"""
pick_controller: PickCube 액션 서버. 지정한 색의 큐브를 위에서 수직으로 집어 들고 유지한다.

입력(제어에 쓰는 것): /cube_estimates (인식 결과, vision_msgs/Detection3DArray), /joint_states.
  Gazebo 실제 자세(/cube_truth)는 구독하지 않는다(공정성 규칙: 실제 자세는 평가 노드만 쓴다).
출력: 액션 /pick_cube (see2pick_interfaces/action/PickCube), 이벤트 /pick/events (std_msgs/String JSON,
  평가 노드가 지연·위치 오차를 계산할 때 쓴다).

단계 (feedback.phase):
  detect   goal을 받은 뒤 새로 들어온 /cube_estimates n_frames개에서 목표 색 위치의 중앙값
  approach 해석적 IK(ik.py)로 대기 높이 z_pre 관절값 → MoveIt(OMPL) 계획 → /execute_trajectory 실행
           → 그리퍼 열기
  descend  수직 직선 하강(IK 점 여러 개) → MoveIt /check_state_validity로 점마다 충돌 검사 → 실행
  grasp    그리퍼 닫기 → /joint_states의 gripper_left_joint로 쥠/빈 손 판정
  lift     수직 직선 상승 lift_height
  hold     hold_s(sim 시간) 동안 그리퍼 관절을 보며 유지(다 닫히면 떨어뜨린 것)
MoveIt 계획·실행이 실패하면 같은 관절 목표를 /arm_controller/follow_joint_trajectory로 직접 보낸다
(대체 경로, result.motion_path에 fjt로 기록).

planning scene: 책상(z ≤ 0 상자)을 충돌 물체로 넣고, 목표가 아닌 큐브는 인식 위치에 상자로 넣는다.
"""

import json
import math
import threading
import time

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (CollisionObject, Constraints, JointConstraint, PlanningScene,
                             RobotState, RobotTrajectory)
from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from see2pick_interfaces.action import PickCube
from see2pick_manipulation import ik
from see2pick_manipulation import pick_logic as L
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Float64, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from vision_msgs.msg import Detection3DArray

MOVEIT_SUCCESS = 1
CUBE_SIZE = 0.03


class PickTimeout(Exception):
    pass


def dur(t):
    return Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))


class PickController(Node):

    def __init__(self):
        super().__init__('pick_controller')
        P = self.declare_parameter
        P('z_pre', 0.065)               # 대기(접근 전) end_effector_link 높이 [m]
        P('grasp_z_offset', 0.011)      # 잡기 높이 = 추정 큐브 중심 z + 이 값 (0.015 + 0.011 = 0.026)
        P('lift_height', 0.05)
        P('hold_s', 2.0)                # sim 시간
        P('velocity_scaling', 0.3)      # MoveIt max_velocity/acceleration_scaling_factor
        P('max_joint_vel', 5.0)         # joint_limits.yaml 값 [rad/s] (대체 경로 시간 계산용)
        P('line_time_s', 2.0)           # 수직 하강/상승 시간(velocity_scaling 0.3 기준) [s]
        P('line_step_m', 0.005)
        P('max_tilt_deg', 20.0)         # 대기·들기 자세에서 수직 해가 없을 때 허용하는 기울기
        #                                 (잡기 높이는 항상 수직: 하강 끝점 기울기 0이 아니면 IK 실패)
        P('gripper_open', 0.010)
        P('gripper_close', -0.010)
        P('gripper_effort', 1.0)
        P('gripper_settle_s', 1.5)      # 닫기 명령 후 판정까지 sim 시간
        P('empty_q', -0.0093)           # 잡기 직후 gripper_left_joint ≤ 이 값이면 빈 손
        P('dropped_q', -0.0099)         # 유지 끝 gripper_left_joint ≤ 이 값(닫힘 끝)이면 떨어뜨림
        P('n_frames', 5)
        P('detect_timeout_s', 5.0)      # wall
        P('goal_timeout_s', 90.0)       # wall, goal 전체
        P('action_timeout_s', 30.0)     # wall, 하위 액션 하나
        P('planning_time_s', 2.0)
        P('use_moveit', True)
        P('add_other_cubes', True)
        P('table_top_z', -0.002)
        self.p = lambda n: self.get_parameter(n).value

        self.cb_action = ReentrantCallbackGroup()
        self.cb_sub = MutuallyExclusiveCallbackGroup()
        self.lock = threading.Lock()
        self.est = []                  # [(recv_mono_ns, stamp_sec, {cls: (x, y, z)})]
        self.joints = {}
        self.busy = False
        self.scene_ids = set()         # planning scene에 넣어 둔 큐브 충돌 물체 id
        self.active_gh = None          # 진행 중인 하위 goal(시간 초과 때 취소)
        self.create_subscription(Detection3DArray, '/cube_estimates', self._on_est, 10,
                                 callback_group=self.cb_sub)
        self.create_subscription(JointState, '/joint_states', self._on_js, 10,
                                 callback_group=self.cb_sub)
        self.events = self.create_publisher(String, '/pick/events', 10)
        # 그리퍼 명령 기록용(데이터셋 action). 보낸 목표 위치를 그대로 내보낸다. 제어에는 쓰지 않는다.
        self.grip_cmd_pub = self.create_publisher(Float64, '/pick/gripper_cmd', 10)

        cg = self.cb_action
        self.move_group = ActionClient(self, MoveGroup, '/move_action', callback_group=cg)
        self.execute = ActionClient(self, ExecuteTrajectory, '/execute_trajectory',
                                    callback_group=cg)
        self.fjt = ActionClient(self, FollowJointTrajectory,
                                '/arm_controller/follow_joint_trajectory', callback_group=cg)
        self.gripper = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd',
                                    callback_group=cg)
        self.apply_scene = self.create_client(ApplyPlanningScene, '/apply_planning_scene',
                                              callback_group=cg)
        self.validity = self.create_client(GetStateValidity, '/check_state_validity',
                                           callback_group=cg)
        self.server = ActionServer(self, PickCube, 'pick_cube', self._execute,
                                   goal_callback=self._on_goal,
                                   cancel_callback=lambda _: CancelResponse.REJECT,
                                   callback_group=cg)
        self.get_logger().info('pick_cube 액션 서버 준비')

    # ---------------- 구독 ----------------
    def _on_est(self, msg):
        t = time.monotonic_ns()
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        d = {}
        for det in msg.detections:
            if det.results:
                h = det.results[0]
                p = h.pose.pose.position
                d[h.hypothesis.class_id] = (p.x, p.y, p.z)
        with self.lock:
            self.est.append((t, st, d))
            if len(self.est) > 100:
                self.est.pop(0)

    def _on_js(self, msg):
        with self.lock:
            self.joints.update(zip(msg.name, msg.position))

    def joint(self, name):
        with self.lock:
            return self.joints.get(name, math.nan)

    def arm_q(self):
        with self.lock:
            return [self.joints.get(j, math.nan) for j in ik.ARM_JOINTS]

    # ---------------- 대기 도구 ----------------
    def _check_deadline(self):
        if time.monotonic() > self.deadline:
            raise PickTimeout()

    def _wait_future(self, fut, timeout=None):
        t_end = time.monotonic() + (timeout or float(self.p('action_timeout_s')))
        while not fut.done():
            if time.monotonic() > min(t_end, self.deadline):
                raise PickTimeout()
            time.sleep(0.005)
        return fut.result()

    def sleep_sim(self, sec):
        """Sim 시간으로 sec초 기다린다(use_sim_time). 시간이 멈추면 deadline에서 끝난다."""
        t_end = self.get_clock().now().nanoseconds + int(sec * 1e9)
        while self.get_clock().now().nanoseconds < t_end:
            self._check_deadline()
            time.sleep(0.01)

    def _action(self, client, goal, timeout=None):
        if not client.wait_for_server(timeout_sec=5.0):
            return None
        gh = self._wait_future(client.send_goal_async(goal), timeout)
        if not gh.accepted:
            return None
        self.active_gh = gh
        res = self._wait_future(gh.get_result_async(), timeout).result
        self.active_gh = None
        return res

    def _cancel_active(self):
        """시간 초과 때 진행 중인 하위 goal(궤적 실행·그리퍼)을 취소한다. 결과는 최대 2 s 기다린다."""
        gh, self.active_gh = self.active_gh, None
        if gh is None:
            return False
        fut = gh.cancel_goal_async()
        t_end = time.monotonic() + 2.0
        while not fut.done() and time.monotonic() < t_end:
            time.sleep(0.01)
        return True

    def _mark_cmd(self):
        if self.info.get('t_first_cmd_ns') is None:
            self.info['t_first_cmd_ns'] = time.monotonic_ns()

    # ---------------- 인식 ----------------
    def detect(self, cls, t_start_ns):
        """Goal 수락 이후 들어온 프레임 n_frames개의 목표 위치 중앙값. 부족하면 None."""
        n = int(self.p('n_frames'))
        t_end = time.monotonic() + float(self.p('detect_timeout_s'))
        while time.monotonic() < t_end:
            with self.lock:
                frames = [f for f in self.est if f[0] > t_start_ns]
            hits = [f for f in frames if cls in f[2]]
            if len(hits) >= n:
                hits = hits[-n:]
                pts = [f[2][cls] for f in hits]
                others = {}
                for c in L.COLORS.values():
                    if c != cls:
                        o = [f[2][c] for f in hits if c in f[2]]
                        if o:
                            others[c] = L.median_xyz(o)
                return {'xyz': L.median_xyz(pts), 'spread_mm': L.spread_mm(pts),
                        'n': n, 'n_frames_seen': len(frames),
                        'last_stamp': hits[-1][1], 'last_recv_ns': hits[-1][0],
                        'stamps': [f[1] for f in hits], 'others': others}
            self._check_deadline()
            time.sleep(0.01)
        return None

    # ---------------- planning scene ----------------
    def update_scene(self, others):
        if not self.apply_scene.wait_for_service(timeout_sec=2.0):
            return False
        sc = PlanningScene()
        sc.is_diff = True
        objs = []
        table = CollisionObject()
        table.header.frame_id = 'world'
        table.id = 'table'
        box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[1.0, 1.0, 0.02])
        pose = Pose()
        pose.position.z = float(self.p('table_top_z')) - 0.01
        pose.orientation.w = 1.0
        table.primitives, table.primitive_poses = [box], [pose]
        table.operation = CollisionObject.ADD
        objs.append(table)
        for c in L.COLORS.values():
            o = CollisionObject()
            o.header.frame_id = 'world'
            o.id = c
            if self.p('add_other_cubes') and c in others:
                x, y, z = others[c]
                b = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[CUBE_SIZE] * 3)
                ps = Pose()
                ps.position.x, ps.position.y, ps.position.z = x, y, z
                ps.orientation.w = 1.0
                o.primitives, o.primitive_poses = [b], [ps]
                o.operation = CollisionObject.ADD
            elif c in self.scene_ids:
                o.operation = CollisionObject.REMOVE   # 없는 물체를 지우면 apply가 실패한다
            else:
                continue
            objs.append(o)
        sc.world.collision_objects = objs
        req = ApplyPlanningScene.Request(scene=sc)
        res = self._wait_future(self.apply_scene.call_async(req), 5.0)
        ok = bool(res and res.success)
        if ok:
            self.scene_ids = {o.id for o in objs
                              if o.operation == CollisionObject.ADD and o.id != 'table'}
        return ok

    # ---------------- 팔 이동 ----------------
    def _fjt(self, qs, times):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = ik.ARM_JOINTS
        for q, t in zip(qs, times):
            pt = JointTrajectoryPoint(positions=list(q), time_from_start=dur(t))
            g.trajectory.points.append(pt)
        self._mark_cmd()
        r = self._action(self.fjt, g, times[-1] + 20.0)
        return r is not None and r.error_code == 0

    def _execute_moveit(self, jt):
        g = ExecuteTrajectory.Goal()
        g.trajectory = RobotTrajectory(joint_trajectory=jt)
        self._mark_cmd()
        r = self._action(self.execute, g)
        return r is not None and r.error_code.val == MOVEIT_SUCCESS

    def move_to(self, q_goal, label, fallback=True):
        """관절 목표를 MoveIt으로 계획+실행. 실패하면(fallback일 때) FJT 직접. 반환 (성공, 경로)."""
        scale = float(self.p('velocity_scaling'))
        if self.p('use_moveit'):
            g = MoveGroup.Goal()
            r = g.request
            r.group_name = 'arm'
            r.num_planning_attempts = 3
            r.allowed_planning_time = float(self.p('planning_time_s'))
            r.max_velocity_scaling_factor = scale
            r.max_acceleration_scaling_factor = scale
            r.start_state.is_diff = True
            c = Constraints()
            for name, v in zip(ik.ARM_JOINTS, q_goal):
                c.joint_constraints.append(JointConstraint(
                    joint_name=name, position=float(v), tolerance_above=1e-3,
                    tolerance_below=1e-3, weight=1.0))
            r.goal_constraints = [c]
            g.planning_options.plan_only = True
            t0 = time.monotonic_ns()
            res = self._action(self.move_group, g)
            self.info['plan_ms'][label] = (time.monotonic_ns() - t0) / 1e6
            if res is not None and res.error_code.val == MOVEIT_SUCCESS:
                if self._execute_moveit(res.planned_trajectory.joint_trajectory):
                    return True, 'moveit'
                self.info['notes'].append(f'{label}: moveit execute 실패')
            else:
                code = None if res is None else res.error_code.val
                self.info['notes'].append(f'{label}: moveit plan 실패 code={code}')
            if not fallback:
                return False, 'none'
        q0 = self.arm_q()
        t = L.joint_move_time(q0, q_goal, float(self.p('max_joint_vel')), scale, 1.0)
        t = max(t, 3.0)
        return self._fjt([q_goal], [t]), 'fjt'

    def line_ok(self, qs):
        """충돌 검사(MoveIt): 모든 점이 유효하면 True, 충돌이 있으면 False, 서비스가 없으면 None."""
        if not self.validity.wait_for_service(timeout_sec=2.0):
            return None
        for q in qs:
            req = GetStateValidity.Request()
            req.group_name = 'arm'
            req.robot_state = RobotState(is_diff=True)
            req.robot_state.joint_state.name = list(ik.ARM_JOINTS)
            req.robot_state.joint_state.position = [float(v) for v in q]
            res = self._wait_future(self.validity.call_async(req), 5.0)
            if res is None:
                return None
            if not res.valid:
                pairs = sorted({f'{c.contact_body_1}-{c.contact_body_2}' for c in res.contacts})
                self.info['notes'].append(f'충돌 접촉: {",".join(pairs) or "?"}')
                return False
        return True

    def move_line(self, qs, label):
        """수직 직선(IK 점 목록). MoveIt 충돌 검사 후 /execute_trajectory, 안 되면 FJT 직접."""
        T = float(self.p('line_time_s')) * 0.3 / float(self.p('velocity_scaling'))
        times = [T * (i + 1) / len(qs) for i in range(len(qs))]
        if self.p('use_moveit'):
            ok = self.line_ok(qs)
            if ok is False:
                self.info['notes'].append(f'{label}: 충돌 검사 실패')
                return False, 'collision'
            if ok:
                jt = JointTrajectory(joint_names=list(ik.ARM_JOINTS))
                for q, t in zip(qs, times):
                    jt.points.append(JointTrajectoryPoint(positions=[float(v) for v in q],
                                                          time_from_start=dur(t)))
                if self._execute_moveit(jt):
                    return True, 'moveit'
                self.info['notes'].append(f'{label}: moveit execute 실패')
            else:
                self.info['notes'].append(f'{label}: check_state_validity 없음')
        return self._fjt(qs, times), 'fjt'

    def grip(self, pos):
        g = GripperCommand.Goal()
        g.command.position = float(pos)
        g.command.max_effort = float(self.p('gripper_effort'))
        self.grip_cmd_pub.publish(Float64(data=float(pos)))
        return self._action(self.gripper, g)

    # ---------------- 액션 ----------------
    def _on_goal(self, goal):
        if L.normalize_color(goal.color) is None:
            self.get_logger().warn(f'모르는 색: {goal.color!r}')
            return GoalResponse.REJECT
        with self.lock:
            if self.busy:
                self.get_logger().warn('이미 실행 중인 goal이 있어 거부')
                return GoalResponse.REJECT
            self.busy = True
        return GoalResponse.ACCEPT

    def _publish_event(self, kind, **kw):
        # sim_ns: 이 이벤트의 sim 시간(/clock). 데이터셋 episode 경계에 쓴다(지연 계산에는 쓰지 않음).
        kw['sim_ns'] = self.get_clock().now().nanoseconds
        self.events.publish(String(data=json.dumps({'event': kind, **kw})))

    def _execute(self, gh):
        try:
            return self._run(gh)
        finally:
            with self.lock:
                self.busy = False

    def _run(self, gh):
        t0 = time.monotonic()
        t0_ns = time.monotonic_ns()
        self.deadline = t0 + float(self.p('goal_timeout_s'))
        cls = L.normalize_color(gh.request.color)
        gid = ''.join(f'{b:02x}' for b in gh.goal_id.uuid)
        self.info = {'goal_id': gid, 'cls': cls, 't_goal_ns': t0_ns, 't_first_cmd_ns': None,
                     'phase_s': {}, 'plan_ms': {}, 'paths': {}, 'notes': [],
                     'lift_height': float(self.p('lift_height'))}   # 평가 노드 성공 기준과 맞춤
        self._publish_event('start', goal_id=gid, cls=cls, t_goal_ns=t0_ns)
        st = {'detected': None, 'ik_ok': None, 'plan_ok': None, 'grasp': None, 'hold': None}
        timed_out = False
        phase_t = [time.monotonic()]

        def phase(name):
            now = time.monotonic()
            if self.info.get('_phase'):
                self.info['phase_s'][self.info['_phase']] = round(now - phase_t[0], 3)
            phase_t[0] = now
            self.info['_phase'] = name
            fb = PickCube.Feedback(phase=name)
            gh.publish_feedback(fb)
            self.get_logger().info(f'[{cls}] {name}')

        try:
            phase('detect')
            det = self.detect(cls, t0_ns)
            st['detected'] = det is not None
            if not det:
                raise StopIteration
            x, y, z = det['xyz']
            self.info.update({'est_xyz': det['xyz'], 'est_spread_mm': det['spread_mm'],
                              'last_frame_stamp': det['last_stamp'],
                              'last_frame_recv_ns': det['last_recv_ns'],
                              'frame_stamps': det['stamps'],
                              'n_frames_seen': det['n_frames_seen']})
            zg = z + float(self.p('grasp_z_offset'))
            zp = float(self.p('z_pre'))
            zl = zg + float(self.p('lift_height'))
            mt = math.radians(float(self.p('max_tilt_deg')))
            stp = float(self.p('line_step_m'))
            down = ik.vertical_line(x, y, zp, zg, stp, mt)
            up = ik.vertical_line(x, y, zg, zl, stp, mt)
            q_pre_s = [down[0]] if down else []
            st['ik_ok'] = (down is not None and up is not None
                           and ik.line_max_tilt(down[-1:]) < 1e-9)
            if st['ik_ok']:
                self.info['tilt_deg'] = {'pre': math.degrees(ik.line_max_tilt(down[:1])),
                                         'lift_top': math.degrees(ik.line_max_tilt(up[-1:]))}
            self.info['t_ik_done_ns'] = time.monotonic_ns()
            if not st['ik_ok']:
                raise StopIteration
            if self.p('use_moveit'):
                self.info['scene_ok'] = self.update_scene(det['others'])

            phase('approach')
            ok, self.info['paths']['approach'] = self.move_to(q_pre_s[0], 'approach')
            if not ok:
                st['plan_ok'] = False
                raise StopIteration
            self.grip(self.p('gripper_open'))
            self.sleep_sim(0.5)

            phase('descend')
            ok, self.info['paths']['descend'] = self.move_line(down, 'descend')
            st['plan_ok'] = ok
            if not ok:
                raise StopIteration

            phase('grasp')
            self.grip(self.p('gripper_close'))
            self.sleep_sim(float(self.p('gripper_settle_s')))
            q = self.joint('gripper_left_joint')
            self.info['q_grip_after_close'] = q
            st['grasp'] = L.gripper_holding(q, float(self.p('empty_q')))
            if not st['grasp']:
                raise StopIteration

            phase('lift')
            ok, self.info['paths']['lift'] = self.move_line(up, 'lift')
            if not ok:
                st['plan_ok'] = False
                raise StopIteration

            phase('hold')
            q_min = self.joint('gripper_left_joint')
            t_end = self.get_clock().now().nanoseconds + int(float(self.p('hold_s')) * 1e9)
            while self.get_clock().now().nanoseconds < t_end:
                self._check_deadline()
                q_min = min(q_min, self.joint('gripper_left_joint'))
                time.sleep(0.02)
            q_end = self.joint('gripper_left_joint')
            self.info['q_grip_min_hold'] = q_min
            self.info['q_grip_end_hold'] = q_end
            # 7단계 수정(1회): 유지 중 최솟값 대신 유지 끝 값이 닫힘 끝(dropped_q)에 있을 때만 떨어뜨린 것으로 본다.
            # 쥔 채로도 손가락이 큐브를 파고들어 최솟값이 empty_q를 넘는 일이 잦았다(docs/stage7_report.md 3절).
            st['hold'] = L.gripper_holding(q_end, float(self.p('dropped_q')))
        except StopIteration:
            pass
        except PickTimeout:
            timed_out = True
            if self._cancel_active():
                self.info['notes'].append('timeout: 진행 중인 하위 goal 취소')
        phase('done')
        self.info['phase_s'].pop('done', None)
        reason = L.classify_failure(st['detected'], st['ik_ok'], st['plan_ok'], st['grasp'],
                                    st['hold'], timed_out)
        if reason in ('empty_grasp', 'plan_failed', 'timeout') and st['ik_ok']:
            # 그리퍼를 열고 대기 높이로 올려 둔다(다음 시도를 위해, 결과에는 영향 없음).
            # MoveIt을 쓸 때는 충돌 검사된 계획으로만 움직이고, 계획이 안 되면 움직이지 않는다.
            try:
                self.deadline = time.monotonic() + 30.0
                self.grip(self.p('gripper_open'))
                if self.p('use_moveit'):
                    ok, path = self.move_to(q_pre_s[0], 'cleanup', fallback=False)
                    if not ok:
                        self.info['notes'].append('cleanup: 계획 실패, 이동하지 않음')
                else:
                    self._fjt([q_pre_s[0]], [2.0])
            except PickTimeout:
                self._cancel_active()
        res = PickCube.Result()
        res.success = reason == ''
        res.failure_reason = reason
        res.duration_s = float(time.monotonic() - t0)
        res.motion_path = ','.join(f'{k}:{v}' for k, v in self.info['paths'].items())
        self.info.pop('_phase', None)
        self.info.update({'reason': reason, 'duration_s': res.duration_s,
                          'stages': st, 'motion_path': res.motion_path})
        res.detail_json = json.dumps(self.info)
        self._publish_event('end', **self.info)
        self.get_logger().info(f'[{cls}] 결과 success={res.success} reason={reason!r} '
                               f'{res.duration_s:.1f} s path={res.motion_path}')
        if res.success:
            gh.succeed()
        else:
            gh.abort()
        return res


def main(args=None):
    rclpy.init(args=args)
    node = PickController()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
