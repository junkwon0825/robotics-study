#!/usr/bin/env python3
"""
6단계 블록 1: 큐브 크기·잡기 물리 시험 (MoveIt 없이, 관절 목표를 컨트롤러에 직접 보낸다).

전제: `ros2 launch see2pick_bringup see2pick.launch.py layout:=grasp_test cube_size:=<s> ...` 실행 중.
red_cube를 scene.GRASP_TEST_XY에 둔 고정 배치다. 이 시험은 물리 확인용이라 큐브 위치를 Gazebo 실제
자세(gz-transport)로 다시 놓고 판정한다. 집기 노드(pick_controller)와 달리 인식 결과를 쓰지 않는다.

회차마다:
  1) 그리퍼 열기(0.019) → 대기 높이 z_pre 수직 자세로 이동
  2) red_cube를 (x, y, s/2, yaw)로 다시 놓고(set_pose) 1 s 정착
  3) z_grasp까지 수직 직선 하강(해석적 IK 점 여러 개, FollowJointTrajectory)
  4) 그리퍼 닫기(−0.010) → 1.5 s 뒤 /joint_states의 gripper_left_joint 기록
  5) z_grasp + lift까지 수직 직선 상승 → 실제 자세 기록 → hold초 유지 → 다시 기록
  6) 그리퍼 열어 놓고 대기 높이로 복귀

판정(실제 자세):
  lifted = (유지 끝 큐브 z − 처음 z) ≥ lift − 0.005
  slip   = 유지 중 큐브 z 하강 > 2 mm, 또는 상승량이 lift보다 5 mm 넘게 모자람(그러나 5 mm 넘게는 듦)
  closed_full = gripper_left_joint ≤ empty_q (다 닫힘 = 못 잡음)

사용: python3 grasp_test.py --size 0.03 --trials 5 --out docs/data/stage6/grasp_size030.csv
"""

import argparse
import csv
import math
import threading
import time

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from see2pick_bringup import scene
from see2pick_manipulation import ik
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


def dur(t):
    return Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))


class GraspTest(Node):

    def __init__(self, world):
        super().__init__('grasp_test')
        self.world = world
        self.arm = ActionClient(self, FollowJointTrajectory,
                                '/arm_controller/follow_joint_trajectory')
        self.grip = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd')
        self.lock = threading.Lock()
        self.joints = {}
        self.truth = {}
        self.create_subscription(JointState, '/joint_states', self._on_js, 10)
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, f'/world/{world}/pose/info', self._on_pose_v)

    def _on_js(self, msg):
        with self.lock:
            self.joints.update(zip(msg.name, msg.position))

    def _on_pose_v(self, msg):
        with self.lock:
            for p in msg.pose:
                if p.name in scene.CUBE_NAMES:
                    self.truth[p.name] = (p.position.x, p.position.y, p.position.z,
                                          p.orientation.x, p.orientation.y, p.orientation.z,
                                          p.orientation.w)

    def q(self, name):
        with self.lock:
            return self.joints.get(name, math.nan)

    def cube(self, name='red_cube'):
        with self.lock:
            return self.truth.get(name)

    @staticmethod
    def wait(fut, timeout):
        t_end = time.monotonic() + timeout
        while not fut.done():
            if time.monotonic() > t_end:
                raise TimeoutError('action timeout')
            time.sleep(0.01)
        return fut.result()

    def send(self, client, goal, timeout=20.0):
        if not client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('action server 없음')
        gh = self.wait(client.send_goal_async(goal), timeout)
        if not gh.accepted:
            raise RuntimeError('goal 거부')
        return self.wait(gh.get_result_async(), timeout).result

    def move(self, qs, duration):
        """qs: 관절값 목록(점 여러 개면 duration 동안 고르게)."""
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = ik.ARM_JOINTS
        n = len(qs)
        for i, q in enumerate(qs):
            pt = JointTrajectoryPoint()
            pt.positions = list(q)
            pt.time_from_start = dur(duration * (i + 1) / n)
            g.trajectory.points.append(pt)
        r = self.send(self.arm, g, duration + 20.0)
        return r.error_code

    def gripper(self, pos, effort):
        g = GripperCommand.Goal()
        g.command.position = pos
        g.command.max_effort = effort
        return self.send(self.grip, g)

    def set_cube(self, x, y, z, yaw, name='red_cube'):
        req = Pose()
        req.name = name
        req.position.x, req.position.y, req.position.z = x, y, z
        req.orientation.z, req.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        for _ in range(10):
            ok, rep = self.gz.request(f'/world/{self.world}/set_pose', req, Pose, Boolean, 3000)
            if ok and rep.data:
                return True
            time.sleep(0.3)
        return False


def tilt_deg(q):
    """큐브 z축과 world z의 각도 [deg] (쿼터니언 x, y, z, w)."""
    x, y, z, w = q
    zz = 1 - 2 * (x * x + y * y)
    return math.degrees(math.acos(max(-1.0, min(1.0, zz))))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--size', type=float, required=True)
    ap.add_argument('--trials', type=int, default=5)
    ap.add_argument('--yaw', type=float, default=0.0, help='큐브 yaw [deg] (그리퍼와의 각)')
    ap.add_argument('--z-pre', type=float, default=0.065)
    ap.add_argument('--z-grasp', type=float, default=0.026)
    ap.add_argument('--lift', type=float, default=0.05)
    ap.add_argument('--hold', type=float, default=2.0)
    ap.add_argument('--open', type=float, default=0.019)
    ap.add_argument('--close', type=float, default=-0.010)
    ap.add_argument('--effort', type=float, default=1.0)
    ap.add_argument('--empty-q', type=float, default=-0.0095)
    ap.add_argument('--settle', type=float, default=1.5)
    ap.add_argument('--world', default=scene.WORLD_NAME)
    ap.add_argument('--label', default='')
    ap.add_argument('--out', required=True)
    ap.add_argument('--plan', default='',
                    help='회차별 CSV(dx_mm, dy_mm, yaw_deg[, tag]): 그리퍼 목표는 GRASP_TEST_XY 그대로, '
                         '큐브를 (x+dx, y+dy, yaw)에 둔다. 주면 --trials·--yaw 대신 쓴다(E3·E4)')
    a = ap.parse_args()
    plan = None
    if a.plan:
        with open(a.plan) as fh:
            plan = list(csv.DictReader(fh))
        a.trials = len(plan)

    rclpy.init()
    node = GraspTest(a.world)
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    x, y = scene.GRASP_TEST_XY
    s = a.size
    yaw = math.radians(a.yaw)
    q_pre = ik.topdown_ik(x, y, a.z_pre)[0]
    down = ik.vertical_line(x, y, a.z_pre, a.z_grasp)
    up = ik.vertical_line(x, y, a.z_grasp, a.z_grasp + a.lift)
    if down is None or up is None:
        raise SystemExit('IK 해 없음')

    t_wait = time.monotonic() + 30
    while node.cube() is None or math.isnan(node.q('gripper_left_joint')):
        if time.monotonic() > t_wait:
            raise SystemExit('/joint_states 또는 큐브 자세 없음')
        time.sleep(0.1)

    rows = []
    for k in range(a.trials):
        node.gripper(a.open, a.effort)
        node.move([q_pre], 3.0)
        time.sleep(0.5)
        dx = dy = 0.0
        yaw_k, tag = yaw, ''
        if plan is not None:
            dx, dy = float(plan[k]['dx_mm']) / 1000, float(plan[k]['dy_mm']) / 1000
            yaw_k, tag = math.radians(float(plan[k]['yaw_deg'])), plan[k].get('tag', '')
        node.set_cube(x + dx, y + dy, s / 2, yaw_k)
        time.sleep(a.settle)
        c0 = node.cube()
        node.move(down, 2.0)
        time.sleep(0.3)
        res = node.gripper(a.close, a.effort)
        time.sleep(1.5)
        q_grip = node.q('gripper_left_joint')
        node.move(up, 2.0)
        time.sleep(0.2)
        c1 = node.cube()
        time.sleep(a.hold)
        c2 = node.cube()
        q_grip_end = node.q('gripper_left_joint')
        rise = c2[2] - c0[2]
        drop_in_hold = c1[2] - c2[2]
        lifted = rise >= a.lift - 0.005
        slip = drop_in_hold > 0.002 or (0.005 < rise < a.lift - 0.005)
        row = {'label': a.label, 'size': s, 'yaw_deg': f'{math.degrees(yaw_k):.2f}', 'trial': k,
               'dx_mm': f'{dx * 1000:.2f}', 'dy_mm': f'{dy * 1000:.2f}', 'tag': tag,
               'z_grasp': a.z_grasp, 'close_cmd': a.close, 'reached_goal': int(res.reached_goal),
               'q_grip_after_close': f'{q_grip:.5f}', 'q_grip_after_hold': f'{q_grip_end:.5f}',
               'closed_full': int(q_grip <= a.empty_q),
               'cube_z0': f'{c0[2]:.4f}', 'cube_z_after_lift': f'{c1[2]:.4f}',
               'cube_z_after_hold': f'{c2[2]:.4f}', 'rise_m': f'{rise:.4f}',
               'drop_in_hold_m': f'{drop_in_hold:.4f}',
               'xy_shift_mm': f'{1000 * math.hypot(c2[0] - c0[0], c2[1] - c0[1]):.1f}',
               'tilt_after_hold_deg': f'{tilt_deg(c2[3:]):.1f}',
               'lifted': int(lifted), 'slip': int(slip)}
        rows.append(row)
        print(' '.join(f'{k}={v}' for k, v in row.items()), flush=True)
        node.gripper(a.open, a.effort)
        time.sleep(1.0)
        node.move([q_pre], 1.5)

    with open(a.out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    n_ok = sum(r['lifted'] for r in rows)
    print(f'SUMMARY size={s} yaw={a.yaw} lifted {n_ok}/{len(rows)} '
          f'slip {sum(r["slip"] for r in rows)} closed_full {sum(r["closed_full"] for r in rows)}')
    ex.shutdown()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
