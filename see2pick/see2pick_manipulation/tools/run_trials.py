#!/usr/bin/env python3
"""
7단계 측정 실행기: seed마다 장면을 다시 만들고 PickCube goal을 하나씩 보낸다.

전제: `ros2 launch see2pick_bringup demo.launch.py detector:=yolo evaluator:=true eval_csv:=...`
실행 중.

회차마다 (장면 초기화는 Gazebo를 직접 쓴다. 이것은 실험 준비이고 집기 제어 입력이 아니다):
  1) 그리퍼 열기 → 팔을 park 자세 [3.0, −1.0, 0.7, 0.3]로 (FollowJointTrajectory)
  2) 큐브 3개를 seed 배치로 옮김(gz set_pose_vector, sampler와 같은 방법) → 도착 확인 → settle초(sim) 대기
  3) 목표 색(빨강→초록→파랑 순환)으로 /pick_cube goal → 결과 기록
판정은 pick_evaluator가 실제 자세로 한다(eval CSV). 이 스크립트의 CSV는 seed·색·goal_id·컨트롤러 결과.

사용: python3 run_trials.py --seeds 4000:4030 --out docs/data/stage7/runs_yolo.csv
"""

import argparse
import csv
import json
import math
import threading
import time

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node as GzNode
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from see2pick_bringup import scene
from see2pick_interfaces.action import PickCube
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

PARK = [3.0, -1.0, 0.7, 0.3]
COLORS = ['red', 'green', 'blue']


def wait(fut, timeout):
    t_end = time.monotonic() + timeout
    while not fut.done():
        if time.monotonic() > t_end:
            return None
        time.sleep(0.01)
    return fut.result()


class Runner(Node):

    def __init__(self, world):
        super().__init__('pick_trials')
        self.world = world
        self.pick = ActionClient(self, PickCube, 'pick_cube')
        self.arm = ActionClient(self, FollowJointTrajectory,
                                '/arm_controller/follow_joint_trajectory')
        self.grip = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd')
        self.lock = threading.Lock()
        self.truth = {}
        self.sim_now = 0.0
        # 회차 정보(seed·색·결과)를 bag에 남기기 위한 토픽. 컨트롤러는 구독하지 않는다.
        self.trial_pub = self.create_publisher(String, '/pick/trial', 10)
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, f'/world/{world}/pose/info', self._on_pose)
        self.gz.subscribe(WorldStatistics, f'/world/{world}/stats', self._on_stats)

    def _on_pose(self, msg):
        with self.lock:
            for p in msg.pose:
                if p.name in scene.CUBE_NAMES:
                    self.truth[p.name] = (p.position.x, p.position.y, p.position.z)

    def _on_stats(self, msg):
        with self.lock:
            self.sim_now = msg.sim_time.sec + msg.sim_time.nsec * 1e-9

    def action(self, client, goal, timeout):
        client.wait_for_server(timeout_sec=10.0)
        gh = wait(client.send_goal_async(goal), 10.0)
        if gh is None or not gh.accepted:
            return None, None
        return gh, wait(gh.get_result_async(), timeout)

    def reset_arm(self):
        g = GripperCommand.Goal()
        g.command.position, g.command.max_effort = 0.019, 1.0
        self.action(self.grip, g, 10.0)
        time.sleep(0.5)
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']
        g.trajectory.points = [JointTrajectoryPoint(positions=PARK,
                                                    time_from_start=Duration(sec=4))]
        self.action(self.arm, g, 30.0)

    def set_poses(self, poses):
        req = Pose_V()
        for name, (x, y, z, yaw) in poses.items():
            p = req.pose.add()
            p.name = name
            p.position.x, p.position.y, p.position.z = x, y, z
            p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        for _ in range(10):
            ok, rep = self.gz.request(f'/world/{self.world}/set_pose_vector', req, Pose_V,
                                      Boolean, 3000)
            if ok and rep.data:
                return True
            time.sleep(0.3)
        return False

    def place(self, seed, r_max, settle, settle_timeout=30.0, n_cubes=3):
        layout = scene.layout_for(seed, n_cubes=n_cubes, r_max=r_max)
        # 모든 큐브를 먼저 치운다. n_cubes=1이면 나머지 둘은 치운 자리(시야·작업 영역 밖)에 남는다.
        away = {n: (1.0 + 0.1 * k, 1.0, scene.CUBE_SIZE / 2, 0.0)
                for k, n in enumerate(scene.CUBE_NAMES)}
        if not (self.set_poses(away) and self.set_poses(layout)):
            raise RuntimeError('set_pose_vector 실패')
        t_end = time.monotonic() + 15.0
        while time.monotonic() < t_end:
            with self.lock:
                ok = all(n in self.truth and math.hypot(self.truth[n][0] - p[0],
                                                        self.truth[n][1] - p[1]) < 0.002
                         for n, p in layout.items())
                t_set = self.sim_now
            if ok:
                break
            time.sleep(0.05)
        else:
            raise RuntimeError(f'seed {seed}: 큐브가 목표 위치에 오지 않음')
        t_end = time.monotonic() + settle_timeout      # /stats가 멈추면 끝나지 않는 것을 막는다
        while time.monotonic() < t_end:
            with self.lock:
                if self.sim_now >= t_set + settle:
                    return layout
            time.sleep(0.02)
        raise RuntimeError(f'seed {seed}: sim 시간이 {settle_timeout} s(wall) 동안 {settle} s 진행하지 않음')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', default='4000:4030', help='a:b 또는 쉼표 목록 4100,4105')
    ap.add_argument('--r-max', type=float, default=scene.R_MAX)
    ap.add_argument('--settle', type=float, default=1.5, help='배치 후 sim 대기 [s]')
    ap.add_argument('--timeout', type=float, default=150.0)
    ap.add_argument('--label', default='')
    ap.add_argument('--colors', default='', help='회차별 색을 고정(쉼표 목록). 비우면 빨강→초록→파랑 순환')
    ap.add_argument('--n-cubes', type=int, default=3, choices=[1, 3],
                    help='1: 큐브 1개 장면(실험 E). 색은 scene.one_cube_color(seed)')
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    if ':' in a.seeds:
        s0, s1 = (int(v) for v in a.seeds.split(':'))
        seeds = list(range(s0, s1))
    else:
        seeds = [int(v) for v in a.seeds.split(',') if v]
    colors = a.colors.split(',') if a.colors else [COLORS[i % 3] for i in range(len(seeds))]
    if a.n_cubes == 1:
        assert not a.colors, '--n-cubes 1에서는 색이 seed로 정해진다'
        colors = [scene.one_cube_color(s).replace('_cube', '') for s in seeds]
    if len(colors) != len(seeds):
        ap.error(f'--colors 개수({len(colors)})가 seed 개수({len(seeds)})와 다르다')
    rclpy.init()
    node = Runner(scene.WORLD_NAME)
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    # wall_start: goal을 보내기 직전 시각, wall_end: 결과를 받은 시각(2026-12-21 정의 변경,
    #   이전 CSV의 wall_start는 결과를 받은 뒤 시각이었다).
    # runner_note: 실행기 쪽 문제(rejected = goal 거부, no_result = 시간 안에 결과 없음).
    #   이때 failure_reason은 컨트롤러 코드가 아니므로 비워 둔다.
    fields = ['label', 'trial', 'seed', 'color', 'goal_id', 'success', 'failure_reason',
              'duration_s', 'motion_path', 'wall_start', 'wall_end', 'runner_note',
              'target_x', 'target_y', 'target_yaw_deg']
    with open(a.out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for i, seed in enumerate(seeds):
            color = colors[i]
            node.reset_arm()
            layout = node.place(seed, a.r_max, a.settle, n_cubes=a.n_cubes)
            tx, ty, _, tyaw = layout[f'{color}_cube']
            wall_start = time.strftime('%H:%M:%S')
            gh, res = node.action(node.pick, PickCube.Goal(color=color), a.timeout)
            row = {'label': a.label, 'trial': i, 'seed': seed, 'color': color,
                   'wall_start': wall_start, 'wall_end': time.strftime('%H:%M:%S'),
                   'target_x': f'{tx:.4f}',
                   'target_y': f'{ty:.4f}', 'target_yaw_deg': f'{math.degrees(tyaw):.1f}'}
            if gh is not None:
                row['goal_id'] = ''.join(f'{b:02x}' for b in gh.goal_id.uuid)
            if res is None:
                row.update(success=0, runner_note='rejected' if gh is None else 'no_result')
            else:
                r = res.result
                row.update(success=int(r.success), failure_reason=r.failure_reason,
                           duration_s=f'{r.duration_s:.2f}', motion_path=r.motion_path)
            w.writerow(row)
            f.flush()
            node.trial_pub.publish(String(data=json.dumps(row)))
            print(f"[{i:2d}] seed {seed} {color:5s} success={row['success']} "
                  f"reason={row.get('failure_reason', '')!r} {row.get('duration_s', '')} s "
                  f"{row.get('motion_path', '')}", flush=True)
            time.sleep(1.0)
        node.reset_arm()
    ex.shutdown()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
