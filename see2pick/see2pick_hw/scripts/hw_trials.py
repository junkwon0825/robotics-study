#!/usr/bin/env python3
"""
mock_hw 궤적 추종 시험: MoveIt(move_group /move_action)으로 정해진 자세 5개를 왕복하고 결과를 CSV로 남긴다.

  ros2 launch see2pick_hw mock_hw.launch.py delay_cycles:=2 time_constant:=0.05 &
  python3 hw_trials.py --label d2_t0.05 --out trials.csv

동작 순서: P1 → P2 → P3 → P4 → P5 → P4 → P3 → P2 → P1 (처음 P1로 가는 것 포함 9번).
한 동작마다 기록:
  - MoveIt 결과(error_code, 1 = SUCCESS), 계획 시간, 실행 시간(요청 → 결과, monotonic)
  - 추종 오차: /arm_controller/controller_state의 error.positions(기준 궤적 − 측정)를 실행 동안 모아
    관절 최대 |오차|의 최댓값과 RMS
  - 끝 오차: 결과를 받은 순간 /joint_states와 목표의 관절 최대 |차|
"""

import argparse
import csv
import math
import os
import threading
import time

from control_msgs.msg import JointTrajectoryControllerState
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
POSES = {
    'P1': [0.0, -1.0, 0.7, 0.3],      # SRDF home
    'P2': [0.6, -0.4, 0.2, 0.9],
    'P3': [-0.6, 0.2, 0.1, -0.2],
    'P4': [1.0, 0.4, -0.5, 0.6],
    'P5': [-1.0, -0.2, 0.6, 0.4],
}
SEQ = ['P1', 'P2', 'P3', 'P4', 'P5', 'P4', 'P3', 'P2', 'P1']


class Trials(Node):

    def __init__(self):
        super().__init__('hw_trials')
        self.lock = threading.Lock()
        self.js = {}
        self.err = None
        self.client = ActionClient(self, MoveGroup, '/move_action')
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.create_subscription(JointTrajectoryControllerState,
                                 '/arm_controller/controller_state', self.on_state, 50)

    def on_js(self, m):
        with self.lock:
            self.js = dict(zip(m.name, m.position))

    def on_state(self, m):
        with self.lock:
            if self.err is not None and len(m.error.positions) == len(m.joint_names):
                e = dict(zip(m.joint_names, m.error.positions))
                self.err.append([e[j] for j in JOINTS])

    def move(self, target, scaling):
        g = MoveGroup.Goal()
        r = g.request
        r.group_name = 'arm'
        r.num_planning_attempts = 5
        r.allowed_planning_time = 5.0
        r.max_velocity_scaling_factor = scaling
        r.max_acceleration_scaling_factor = scaling
        c = Constraints()
        for j, v in zip(JOINTS, target):
            c.joint_constraints.append(JointConstraint(joint_name=j, position=float(v),
                                                       tolerance_above=1e-3,
                                                       tolerance_below=1e-3, weight=1.0))
        r.goal_constraints.append(c)
        g.planning_options.plan_only = False
        with self.lock:
            self.err = []
        t0 = time.monotonic()
        fut = self.client.send_goal_async(g)
        while not fut.done():
            time.sleep(0.01)
        h = fut.result()
        if not h.accepted:
            return None
        rf = h.get_result_async()
        while not rf.done():
            time.sleep(0.01)
        t1 = time.monotonic()
        res = rf.result().result
        with self.lock:
            errs, self.err = self.err, None
            js = dict(self.js)
        end = max(abs(js.get(j, float('nan')) - v) for j, v in zip(JOINTS, target))
        if errs:
            mx = max(max(abs(x) for x in e) for e in errs)
            rms = math.sqrt(sum(x * x for e in errs for x in e) / (len(errs) * len(JOINTS)))
        else:
            mx = rms = float('nan')
        return {'code': res.error_code.val, 'plan_s': res.planning_time, 'wall_s': t1 - t0,
                'track_max': mx, 'track_rms': rms, 'n_state': len(errs), 'end_err': end}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--label', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--scaling', type=float, default=0.5)
    a = ap.parse_args()
    rclpy.init()
    n = Trials()
    th = threading.Thread(target=rclpy.spin, args=(n,), daemon=True)
    th.start()
    if not n.client.wait_for_server(timeout_sec=60.0):
        raise SystemExit('/move_action 없음')
    time.sleep(1.0)
    new = not os.path.exists(a.out)
    with open(a.out, 'a', newline='') as f:
        w = csv.writer(f)
        if new:
            w.writerow(['label', 'step', 'from', 'to', 'code', 'plan_s', 'wall_s', 'track_max_rad',
                        'track_rms_rad', 'n_state', 'end_err_rad'])
        prev = 'start'
        for i, p in enumerate(SEQ):
            r = n.move(POSES[p], a.scaling)
            if r is None:
                w.writerow([a.label, i, prev, p, 'rejected'] + [''] * 6)
                continue
            w.writerow([a.label, i, prev, p, r['code'], f"{r['plan_s']:.3f}", f"{r['wall_s']:.3f}",
                        f"{r['track_max']:.4f}", f"{r['track_rms']:.4f}", r['n_state'],
                        f"{r['end_err']:.4f}"])
            f.flush()
            print(f"[{a.label}] {prev}->{p} code {r['code']} wall {r['wall_s']:.2f} s "
                  f"track max {r['track_max']:.3f} end {r['end_err']:.4f}", flush=True)
            prev = p
    # spin 스레드가 살아 있는 채로 rclpy.shutdown()을 부르면 종료 때 abort가 나서, 기록을 닫은 뒤 바로 끝낸다
    os._exit(0)


if __name__ == '__main__':
    main()
