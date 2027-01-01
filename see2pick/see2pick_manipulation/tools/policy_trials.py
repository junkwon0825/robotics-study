#!/usr/bin/env python3
"""
학습한 정책의 폐루프 평가(시스템 Python, ROS 2). policy_server.py(lerobot venv)와 로컬 TCP로 통신한다.

전제: demo.launch.py(evaluator:=true)가 떠 있고, policy_server.py가 --port에서 기다린다.
회차마다:
  1) run_trials.py와 같은 방법으로 팔 park·그리퍼 열기, 큐브를 seed 배치로 옮김(실험 준비)
  2) /pick/events 'start'(평가 노드가 실제 자세 기록 시작)
     → 정책 루프 duration_s(sim) 동안 10 Hz:
     최신 /camera/image + /joint_states(관절 4 + 그리퍼) → 서버 → action[5]
     팔: /arm_controller/joint_trajectory에 점 1개(time_from_start = 1/fps)
     그리퍼: 목표가 바뀌면 GripperCommand
  3) /pick/events 'end' → 평가 노드가 실제 자세로 판정(끝 시각에 5 cm 들려 있으면 성공)
정책 입력은 이미지와 관절값뿐이다(/cube_truth·/cube_estimates를 쓰지 않는다).

사용: python3 policy_trials.py --seeds 4030:4050 --out runs_policy.csv [--duration 25]
"""

import argparse
import bisect
from collections import deque
import csv
import importlib.util
import json
import math
from multiprocessing.connection import Client
import os
import threading
import time
import uuid

from control_msgs.action import GripperCommand
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from see2pick_bringup import scene
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from vision_msgs.msg import Detection3DArray

ARM = ['joint1', 'joint2', 'joint3', 'joint4']
COLORS = ['red', 'green', 'blue']
# 검출이 episode 시작부터 없을 때 쓰는 값. detect_coords_offline.DEFAULT_XYZ와 같아야 한다.
DEFAULT_XYZ = (scene.JOINT1_XY[0] + 0.17, scene.JOINT1_XY[1], 0.015)

_spec = importlib.util.spec_from_file_location(
    'run_trials', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'run_trials.py'))
run_trials = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(run_trials)


def _ns(m):
    return m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec


def _rgb_bytes(m):
    data = bytes(m.data)
    if m.encoding == 'bgr8':
        import numpy as np
        data = np.frombuffer(data, np.uint8).reshape(m.height, m.width, 3)[:, :, ::-1].tobytes()
    return data


class PolicyRunner(run_trials.Runner):

    def __init__(self, world):
        super().__init__(world)
        # 정책 루프·이벤트 시각은 sim 시간이어야 한다(데이터셋 10 fps가 sim 기준, JTC도 sim 시간).
        # 이것이 없던 첫 실행(policy_act_v1)은 wall 10 Hz·wall 15 s로 돌아 무효다(docs/policy_report.md).
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.img = None
        self.js = {}
        # 학습 데이터 정의와 같게: state = 이미지 header 스탬프 시각의 /joint_states 보간값
        # (docs/lerobot_dataset.md). 5일차 블록 A에서 "최신 관절값 + 평균 59 ms 묵은 이미지" 불일치를 찾았다.
        self.js_buf = deque(maxlen=2000)   # (stamp_ns, [joint1..4, gripper])
        self.state_at_image = True
        # 5-2 검출 좌표 입력(--env-state): /cube_estimates(색 검출기 + localizer)만 쓴다. /cube_truth는 쓰지 않는다.
        # est_buf[stamp_ns] = {class_id: (x, y, z)}. 학습 라벨(detect_coords_offline.py)과 같은 규칙:
        # 이 이미지에서 목표가 검출되지 않았으면 직전 유효 추정을 유지, 처음부터 없으면 DEFAULT_XYZ.
        self.use_env_state = False
        # 5-3 목표 색 one-hot 입력(--goal-onehot): pick goal의 color(과제 명령)만 쓴다.
        self.goal_onehot = False
        self.est_buf = {}
        self.create_subscription(Image, '/camera/image', self._on_img, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self._on_js, 10)
        self.create_subscription(Detection3DArray, '/cube_estimates', self._on_est, 10)
        # 실험 E2: 손목 이미지. 위 카메라 이미지 스탬프(τ_k)에 가장 가까운 것을 짝짓는다(데이터셋과 같은 규칙).
        self.use_wrist = False
        self.wrist_buf = deque(maxlen=30)
        self.create_subscription(Image, '/camera_wrist/image', self._on_wrist,
                                 qos_profile_sensor_data)
        self.arm_pub = self.create_publisher(JointTrajectory,
                                             '/arm_controller/joint_trajectory', 10)
        self.ev_pub = self.create_publisher(String, '/pick/events', 10)

    def _on_est(self, m):
        t = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        d = {}
        for det in m.detections:
            if det.results:
                h = det.results[0]
                p = h.pose.pose.position
                d[h.hypothesis.class_id] = (p.x, p.y, p.z)
        with self.lock:
            self.est_buf[t] = d
            if len(self.est_buf) > 4000:
                for k in sorted(self.est_buf)[:1000]:
                    del self.est_buf[k]

    def env_state_at(self, cls, img_ns, t_start_ns, wait_s=0.15):
        """이미지 스탬프의 추정이 오기를 최대 wait_s(wall) 기다린 뒤, img_ns 이하 가장 최근 유효 추정."""
        t_end = time.monotonic() + wait_s
        while time.monotonic() < t_end:
            with self.lock:
                if img_ns in self.est_buf:
                    break
            time.sleep(0.002)
        with self.lock:
            arrived = img_ns in self.est_buf
            keys = sorted(k for k in self.est_buf if t_start_ns <= k <= img_ns)
            for k in reversed(keys):
                if cls in self.est_buf[k]:
                    return list(self.est_buf[k][cls]), arrived, False
        return list(DEFAULT_XYZ), arrived, True

    def _on_img(self, m):
        with self.lock:
            self.img = m

    def _on_wrist(self, m):
        with self.lock:
            self.wrist_buf.append(m)

    def wrist_at(self, img_ns, wait_s=0.15):
        """스탬프가 img_ns에 가장 가까운 손목 이미지. 같은 sim 시각 이후 것이 올 때까지 최대 wait_s(wall) 기다린다."""
        t_end = time.monotonic() + wait_s
        while True:
            with self.lock:
                buf = list(self.wrist_buf)
            if buf and (max(_ns(w) for w in buf) >= img_ns or time.monotonic() > t_end):
                return min(buf, key=lambda w: abs(_ns(w) - img_ns))
            if not buf and time.monotonic() > t_end:
                return None
            time.sleep(0.002)

    def _on_js(self, m):
        with self.lock:
            self.js.update(zip(m.name, m.position))
            if all(j in self.js for j in ARM + ['gripper_left_joint']):
                self.js_buf.append((m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec,
                                    [self.js[j] for j in ARM] + [self.js['gripper_left_joint']]))

    def state_at(self, t_ns):
        """js_buf를 t_ns에서 열마다 선형 보간(범위 밖은 끝값, bag_to_episodes.interp와 같음)."""
        with self.lock:
            buf = list(self.js_buf)
        ts = [b[0] for b in buf]
        i = bisect.bisect_left(ts, t_ns)
        if i <= 0:
            return list(buf[0][1])
        if i >= len(ts):
            return list(buf[-1][1])
        (t0, q0), (t1, q1) = buf[i - 1], buf[i]
        w = 0.0 if t1 == t0 else (t_ns - t0) / (t1 - t0)
        return [a + w * (b - a) for a, b in zip(q0, q1)]

    def sim_ns(self):
        return self.get_clock().now().nanoseconds

    def event(self, kind, **kw):
        kw['sim_ns'] = self.sim_ns()
        self.ev_pub.publish(String(data=json.dumps({'event': kind, **kw})))

    def wait_sim(self, t_ns):
        while self.sim_ns() < t_ns:
            time.sleep(0.002)

    def episode(self, conn, color, duration, fps, lift_height, seed=None, steplog=None):
        gid = uuid.uuid4().hex
        cls = f'{color}_cube'
        conn.send({'cmd': 'reset', 'name': f'seed{seed}_{color}' if seed is not None else None})
        conn.recv()
        self.event('start', goal_id=gid, cls=cls, t_goal_ns=time.monotonic_ns())
        t0 = self.sim_ns()
        t_est0 = t0 - 1_000_000_000  # episode 시작 직전 1 s부터의 추정만 쓴다(이전 배치 것 제외)
        dt = int(1e9 / fps)
        last_g = None
        n, infer = 0, []
        while self.sim_ns() < t0 + int(duration * 1e9):
            tk = t0 + n * dt
            self.wait_sim(tk)
            with self.lock:
                m, js = self.img, dict(self.js)
            if m is None or not all(j in js for j in ARM + ['gripper_left_joint']):
                n += 1
                continue
            data = bytes(m.data)
            if m.encoding == 'bgr8':
                import numpy as np
                a = np.frombuffer(data, np.uint8).reshape(m.height, m.width, 3)[:, :, ::-1]
                data = a.tobytes()
            state_latest = [js[j] for j in ARM] + [js['gripper_left_joint']]
            img_ns = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
            state = self.state_at(img_ns) if self.state_at_image else state_latest
            wdata, wh, ww, w_ns = None, None, None, None
            if self.use_wrist:
                wm = self.wrist_at(img_ns)
                if wm is None:
                    n += 1
                    continue
                w_ns = _ns(wm)
                wdata, wh, ww = _rgb_bytes(wm), wm.height, wm.width
            env, est_arrived, est_default = None, None, None
            if self.use_env_state:
                env, est_arrived, est_default = self.env_state_at(cls, img_ns, t_est0)
            elif self.goal_onehot:
                env = [1.0 if c == color else 0.0 for c in COLORS]
            conn.send({'cmd': 'act', 'img': data, 'h': m.height, 'w': m.width, 'state': state,
                       'task': f'pick the {color} cube', 'env_state': env,
                       'img_wrist': wdata, 'h_wrist': wh, 'w_wrist': ww})
            r = conn.recv()
            infer.append(r['infer_ms'])
            act = r['action']
            if steplog is not None:
                # 루프 주기(sim)·지연(wall monotonic) 실측과 실패 분류용. 이미지 스탬프는 header(sim)
                steplog.write(json.dumps({
                    'goal_id': gid, 'seed': seed, 'color': color, 'k': n, 'tk_ns': tk,
                    'sim_ns': self.sim_ns(), 'wall_mono_ns': time.monotonic_ns(),
                    'img_stamp_ns': img_ns, 'state_at_image': self.state_at_image,
                    'state': state, 'state_latest': state_latest,
                    'action': [float(v) for v in act],
                    'env_state': env, 'est_arrived': est_arrived, 'est_default': est_default,
                    'wrist_stamp_ns': w_ns,
                    'infer_ms': r['infer_ms']}) + '\n')
            jt = JointTrajectory(joint_names=ARM)
            pt = JointTrajectoryPoint(positions=[float(v) for v in act[:4]])
            pt.time_from_start.nanosec = dt
            jt.points = [pt]
            self.arm_pub.publish(jt)
            g = float(act[4])
            if last_g is None or abs(g - last_g) > 0.002:
                goal = GripperCommand.Goal()
                goal.command.position, goal.command.max_effort = g, 1.0
                self.grip.send_goal_async(goal)
                last_g = g
            n += 1
        # 성공 기준 높이는 컨트롤러와 같은 값(lift_height)을 평가 노드에 넘긴다
        self.event('end', goal_id=gid, cls=cls, reason='', duration_s=duration,
                   lift_height=lift_height, notes=['policy'])
        return gid, n, (sorted(infer)[len(infer) // 2] if infer else math.nan)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', default='4030:4050')
    ap.add_argument('--out', required=True)
    ap.add_argument('--port', type=int, default=5555)
    ap.add_argument('--duration', type=float, default=25.0, help='episode 길이 [s, sim]')
    ap.add_argument('--fps', type=float, default=10.0)
    ap.add_argument('--lift-height', type=float, default=0.05)
    ap.add_argument('--settle', type=float, default=1.5)
    ap.add_argument('--label', default='policy')
    ap.add_argument('--state-latest', action='store_true',
                    help='(4일차 방식) state = 최신 /joint_states. 기본은 이미지 스탬프 시각 보간값')
    ap.add_argument('--env-state', action='store_true',
                    help='5-2 v3 정책: /cube_estimates의 목표 색 추정 xyz를 '
                         'observation.environment_state로 보냄')
    ap.add_argument('--n-cubes', type=int, default=3, choices=[1, 3],
                    help='1: 큐브 1개 장면(실험 E). 색은 scene.one_cube_color(seed)')
    ap.add_argument('--wrist', action='store_true',
                    help='실험 E2: /camera_wrist/image를 observation.images.wrist로 보냄')
    ap.add_argument('--goal-onehot', action='store_true',
                    help='5-3 v4 정책: 목표 색 one-hot(red, green, blue)을 '
                         'observation.environment_state로 보냄')
    ap.add_argument('--step-log', default=None, help='매 step 기록 jsonl(기본: <out>의 .steps.jsonl)')
    a = ap.parse_args()
    s0, s1 = (int(v) for v in a.seeds.split(':'))
    seeds = list(range(s0, s1))
    rclpy.init()
    node = PolicyRunner(scene.WORLD_NAME)
    node.state_at_image = not a.state_latest
    node.use_env_state = a.env_state
    node.goal_onehot = a.goal_onehot
    node.use_wrist = a.wrist
    assert not (a.env_state and a.goal_onehot)
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    conn = Client(('127.0.0.1', a.port), authkey=b'see2pick')
    fields = ['label', 'trial', 'seed', 'color', 'goal_id', 'n_steps', 'infer_ms_median',
              'wall_start', 'wall_end', 'target_x', 'target_y', 'target_yaw_deg']
    steplog = open(a.step_log or os.path.splitext(a.out)[0] + '.steps.jsonl', 'w')
    with open(a.out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for i, seed in enumerate(seeds):
            color = COLORS[i % 3]
            if a.n_cubes == 1:
                color = scene.one_cube_color(seed).replace('_cube', '')
            node.reset_arm()
            layout = node.place(seed, scene.R_MAX, a.settle, n_cubes=a.n_cubes)
            tx, ty, _, tyaw = layout[f'{color}_cube']
            ws = time.strftime('%H:%M:%S')
            gid, n, im = node.episode(conn, color, a.duration, a.fps, a.lift_height, seed, steplog)
            steplog.flush()
            row = {'label': a.label, 'trial': i, 'seed': seed, 'color': color, 'goal_id': gid,
                   'n_steps': n, 'infer_ms_median': f'{im:.1f}', 'wall_start': ws,
                   'wall_end': time.strftime('%H:%M:%S'), 'target_x': f'{tx:.4f}',
                   'target_y': f'{ty:.4f}', 'target_yaw_deg': f'{math.degrees(tyaw):.1f}'}
            w.writerow(row)
            f.flush()
            print(f'[{i:2d}] seed {seed} {color:5s} steps {n} infer {im:.1f} ms', flush=True)
            time.sleep(2.0)
        node.reset_arm()
    steplog.close()
    conn.close()
    ex.shutdown()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
