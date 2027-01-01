"""
pick_evaluator: 집기 결과를 Gazebo 실제 자세로 판정하고 CSV에 기록한다. 제어에는 관여하지 않는다.

입력:
  /pick/events  (std_msgs/String JSON, pick_controller가 goal 시작·끝에 발행)
  /cube_truth   (vision_msgs/Detection3DArray, Gazebo 실제 자세 — 평가에만 쓴다)
  /camera/image (수신 시각만 기록: 이미지 수신 → 첫 팔 명령 지연 계산용, time.monotonic_ns)
출력: csv_path에 goal 하나당 한 줄.

판정(성공 정의): 유지가 끝난 시점(end 이벤트 수신)의 목표 큐브 z − goal 시작 때 z ≥ lift_height − tol.
위치 추정 오차: 컨트롤러가 쓴 추정 xy(중앙값) − goal 시작 때 실제 xy.
지연: t_first_cmd_ns(컨트롤러, 첫 팔 명령 전송 직전) − 마지막으로 쓴 프레임 이미지의 수신 시각(이 노드).
  두 값 모두 같은 컴퓨터의 CLOCK_MONOTONIC(time.monotonic_ns)이다. sim 시간과 섞지 않는다.
"""

import csv
import json
import math
import os
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from vision_msgs.msg import Detection3DArray

FIELDS = ['goal_id', 'cls', 'wall_time', 'ctrl_reason', 'ctrl_success', 'truth_success',
          'rise_m', 'max_rise_m', 'truth_x0', 'truth_y0', 'truth_z0', 'truth_z_end',
          'est_x', 'est_y', 'est_err_mm', 'est_spread_mm', 'duration_s',
          'latency_img_to_cmd_ms', 'latency_goal_to_cmd_ms', 'latency_frame_to_cmd_ms',
          'plan_ms_approach', 'path_approach', 'path_descend', 'path_lift', 'n_fjt',
          't_detect_s', 't_approach_s', 't_descend_s', 't_grasp_s', 't_lift_s', 't_hold_s',
          'q_grip_after_close', 'q_grip_min_hold', 'q_grip_end_hold', 'notes']


def stamp_key(sec):
    return round(sec, 6)


class PickEvaluator(Node):

    def __init__(self):
        super().__init__('pick_evaluator')
        self.declare_parameter('csv_path', os.path.expanduser('~/see2pick_pick_eval.csv'))
        self.declare_parameter('lift_height', 0.05)
        self.declare_parameter('tol', 0.005)
        self.lock = threading.Lock()
        self.truth = {}
        self.img_recv = {}              # stamp_sec(반올림) → monotonic_ns
        self.cur = None
        self.create_subscription(Detection3DArray, '/cube_truth', self._on_truth, 10)
        self.create_subscription(Image, '/camera/image', self._on_img, qos_profile_sensor_data)
        self.create_subscription(String, '/pick/events', self._on_event, 10)
        # 평가 결과(CSV 한 행과 같은 내용)를 bag에 남기기 위한 토픽. 컨트롤러는 구독하지 않는다.
        self.eval_pub = self.create_publisher(String, '/pick/eval', 10)
        path = self.get_parameter('csv_path').value
        new = not os.path.exists(path)
        self.f = open(path, 'a', newline='')
        self.w = csv.DictWriter(self.f, fieldnames=FIELDS)
        if new:
            self.w.writeheader()
            self.f.flush()
        self.get_logger().info(f'기록: {path}')

    def _on_img(self, msg):
        t = time.monotonic_ns()
        k = stamp_key(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        with self.lock:
            self.img_recv[k] = t
            if len(self.img_recv) > 600:
                self.img_recv.pop(next(iter(self.img_recv)))

    def _on_truth(self, msg):
        with self.lock:
            for d in msg.detections:
                h = d.results[0]
                p = h.pose.pose.position
                self.truth[h.hypothesis.class_id] = (p.x, p.y, p.z)
            if self.cur and self.cur['cls'] in self.truth:
                z = self.truth[self.cur['cls']][2]
                self.cur['z_max'] = max(self.cur.get('z_max', z), z)

    def _on_event(self, msg):
        ev = json.loads(msg.data)
        with self.lock:
            if ev['event'] == 'start':
                t0 = self.truth.get(ev['cls'])
                self.cur = {'goal_id': ev['goal_id'], 'cls': ev['cls'], 't0': t0}
                return
            if ev['event'] != 'end' or not self.cur or self.cur['goal_id'] != ev['goal_id']:
                return
            cur, self.cur = self.cur, None
            t_end = self.truth.get(ev['cls'])
            img_t = self.img_recv.get(stamp_key(ev['last_frame_stamp'])) \
                if ev.get('last_frame_stamp') is not None else None
        self._write(ev, cur, t_end, img_t)

    def _write(self, ev, cur, t_end, img_t):
        # 성공 기준 높이는 컨트롤러가 실제로 쓴 lift_height(이벤트에 실림)를 따른다. 없으면 파라미터 값.
        lift = float(ev.get('lift_height', self.get_parameter('lift_height').value))
        tol = float(self.get_parameter('tol').value)
        t0 = cur['t0']
        row = {k: '' for k in FIELDS}
        row.update(goal_id=ev['goal_id'], cls=ev['cls'], wall_time=time.strftime('%H:%M:%S'),
                   ctrl_reason=ev['reason'], ctrl_success=int(ev['reason'] == ''),
                   duration_s=f"{ev['duration_s']:.2f}", notes='; '.join(ev.get('notes', [])))
        if t0 and t_end:
            rise = t_end[2] - t0[2]
            row.update(truth_success=int(rise >= lift - tol), rise_m=f'{rise:.4f}',
                       max_rise_m=f"{cur.get('z_max', t_end[2]) - t0[2]:.4f}",
                       truth_x0=f'{t0[0]:.4f}', truth_y0=f'{t0[1]:.4f}',
                       truth_z0=f'{t0[2]:.4f}', truth_z_end=f'{t_end[2]:.4f}')
        else:
            # 실제 자세가 없으면 판정 불가: 실패(0)로 섞지 않고 빈 값으로 남긴다.
            row['truth_success'] = ''
            row['notes'] = '; '.join(filter(None, [row['notes'], '판정 불가: /cube_truth 없음']))
        est = ev.get('est_xyz')
        if est:
            row.update(est_x=f'{est[0]:.4f}', est_y=f'{est[1]:.4f}',
                       est_spread_mm=f"{ev.get('est_spread_mm', math.nan):.2f}")
            if t0:
                row['est_err_mm'] = f'{1000 * math.hypot(est[0] - t0[0], est[1] - t0[1]):.2f}'
        tc = ev.get('t_first_cmd_ns')
        if tc:
            row['latency_goal_to_cmd_ms'] = f"{(tc - ev['t_goal_ns']) / 1e6:.1f}"
            row['latency_frame_to_cmd_ms'] = f"{(tc - ev['last_frame_recv_ns']) / 1e6:.1f}"
            if img_t:
                row['latency_img_to_cmd_ms'] = f'{(tc - img_t) / 1e6:.1f}'
        paths = ev.get('paths', {})
        row.update(path_approach=paths.get('approach', ''), path_descend=paths.get('descend', ''),
                   path_lift=paths.get('lift', ''),
                   n_fjt=sum(1 for v in paths.values() if v == 'fjt'),
                   plan_ms_approach=f"{ev.get('plan_ms', {}).get('approach', math.nan):.1f}")
        for ph in ('detect', 'approach', 'descend', 'grasp', 'lift', 'hold'):
            v = ev.get('phase_s', {}).get(ph)
            row[f't_{ph}_s'] = '' if v is None else f'{v:.3f}'
        for k in ('q_grip_after_close', 'q_grip_min_hold', 'q_grip_end_hold'):
            if ev.get(k) is not None:
                row[k] = f'{ev[k]:.5f}'
        self.w.writerow(row)
        self.f.flush()
        self.eval_pub.publish(String(data=json.dumps(row)))
        self.get_logger().info(
            f"{row['cls']}: truth_success={row['truth_success']} rise={row['rise_m']} "
            f"ctrl={row['ctrl_reason'] or 'ok'} est_err={row['est_err_mm']} mm "
            f"img→cmd={row['latency_img_to_cmd_ms']} ms")


def main(args=None):
    rclpy.init(args=args)
    node = PickEvaluator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.f.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
