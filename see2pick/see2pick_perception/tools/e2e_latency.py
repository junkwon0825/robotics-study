#!/usr/bin/env python3
"""
인식 전체 지연: /camera/image 수신 → 같은 stamp의 /cube_estimates 수신 (wall, time.monotonic_ns).

이 프로브 노드가 두 토픽을 모두 구독하고, 같은 헤더 stamp(sim time, 이미지 stamp가 그대로 전달됨)끼리
짝지어 수신 시각 차이를 잰다. 검출 노드·localizer 처리 + DDS 전달 2번이 포함된다.
프로브가 이미지를 못 받은 프레임(ROS 쪽 9~11 Hz 문제)은 짝이 없으므로 빠진다.

사용: python3 e2e_latency.py --n 1000 --csv out.csv --label color
"""

import argparse
import csv
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection3DArray


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--n', type=int, default=1000)
    ap.add_argument('--timeout', type=float, default=300.0)
    ap.add_argument('--csv', required=True)
    ap.add_argument('--label', default='')
    a = ap.parse_args()
    rclpy.init()
    node = Node('e2e_latency_probe')
    t_img = {}
    pairs = []

    def key(st):
        return (st.sec, st.nanosec)

    def on_img(msg):
        t_img[key(msg.header.stamp)] = time.monotonic_ns()
        if len(t_img) > 200:
            t_img.pop(next(iter(t_img)))

    def on_est(msg):
        t1 = time.monotonic_ns()
        k = key(msg.header.stamp)
        if k in t_img:
            pairs.append((k[0] + k[1] * 1e-9, (t1 - t_img.pop(k)) / 1e6, len(msg.detections)))

    node.create_subscription(Image, '/camera/image', on_img, qos_profile_sensor_data)
    node.create_subscription(Detection3DArray, '/cube_estimates', on_est, 10)
    t_end = time.monotonic() + a.timeout
    while len(pairs) < a.n + 1 and time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()
    with open(a.csv, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['stamp_sec', 'e2e_ms', 'n_estimates'])
        for p in pairs:
            w.writerow([f'{p[0]:.3f}', f'{p[1]:.3f}', p[2]])
    ms = np.array([p[1] for p in pairs[1:a.n + 1]])  # 첫 짝은 버림
    print(f'[{a.label}] e2e image->/cube_estimates N={ms.size} median={np.median(ms):.2f} ms '
          f'p95={np.percentile(ms, 95):.2f} ms mean={ms.mean():.2f} max={ms.max():.2f}')


if __name__ == '__main__':
    main()
