#!/usr/bin/env python3
"""
토픽 수신 주기 측정: wall 기준 Hz와 헤더 stamp(sim time) 기준 Hz.

사용: python3 measure_hz.py /camera/image --duration 30 [--type image|detections] [--csv f --label l]
"""

import argparse
import csv
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('topic')
    ap.add_argument('--duration', type=float, default=30.0)
    ap.add_argument('--type', default='image')
    ap.add_argument('--csv', default='')
    ap.add_argument('--label', default='')
    a = ap.parse_args()
    if a.type == 'image':
        from sensor_msgs.msg import Image as T
    else:
        from vision_msgs.msg import Detection2DArray as T
    rclpy.init()
    node = Node('measure_hz')
    wall, stamps = [], []

    def cb(msg):
        wall.append(time.monotonic())
        stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)

    node.create_subscription(T, a.topic, cb, qos_profile_sensor_data)
    t_end = time.monotonic() + a.duration
    while time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()
    if len(wall) < 2:
        print('수신 부족')
        return
    w = np.diff(wall)
    hz_wall = (len(wall) - 1) / (wall[-1] - wall[0])
    span = stamps[-1] - stamps[0]
    hz_sim = (len(stamps) - 1) / span if span > 0 else float('nan')
    print(f'[{a.label}] {a.topic}: N={len(wall)} wall Hz={hz_wall:.2f} '
          f'(dt median {np.median(w) * 1e3:.1f} ms, max {w.max() * 1e3:.1f} ms) | '
          f'sim-stamp Hz={hz_sim:.2f}')
    if a.csv:
        new = not os.path.exists(a.csv)
        with open(a.csv, 'a', newline='') as f:
            wr = csv.writer(f)
            if new:
                wr.writerow(['label', 'topic', 'n', 'hz_wall', 'dt_median_ms', 'dt_max_ms',
                             'hz_simstamp', 'gallium_driver'])
            wr.writerow([a.label, a.topic, len(wall), f'{hz_wall:.2f}',
                         f'{np.median(w) * 1e3:.1f}', f'{w.max() * 1e3:.1f}', f'{hz_sim:.2f}',
                         os.environ.get('GALLIUM_DRIVER', 'default')])


if __name__ == '__main__':
    main()
