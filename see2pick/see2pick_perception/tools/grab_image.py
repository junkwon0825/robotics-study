#!/usr/bin/env python3
"""
이미지 토픽 한 장을 PNG로 저장 (GUI 캡처 대신).

사용: python3 grab_image.py <topic> <out.png> [--skip N]
  --skip N: 처음 N장은 버리고 그다음 장을 저장(시작 직후 프레임을 피하려고).
"""

import argparse
import sys

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from see2pick_perception.image_conv import to_bgr
from sensor_msgs.msg import Image


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('topic')
    ap.add_argument('out')
    ap.add_argument('--skip', type=int, default=2)
    ap.add_argument('--timeout', type=float, default=20.0)
    a = ap.parse_args()
    rclpy.init()
    node = Node('grab_image')
    state = {'n': 0, 'done': False}

    def cb(msg):
        state['n'] += 1
        if state['n'] > a.skip and not state['done']:
            cv2.imwrite(a.out, to_bgr(msg))
            print(f'saved {a.out} stamp={msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d} '
                  f'{msg.width}x{msg.height} {msg.encoding}')
            state['done'] = True

    node.create_subscription(Image, a.topic, cb, qos_profile_sensor_data)
    import time
    t_end = time.monotonic() + a.timeout
    while not state['done'] and time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if state['done'] else 1)


if __name__ == '__main__':
    main()
