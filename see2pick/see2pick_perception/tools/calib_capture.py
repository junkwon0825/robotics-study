"""
캘리브레이션 이미지 저장: 체커보드를 gz set_pose로 옮겨 가며 위 카메라 이미지를 저장한다.

시뮬레이션이 checkerboard:=true로 떠 있어야 한다(see2pick.launch.py). 큐브는 시야 밖으로 치운다.
  python3 calib_capture.py --out DIR --n 30 --seed 0
출력: DIR/img_XXX.png(BGR), DIR/poses.csv(보드 정답 자세: x y z roll pitch yaw, 이미지 stamp),
      DIR/camera_info.json(gz가 낸 camera_info: 이상적 K, D)

자세 고르기: 보드 중심을 카메라 아래 작업 공간에서 무작위로 뽑고(높이 0.12–0.32 m, 기울기 ±30°,
yaw ±35°), 이상적 핀홀 모델로 내부 코너 48개를 투영해 모두 이미지 안(가장자리 25 px 여유)에
들어오는 자세만 쓴다. 가장자리·모서리까지 덮도록 이미지 9구역마다 고르게 뽑는다.
"""

import argparse
import csv
import json
import math
import os
import random
import sys
import threading
import time

import cv2
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node as GzNode
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from see2pick_bringup import scene
from see2pick_perception import geometry as G
from see2pick_perception.image_conv import to_bgr
from sensor_msgs.msg import CameraInfo, Image


def rpy_quat(r, p, y):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def board_corners_world(pose):
    x, y, z, r, p, yw = pose
    T = G.make_T(G.rpy_to_rot(r, p, yw), [x, y, z])
    P = np.array(scene.checker_corners_local())
    return (T[:3, :3] @ P.T).T + T[:3, 3]


def sample_poses(n, seed, margin=25.0):
    c = scene.CAMERA_DEFAULTS
    T_wo = G.camera_T_world_optical(c['cam_x'], c['cam_y'], c['cam_z'], c['cam_roll'],
                                    c['cam_pitch'], c['cam_yaw'])
    W, H = int(c['cam_width']), int(c['cam_height'])
    fx = scene.expected_fx(W, c['cam_hfov'])
    rng = random.Random(seed)
    cells = [(i, j) for j in range(3) for i in range(3)]
    out, tries = [], 0
    while len(out) < n:
        tries += 1
        if tries > 200000:
            raise RuntimeError('자세를 충분히 못 뽑음')
        ci, cj = cells[len(out) % 9]
        z = rng.uniform(0.12, 0.32)
        roll, pitch = rng.uniform(-0.52, 0.52), rng.uniform(-0.52, 0.52)
        yaw = rng.uniform(-0.6, 0.6)
        # 목표 구역 중심 화소를 높이 z 평면으로 되돌려 보드 중심으로 쓴다(+ 흔들기)
        u = (ci + 0.5) / 3 * W + rng.uniform(-60, 60)
        v = (cj + 0.5) / 3 * H + rng.uniform(-45, 45)
        p = G.pixel_to_plane(u, v, fx, fx, W / 2, H / 2, T_wo, z)
        if p is None:
            continue
        pose = (float(p[0]), float(p[1]), z, roll, pitch, yaw)
        uv, Z = G.project_points(board_corners_world(pose), T_wo, fx, fx, W / 2, H / 2)
        if (Z <= 0.05).any():
            continue
        if (uv[:, 0] < margin).any() or (uv[:, 0] > W - margin).any() or \
                (uv[:, 1] < margin).any() or (uv[:, 1] > H - margin).any():
            continue
        # 보드가 카메라를 너무 비스듬히 보지 않게(법선과 시선 각 < 50°)
        n_w = G.rpy_to_rot(roll, pitch, yaw)[:, 2]
        view = T_wo[:3, 3] - np.array(pose[:3])
        if np.dot(n_w, view) / np.linalg.norm(view) < math.cos(math.radians(50)):
            continue
        out.append(pose)
    return out


class Grabber(Node):

    def __init__(self):
        super().__init__('calib_capture')
        self.lock = threading.Lock()
        self.img = None
        self.info = None
        self.create_subscription(Image, '/camera/image', self.on_img, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)

    def on_img(self, m):
        with self.lock:
            self.img = m

    def on_info(self, m):
        self.info = m


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--n', type=int, default=30)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--settle', type=float, default=0.4, help='set_pose 뒤 기다릴 sim 시간 [s]')
    ap.add_argument('--world', default=scene.WORLD_NAME)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    node = Grabber()
    th = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    th.start()
    gz = GzNode()

    def set_pose(name, pose):
        req = Pose()
        req.name = name
        req.position.x, req.position.y, req.position.z = pose[:3]
        q = rpy_quat(*pose[3:])
        req.orientation.x, req.orientation.y, req.orientation.z, req.orientation.w = q
        for _ in range(10):
            ok, rep = gz.request(f'/world/{a.world}/set_pose', req, Pose, Boolean, 3000)
            if ok and rep.data:
                return True
            time.sleep(0.3)
        return False

    for k, name in enumerate(scene.CUBE_NAMES):   # 큐브를 시야 밖으로
        if not set_pose(name, (1.0 + 0.1 * k, 1.0, scene.CUBE_SIZE / 2, 0, 0, 0)):
            sys.exit(f'set_pose {name} 실패')
    t_end = time.monotonic() + 20
    while (node.img is None or node.info is None) and time.monotonic() < t_end:
        time.sleep(0.05)
    if node.img is None:
        sys.exit('/camera/image 없음')
    info = node.info
    with open(os.path.join(a.out, 'camera_info.json'), 'w') as f:
        json.dump({'width': info.width, 'height': info.height, 'k': list(info.k),
                   'd': list(info.d), 'distortion_model': info.distortion_model,
                   'p': list(info.p)}, f, indent=1)
    poses = sample_poses(a.n, a.seed)
    rows = []
    for i, pose in enumerate(poses):
        with node.lock:
            t_prev = stamp(node.img)
        if not set_pose('checkerboard', pose):
            sys.exit(f'set_pose checkerboard 실패 ({i})')
        # 옮긴 뒤 settle(sim) 넘게 지난 이미지를 쓴다
        t_end = time.monotonic() + 15
        m = None
        while time.monotonic() < t_end:
            with node.lock:
                m = node.img
            if stamp(m) > t_prev + a.settle:
                break
            time.sleep(0.02)
        else:
            sys.exit(f'새 이미지 없음 ({i})')
        cv2.imwrite(os.path.join(a.out, f'img_{i:03d}.png'), to_bgr(m))
        rows.append([i, *[f'{v:.6f}' for v in pose], f'{stamp(m):.3f}'])
        print(f'[{i + 1}/{len(poses)}] z {pose[2]:.3f} rpy ({pose[3]:.2f}, {pose[4]:.2f}, '
              f'{pose[5]:.2f}) stamp {stamp(m):.2f}', flush=True)
    set_pose('checkerboard', scene.CHECKER_PARK)
    with open(os.path.join(a.out, 'poses.csv'), 'w') as f:
        w = csv.writer(f)
        w.writerow(['i', 'x', 'y', 'z', 'roll', 'pitch', 'yaw', 'stamp'])
        w.writerows(rows)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
