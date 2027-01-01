#!/usr/bin/env python3
"""
E3: 손목 카메라로 큐브 배치 이미지 수집 (시뮬레이션).

시뮬레이션이 wrist_camera:=true [wrist_mount_error:="..."]로 떠 있어야 한다.
팔을 '내려다보기 자세'(순기구학 + 명목 장착값으로 작업 영역(r 0.13~0.21 m, ±60°)이 가장 잘 보이는
관절 값을 찾는다) 하나에 두고, seed마다 큐브를 scene.sample_layout(seed) 자리로 set_pose한 뒤
손목 이미지, T_base←link5(tf), 큐브 참값(set_pose 목표)을 저장한다.
  python3 wrist_cube_capture.py --seeds 8000:8012 --out FILE.npz
"""

import argparse
import sys
import threading
import time

from control_msgs.action import FollowJointTrajectory
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node as GzNode
import numpy as np
import rclpy
from rclpy.duration import Duration
from see2pick_bringup import scene
from see2pick_perception import handeye as HE
from see2pick_perception.image_conv import to_bgr
from trajectory_msgs.msg import JointTrajectoryPoint

from handeye_capture import ARM, Grab, rpy_quat, stamp, wait_future  # noqa: I100


def find_look_pose(K, W, H, seed=0, tries=200000, margin=15):
    """작업 영역 격자점이 손가락 가림 밖 이미지 안에 가장 많이 들어오는 관절 자세."""
    rr, tt = np.meshgrid(np.linspace(scene.R_MIN, scene.R_MAX, 5),
                         np.linspace(-scene.THETA_MAX, scene.THETA_MAX, 9))
    P = np.c_[rr.ravel() * np.cos(tt.ravel()), rr.ravel() * np.sin(tt.ravel()),
              np.full(rr.size, scene.CUBE_SIZE / 2), np.ones(rr.size)].T
    X = HE.wrist_X()
    rng = np.random.default_rng(seed)
    best, best_n = None, -1
    for _ in range(tries):
        q = [rng.uniform(-0.3, 0.3), rng.uniform(-1.5, 0.3), rng.uniform(-1.0, 1.2),
             rng.uniform(-1.2, 1.9)]
        T5 = HE.omx_fk(q)
        Tc = T5 @ X
        ee = T5 @ np.array([0.126, 0, 0, 1.0])
        if min(T5[2, 3], Tc[2, 3], ee[2]) < 0.08:
            continue
        pc = (HE.inv_T(Tc) @ P)[:3]
        if pc[2].min() < 0.1:
            continue
        uv = (K @ pc)[:2] / pc[2]
        inside = ((uv[0] > margin) & (uv[0] < W - margin) & (uv[1] > margin)
                  & (uv[1] < H - margin))
        fing = (uv[1] > 0.40 * H) & ((uv[0] < 0.40 * W) | (uv[0] > 0.62 * W))
        n = int((inside & ~fing).sum())
        if n > best_n:
            best, best_n = q, n
    return best, best_n, P.shape[1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', default='8000:8012')
    ap.add_argument('--out', required=True)
    ap.add_argument('--settle', type=float, default=1.0)
    ap.add_argument('--world', default=scene.WORLD_NAME)
    a = ap.parse_args()
    lo, hi = map(int, a.seeds.split(':'))
    rclpy.init()
    node = Grab()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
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

    t_end = time.monotonic() + 30
    while (node.img is None or node.info is None) and time.monotonic() < t_end:
        time.sleep(0.05)
    if node.img is None or not node.arm.wait_for_server(timeout_sec=20):
        sys.exit('손목 이미지 또는 arm_controller 없음')
    K = np.array(node.info.k, float).reshape(3, 3)
    W, H = int(node.info.width), int(node.info.height)
    q, n_vis, n_all = find_look_pose(K, W, H)
    print(f'내려다보기 자세 q={np.round(q, 3)}: 작업 영역 격자 {n_vis}/{n_all} 보임', flush=True)
    g = FollowJointTrajectory.Goal()
    g.trajectory.joint_names = ARM
    pt = JointTrajectoryPoint()
    pt.positions = [float(v) for v in q]
    pt.time_from_start = Duration(seconds=2.0).to_msg()
    g.trajectory.points = [pt]
    f = node.arm.send_goal_async(g)
    wait_future(f, 10)
    wait_future(f.result().get_result_async(), 30)
    imgs, Tg, truth, seeds = [], [], [], []
    for seed in range(lo, hi):
        lay = scene.sample_layout(seed)
        for n, (x, y, _, yaw) in lay.items():
            if not set_pose(n, (x, y, scene.CUBE_SIZE / 2, 0.0, 0.0, yaw)):
                sys.exit(f'set_pose {n} 실패')
        with node.lock:
            t0 = stamp(node.img)
        t_end = time.monotonic() + 20
        while time.monotonic() < t_end:
            with node.lock:
                m = node.img
            if stamp(m) > t0 + a.settle:
                break
            time.sleep(0.02)
        imgs.append(to_bgr(m))
        Tg.append(node.T('world', 'link5'))
        truth.append([lay[n][:2] + (scene.CUBE_SIZE / 2,) for n in scene.CUBE_NAMES])
        seeds.append(seed)
        print(f'seed {seed} 저장', flush=True)
    np.savez_compressed(a.out, imgs=np.array(imgs), T_b_g=np.array(Tg), truth=np.array(truth),
                        names=np.array(scene.CUBE_NAMES), seeds=np.array(seeds), K=K,
                        X_tf=node.T('link5', 'wrist_camera_optical_frame'), look_q=np.array(q))
    print('완료', flush=True)
    import os
    os._exit(0)


if __name__ == '__main__':
    main()
