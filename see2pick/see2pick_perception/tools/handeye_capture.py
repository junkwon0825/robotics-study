#!/usr/bin/env python3
"""
Eye-in-hand hand-eye 쌍 수집 (시뮬레이션).

시뮬레이션이 wrist_camera:=true checkerboard:=true로 떠 있어야 한다(see2pick.launch.py).
체커보드를 gz set_pose로 탁자 위(--board, 기본 (0.15, −0.24): seed 0 큐브 생성 자리와 겹치지 않게)에 놓고 큐브는 시야 밖으로 치운 뒤,
팔을 무작위 관절 자세로 움직여 가며 자세마다
  T_base←gripper : tf (--base → link5)
  T_cam←target   : findChessboardCorners + solvePnP (K = /camera_wrist/camera_info 참값, D = 0)
를 저장한다. 보드 검출 실패 자세도 기록하고(ok=0) 분석에서 버린다.

참값 X = T_link5←wrist_camera_optical_frame 은 tf(robot_state_publisher, URDF)에서 읽는다.

보드는 9×7칸이라 180° 회전 대칭이다: 코너 순서가 뒤집혀 검출될 수 있다.
두 순서로 PnP를 풀어 tf·URDF 참값으로 예측한 T_cam←target 회전에 가까운 쪽을 고른다
(순서 모호성 해소에만 참값을 쓴다. 실제 장비에서는 ChArUco 같은 비대칭 보드로 푼다).

  python3 handeye_capture.py --out DIR --n 60 --seed 0
출력: DIR/pairs.npz, DIR/pairs.csv, DIR/img_XXX.png(검출 성공 자세 일부)
"""

import argparse
import csv
import math
import os
import sys
import threading
import time

from control_msgs.action import FollowJointTrajectory
import cv2
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_pb2 import Pose
from gz.transport13 import Node as GzNode
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from see2pick_bringup import scene
from see2pick_perception import geometry as G
from see2pick_perception import handeye as HE
from see2pick_perception.image_conv import to_bgr
from sensor_msgs.msg import CameraInfo, Image
import tf2_ros
from trajectory_msgs.msg import JointTrajectoryPoint

ARM = ['joint1', 'joint2', 'joint3', 'joint4']


def rpy_quat(r, p, y):
    cr, sr = math.cos(r / 2), math.sin(r / 2)
    cp, sp = math.cos(p / 2), math.sin(p / 2)
    cy, sy = math.cos(y / 2), math.sin(y / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


class Grab(Node):

    def __init__(self):
        super().__init__('handeye_capture')
        self.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.lock = threading.Lock()
        self.img = self.info = None
        self.create_subscription(Image, '/camera_wrist/image', self.on_img,
                                 qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera_wrist/camera_info', self.on_info,
                                 qos_profile_sensor_data)
        self.buf = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.buf, self)
        self.arm = ActionClient(self, FollowJointTrajectory,
                                '/arm_controller/follow_joint_trajectory')

    def on_img(self, m):
        with self.lock:
            self.img = m

    def on_info(self, m):
        self.info = m

    def T(self, parent, child):
        tf = self.buf.lookup_transform(parent, child, Time(), Duration(seconds=2.0))
        t, q = tf.transform.translation, tf.transform.rotation
        return G.make_T(G.quat_to_rot(q.x, q.y, q.z, q.w), [t.x, t.y, t.z])


def sample_joints(n, seed, K, W, H, T_b_t, obj, margin=12, tries=200000, max_dist=0.55):
    """
    보드가 보이는 관절 자세 n개를 고른다.

    관절 자세를 넓게 무작위로 뽑아, URDF 순기구학으로 예측한 보드 코너가 모두 이미지 안(margin px)에
    들어오고 보드까지 0.15~0.55 m, link5·카메라·손끝 높이가 탁자 위 5 cm 이상인 후보를 40n개 모아
    관절 공간 최원점 샘플링으로 n개 고른다.

    j1 [−1.8, 0.4], j2 [−1.2, 0.6], j3 [−1.0, 1.2], j4 [−1.2, 1.8] rad.
    """
    rng = np.random.default_rng(seed)
    X = HE.wrist_X()
    P = np.c_[obj, np.ones(len(obj))].T
    out = []
    for _ in range(tries):
        q = [rng.uniform(-1.8, 0.4), rng.uniform(-1.2, 0.6), rng.uniform(-1.0, 1.2),
             rng.uniform(-1.2, 1.8)]
        T5 = HE.omx_fk(q)
        Tc = T5 @ X
        ee = T5 @ np.array([0.126, 0, 0, 1.0])
        if min(T5[2, 3], Tc[2, 3], ee[2]) < 0.05:
            continue
        pc = (HE.inv_T(Tc) @ T_b_t @ P)[:3]
        if pc[2].min() < 0.15 or pc[2].max() > max_dist:
            continue
        uv = (K @ pc)[:2] / pc[2]
        if (uv[0].min() < margin or uv[0].max() > W - margin or uv[1].min() < margin
                or uv[1].max() > H - margin):
            continue
        # 손가락이 가리는 영역(이미지 아래쪽 좌우, 시뮬레이션 이미지에서 눈으로 잡은 경계)
        fing = (uv[1] > 0.40 * H) & ((uv[0] < 0.40 * W) | (uv[0] > 0.62 * W))
        if fing.any():
            continue
        out.append(q)
        if len(out) >= 40 * n:
            break
    # 관절 공간에서 고르게: 최원점 샘플링(첫 자세는 후보 첫 번째)
    C = np.array(out)
    pick = [0]
    dmin = np.linalg.norm(C - C[0], axis=1)
    while len(pick) < min(n, len(C)):
        k = int(np.argmax(dmin))
        pick.append(k)
        dmin = np.minimum(dmin, np.linalg.norm(C - C[k], axis=1))
    return [list(C[k]) for k in pick]


def wait_future(f, timeout):
    t_end = time.monotonic() + timeout
    while not f.done() and time.monotonic() < t_end:
        time.sleep(0.02)
    return f.done()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--n', type=int, default=60)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--base', default='world')
    ap.add_argument('--board', type=float, nargs=6, default=[0.15, -0.24, 0.001, 0.0, 0.0, 0.0],
                    help='보드 자세 x y z roll pitch yaw (world)')
    ap.add_argument('--move_time', type=float, default=1.5)
    ap.add_argument('--settle', type=float, default=0.6)
    ap.add_argument('--save_img', type=int, default=6)
    ap.add_argument('--world', default=scene.WORLD_NAME)
    ap.add_argument('--board_model', default='checkerboard', choices=['checkerboard', 'charuco'],
                    help='charuco: launch charuco:=true. 코너 id로 순서를 정한다(참값 안 씀)')
    ap.add_argument('--max_dist', type=float, default=0.55, help='보드 코너까지 최대 거리 [m]')
    ap.add_argument('--raw_dir', default='',
                    help='자세마다 원본 이미지(png)를 저장할 폴더(E1 오프라인 재처리용)')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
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

    for k, name in enumerate(scene.CUBE_NAMES):
        if not set_pose(name, (1.0 + 0.1 * k, 1.0, scene.CUBE_SIZE / 2, 0, 0, 0)):
            sys.exit(f'set_pose {name} 실패')
    if not set_pose(a.board_model, a.board):
        sys.exit(f'set_pose {a.board_model} 실패')
    T_b_t_true = G.make_T(G.quat_to_rot(*rpy_quat(*a.board[3:])), a.board[:3])

    t_end = time.monotonic() + 30
    while (node.img is None or node.info is None) and time.monotonic() < t_end:
        time.sleep(0.05)
    if node.img is None or node.info is None:
        sys.exit('/camera_wrist/image 또는 camera_info 없음')
    if not node.arm.wait_for_server(timeout_sec=20):
        sys.exit('arm_controller 없음')
    K = np.array(node.info.k, float).reshape(3, 3)
    X_true = node.T('link5', 'wrist_camera_optical_frame')
    obj = np.array(scene.checker_corners_local(), np.float64)
    pat = (scene.CHECKER_COLS - 1, scene.CHECKER_ROWS - 1)
    charuco = a.board_model == 'charuco'
    if charuco:
        cboard = scene.charuco_board()
        cobj = np.array(cboard.chessboardCorners, np.float64)   # OpenCV 보드 좌표(id 순)
        # 자세 고르기용: 모델 좌표(중심 원점)의 내부 코너 격자
        obj_vis = np.array(scene.checker_corners_local(
            scene.CHARUCO_COLS, scene.CHARUCO_ROWS, scene.CHARUCO_SQUARE), np.float64)
        n_c = len(cobj)
    else:
        obj_vis = obj
        n_c = len(obj)
    C_all = np.full((a.n, n_c, 2), np.nan)

    W, H = int(node.info.width), int(node.info.height)
    plan = sample_joints(a.n, a.seed, K, W, H, T_b_t_true, obj_vis, max_dist=a.max_dist)
    print(f'자세 {len(plan)}개 (FK로 보드 코너 48개가 모두 보이는 것만)', flush=True)
    rows, Tg, Tc, Tc_pred, oks, J = [], [], [], [], [], []
    saved = 0
    for i, q in enumerate(plan):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = ARM
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q]
        pt.time_from_start = Duration(seconds=a.move_time).to_msg()
        g.trajectory.points = [pt]
        f = node.arm.send_goal_async(g)
        if not wait_future(f, 10) or not f.result().accepted:
            print(f'[{i}] goal 거부', flush=True)
            continue
        r = f.result().get_result_async()
        wait_future(r, 30)
        with node.lock:
            t0 = stamp(node.img)
        t_end = time.monotonic() + 20
        while time.monotonic() < t_end:
            with node.lock:
                m = node.img
            if stamp(m) > t0 + a.settle:
                break
            time.sleep(0.02)
        T_b_g = node.T(a.base, 'link5')
        bgr = to_bgr(m)
        if a.raw_dir:
            os.makedirs(a.raw_dir, exist_ok=True)
            cv2.imwrite(os.path.join(a.raw_dir, f'raw_{i:03d}.png'), bgr)
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        pred = G.invert_T(T_b_g @ X_true) @ T_b_t_true
        ok, T_c_t, err_px = False, np.full((4, 4), np.nan), float('nan')
        found = False
        if charuco:
            det = HE.detect_charuco(gray, cboard)
            if det is not None:
                cc, ids = det
                T, e = HE.pnp_T(cobj[ids], cc, K)
                if T is not None:
                    ok, T_c_t, err_px = True, T, e
                    C_all[i, ids] = cc
        else:
            found, corners = cv2.findChessboardCorners(gray, pat)
        if found:
            corners = cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1),
                                       (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER,
                                        50, 1e-4))
            best = None
            for c in (corners, corners[::-1]):
                s, rv, tv = cv2.solvePnP(obj, c, K, None, flags=cv2.SOLVEPNP_ITERATIVE)
                if not s:
                    continue
                R = cv2.Rodrigues(rv)[0]
                ang = np.degrees(np.arccos(np.clip((np.trace(R.T @ pred[:3, :3]) - 1) / 2, -1, 1)))
                proj = cv2.projectPoints(obj, rv, tv, K, None)[0]
                e = float(np.sqrt(np.mean(np.sum((proj - c) ** 2, axis=2))))
                if best is None or ang < best[0]:
                    best = (ang, G.make_T(R, tv.ravel()), e, c)
            if best is not None:
                ok, T_c_t, err_px = True, best[1], best[2]
                C_all[i] = best[3].reshape(-1, 2)
                if saved < a.save_img:
                    cv2.drawChessboardCorners(bgr, pat, corners, True)
                    cv2.imwrite(os.path.join(a.out, f'img_{i:03d}.png'), bgr)
                    saved += 1
        Tg.append(T_b_g)
        Tc.append(T_c_t)
        Tc_pred.append(pred)
        oks.append(ok)
        J.append(q)
        # charuco는 OpenCV 보드 좌표가 모델 좌표와 달라 예측 비교를 하지 않는다(분석에서 따로)
        dt = (float(np.linalg.norm(T_c_t[:3, 3] - pred[:3, 3]) * 1000) if ok and not charuco
              else float('nan'))
        rows.append([i, *[f'{v:.4f}' for v in q], int(ok), f'{err_px:.3f}', f'{dt:.3f}',
                     f'{stamp(m):.3f}'])
        print(f'[{i + 1}/{a.n}] q={np.round(q, 2)} ok={int(ok)} reproj {err_px:.3f}px '
              f'PnP−예측 {dt:.2f} mm', flush=True)
    np.savez(os.path.join(a.out, 'pairs.npz'), T_b_g=np.array(Tg), T_c_t=np.array(Tc),
             T_c_t_pred=np.array(Tc_pred), ok=np.array(oks), joints=np.array(J), K=K,
             X_true=X_true, T_b_t_true=T_b_t_true, board=np.array(a.board), seed=a.seed,
             width=node.info.width, height=node.info.height, corners=C_all[:len(Tg)],
             board_model=a.board_model)
    with open(os.path.join(a.out, 'pairs.csv'), 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['i', 'j1', 'j2', 'j3', 'j4', 'ok', 'reproj_rms_px', 'pnp_minus_pred_mm',
                    'stamp'])
        w.writerows(rows)
    print(f'검출 {sum(oks)}/{len(oks)}. X_true t = {np.round(X_true[:3, 3], 4)}', flush=True)
    os._exit(0)


if __name__ == '__main__':
    main()
