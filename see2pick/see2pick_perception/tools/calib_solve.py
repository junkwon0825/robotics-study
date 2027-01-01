"""
캘리브레이션 풀기(오프라인): calib_capture.py가 저장한 이미지로 내부·외부 파라미터를 추정하고 정답과 비교한다.

  python3 calib_solve.py --dir DIR --out OUT.json [--truth-lens k1,k2,k3,p1,p2]

1. 내부 파라미터 두 가지로 같은 이미지를 푼다.
   (a) ROS 2 camera_calibration 패키지의 MonoCalibrator.cal(images)
       (GUI 노드 cameracalibrator는 창과 버튼이 필요해 헤드리스에서 쓸 수 없어, 같은 패키지의 계산 클래스를 직접 부른다)
   (b) OpenCV findChessboardCorners + cornerSubPix + calibrateCamera
2. 정답:
   - K: gz camera_info(카메라 화각에서 계산, fx = W / (2 tan(hfov/2))).
   - 왜곡: SDF에 넣은 값(gz 규약). OpenCV 모델과 규약이 같은지 모르므로, 보드 정답 자세로 투영한
     이상적 화소 ↔ 검출 코너로 K를 고정한 채 OpenCV 왜곡 계수를 직접 맞춘 "OpenCV 기준 정답"도 만든다.
3. 외부 파라미터: 이미지마다 solvePnP(보드 정답 자세로 만든 world 코너, 검출 코너, 추정 K·D)
   → world 기준 카메라 자세를 정답(SDF 카메라 자세)과 비교(위치 mm, 회전 deg).
   같은 일을 "이상적 파라미터 가정(K 정답, D = 0)"으로도 해서 보정하지 않았을 때의 오차를 잰다.
"""

import argparse
import csv
import glob
import json
import math
import os

import cv2
import numpy as np
from scipy.optimize import least_squares
from see2pick_bringup import scene
from see2pick_perception import geometry as G

PATTERN = (scene.CHECKER_COLS - 1, scene.CHECKER_ROWS - 1)   # 내부 코너 (8, 6)
SQUARE = scene.CHECKER_SQUARE


SUBPIX_WIN = [0]   # 0 = camera_calibration과 같은 규칙(코너 최소 간격의 절반), 그 밖은 고정 반경 [px]


def detect(gray):
    ok, c = cv2.findChessboardCorners(gray, PATTERN, cv2.CALIB_CB_ADAPTIVE_THRESH |
                                      cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not ok:
        return None
    r = SUBPIX_WIN[0]
    if r <= 0:
        g = c.reshape(PATTERN[1], PATTERN[0], 2)
        dmin = min(np.linalg.norm(np.diff(g, axis=1), axis=2).min(),
                   np.linalg.norm(np.diff(g, axis=0), axis=2).min())
        r = int(math.ceil(dmin * 0.5))
    c = cv2.cornerSubPix(gray, c, (r, r), (-1, -1),
                         (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4))
    return c.reshape(-1, 2).astype(np.float64)


# 보이는 코너는 검은 칸 윗면(흰 판 위 0.5 mm, scene.checkerboard_sdf)에 있다
CORNER_Z = 0.0005


def board_world(pose):
    x, y, z, r, p, yw = pose
    T = G.make_T(G.rpy_to_rot(r, p, yw), [x, y, z])
    P = np.array(scene.checker_corners_local())
    P[:, 2] = CORNER_Z
    return (T[:3, :3] @ P.T).T + T[:3, 3]


def T_world_optical_truth():
    c = scene.CAMERA_DEFAULTS
    return G.camera_T_world_optical(c['cam_x'], c['cam_y'], c['cam_z'], c['cam_roll'],
                                    c['cam_pitch'], c['cam_yaw'])


def match_order(det, pred):
    """검출 코너 순서를 정답 투영 순서에 맞춘다(체커보드 180° 모호성). 순서와 평균 거리 반환."""
    best = None
    n_c, n_r = PATTERN
    grid = det.reshape(n_r, n_c, 2)
    cands = [grid, grid[::-1, ::-1], grid[:, ::-1], grid[::-1, :]]
    for g in cands:
        d = g.reshape(-1, 2)
        e = np.linalg.norm(d - pred, axis=1).mean()
        if best is None or e < best[1]:
            best = (d, e)
    return best


def rot_angle_deg(Ra, Rb):
    c = (np.trace(Ra.T @ Rb) - 1) / 2
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def distort_norm(xy, d):
    k1, k2, p1, p2, k3 = d
    x, y = xy[:, 0], xy[:, 1]
    r2 = x * x + y * y
    rad = 1 + k1 * r2 + k2 * r2 * r2 + k3 * r2 ** 3
    xd = x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    return np.stack([xd, yd], 1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--truth-lens', default='', help='정답 설명(기록용)')
    ap.add_argument('--truth-D', default='0,0,0,0,0',
                    help='정답 왜곡 계수 OpenCV 순서 k1,k2,p1,p2,k3 (lens_sim 값, ideal은 0)')
    ap.add_argument('--subpix-win', type=int, default=0,
                    help='cornerSubPix 반경 [px], 0이면 코너 최소 간격의 절반(camera_calibration 규칙)')
    a = ap.parse_args()
    SUBPIX_WIN[0] = a.subpix_win
    info = json.load(open(os.path.join(a.dir, 'camera_info.json')))
    K_true = np.array(info['k'], dtype=float).reshape(3, 3)
    W, H = info['width'], info['height']
    poses = {int(r['i']): tuple(float(r[k]) for k in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'))
             for r in csv.DictReader(open(os.path.join(a.dir, 'poses.csv')))}
    files = sorted(glob.glob(os.path.join(a.dir, 'img_*.png')))
    imgs = [cv2.imread(f) for f in files]
    T_wo = T_world_optical_truth()
    # 화소 중심 규약: gz camera_info는 cx = W/2 = 320이지만, 화소 (0,0)의 중심을 0으로 두는
    # OpenCV 규약에서 같은 광학 중심은 (W-1)/2 = 319.5다(이상적 카메라에서 정답 투영 대비
    # 검출 코너 평균 편차 (-0.51, -0.57) px로 확인). 정답 K는 OpenCV 규약 값으로 비교한다.
    K_info = K_true.copy()
    K_true = K_true.copy()
    K_true[0, 2] -= 0.5
    K_true[1, 2] -= 0.5
    fx, fy, cx, cy = K_true[0, 0], K_true[1, 1], K_true[0, 2], K_true[1, 2]

    obj = np.array([[(i) * SQUARE, (j) * SQUARE, 0.0] for j in range(PATTERN[1])
                    for i in range(PATTERN[0])], np.float32)
    ipts, opts, used, world_pts, pred_pts = [], [], [], [], []
    for f, im in zip(files, imgs):
        i = int(os.path.basename(f)[4:7])
        c = detect(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY))
        if c is None:
            continue
        Pw = board_world(poses[i])
        pred, _ = G.project_points(Pw, T_wo, fx, fy, cx, cy)
        c, e = match_order(c, pred)
        ipts.append(c.astype(np.float32))
        opts.append(obj)
        used.append(i)
        world_pts.append(Pw)
        pred_pts.append(pred)
    n = len(used)
    res = {'dir': a.dir, 'n_images': len(files), 'n_detected': n, 'image_size': [W, H],
           'subpix_win': a.subpix_win,
           'K_true_opencv': K_true.tolist(), 'K_camera_info': K_info.tolist(),
           'truth_lens_sdf': a.truth_lens}

    # (b) OpenCV
    rms, K_cv, D_cv, rv, tv = cv2.calibrateCamera(opts, ipts, (W, H), None, None)
    D_cv = D_cv.ravel()[:5]
    per = []
    for o, ip, r, t in zip(opts, ipts, rv, tv):
        pr, _ = cv2.projectPoints(o, r, t, K_cv, D_cv)
        per.append(np.sqrt(np.mean(np.sum((pr.reshape(-1, 2) - ip) ** 2, 1))))
    res['opencv'] = {'rms_px': rms, 'per_view_rms_px_median': float(np.median(per)),
                     'per_view_rms_px_max': float(np.max(per)), 'K': K_cv.tolist(),
                     'D': D_cv.tolist()}

    # (a) ROS 2 camera_calibration (같은 이미지)
    try:
        from camera_calibration.calibrator import ChessboardInfo, MonoCalibrator
        mc = MonoCalibrator([ChessboardInfo('chessboard', PATTERN[0], PATTERN[1], SQUARE)],
                            checkerboard_flags=cv2.CALIB_CB_ADAPTIVE_THRESH)
        mc.cal(imgs)
        n_mc = len(mc.collect_corners(imgs))
        Kr, Dr = np.array(mc.intrinsics), np.array(mc.distortion).ravel()[:5]
        res['ros_camera_calibration'] = {'n_used': n_mc, 'K': Kr.tolist(), 'D': Dr.tolist(),
                                         'P': np.array(mc.P).tolist(), 'yaml': mc.yaml()}
    except Exception as ex:  # noqa: B902 (기록만 하고 OpenCV 결과로 계속)
        res['ros_camera_calibration'] = {'error': repr(ex)}

    # OpenCV 기준 왜곡 정답: K = 정답, 보드 정답 자세 → 이상적 정규화 좌표 ↔ 검출 코너
    xn = np.concatenate([np.stack([(p[:, 0] - cx) / fx, (p[:, 1] - cy) / fy], 1)
                         for p in pred_pts])
    obs = np.concatenate(ipts).astype(float)

    def resid(d):
        xd = distort_norm(xn, d)
        return np.concatenate([xd[:, 0] * fx + cx - obs[:, 0], xd[:, 1] * fy + cy - obs[:, 1]])
    fit = least_squares(resid, np.zeros(5))
    r_fit = fit.fun.reshape(2, -1).T
    r0 = resid(np.zeros(5)).reshape(2, -1).T
    res['distortion_truth_opencv_fit'] = {
        'D': fit.x.tolist(),
        'residual_rms_px': float(np.sqrt(np.mean(np.sum(r_fit ** 2, 1)))),
        'residual_max_px': float(np.max(np.linalg.norm(r_fit, axis=1))),
        'no_distortion_rms_px': float(np.sqrt(np.mean(np.sum(r0 ** 2, 1)))),
        'no_distortion_max_px': float(np.max(np.linalg.norm(r0, axis=1)))}

    # 왜곡장 오차: 계수는 서로 상관(k2·k3)이 커서 하나씩 비교하면 오해하기 쉽다. 이미지 전체 격자
    # (16 px 간격)에서 "추정 K·D로 왜곡 보정한 점"을 정답 K로 다시 투영한 것과 "정답 K·D로 보정한 점"의
    # 화소 거리를 잰다. 집기에서 실제로 쓰는 것은 이 보정 결과다.
    D_true = np.array([float(v) for v in a.truth_D.split(',')])
    gu, gv = np.meshgrid(np.arange(0, W, 16.0), np.arange(0, H, 16.0))
    grid = np.stack([gu.ravel(), gv.ravel()], 1).reshape(-1, 1, 2)
    ref = cv2.undistortPoints(grid, K_true, D_true, P=K_true).reshape(-1, 2)

    def field_err(K, D):
        est = cv2.undistortPoints(grid, np.asarray(K, float), np.asarray(D, float),
                                  P=K_true).reshape(-1, 2)
        e = np.linalg.norm(est - ref, axis=1)
        return {'median_px': float(np.median(e)), 'p95_px': float(np.percentile(e, 95)),
                'max_px': float(e.max())}
    res['truth_D_opencv'] = D_true.tolist()
    res['field_err_opencv'] = field_err(K_cv, D_cv)
    if 'K' in res['ros_camera_calibration']:
        res['field_err_ros'] = field_err(Kr, Dr)
    res['field_err_uncorrected'] = field_err(K_info, np.zeros(5))

    # 외부 파라미터: solvePnP(world 코너) → T_optical_world → 카메라 자세
    R_true, t_true = T_wo[:3, :3], T_wo[:3, 3]

    def extrinsic(K, D):
        rows = []
        for i, Pw, ip in zip(used, world_pts, ipts):
            ok, r, t = cv2.solvePnP(Pw.astype(np.float64), ip.astype(np.float64), K, D,
                                    flags=cv2.SOLVEPNP_ITERATIVE)
            R_ow, _ = cv2.Rodrigues(r)
            R_wo = R_ow.T
            p_cam = -R_wo @ t.ravel()
            rows.append((i, np.linalg.norm(p_cam - t_true) * 1000, rot_angle_deg(R_wo, R_true),
                         *(p_cam - t_true) * 1000))
        e = np.array([r[1] for r in rows])
        g = np.array([r[2] for r in rows])
        return {'per_image': [[int(r[0]), *map(float, r[1:])] for r in rows],
                'pos_err_mm_median': float(np.median(e)), 'pos_err_mm_max': float(e.max()),
                'rot_err_deg_median': float(np.median(g)), 'rot_err_deg_max': float(g.max())}

    res['extrinsic_calibrated'] = extrinsic(K_cv, D_cv)
    # 보정하지 않음 = 시스템이 지금 쓰는 값(gz camera_info K, D = 0)
    res['extrinsic_ideal_assumed'] = extrinsic(K_info, np.zeros(5))
    res['extrinsic_true_K_opencv'] = extrinsic(K_true, np.zeros(5))
    json.dump(res, open(a.out, 'w'), indent=1)
    cv_ = res['opencv']
    print(f"검출 {n}/{len(files)}  OpenCV RMS {cv_['rms_px']:.3f} px")
    print('K 정답(OpenCV 규약) fx fy cx cy', np.round([fx, fy, cx, cy], 2))
    print('K OpenCV', np.round([K_cv[0, 0], K_cv[1, 1], K_cv[0, 2], K_cv[1, 2]], 2))
    if 'K' in res['ros_camera_calibration']:
        print('K ROS   ', np.round([Kr[0, 0], Kr[1, 1], Kr[0, 2], Kr[1, 2]], 2),
              'D', np.round(Dr, 4))
    else:
        print('ROS camera_calibration:', res['ros_camera_calibration'])
    print('D OpenCV', np.round(D_cv, 4))
    print('D 정답(OpenCV 기준 맞춤)', np.round(fit.x, 4), 'residual rms',
          round(res['distortion_truth_opencv_fit']['residual_rms_px'], 3), 'px;',
          '왜곡 없다고 볼 때 rms', round(res['distortion_truth_opencv_fit']['no_distortion_rms_px'], 2))
    for k in ('field_err_opencv', 'field_err_ros', 'field_err_uncorrected'):
        if k in res:
            e = res[k]
            print(f"{k}: 중앙값 {e['median_px']:.3f} px, p95 {e['p95_px']:.3f}, "
                  f"최대 {e['max_px']:.3f}")
    for k in ('extrinsic_calibrated', 'extrinsic_ideal_assumed', 'extrinsic_true_K_opencv'):
        e = res[k]
        print(f"{k}: 위치 중앙값 {e['pos_err_mm_median']:.2f} mm (최대 {e['pos_err_mm_max']:.2f}),"
              f" 회전 {e['rot_err_deg_median']:.3f} deg (최대 {e['rot_err_deg_max']:.3f})")


if __name__ == '__main__':
    main()
