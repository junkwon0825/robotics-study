#!/usr/bin/env python3
"""
E1: PnP 관측 T_cam←target과 tf·URDF 예측의 어긋남 원인 후보를 하나씩 바꿔 본다 (오프라인).

입력: handeye_capture --raw_dir 로 저장한 원본 이미지와 pairs.npz.
후보마다 바꾼 것 → 평행이동 어긋남 평균(카메라 좌표 성분), 회전, 예측 코너 투영 − 검출 코너 화소 평균.
  python3 handeye_pnp_check.py --cap DIR [--cap2 DIR2] --out FILE
"""

import argparse
import glob
import os

import cv2
import numpy as np
from see2pick_bringup import scene
from see2pick_perception import handeye as HE


def detect(gray, subpix=True):
    pat = (scene.CHECKER_COLS - 1, scene.CHECKER_ROWS - 1)
    ok, c = cv2.findChessboardCorners(gray, pat)
    if not ok:
        return None
    if subpix:
        c = cv2.cornerSubPix(gray, c, (5, 5), (-1, -1),
                             (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-4))
    return c.reshape(-1, 2)


def pnp(obj, c, K, pred):
    """두 코너 순서 중 예측 회전에 가까운 쪽(체커보드 180° 대칭)."""
    best = None
    for cc in (c, c[::-1]):
        s, rv, tv = cv2.solvePnP(obj, cc, K, None, flags=cv2.SOLVEPNP_ITERATIVE)
        R = cv2.Rodrigues(rv)[0]
        ang = HE.rot_angle_deg(R.T @ pred[:3, :3])
        if best is None or ang < best[0]:
            best = (ang, HE.make_T(R, tv.ravel()), cc)
    return best[1], best[2]


def run(cap, K_mode='info', subpix=True, board_dz=0.0, square=None):
    d = np.load(os.path.join(cap, 'pairs.npz'))
    K = d['K'].copy()
    W, H = int(d['width']), int(d['height'])
    if K_mode == 'halfpx':
        K[0, 2], K[1, 2] = (W - 1) / 2.0, (H - 1) / 2.0
    sq = square or scene.CHECKER_SQUARE
    obj = np.array(scene.checker_corners_local(square=sq), np.float64)
    X = d['X_true']
    Tbt = d['T_b_t_true'].copy()
    Tbt[2, 3] += board_dz
    dts, drs, dpx = [], [], []
    files = sorted(glob.glob(os.path.join(cap, 'raw', 'raw_*.png')))
    for f in files:
        i = int(os.path.basename(f)[4:7])
        gray = cv2.cvtColor(cv2.imread(f), cv2.COLOR_BGR2GRAY)
        c = detect(gray, subpix)
        if c is None:
            continue
        pred = HE.inv_T(d['T_b_g'][i] @ X) @ Tbt
        T, cc = pnp(obj, c, K, pred)
        dts.append((T[:3, 3] - pred[:3, 3]) * 1000)
        drs.append(HE.rot_angle_deg(T[:3, :3].T @ pred[:3, :3]))
        # 예측 자세로 코너 투영(원래 K) − 검출 코너
        pc = (pred @ np.c_[obj, np.ones(len(obj))].T)[:3]
        uv = (d['K'] @ pc)[:2] / pc[2]
        dpx.append((cc - uv.T).mean(axis=0))
    dts, dpx = np.array(dts), np.array(dpx)
    return {'n': len(dts), 'norm': np.linalg.norm(dts, axis=1).mean(), 'vec': dts.mean(0),
            'rot': float(np.mean(drs)), 'px': dpx.mean(0)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cap', required=True)
    ap.add_argument('--cap2', default='')
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    cases = [('기준(capture와 같음: subpix, camera_info K, 보드 윗면 z=0.001)', a.cap, {}),
             ('(a) 코너 높이 +0.5 mm(검은 칸 윗면)', a.cap, {'board_dz': 0.0005}),
             ('(a) 칸 크기 25 → 25.1 mm(민감도)', a.cap, {'square': 0.0251}),
             ('(b) 주점 (W−1)/2, (H−1)/2 (반 화소)', a.cap, {'K_mode': 'halfpx'}),
             ('(b)+(a) 반 화소 + 코너 높이 +0.5 mm', a.cap, {'K_mode': 'halfpx', 'board_dz': 0.0005}),
             ('(d) cornerSubPix 없음', a.cap, {'subpix': False})]
    if a.cap2:
        cases.append(('(e) settle 2.0 s(이미지·tf 정지 후 더 기다림)', a.cap2, {}))
    lines = ['후보 | N | 평행이동 어긋남 평균 ‖Δt‖ mm | Δt 평균 (x, y, z)_cam mm | 회전 ° | '
             '예측 투영 대비 검출 코너 (du, dv) px']
    for name, cap, kw in cases:
        r = run(cap, **kw)
        v, px = r['vec'], r['px']
        lines.append(f"{name} | {r['n']} | {r['norm']:.3f} | ({v[0]:+.3f}, {v[1]:+.3f}, "
                     f"{v[2]:+.3f}) | {r['rot']:.3f} | ({px[0]:+.3f}, {px[1]:+.3f})")
    txt = '\n'.join(lines)
    print(txt)
    with open(a.out, 'w') as fh:
        fh.write(txt + '\n')


if __name__ == '__main__':
    main()
