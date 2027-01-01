#!/usr/bin/env python3
"""
E3: 손목 카메라 장착 어긋남 응용 (오프라인).

같은 손목 이미지(wrist_cube_capture.py)에서 색 검출 박스 중심 → 광선 → 탁자 위 평면 z = 큐브 반높이
→ world 좌표를 세 가지 X(T_link5←optical)로 계산해 참값과 비교한다.
  (1) 명목 X(URDF 기본값, tf가 내는 값)
  (2) 어긋난 상태에서 hand-eye로 다시 구한 X (체커보드·ChArUco 쌍, 방법별)
  (3) 참 X(launch wrist_mount_error를 더한 값)
  python3 e3_analyze.py --cubes C.npz --he checker=A/pairs.npz charuco=B/pairs.npz \
      --err "0.005 -0.004 0.0047 0.03 -0.03 0.03" --out DIR
"""

import argparse
import csv
import os

import cv2
import numpy as np
from see2pick_bringup import scene
from see2pick_perception import handeye as HE
from see2pick_perception.color_detector import detect_colors
from see2pick_perception.localizer import localize


def boot(x, B=10000, seed=0):
    x = np.asarray(x, float)
    r = np.random.default_rng(seed)
    return np.percentile(x[r.integers(0, len(x), (B, len(x)))].mean(1), [2.5, 97.5])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cubes', required=True)
    ap.add_argument('--he', nargs='*', default=[])
    ap.add_argument('--err', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--mask_r', type=int, default=35)
    a = ap.parse_args()
    e = [float(v) for v in a.err.split()]
    X_nom = HE.wrist_X()
    X_true = HE.wrist_X(x=0.07 + e[0], y=e[1], z=0.05 + e[2], roll=e[3], pitch=0.56 + e[4],
                        yaw=e[5])
    Xs = {'nominal': X_nom}
    lines = [f'장착 어긋남(참 − 명목): 평행이동 {np.linalg.norm(X_true[:3, 3] - X_nom[:3, 3]) * 1000:.2f} mm, '
             f'회전 {HE.rot_angle_deg(X_nom[:3, :3].T @ X_true[:3, :3]):.2f}°']
    for spec in a.he:
        tag, path = spec.split('=')
        d = np.load(path)
        ok = d['ok'].astype(bool)
        for m in HE.METHODS:
            X = HE.solve(list(d['T_b_g'][ok]), list(d['T_c_t'][ok]), m)
            et, er = HE.errors(X, X_true)
            lines.append(f'hand-eye {tag} {m} (쌍 {ok.sum()}): 참 X 대비 {et:.2f} mm, {er:.3f}°')
            if m == 'Park':
                Xs[f'he_{tag}_Park'] = X
    Xs['true'] = X_true
    c = np.load(a.cubes)
    K = c['K']
    rows = []
    # ROBOTIS end_effector_link의 1 cm 빨간 상자 visual(link5 x 0.126 m)이 손목 이미지 손가락 사이에
    # 늘 보인다. 명목 X로 투영한 자리 주변(반지름 --mask_r px)을 배경색으로 덮고 검출한다.
    pe = HE.inv_T(X_nom) @ np.array([0.126, 0, 0, 1.0])
    ue, ve = (K @ pe[:3])[:2] / pe[2]
    lines.append(f'끝점 표시 상자 투영(명목 X): ({ue:.0f}, {ve:.0f}) px, 가림 반지름 {a.mask_r} px')
    for img, Tg, tr, seed in zip(c['imgs'], c['T_b_g'], c['truth'], c['seeds']):
        img = img.copy()
        if a.mask_r > 0:
            cv2.circle(img, (int(round(ue)), int(round(ve))), a.mask_r, (205, 205, 205), -1)
        dets = detect_colors(img)
        res = {k: localize(dets, K, Tg @ X, scene.CUBE_SIZE / 2) for k, X in Xs.items()}
        for n, t in zip(c['names'], tr):
            n = str(n)
            r = {'seed': int(seed), 'cube': n}
            for k in Xs:
                if n in res[k]:
                    p = np.asarray(res[k][n][1])
                    r[f'{k}_xy_mm'] = float(np.hypot(*(p[:2] - t[:2])) * 1000)
                    r[f'{k}_ex_mm'], r[f'{k}_ey_mm'] = ((p[:2] - t[:2]) * 1000).tolist()
                else:
                    r[f'{k}_xy_mm'] = r[f'{k}_ex_mm'] = r[f'{k}_ey_mm'] = float('nan')
            rows.append(r)
    with open(os.path.join(a.out, 'e3_errors.csv'), 'w', newline='') as fh:
        w = csv.DictWriter(fh, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    det = [r for r in rows if np.isfinite(r['true_xy_mm'])]
    lines.append(f'\n큐브 {len(rows)}개(seed {len(c["seeds"])}개 × 3) 중 손목 이미지에서 검출 {len(det)}개')
    lines.append('X | xy 오차 평균 [95% CI] mm | 중앙값 | p95 | 최대')
    for k in Xs:
        x = np.array([r[f'{k}_xy_mm'] for r in det])
        lo, hi = boot(x)
        lines.append(f'{k} | {x.mean():.2f} [{lo:.2f}, {hi:.2f}] | {np.median(x):.2f} | '
                     f'{np.percentile(x, 95):.2f} | '
                     f'{x.max():.2f}')
    for k in Xs:
        if k in ('nominal', 'true'):
            continue
        for ref in ('nominal', 'true'):
            dd = np.array([r[f'{k}_xy_mm'] - r[f'{ref}_xy_mm'] for r in det])
            lo, hi = boot(dd)
            lines.append(f'쌍 차이 {k} − {ref}: {dd.mean():+.2f} mm [{lo:+.2f}, {hi:+.2f}]')
    txt = '\n'.join(lines)
    print(txt)
    with open(os.path.join(a.out, 'e3_summary.txt'), 'w') as fh:
        fh.write(txt + '\n')


if __name__ == '__main__':
    main()
