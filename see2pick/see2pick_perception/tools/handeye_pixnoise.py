#!/usr/bin/env python3
"""
E2: 저장한 보드 코너에 화소 노이즈를 넣어 solvePnP부터 다시 풀고 hand-eye 오차를 본다 (오프라인).

입력: corners가 든 pairs.npz 하나 이상(같은 보드·같은 보드 자세면 합쳐 쓴다).
  board_model = checkerboard: corners[i] (48,2), 순서 = scene.checker_corners_local
  board_model = charuco:      corners[i] (15,2), 행 = 코너 id, 검출 안 된 id는 NaN
조건: 화소 노이즈 σ (기본 0, 0.2, 0.5, 1.0 px) × N (5, 10, 15, 20, 30) × 반복 20 × 5가지 방법.
노이즈는 반복마다 새로 뽑는다(seed 고정). 또 보드 자세 일관성(T_b←t = T_b←g X_true T_c←t의 흩어짐)을 낸다.
  python3 handeye_pixnoise.py --pairs A.npz [B.npz] --out DIR --tag charuco
"""

import argparse
import csv
import os

import numpy as np
from see2pick_bringup import scene
from see2pick_perception import handeye as HE


def load(paths):
    Tg, C, K, X, bm = [], [], None, None, None
    for p in paths:
        d = np.load(p)
        ok = d['ok'].astype(bool)
        Tg += list(d['T_b_g'][ok])
        C += list(d['corners'][ok])
        K, X, bm = d['K'], d['X_true'], str(d['board_model'])
    if bm == 'charuco':
        obj = np.array(scene.charuco_board().chessboardCorners, np.float64)
    else:
        obj = np.array(scene.checker_corners_local(), np.float64)
    return np.array(Tg), np.array(C), K, X, obj, bm


def board_consistency(Tg, Tc, X):
    Tb = np.array([g @ X @ c for g, c in zip(Tg, Tc)])
    m = Tb[:, :3, 3].mean(0)
    dt = np.linalg.norm(Tb[:, :3, 3] - m, axis=1) * 1000
    R0 = Tb[0, :3, :3]
    dr = [HE.rot_angle_deg(R0.T @ T[:3, :3]) for T in Tb]
    return dt, np.array(dr), Tb


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pairs', nargs='+', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--tag', required=True)
    ap.add_argument('--Ns', type=int, nargs='*', default=[5, 10, 15, 20, 30])
    ap.add_argument('--reps', type=int, default=20)
    ap.add_argument('--px', type=float, nargs='*', default=[0.0, 0.2, 0.5, 1.0])
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    Tg, C, K, X, obj, bm = load(a.pairs)
    M = len(Tg)
    Tc0 = []
    for c in C:
        f = np.isfinite(c[:, 0])
        Tc0.append(HE.pnp_T(obj[f], c[f], K)[0])
    dt, dr, _ = board_consistency(Tg, Tc0, X)
    ncorn = [int(np.isfinite(c[:, 0]).sum()) for c in C]
    lines = [f'{a.tag} ({bm}): 쌍 {M}개, 자세당 코너 수 중앙값 {np.median(ncorn):.0f} '
             f'(최소 {min(ncorn)})',
             f'보드 자세 일관성(T_b←g·X_true·T_c←t, 노이즈 0): 평행이동 평균 편차 {dt.mean():.2f} mm '
             f'(최대 {dt.max():.2f}), 회전 평균 {dr.mean():.3f}°']
    rng = np.random.default_rng(a.seed)
    rows = []
    for px in a.px:
        for N in a.Ns:
            n = min(N, M)
            for r in range(a.reps):
                idx = rng.choice(M, n, replace=False)
                Tc = []
                for i in idx:
                    c = C[i]
                    f = np.isfinite(c[:, 0])
                    noisy = c[f] + (rng.normal(0, px, c[f].shape) if px > 0 else 0)
                    Tc.append(HE.pnp_T(obj[f], noisy, K)[0])
                for m in HE.METHODS:
                    try:
                        et, er = HE.errors(HE.solve(list(Tg[idx]), Tc, m), X)
                    except Exception:  # noqa: BLE001
                        et, er = float('nan'), float('nan')
                    rows.append({'board': a.tag, 'px_noise': px, 'N': N, 'n_used': n, 'rep': r,
                                 'method': m, 't_err_mm': et, 'r_err_deg': er})
    with open(os.path.join(a.out, f'pixnoise_{a.tag}.csv'), 'w', newline='') as fh:
        w = csv.DictWriter(fh, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    lines.append(f'\n평행이동 오차 중앙값 [p95] mm / 회전 중앙값 °, 반복 {a.reps}회')
    for px in a.px:
        lines.append(f'\n-- 코너 화소 노이즈 σ {px} px --')
        lines.append('N(사용) | ' + ' | '.join(HE.METHODS))
        for N in a.Ns:
            cells = []
            for m in HE.METHODS:
                sub = [x for x in rows if x['px_noise'] == px and x['N'] == N and x['method'] == m]
                t = np.array([x['t_err_mm'] for x in sub])
                e = np.array([x['r_err_deg'] for x in sub])
                f = np.isfinite(t)
                cells.append(f'{np.median(t[f]):.2f} [{np.percentile(t[f], 95):.2f}] / '
                             f'{np.median(e[f]):.3f}'
                             + (f' nan{(~f).sum()}' if (~f).any() else ''))
            lines.append(f'{N}({min(N, M)}) | ' + ' | '.join(cells))
    txt = '\n'.join(lines)
    print(txt)
    with open(os.path.join(a.out, f'pixnoise_{a.tag}.txt'), 'w') as fh:
        fh.write(txt + '\n')


if __name__ == '__main__':
    main()
