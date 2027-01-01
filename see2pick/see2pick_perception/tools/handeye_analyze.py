#!/usr/bin/env python3
"""
hand-eye 오프라인 분석: handeye_capture의 pairs.npz → 5가지 방법 × N × 반복 오차.

N마다 검출 성공 쌍에서 N개를 무작위로 뽑아(반복 --reps회, seed 고정) cv2.calibrateHandEye로 X를 풀고
URDF 참값 X_true(T_link5←wrist_camera_optical_frame)와 비교한다: 평행이동 오차 [mm], 회전 오차 [deg].
조건: 노이즈 없음, T_base←gripper 회전 노이즈 σ (--rot_noise, deg).
  python3 handeye_analyze.py --pairs DIR/pairs.npz --out DIR
출력: DIR/handeye_errors.csv, DIR/handeye_summary.txt, DIR/handeye_pose_spread.txt
"""

import argparse
import csv
import os

import numpy as np
from see2pick_perception import handeye as HE


def spread(Tg):
    """그리퍼 자세 회전 다양성: 쌍별 상대 회전각, 상대 회전축의 주성분 분산 비율."""
    angs, axes = [], []
    for i in range(len(Tg)):
        for j in range(i + 1, len(Tg)):
            R = Tg[i][:3, :3].T @ Tg[j][:3, :3]
            a = HE.rot_angle_deg(R)
            angs.append(a)
            if a > 1.0:
                v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
                v = Tg[i][:3, :3] @ (v / np.linalg.norm(v))   # base 좌표로
                axes.append(v * np.sign(v[np.argmax(np.abs(v))]))
    A = np.array(axes)
    ev = np.sort(np.linalg.eigvalsh(A.T @ A / len(A)))[::-1]
    return np.array(angs), ev / ev.sum()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pairs', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--Ns', type=int, nargs='*', default=[5, 10, 15, 20, 30])
    ap.add_argument('--reps', type=int, default=20)
    ap.add_argument('--rot_noise', type=float, nargs='*', default=[0.0, 0.1, 0.5])
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    d = np.load(a.pairs)
    ok = d['ok'].astype(bool)
    Tg, Tc, X = d['T_b_g'][ok], d['T_c_t'][ok], d['X_true']
    M = len(Tg)
    lines = [f'쌍 {M}개 (검출 성공 {ok.sum()}/{len(ok)}). X_true t = {np.round(X[:3, 3], 4)} m']
    angs, ev = spread(list(Tg))
    lines.append(f'그리퍼 쌍별 상대 회전각: 중앙값 {np.median(angs):.1f}°, 최대 {angs.max():.1f}°; '
                 f'상대 회전축 주성분 분산 비율 {np.round(ev, 3)}')
    # PnP vs tf·URDF 예측 (같은 시뮬레이션 안의 일관성)
    pr = d['T_c_t_pred'][ok]
    dt = np.linalg.norm(Tc[:, :3, 3] - pr[:, :3, 3], axis=1) * 1000
    dr = [HE.rot_angle_deg(Tc[i, :3, :3].T @ pr[i, :3, :3]) for i in range(M)]
    lines.append(f'PnP − 예측 T_cam←target: 평행이동 평균 {dt.mean():.2f} mm (최대 {dt.max():.2f}), '
                 f'회전 평균 {np.mean(dr):.3f}° (최대 {np.max(dr):.3f})')
    rng = np.random.default_rng(a.seed)
    rows = []
    for sig in a.rot_noise:
        for N in a.Ns:
            n = min(N, M)
            for r in range(a.reps):
                idx = rng.choice(M, n, replace=False)
                g = [HE.perturb_rot(T, sig, rng) if sig > 0 else T for T in Tg[idx]]
                c = list(Tc[idx])
                for m in HE.METHODS:
                    try:
                        et, er = HE.errors(HE.solve(g, c, m), X)
                    except Exception:  # noqa: BLE001  cv2 오류도 실패로 기록
                        et, er = float('nan'), float('nan')
                    rows.append({'rot_noise_deg': sig, 'N': N, 'n_used': n, 'rep': r, 'method': m,
                                 't_err_mm': et, 'r_err_deg': er})
    with open(os.path.join(a.out, 'handeye_errors.csv'), 'w', newline='') as fh:
        w = csv.DictWriter(fh, list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    lines.append('\n조건별 (반복 %d회): 평행이동 오차 중앙값 [p95] mm / 회전 오차 중앙값 [p95] °, '
                 'NaN 수' % a.reps)
    for sig in a.rot_noise:
        lines.append(f'\n-- T_base←gripper 회전 노이즈 σ {sig}° --')
        lines.append('N(사용) | ' + ' | '.join(HE.METHODS))
        for N in a.Ns:
            cells = []
            for m in HE.METHODS:
                sub = [x for x in rows if x['rot_noise_deg'] == sig and x['N'] == N
                       and x['method'] == m]
                t = np.array([x['t_err_mm'] for x in sub])
                e = np.array([x['r_err_deg'] for x in sub])
                f = np.isfinite(t)
                cells.append(f'{np.median(t[f]):.2f} [{np.percentile(t[f], 95):.2f}] mm / '
                             f'{np.median(e[f]):.3f} [{np.percentile(e[f], 95):.3f}]° '
                             f'nan{(~f).sum()}' if f.any() else 'all nan')
            lines.append(f'{N}({min(N, M)}) | ' + ' | '.join(cells))
    txt = '\n'.join(lines)
    print(txt)
    with open(os.path.join(a.out, 'handeye_summary.txt'), 'w') as fh:
        fh.write(txt + '\n')


if __name__ == '__main__':
    main()
