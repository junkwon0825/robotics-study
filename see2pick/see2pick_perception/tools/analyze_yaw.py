#!/usr/bin/env python3
"""
D3 yaw 추정(인식만) 분석: rgbd_capture --yaw_random 1 npz → 방법별 yaw 오차(90° 접기).

방법(모두 point cloud 윗면 점 xy, pointcloud.localize_cubes의 top band):
  pca          공분산 주축 (정사각형은 등방이라 이론상 정해지지 않음)
  icp_pca      2D 대칭 point-to-point ICP, 초기값 pca
  minrect      cv2.minAreaRect
  icp_minrect  ICP, 초기값 minrect
  python3 analyze_yaw.py --out DIR --cond noise0 'cap_yaw0/*.npz' --cond noise2 'cap_yaw2/*.npz'
"""

import argparse
import csv
import glob
import os
import time

import numpy as np
from see2pick_perception import pointcloud as PC


def boot_ci(x, B=10000, seed=0):
    x = np.asarray(x, float)
    r = np.random.default_rng(seed)
    return np.percentile(x[r.integers(0, len(x), (B, len(x)))].mean(1), [2.5, 97.5])


METHODS = ('pca', 'icp_pca', 'minrect', 'icp_minrect')


def run(files, cond):
    rows = []
    for f in files:
        d = np.load(f)
        est, diag = PC.localize_cubes(d['depth'], d['color'], d['K_rgbd'], d['T_wo'],
                                      keep_points=True)
        for n, tr in zip(d['truth_names'], d['truth']):
            n = str(n)
            yt = np.degrees(2 * np.arctan2(tr[5], tr[6]))
            r = {'cond': cond, 'file': os.path.basename(f), 'cube': n, 'yaw_true_deg': yt}
            pts = diag.get(f'{n}_top_pts')
            if pts is None:
                rows.append(r)
                continue
            xy = pts[:, :2]
            r['n_top'] = len(xy)
            t0 = time.perf_counter()
            y = {'pca': PC.yaw_pca(xy)}
            t1 = time.perf_counter()
            y['icp_pca'] = PC.yaw_icp(xy, PC.DEFAULTS['cube_size'], y['pca'])[0]
            t2 = time.perf_counter()
            y['minrect'] = PC.yaw_min_rect(xy)
            t3 = time.perf_counter()
            y['icp_minrect'] = PC.yaw_icp(xy, PC.DEFAULTS['cube_size'], y['minrect'])[0]
            t4 = time.perf_counter()
            for m, v in y.items():
                r[f'{m}_deg'] = np.degrees(v)
                r[f'{m}_err_deg'] = float(PC.fold90(np.degrees(v) - yt))
            r['t_icp_ms'] = (t2 - t1) * 1000
            r['t_minrect_ms'] = (t3 - t2) * 1000
            r['t_pca_ms'] = (t1 - t0) * 1000
            r['t_icp_minrect_ms'] = (t4 - t3) * 1000
            rows.append(r)
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--cond', nargs=2, action='append', metavar=('NAME', 'GLOB'), required=True)
    a = ap.parse_args()
    rows = []
    for name, g in a.cond:
        rows += run(sorted(glob.glob(g)), name)
    keys = []
    for r in rows:
        keys += [k for k in r if k not in keys]
    with open(os.path.join(a.out, 'yaw_errors.csv'), 'w', newline='') as fh:
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        w.writerows(rows)
    lines = ['yaw 오차 = 90° 접은 최소 각 차이 [0, 45]°. 평균 [bootstrap 95% CI], p95, 최대.']
    for name, _ in a.cond:
        sub = [r for r in rows if r['cond'] == name]
        det = [r for r in sub if 'pca_err_deg' in r]
        lines.append(f'\n-- {name}: 검출 {len(det)}/{len(sub)}, 윗면 점 수 중앙값 '
                     f'{np.median([r["n_top"] for r in det]):.0f} --')
        for m in METHODS:
            e = np.array([r[f'{m}_err_deg'] for r in det])
            lo, hi = boot_ci(e)
            lines.append(f'{m:12s} 평균 {e.mean():.2f}° [{lo:.2f}, {hi:.2f}]  '
                         f'p95 {np.percentile(e, 95):.2f}°'
                         f'  최대 {e.max():.2f}°')
        for m in ('icp_pca', 'icp_minrect'):
            d_ = np.array([r[f'{m}_err_deg'] - r['minrect_err_deg'] for r in det])
            lo, hi = boot_ci(d_)
            lines.append(f'쌍 차이 {m} − minrect: {d_.mean():+.2f}° [{lo:+.2f}, {hi:+.2f}]')
        lines.append('시간 중앙값 ms: ' + ', '.join(
            f'{k[2:-3]} {np.median([r[k] for r in det]):.2f}'
            for k in ('t_pca_ms', 't_icp_ms', 't_minrect_ms', 't_icp_minrect_ms')))
    txt = '\n'.join(lines)
    print(txt)
    with open(os.path.join(a.out, 'yaw_summary.txt'), 'w') as fh:
        fh.write(txt + '\n')


if __name__ == '__main__':
    main()
