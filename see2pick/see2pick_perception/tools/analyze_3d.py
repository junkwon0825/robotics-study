#!/usr/bin/env python3
"""
3D 비전 분석: rgbd_capture npz → (1) 깊이 측정 vs 참값, (2) 평면 가정 localizer vs pointcloud 위치 오차.

평면 가정(기존): /camera/image → detect_colors → 박스 중심 → localizer.localize(plane_z = 0.015).
pointcloud(신규): /camera_rgbd depth + color → pointcloud.localize_cubes.
두 방법은 같은 프레임(같은 배치)의 같은 큐브로 비교한다(쌍 비교).

출력: <out>/loc_errors.csv, <out>/depth_check.csv, 표준출력 요약(평균·p95·bootstrap 95% CI).
사용:
  python3 analyze_3d.py --out DIR --loc 'cap_main/*.npz' --depth 'cap_main/*.npz' 'cap_camz/*.npz'
"""

import argparse
import csv
import glob
import os

import numpy as np
from see2pick_perception import geometry as G
from see2pick_perception import pointcloud as PC
from see2pick_perception.color_detector import detect_colors
from see2pick_perception.localizer import localize

CUBE = 0.03
B = 10000


def boot_ci(x, B=B, seed=0, stat=np.mean):
    x = np.asarray(x, float)
    rng = np.random.default_rng(seed)
    s = np.array([stat(x[rng.integers(0, len(x), len(x))]) for _ in range(B)])
    return np.percentile(s, [2.5, 97.5])


def p95(x):
    return float(np.percentile(x, 95))


def truth_top_depth(tr, T_wo, K):
    """참값 큐브 윗면 중심 → (u, v, 광학 z)."""
    T_ow = G.invert_T(T_wo)
    p = T_ow @ np.array([tr[0], tr[1], tr[2] + CUBE / 2, 1.0])
    fx, fy, cx, cy = G.intrinsics_from_K(K)
    return fx * p[0] / p[2] + cx, fy * p[1] / p[2] + cy, p[2]


def depth_rows(files):
    rows = []
    for f in files:
        d = np.load(f)
        dep, K, T = d['depth'], d['K_rgbd'], d['T_wo']
        for n, tr in zip(d['truth_names'], d['truth']):
            u, v, zt = truth_top_depth(tr, T, K)
            ui, vi = int(round(u)), int(round(v))
            patch = dep[vi - 1:vi + 2, ui - 1:ui + 2]
            rows.append({'file': os.path.basename(f), 'cube': str(n), 'ped_h': float(d['ped_h']),
                         'cam_z': float(T[2, 3]), 'u': u, 'v': v, 'z_true': zt,
                         'z_center': float(dep[vi, ui]), 'z_med3': float(np.median(patch)),
                         'color_bgr': '/'.join(str(c) for c in d['color'][vi, ui])})
    return rows


def loc_rows(files, K_override=None):
    rows = []
    for f in files:
        d = np.load(f)
        T = d['T_wo']
        Kc = d['K_cam'] if K_override is None else K_override
        Kr = d['K_rgbd'] if K_override is None else K_override
        base = localize(detect_colors(d['cam_bgr']), Kc, T, CUBE / 2.0)
        pc, _ = PC.localize_cubes(d['depth'], d['color'], Kr, T)
        for n, tr in zip(d['truth_names'], d['truth']):
            n = str(n)
            r = {'file': os.path.basename(f), 'seed': int(d['seed']), 'ped_h': float(d['ped_h']),
                 'cube': n, 'tx': tr[0], 'ty': tr[1], 'tz': tr[2]}
            for name, est in (('plane', base.get(n, (None, None))[1] if n in base else None),
                              ('pc', pc.get(n))):
                if est is None:
                    r[f'{name}_xy_mm'] = r[f'{name}_3d_mm'] = float('nan')
                    continue
                e = (np.asarray(est) - tr[:3]) * 1000.0
                r[f'{name}_ex_mm'], r[f'{name}_ey_mm'], r[f'{name}_ez_mm'] = e
                r[f'{name}_xy_mm'] = float(np.hypot(e[0], e[1]))
                r[f'{name}_3d_mm'] = float(np.linalg.norm(e))
            rows.append(r)
    return rows


def write(path, rows):
    keys = []
    for r in rows:
        keys += [k for k in r if k not in keys]
    with open(path, 'w', newline='') as fh:
        w = csv.DictWriter(fh, keys)
        w.writeheader()
        w.writerows(rows)


def summarize(rows, label):
    print(f'\n== {label} ==')
    for h in sorted({r['ped_h'] for r in rows}):
        sub = [r for r in rows if r['ped_h'] == h]
        print(f'받침 {h * 1000:.0f} mm: N={len(sub)} (seed {len({r["seed"] for r in sub})}개 × 큐브 3)')
        for m in ('plane', 'pc'):
            for met in ('xy', '3d'):
                x = np.array([r[f'{m}_{met}_mm'] for r in sub])
                ok = np.isfinite(x)
                x = x[ok]
                lo, hi = boot_ci(x)
                print(f'  {m:5s} {met}: 검출 {ok.sum()}/{len(ok)}  평균 {x.mean():.2f} mm '
                      f'[95% CI {lo:.2f}, {hi:.2f}]  p95 {p95(x):.2f}  최대 {x.max():.2f}')
        for met in ('xy', '3d'):
            a = np.array([r[f'plane_{met}_mm'] for r in sub])
            b = np.array([r[f'pc_{met}_mm'] for r in sub])
            ok = np.isfinite(a) & np.isfinite(b)
            dlt = a[ok] - b[ok]
            lo, hi = boot_ci(dlt)
            print(f'  차이(plane - pc) {met}: 쌍 N={ok.sum()} 평균 {dlt.mean():.2f} mm '
                  f'[95% CI {lo:.2f}, {hi:.2f}]')
        for m in ('plane', 'pc'):
            ex = np.array([r.get(f'{m}_ex_mm', np.nan) for r in sub])
            ey = np.array([r.get(f'{m}_ey_mm', np.nan) for r in sub])
            ez = np.array([r.get(f'{m}_ez_mm', np.nan) for r in sub])
            print(f'  {m:5s} 평균 성분 (ex, ey, ez) = ({np.nanmean(ex):.2f}, {np.nanmean(ey):.2f}, '
                  f'{np.nanmean(ez):.2f}) mm')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--loc', nargs='*', default=[])
    ap.add_argument('--depth', nargs='*', default=[])
    ap.add_argument('--tag', default='')
    ap.add_argument('--half_pixel', action='store_true',
                    help='사후 분석: K의 cx, cy를 (W-1)/2, (H-1)/2로 바꿔 다시 계산')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    lf = sorted(f for g in a.loc for f in glob.glob(g))
    df = sorted(f for g in a.depth for f in glob.glob(g))
    if df:
        rows = depth_rows(df)
        write(os.path.join(a.out, f'{a.tag}depth_check.csv'), rows)
        e = np.array([(r['z_center'] - r['z_true']) * 1000 for r in rows])
        print(f'== 깊이 측정 - 참값 (윗면 중심 화소) == N={len(e)} 파일 {len(df)}')
        zt = np.array([r['z_true'] for r in rows])
        print(f'  참 깊이 범위 {zt.min():.3f} ~ {zt.max():.3f} m')
        print(f'  오차 평균 {e.mean():.3f} mm, 표준편차 {e.std(ddof=1):.3f}, |오차| 최대 '
              f'{np.abs(e).max():.3f} mm, CI {boot_ci(e).round(3)}')
        for cz in sorted({round(r['cam_z'], 2) for r in rows}):
            for h in sorted({r['ped_h'] for r in rows}):
                s = [(r['z_center'] - r['z_true']) * 1000 for r in rows
                     if round(r['cam_z'], 2) == cz and r['ped_h'] == h]
                if s:
                    s = np.array(s)
                    print(f'  cam_z {cz:.2f} 받침 {h * 1000:.0f}: N={len(s)} 평균 {s.mean():.3f} '
                          f'표준편차 {s.std(ddof=1):.3f} 최대|e| {np.abs(s).max():.3f} mm')
    if lf:
        K = None
        if a.half_pixel:
            K0 = np.load(lf[0])['K_rgbd'].reshape(3, 3).copy()
            K0[0, 2], K0[1, 2] = (640 - 1) / 2.0, (480 - 1) / 2.0
            K = K0.ravel()
        rows = loc_rows(lf, K)
        write(os.path.join(a.out, f'{a.tag}loc_errors.csv'), rows)
        summarize(rows, f'{a.tag or "loc"}' + (' (half_pixel K)' if a.half_pixel else ''))


if __name__ == '__main__':
    main()
