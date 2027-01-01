#!/usr/bin/env python3
"""
5단계 위치 추정 오차 분석: sampler mode:=localize 의 CSV들 → 통계 + 그림.

사용: python3 analyze_localization.py --csv color=a.csv --csv yolo=b.csv --out docs/data/stage5
출력: stats.txt (평균·중앙값·p95·최대, x/y 편향), worst.txt (큰 오차 3건), loc_error.png
카메라 자세는 scene.CAMERA_DEFAULTS (launch 기본값)로 계산한다.
"""

import argparse
import csv
import math
import os

import matplotlib.pyplot as plt
import numpy as np
from see2pick_bringup import scene
from see2pick_perception import geometry as G

COL = {'color': '#1f77b4', 'yolo': '#d62728'}


def load(path):
    rows = list(csv.DictReader(open(path)))
    found = [r for r in rows if r['found'] == '1']
    return rows, found


def summarize(name, rows, found):
    e = np.array([float(r['err_xy_mm']) for r in found])
    dx = np.array([(float(r['ex']) - float(r['tx'])) * 1000 for r in found])
    dy = np.array([(float(r['ey']) - float(r['ty'])) * 1000 for r in found])
    lines = [
        f'[{name}] positions={len(rows)} found={len(found)} '
        f'seeds={len({r["seed"] for r in rows})}',
        f'[{name}] err_xy mm: mean={e.mean():.2f} median={np.median(e):.2f} '
        f'p95={np.percentile(e, 95):.2f} max={e.max():.2f} std={e.std(ddof=1):.2f}',
        f'[{name}] bias mm: x mean={dx.mean():+.2f} (std {dx.std(ddof=1):.2f}), '
        f'y mean={dy.mean():+.2f} (std {dy.std(ddof=1):.2f})',
    ]
    return lines


def main():
    plt.switch_backend('Agg')
    ap = argparse.ArgumentParser()
    ap.add_argument('--csv', action='append', required=True, help='name=path')
    ap.add_argument('--out', default='docs/data/stage5')
    ap.add_argument('--r-max', type=float, default=None,
                    help='측정 때 쓴 배치 반경 상한(기본 scene.R_MAX). seed 2800-2829 1차 측정은 0.24')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    c = scene.CAMERA_DEFAULTS
    cam = np.array([c['cam_x'], c['cam_y'], c['cam_z']])
    data = {}
    out_lines, worst_lines = [], []
    for item in a.csv:
        name, path = item.split('=', 1)
        rows, found = load(path)
        data[name] = found
        out_lines += summarize(name, rows, found)
        for r in sorted(found, key=lambda r: -float(r['err_xy_mm']))[:3]:
            t = np.array([float(r['tx']), float(r['ty']), float(r['tz'])])
            worst_lines.append(
                f'[{name}] seed={r["seed"]} {r["cls"]} err={float(r["err_xy_mm"]):.2f} mm '
                f'truth=({t[0]:.3f},{t[1]:.3f}) est=({float(r["ex"]):.3f},{float(r["ey"]):.3f}) '
                f'truth_px=({float(r["u"]):.0f},{float(r["v"]):.0f}) '
                f'r_img={math.hypot(float(r["u"]) - 320, float(r["v"]) - 240):.0f}px '
                f'dist_cam={np.linalg.norm(t - cam) * 1000:.0f}mm')
    # 이상적 검출기 기준선: 실제 자세(위치 + seed의 yaw)로 8꼭짓점 투영 박스를 만들고 그 중심으로 같은 방법 적용
    #  → 검출 잡음 없이 '박스 중심 ≠ 큐브 중심' 때문에 생기는 방법 자체의 오차
    T = G.camera_T_world_optical(c['cam_x'], c['cam_y'], c['cam_z'], c['cam_roll'],
                                 c['cam_pitch'], c['cam_yaw'])
    fx = fy = scene.expected_fx(c['cam_width'], c['cam_hfov'])
    cx, cy = c['cam_width'] / 2.0, c['cam_height'] / 2.0
    r_max = scene.R_MAX if a.r_max is None else a.r_max
    first = next(iter(data.values()))
    ideal = []
    for r in first:
        yaw = scene.sample_layout(int(r['seed']), r_max=r_max)[r['cls']][3]
        t = np.array([float(r['tx']), float(r['ty']), float(r['tz'])])
        q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
        uv, _ = G.project_points(G.cube_corners(t, q, scene.CUBE_SIZE), T, fx, fy, cx, cy)
        x0, y0, x1, y1 = G.bbox_of_points(uv)
        p = G.pixel_to_plane((x0 + x1) / 2, (y0 + y1) / 2, fx, fy, cx, cy, T,
                             scene.CUBE_SIZE / 2)
        ideal.append(math.hypot(p[0] - t[0], p[1] - t[1]) * 1000)
    ideal = np.array(ideal)
    out_lines.append(f'[ideal-box baseline] N={ideal.size} err_xy mm: mean={ideal.mean():.2f} '
                     f'median={np.median(ideal):.2f} p95={np.percentile(ideal, 95):.2f} '
                     f'max={ideal.max():.2f}')
    for name, found in data.items():
        e = np.array([float(r['err_xy_mm']) for r in found])
        rimg = np.array([math.hypot(float(r['u']) - 320, float(r['v']) - 240) for r in found])
        t = np.array([[float(r['tx']), float(r['ty']), float(r['tz'])] for r in found])
        dcam = np.linalg.norm(t - cam, axis=1)
        out_lines.append(f'[{name}] Pearson r: err vs image-centre distance '
                         f'{np.corrcoef(e, rimg)[0, 1]:+.3f}, err vs camera distance '
                         f'{np.corrcoef(e, dcam)[0, 1]:+.3f}')
        mm_per_px = float(np.mean(dcam)) / fx * 1000
        out_lines.append(f'[{name}] 1 px at mean camera distance {np.mean(dcam):.3f} m '
                         f'= {mm_per_px:.3f} mm on the plane')
    open(os.path.join(a.out, 'stats.txt'), 'w').write('\n'.join(out_lines) + '\n')
    open(os.path.join(a.out, 'worst.txt'), 'w').write('\n'.join(worst_lines) + '\n')
    print('\n'.join(out_lines + worst_lines))

    fig, ax = plt.subplots(1, 3, figsize=(15, 4.4))
    for name, found in data.items():
        e = np.array([float(r['err_xy_mm']) for r in found])
        rimg = np.array([math.hypot(float(r['u']) - 320, float(r['v']) - 240) for r in found])
        t = np.array([[float(r['tx']), float(r['ty']), float(r['tz'])] for r in found])
        dcam = np.linalg.norm(t - cam, axis=1) * 1000
        ax[0].scatter(rimg, e, s=14, alpha=0.7, label=name, color=COL.get(name))
        ax[1].scatter(dcam, e, s=14, alpha=0.7, label=name, color=COL.get(name))
        dx = np.array([float(r['ex']) - float(r['tx']) for r in found]) * 1000
        dy = np.array([float(r['ey']) - float(r['ty']) for r in found]) * 1000
        ax[2].quiver(t[:, 1] * 1000, t[:, 0] * 1000, dy, dx, angles='xy', scale_units='xy',
                     scale=0.1, width=0.004, color=COL.get(name), alpha=0.7, label=name)
    ax[0].set_xlabel('distance of true cube centre projection from image centre [px]')
    ax[0].set_ylabel('xy error [mm]')
    ax[0].set_title('error vs image position')
    ax[1].set_xlabel('camera-to-cube distance [mm]')
    ax[1].set_ylabel('xy error [mm]')
    ax[1].set_title('error vs distance to camera')
    ax[2].set_xlabel('world y [mm]')
    ax[2].set_ylabel('world x [mm]')
    ax[2].invert_xaxis()
    ax[2].set_aspect('equal')
    ax[2].plot(c['cam_y'] * 1000, c['cam_x'] * 1000, 'k+', ms=12)
    ax[2].set_title('error vectors x10 (+ = camera nadir)')
    for x in ax:
        x.grid(alpha=0.3)
        x.legend(loc='upper left', fontsize=8)
    fig.suptitle('see2pick stage 5: localization error, laptop (WSL2, Gazebo Harmonic), '
                 'top-down camera 0.60 m', fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, 'loc_error.png'), dpi=110)


if __name__ == '__main__':
    main()
