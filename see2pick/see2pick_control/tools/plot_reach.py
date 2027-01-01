#!/usr/bin/env python3
"""
reach_grid.csv / reach_seeds.csv → 도달 영역 그림 + 높이별 반경 범위 출력.

사용: python3 plot_reach.py docs/data/stage6_prep
"""

import csv
import os
import sys

import matplotlib.pyplot as plt
import numpy as np


def main():
    plt.switch_backend('Agg')
    d = sys.argv[1] if len(sys.argv) > 1 else 'docs/data/stage6_prep'
    g = list(csv.DictReader(open(os.path.join(d, 'reach_grid.csv'))))
    s = list(csv.DictReader(open(os.path.join(d, 'reach_seeds.csv'))))
    heights = sorted({r['z_ee'] for r in g}, key=float)
    fig, ax = plt.subplots(1, len(heights), figsize=(6 * len(heights), 5.2))
    for a, h in zip(np.atleast_1d(ax), heights):
        rows = [r for r in g if r['z_ee'] == h]
        ok = np.array([[float(r['y']), float(r['x'])] for r in rows if r['topdown_ok'] == '1'])
        bad = np.array([[float(r['y']), float(r['x'])] for r in rows if r['topdown_ok'] != '1'])
        rr = np.array([float(r['r_from_j1']) for r in rows if r['topdown_ok'] == '1'])
        print(f'grid z_ee={h}: top-down ok {len(ok)}/{len(rows)}, '
              f'r_from_j1 range {rr.min():.3f}..{rr.max():.3f} m')
        a.scatter(bad[:, 0], bad[:, 1], s=6, c='#dddddd', label='no top-down solution')
        a.scatter(ok[:, 0], ok[:, 1], s=6, c='#2ca02c', label='top-down IK ok (FK-verified)')
        for z in sorted({r['z_ee'] for r in s}):
            if z != h:
                continue
            so = [(float(r['y']), float(r['x'])) for r in s if r['z_ee'] == z
                  and r['topdown_ok'] == '1']
            sb = [(float(r['y']), float(r['x'])) for r in s if r['z_ee'] == z
                  and r['topdown_ok'] != '1']
            if so:
                a.scatter(*zip(*so), s=28, marker='o', facecolors='none', edgecolors='k',
                          label=f'stage-5 cube positions ok ({len(so)})')
            if sb:
                a.scatter(*zip(*sb), s=40, marker='x', c='r',
                          label=f'stage-5 cube positions fail ({len(sb)})')
        a.set_title(f'end_effector_link z = {float(h) * 1000:.0f} mm, gripper pointing down')
        a.set_xlabel('world y [m]')
        a.set_ylabel('world x [m]')
        a.invert_xaxis()
        a.set_aspect('equal')
        a.grid(alpha=0.3)
        a.legend(fontsize=7, loc='lower left')
    fig.suptitle('OM-X top-down reach (analytic IK + MoveIt /compute_fk check, URDF joint '
                 'limits)', fontsize=10)
    fig.tight_layout()
    out = os.path.join(d, 'reach_map.png')
    fig.savefig(out, dpi=100)
    for h in sorted({r['z_ee'] for r in s}, key=float):
        rows = [r for r in s if r['z_ee'] == h]
        fails = [r for r in rows if r['topdown_ok'] != '1']
        rf = [float(r['r_from_j1']) for r in fails]
        print(f'seeds z_ee={h}: ok {len(rows) - len(fails)}/{len(rows)}' +
              (f', failing r {min(rf):.3f}..{max(rf):.3f} m' if rf else ''))
    print('saved', out)


if __name__ == '__main__':
    main()
