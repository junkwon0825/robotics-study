#!/usr/bin/env python3
"""
3D 비전 그림: loc_errors.csv → 받침 높이별 xy 오차(평면 가정 vs pointcloud), 평균 + bootstrap 95% CI.

사용: python3 plot_3d.py <loc_errors.csv> <out.png> [제목 덧말]
"""

import csv
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

COL = {'plane': '#257de0', 'pc': '#f47230'}
LABEL = {'plane': 'plane assumption (existing localizer)', 'pc': 'point cloud (new)'}
# 글자는 영어(이 환경 Linux에 한글 글꼴이 없다)


def ci(x, B=10000, seed=0):
    rng = np.random.default_rng(seed)
    s = [x[rng.integers(0, len(x), len(x))].mean() for _ in range(B)]
    return np.percentile(s, [2.5, 97.5])


def main():
    rows = list(csv.DictReader(open(sys.argv[1])))
    extra = sys.argv[3] if len(sys.argv) > 3 else ''
    hs = sorted({float(r['ped_h']) for r in rows})
    fig, ax = plt.subplots(figsize=(6.4, 4.0), dpi=150)
    for k, m in enumerate(('plane', 'pc')):
        xs, mu, lo, hi = [], [], [], []
        for i, h in enumerate(hs):
            x = np.array([float(r[f'{m}_xy_mm']) for r in rows if float(r['ped_h']) == h])
            x = x[np.isfinite(x)]
            c = ci(x)
            xs.append(i + (k - 0.5) * 0.18)
            mu.append(x.mean())
            lo.append(x.mean() - c[0])
            hi.append(c[1] - x.mean())
            ax.scatter(np.full(len(x), xs[-1]) + np.linspace(-0.05, 0.05, len(x)), x, s=9,
                       color=COL[m], alpha=0.35, linewidths=0)
        ax.errorbar(xs, mu, yerr=[lo, hi], fmt='o', ms=7, color=COL[m], capsize=4, lw=2,
                    label=LABEL[m])
        for x, y in zip(xs, mu):
            ax.annotate(f'{y:.2f}', (x, y), textcoords='offset points', xytext=(9, -3),
                        fontsize=8, color='#333333')
    n = len([r for r in rows if float(r['ped_h']) == hs[0]])
    ax.set_xticks(range(len(hs)), [f'{h * 1000:.0f} mm' for h in hs])
    ax.set_xlabel('pedestal height under cube')
    ax.set_ylabel('horizontal (xy) position error [mm]')
    ax.set_title(f'Cube position error, N={n} per height (dot: one cube, bar: mean 95% CI)\n'
                 f'simulation, fixed camera z 0.6 m, depth noise 0{extra}', fontsize=9)
    ax.grid(axis='y', color='#e5e5e5', lw=0.8)
    ax.set_axisbelow(True)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    ax.legend(frameon=False, fontsize=8, loc='upper left')
    fig.tight_layout()
    fig.savefig(sys.argv[2])
    print('저장', sys.argv[2])


if __name__ == '__main__':
    main()
