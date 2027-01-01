#!/usr/bin/env python3
"""handeye_errors.csv → 평행이동 오차 중앙값 vs N (회전 노이즈 조건별 패널). 시뮬레이션."""

import csv
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

COL = {'Tsai': '#257de0', 'Park': '#f47230', 'Horaud': '#00b894', 'Andreff': '#f2a600',
       'Daniilidis': '#ee7fac'}
MK = {'Tsai': 'o', 'Park': 's', 'Horaud': 'x', 'Andreff': '^', 'Daniilidis': 'D'}


def main(csv_path, out):
    rows = list(csv.DictReader(open(csv_path)))
    sig = sorted({float(r['rot_noise_deg']) for r in rows})
    Ns = sorted({int(r['N']) for r in rows})
    fig, axs = plt.subplots(1, len(sig), figsize=(4 * len(sig), 3.4), sharey=True)
    for ax, s in zip(np.atleast_1d(axs), sig):
        for m in COL:
            med = [np.nanmedian([float(r['t_err_mm']) for r in rows
                                 if float(r['rot_noise_deg']) == s and int(r['N']) == n
                                 and r['method'] == m]) for n in Ns]
            ax.plot(Ns, med, color=COL[m], lw=2, marker=MK[m], ms=7, label=m,
                    mec='white' if MK[m] != 'x' else COL[m], mew=1)
        ax.set_yscale('log')
        ax.set_title(f'T_base<-gripper rotation noise sigma {s:g} deg', fontsize=9)
        ax.set_xlabel('pairs N (N=30 uses all 29)')
        ax.set_xticks(Ns)
        ax.grid(axis='y', color='#e5e5e5', lw=0.8, which='both')
        for sp in ('top', 'right'):
            ax.spines[sp].set_visible(False)
    np.atleast_1d(axs)[0].set_ylabel('translation error median [mm] (log)')
    np.atleast_1d(axs)[0].legend(fontsize=8, frameon=False)
    fig.suptitle('Eye-in-hand hand-eye, 20 random subsets per N, simulation', fontsize=10)
    fig.tight_layout()
    fig.savefig(out, dpi=130)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
