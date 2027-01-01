#!/usr/bin/env python3
"""
4단계 비교 그림 1장: (a) warm 지연 분포(라이브 노드, 1,000 프레임) (b) test 세트 TP IoU 분포.

사용: python3 plot_stage4.py --lat color=a.csv --lat yolo=b.csv \
          --matches docs/data/stage4/detector_compare/matches.csv \
          --out docs/media/stage4_04_color_vs_yolo.png
"""

import argparse
import csv

import matplotlib.pyplot as plt
import numpy as np

COL = {'color': '#1f77b4', 'yolo': '#d62728'}


def main():
    plt.switch_backend('Agg')
    ap = argparse.ArgumentParser()
    # --lat name=path 또는 name,skip=path (skip: 앞에서 버릴 프레임 수, 없으면 --skip)
    ap.add_argument('--lat', action='append', required=True)
    ap.add_argument('--matches', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--n', type=int, default=1000)
    ap.add_argument('--skip', type=int, default=1)
    a = ap.parse_args()
    fig, ax = plt.subplots(1, 2, figsize=(11, 4))
    for item in a.lat:
        name, path = item.split('=', 1)
        skip = a.skip
        if ',' in name:
            name, skip = name.split(',', 1)
            skip = int(skip)
        ms = np.array([float(r['latency_ms']) for r in csv.DictReader(open(path))])
        warm = ms[skip:skip + a.n]
        ax[0].hist(warm, bins=60, alpha=0.6, color=COL.get(name),
                   label=f'{name}: median {np.median(warm):.2f} ms, '
                         f'p95 {np.percentile(warm, 95):.2f} ms (N={warm.size}, skip {skip})')
    ax[0].set_xscale('log')
    ax[0].set_xlabel('latency: image callback -> /detections publish [ms, log]')
    ax[0].set_ylabel('frames')
    ax[0].set_title('(a) warm latency, live node')
    ax[0].legend(fontsize=8)
    rows = list(csv.DictReader(open(a.matches)))
    for name in ('color', 'yolo'):
        v = np.array([float(r['iou']) for r in rows if r['detector'] == name and r['tp'] == '1'])
        if v.size:
            ax[1].hist(v, bins=np.linspace(0.5, 1.0, 51), alpha=0.6, color=COL.get(name),
                       label=f'{name}: TP N={v.size}, mean IoU {v.mean():.3f}')
    ax[1].set_xlabel('IoU with projected ground-truth box (TP, IoU >= 0.5)')
    ax[1].set_ylabel('boxes')
    ax[1].set_title('(b) box quality on test seeds 2800-3099')
    ax[1].legend(fontsize=8)
    for x in ax:
        x.grid(alpha=0.3)
    fig.suptitle('see2pick stage 4: color vs YOLO, laptop (i7-13620H, RTX 4060 Laptop, WSL2)',
                 fontsize=10)
    fig.tight_layout()
    fig.savefig(a.out, dpi=110)
    print('saved', a.out)


if __name__ == '__main__':
    main()
