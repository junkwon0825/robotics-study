#!/usr/bin/env python3
"""
문서에 쓰는 통계를 CSV에서 다시 계산한다(문서의 숫자는 모두 이 출력에서 옮긴다).

사용:
  python3 stats.py latency <latency.csv> [--n 1000] [--skip 1]
      첫 skip 프레임(cold)은 따로 보고, 그다음 n 프레임의 중앙값·p95·평균·최대.
  python3 stats.py iou <eval.csv>
      seed별 3개 모두 검출 횟수, IoU 분포.
"""

import argparse
import csv

import numpy as np


def latency(a):
    rows = list(csv.DictReader(open(a.csv)))
    ms = np.array([float(r['latency_ms']) for r in rows])
    cold = ms[:a.skip]
    warm = ms[a.skip:a.skip + a.n]
    print(f'file={a.csv}')
    print(f'cold (first {a.skip} frame): ' + ', '.join(f'{v:.2f} ms' for v in cold))
    print(f'warm N={warm.size} median={np.median(warm):.2f} ms p95={np.percentile(warm, 95):.2f} '
          f'ms mean={warm.mean():.2f} ms std={warm.std(ddof=1):.2f} ms max={warm.max():.2f} ms')


def iou(a):
    rows = list(csv.DictReader(open(a.csv)))
    seeds = {}
    for r in rows:
        seeds.setdefault(r['seed'], []).append(r['det'] == '1')
    v = np.array([float(r['iou']) for r in rows if r['det'] == '1'])
    print(f'file={a.csv}')
    print(f'seeds={len(seeds)} all-3-detected={sum(all(x) for x in seeds.values())} '
          f'cubes detected={int(sum(r["det"] == "1" for r in rows))}/{len(rows)}')
    print(f'IoU N={v.size} mean={v.mean():.4f} std={v.std(ddof=1):.4f} min={v.min():.4f} '
          f'p5={np.percentile(v, 5):.4f} median={np.median(v):.4f} max={v.max():.4f}')
    d = [r for r in rows if r['det'] == '1']
    dw = [(float(r['x1']) - float(r['x0'])) - (float(r['gt_x1']) - float(r['gt_x0'])) for r in d]
    dh = [(float(r['y1']) - float(r['y0'])) - (float(r['gt_y1']) - float(r['gt_y0'])) for r in d]
    print(f'det-gt size px: width mean={np.mean(dw):.2f}, height mean={np.mean(dh):.2f}')
    print('IoU histogram: ' + ', '.join(
        f'[{lo:.2f},{hi:.2f}):{int(((v >= lo) & (v < hi)).sum())}'
        for lo, hi in zip(np.arange(0.5, 1.0, 0.05), np.arange(0.55, 1.05, 0.05))))


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    p = sub.add_parser('latency')
    p.add_argument('csv')
    p.add_argument('--n', type=int, default=1000)
    p.add_argument('--skip', type=int, default=1)
    p = sub.add_parser('iou')
    p.add_argument('csv')
    a = ap.parse_args()
    {'latency': latency, 'iou': iou}[a.cmd](a)


if __name__ == '__main__':
    main()
