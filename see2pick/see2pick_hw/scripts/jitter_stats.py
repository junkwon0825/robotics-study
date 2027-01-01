#!/usr/bin/env python3
"""
MockOmxSystem timing_csv(read/write 시각, steady_clock ns) → 실제 주기와 지터 통계.

  python3 jitter_stats.py <timing.csv> <update_rate_hz> [--skip-s 2]
출력(한 줄 CSV): rate, n, 평균 주기 ms, 표준편차 us, p50·p99·최대 |주기 − 목표| us, 목표 1.5배 넘은 주기 수
"""
import argparse
import csv

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('rate', type=float)
    ap.add_argument('--skip-s', type=float, default=2.0,
                    help='앞부분(활성화 직후) 버릴 시간 [s]')
    ap.add_argument('--kind', default='read')
    a = ap.parse_args()
    t = np.array([int(r['steady_ns']) for r in csv.DictReader(open(a.csv)) if r['kind'] == a.kind],
                 dtype=np.int64)
    t = t[t >= t[0] + int(a.skip_s * 1e9)]
    dt = np.diff(t) / 1e3  # us
    target = 1e6 / a.rate
    dev = np.abs(dt - target)
    print(f'{a.rate:.0f},{len(dt)},{dt.mean() / 1e3:.4f},{dt.std():.1f},{np.percentile(dev, 50):.1f},'
          f'{np.percentile(dev, 99):.1f},{dev.max():.1f},{int((dt > 1.5 * target).sum())}')


if __name__ == '__main__':
    main()
