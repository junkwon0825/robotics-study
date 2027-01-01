#!/usr/bin/env python3
"""
grasp_test --plan 결과 요약 (E3·E4).

--mode yaw : 상대 yaw(큐브 yaw − atan2(y, x), 90° 접어 [0, 45]) 구간별 성공률(lifted), Wilson 95% CI.
--mode tag : tag 앞부분(':' 앞)별 성공률과, 큐브 오프셋 크기(‖dx, dy‖) 요약.
  python3 analyze_grasp_plan.py --csv grasp.csv --mode yaw --out summary.txt
"""

import argparse
import csv
import math

import numpy as np


def wilson(k, n, z=1.96):
    if n == 0:
        return float('nan'), float('nan')
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return c - h, c + h


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--csv', required=True)
    ap.add_argument('--mode', choices=['yaw', 'tag'], required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--grasp_xy', type=float, nargs=2, default=[0.18, 0.0])
    a = ap.parse_args()
    rows = list(csv.DictReader(open(a.csv)))
    lines = [f'{a.csv}: 시행 {len(rows)}회, 성공(lifted) {sum(int(r["lifted"]) for r in rows)}']
    if a.mode == 'yaw':
        app = math.degrees(math.atan2(a.grasp_xy[1], a.grasp_xy[0]))
        for r in rows:
            r['rel'] = abs((float(r['yaw_deg']) - app + 45.0) % 90.0 - 45.0)
        for lo, hi in ((0, 15), (15, 30), (30, 45.001)):
            sub = [r for r in rows if lo <= r['rel'] < hi]
            k = sum(int(r['lifted']) for r in sub)
            cl, ch = wilson(k, len(sub))
            lines.append(f'상대 yaw [{lo}, {min(hi, 45):.0f}]°: {k}/{len(sub)} '
                         f'(Wilson 95% [{cl:.2f}, {ch:.2f}]), '
                         f'slip {sum(int(r["slip"]) for r in sub)}, '
                         f'xy 밀림 중앙값 {np.median([float(r["xy_shift_mm"]) for r in sub]):.1f} mm')
    else:
        tags = sorted({r['tag'].split(':')[0] for r in rows})
        for t in tags:
            sub = [r for r in rows if r['tag'].split(':')[0] == t]
            k = sum(int(r['lifted']) for r in sub)
            off = [math.hypot(float(r['dx_mm']), float(r['dy_mm'])) for r in sub]
            cl, ch = wilson(k, len(sub))
            lines.append(f'{t}: {k}/{len(sub)} (Wilson 95% [{cl:.2f}, {ch:.2f}]), '
                         f'오프셋 평균 {np.mean(off):.1f} mm (최대 {max(off):.1f}), '
                         f'xy 밀림 중앙값 {np.median([float(r["xy_shift_mm"]) for r in sub]):.1f} mm')
    txt = '\n'.join(lines)
    print(txt)
    with open(a.out, 'w') as fh:
        fh.write(txt + '\n')


if __name__ == '__main__':
    main()
