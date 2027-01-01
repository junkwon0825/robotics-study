#!/usr/bin/env python3
"""
반복 측정 분석: 조건(detector)마다 같은 seed 30개를 여러 번 돌린 결과를 모은다.

입력: <dir>/runs_<det>_r<k>.csv, <dir>/eval_<det>_r<k>.csv (scripts/measure_run.sh 출력)
출력(표준 출력 → 보고서에 붙임):
  - 반복별 성공 수(실제 자세 판정), 조건 전체 성공률과 Wilson 95% CI
  - YOLO 대 색: 반복 단위 성공률과, 전체 비율 차이의 Newcombe(Wilson 기반) 95% CI
    (같은 seed를 반복하므로 회차들이 완전히 독립은 아니다. 참고용 구간)
  - seed별 성공 횟수(0~반복 수) 분포 = 물리 비결정성 표
  - 실패 유형(컨트롤러 코드 + 실제 판정), 지연 중앙값(이미지 수신 → 첫 팔 명령)

사용: python3 analyze_repeats.py --dir <dir> --dets yolo color --reps 1 2 3
"""

import argparse
import collections
import csv
import math
import os
import statistics as stt

Z = 1.959964


def wilson(k, n):
    if n == 0:
        return math.nan, math.nan
    p = k / n
    d = 1 + Z * Z / n
    c = (p + Z * Z / (2 * n)) / d
    h = Z * math.sqrt(p * (1 - p) / n + Z * Z / (4 * n * n)) / d
    return c - h, c + h


def newcombe(k1, n1, k2, n2):
    """p1 − p2의 95% CI (Newcombe 1998 방법 10, Wilson 구간 결합)."""
    p1, p2 = k1 / n1, k2 / n2
    l1, u1 = wilson(k1, n1)
    l2, u2 = wilson(k2, n2)
    d = p1 - p2
    lo = d - math.sqrt((p1 - l1) ** 2 + (u2 - p2) ** 2)
    hi = d + math.sqrt((u1 - p1) ** 2 + (p2 - l2) ** 2)
    return d, lo, hi


def load(dirpath, det, r):
    runs = list(csv.DictReader(open(os.path.join(dirpath, f'runs_{det}_r{r}.csv'))))
    epath = os.path.join(dirpath, f'eval_{det}_r{r}.csv')
    ev = {e['goal_id']: e for e in csv.DictReader(open(epath))}
    return [(x, ev.get(x['goal_id'], {})) for x in runs]


def med(v):
    return stt.median(v) if v else math.nan


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', required=True)
    ap.add_argument('--dets', nargs='+', default=['yolo', 'color'])
    ap.add_argument('--reps', nargs='+', type=int, default=[1, 2, 3])
    a = ap.parse_args()
    tot = {}
    per_seed = collections.defaultdict(lambda: collections.defaultdict(int))
    print('## 반복별 결과 (실제 자세 판정: 5 cm 들어 2 s 유지 후 상승 ≥ 0.045 m)')
    print('| 조건 | 반복 | 판정 N | 성공 | 성공률 | Wilson 95% CI | 판정 불가 | 컨트롤러 성공 | '
          '실패 코드(컨트롤러) | 실제 실패 seed | 이미지→첫 명령 중앙값 [ms] (N) |')
    print('|---|---|---|---|---|---|---|---|---|---|---|')
    for det in a.dets:
        K = N = 0
        lat_all, codes_all, fails_all = [], collections.Counter(), []
        rates = []
        for r in a.reps:
            rows = load(a.dir, det, r)
            judged = [(x, e) for x, e in rows if e.get('truth_success', '') in ('0', '1')]
            k = sum(1 for _, e in judged if e['truth_success'] == '1')
            n = len(judged)
            unk = len(rows) - n
            kc = sum(1 for x, _ in rows if x['success'] == '1')
            codes = collections.Counter(x['failure_reason'] or x.get('runner_note', '') or 'ok'
                                        for x, _ in rows)
            codes.pop('ok', None)
            fails = [f"{x['seed']}{x['color'][0]}" for x, e in judged if e['truth_success'] == '0']
            lat = [float(e['latency_img_to_cmd_ms']) for _, e in rows
                   if e.get('latency_img_to_cmd_ms')]
            for x, e in judged:
                per_seed[det][x['seed']] += int(e['truth_success'] == '1')
            lo, hi = wilson(k, n)
            rates.append(k / n if n else math.nan)
            print(f'| {det} | {r} | {n} | {k} | {k / n:.3f} | [{lo:.3f}, {hi:.3f}] | {unk} | '
                  f"{kc}/{len(rows)} | {dict(codes) or '-'} | {', '.join(fails) or '-'} | "
                  f'{med(lat):.1f} ({len(lat)}) |')
            K += k
            N += n
            lat_all += lat
            codes_all += codes
            fails_all += fails
        lo, hi = wilson(K, N)
        tot[det] = (K, N, rates, lat_all)
        print(f'| **{det} 합계** | {len(a.reps)}번 | {N} | {K} | {K / N:.3f} | [{lo:.3f}, {hi:.3f}] '
              f"| | | {dict(codes_all) or '-'} | {len(fails_all)}회 | {med(lat_all):.1f} "
              f'({len(lat_all)}) |')
    print()
    if len(a.dets) == 2:
        (k1, n1, r1, _), (k2, n2, r2, _) = tot[a.dets[0]], tot[a.dets[1]]
        d, lo, hi = newcombe(k1, n1, k2, n2)
        print(f'## {a.dets[0]} − {a.dets[1]}')
        print(f'- 반복별 성공률: {a.dets[0]} {[round(x, 3) for x in r1]}, '
              f'{a.dets[1]} {[round(x, 3) for x in r2]}')
        print(f'- 전체 비율 차이 {d:+.3f}, Newcombe 95% CI [{lo:+.3f}, {hi:+.3f}] '
              f"→ {'0을 포함: 차이를 확인하지 못함' if lo <= 0 <= hi else '0을 포함하지 않음'}")
        print()
    print(f'## seed별 성공 횟수 (0~{len(a.reps)}) = 물리 비결정성')
    for det in a.dets:
        c = collections.Counter(per_seed[det].values())
        mixed = sorted(s for s, v in per_seed[det].items() if 0 < v < len(a.reps))
        never = sorted(s for s, v in per_seed[det].items() if v == 0)
        counts = ', '.join(f'{v}번 성공 {c.get(v, 0)}개 seed' for v in range(len(a.reps), -1, -1))
        print(f'- {det}: ' + counts
              + f" | 결과가 반복마다 달랐던 seed: {', '.join(mixed) or '-'}"
              + f" | 한 번도 성공 못 한 seed: {', '.join(never) or '-'}")


if __name__ == '__main__':
    main()
