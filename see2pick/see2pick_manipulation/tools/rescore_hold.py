#!/usr/bin/env python3
"""
폐루프 episode를 "들어 2 s 유지" 기준으로 다시 판정한다(시스템 Python, rosbag2_py). 5일차 블록 A.

배경: 스크립트 정책은 들어 올린 뒤 2 s 유지한 끝 시각에 상승 ≥ 0.045 m면 성공이다.
정책 폐루프는 episode 끝(15 s, sim)에 같은 기준으로 봐서, 들고 있는 시간이 더 길다.
시연 action을 그대로 재생해도 10회 중 4회가 유지 중에 미끄러졌다(팔 정지 상태). 그래서 두 판정을 같이 낸다.

hold2s 성공 = episode 안에서 목표 큐브 상승(실제 자세 z − 처음 z)이 0.045 m 이상인 상태가 2.0 s(sim) 이상 이어짐.
실제 자세는 판정에만 쓴다.

사용: python3 rescore_hold.py --bag <bag> --eval <eval.csv> --out <out.csv> [--thr 0.045 --hold 2.0]
"""

import argparse
import csv
import importlib.util
import json
import os


_spec = importlib.util.spec_from_file_location(
    'cpf', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'classify_policy_failures.py')
)
cpf = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(cpf)


def longest_run(t, ok):
    best, start = 0.0, None
    for ti, oi in zip(t, ok):
        if oi and start is None:
            start = ti
        if not oi:
            start = None
        if start is not None:
            best = max(best, ti - start)
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', required=True)
    ap.add_argument('--eval', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--thr', type=float, default=0.045)
    ap.add_argument('--hold', type=float, default=2.0)
    a = ap.parse_args()
    _, _, cube, ev = cpf.read(a.bag)
    st = {e['goal_id']: e['sim_ns'] for e in ev if e['event'] == 'start'}
    en = {e['goal_id']: e['sim_ns'] for e in ev if e['event'] == 'end'}
    rows = []
    for r in csv.DictReader(open(a.eval)):
        gid = r['goal_id']
        C = cube[r['cls']]
        m = (C[:, 0] >= st[gid]) & (C[:, 0] <= en[gid])
        C = C[m]
        t = (C[:, 0] - st[gid]) / 1e9
        rise = C[:, 3] - C[0, 3]
        ok = rise >= a.thr
        lr = longest_run(t, ok)
        first = float(t[ok][0]) if ok.any() else None
        rows.append(
            {
                'goal_id': gid,
                'cls': r['cls'],
                'success_end': int(r['truth_success']),
                'success_hold2s': int(lr >= a.hold),
                'longest_hold_s': f'{lr:.2f}',
                't_first_lift_s': '' if first is None else f'{first:.2f}',
                'max_rise_m': f'{rise.max():.4f}',
                'end_rise_m': f'{rise[-1]:.4f}',
            }
        )
    with open(a.out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    s = {
        'n': len(rows),
        'success_end': sum(r['success_end'] for r in rows),
        'success_hold2s': sum(r['success_hold2s'] for r in rows),
        'thr_m': a.thr,
        'hold_s': a.hold,
    }
    print(json.dumps(s))


if __name__ == '__main__':
    main()
