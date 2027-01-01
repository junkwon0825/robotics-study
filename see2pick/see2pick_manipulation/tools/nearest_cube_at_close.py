#!/usr/bin/env python3
"""
그리퍼를 닫기 시작한 순간 엔드이펙터가 세 큐브 중 어느 것에 가장 가까웠는지 잰다.

사후 분석 전용(시스템 Python, ROS 2 rosbag2_py). 실제 자세(/cube_truth)는 여기서만 쓴다.
닫지 않은 episode는 엔드이펙터가 가장 낮았던 순간을 쓴다.
xy 거리는 classify_policy_failures.py와 같은 기준 오프셋(스크립트 시연 중앙값)을 뺀 값이다.
사용: python3 nearest_cube_at_close.py --bag <bag> --eval <eval.csv> --out out.csv
"""

import argparse
import csv
import importlib.util
import json
import math
import os

import numpy as np

_here = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location(
    'classify_policy_failures', os.path.join(_here, 'classify_policy_failures.py')
)
cpf = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(cpf)

MED_XY = (-0.0004, 0.0004)  # classify_policy_failures 기준 중앙값(스크립트 시연 175개)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', required=True)
    ap.add_argument('--eval', required=True)
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    js_t, js_q, cube, ev = cpf.read(a.bag)
    starts = {e['goal_id']: e for e in ev if e['event'] == 'start'}
    ends = {e['goal_id']: e for e in ev if e['event'] == 'end'}
    rows = []
    for r in csv.DictReader(open(a.eval)):
        gid = r['goal_id']
        t0, t1 = starts[gid]['sim_ns'], ends[gid]['sim_ns']
        m = (js_t >= t0) & (js_t <= t1)
        T, Q = js_t[m], js_q[m]
        ee = np.array([cpf.ik.fk(q[:4])[:3] for q in Q])
        kc = np.nonzero(Q[:, 4] < 0.0)[0]
        closed = len(kc) > 0
        k = int(kc[0]) if closed else int(np.argmin(ee[:, 2]))
        e = ee[k]
        d = {}
        for name, c in cube.items():
            cm = (c[:, 0] >= t0) & (c[:, 0] <= T[k])
            if cm.any():
                cc = c[cm][-1, 1:]
            else:
                # 실험 E: 기준 시점이 episode 첫 /cube_truth보다 앞이면(예: 닫지 않고 시작 자세가 가장 낮음) 첫 값을 쓴다
                cw = (c[:, 0] >= t0) & (c[:, 0] <= t1)
                if not cw.any():
                    continue
                cc = c[cw][0, 1:]
            d[name] = math.hypot(e[0] - cc[0] - MED_XY[0], e[1] - cc[1] - MED_XY[1])
        near = min(d, key=d.get)
        rows.append(
            {
                'goal_id': gid,
                'seed': r.get('seed', ''),
                'target': r['cls'],
                'truth_success': r['truth_success'],
                'closed': int(closed),
                't_s': f'{(T[k] - t0) / 1e9:.2f}',
                'nearest': near,
                'nearest_is_target': int(near == r['cls']),
                **{f'd_{n}_mm': f'{v * 1e3:.1f}' for n, v in sorted(d.items())},
            }
        )
    keys = list(rows[0].keys())
    for row in rows:
        for k2 in row:
            if k2 not in keys:
                keys.append(k2)
    with open(a.out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    n = len(rows)
    nt = sum(x['nearest_is_target'] for x in rows)
    within = sum(1 for x in rows if float(x[f"d_{x['nearest']}_mm"]) <= 30.0)
    print(json.dumps({'n': n, 'nearest_is_target': nt, 'nearest_within_30mm': within}))


if __name__ == '__main__':
    main()
