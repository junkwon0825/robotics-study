#!/usr/bin/env python3
"""
데이터셋 v2 녹화 전 seed 분할 검사(5일차 블록 B). 겹치면 종료 코드 1.

  - v2 녹화 seed ∩ (v1 seed 4000–4029 ∪ 폐루프 평가 seed 4030–4049) = ∅ 이어야 한다.
    (4025–4029는 오프라인 held-out, 4030–4049는 폐루프 held-out)
  - 참고: 배치가 우연히 거의 같은 경우를 보려고, 평가 seed 배치의 목표 큐브와 v2 배치의 같은 색 큐브 사이
    최소 거리도 적는다(같은 색 = 같은 task). seed가 달라도 배치가 비슷할 수 있으므로 기록만 한다.

사용: python3 check_seed_split.py --v2 4200:4360 [--colors-from-runs 40] --out split.json
"""

import argparse
import json
import math
import os
import sys

sys.path.insert(
    0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'see2pick_bringup')
)
from see2pick_bringup import scene  # noqa: E402

COLORS = ['red', 'green', 'blue']


def rng(s):
    a, b = (int(v) for v in s.split(':'))
    return list(range(a, b))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--v1', default='4000:4030')
    ap.add_argument('--heldout', default='4030:4050')
    ap.add_argument('--v2', required=True)
    ap.add_argument('--run-size', type=int, default=40, help='run 1번의 seed 수(색 순환 시작점)')
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    v1, ho, v2 = rng(a.v1), rng(a.heldout), rng(a.v2)
    inter_ho = sorted(set(v2) & set(ho))
    inter_v1 = sorted(set(v2) & set(v1))
    # 색: run_trials는 run 안의 순번 i로 COLORS[i % 3]
    c_ho = {s: COLORS[i % 3] for i, s in enumerate(ho)}
    c_v2 = {s: COLORS[(i % a.run_size) % 3] for i, s in enumerate(v2)}
    L = {s: scene.sample_layout(s, r_max=scene.R_MAX) for s in set(ho) | set(v2)}
    near = []
    for h in ho:
        x, y, _, _ = L[h][f'{c_ho[h]}_cube']
        best = min(
            (math.hypot(x - L[s][f'{c_ho[h]}_cube'][0], y - L[s][f'{c_ho[h]}_cube'][1]), s)
            for s in v2
            if c_v2[s] == c_ho[h]
        )
        near.append(
            {
                'heldout_seed': h,
                'color': c_ho[h],
                'nearest_v2_seed': best[1],
                'target_dist_mm': round(best[0] * 1e3, 1),
            }
        )
    out = {
        'v1': [v1[0], v1[-1]],
        'heldout': [ho[0], ho[-1]],
        'v2': [v2[0], v2[-1]],
        'n_v2': len(v2),
        'v2_and_heldout': inter_ho,
        'v2_and_v1': inter_v1,
        'ok': not inter_ho and not inter_v1,
        'nearest_same_color_target': near,
    }
    json.dump(out, open(a.out, 'w'), indent=1)
    print(json.dumps({k: out[k] for k in ('n_v2', 'v2_and_heldout', 'v2_and_v1', 'ok')}))
    print('평가 seed별 v2 같은 색 목표 큐브 최소 거리 [mm]:', [n['target_dist_mm'] for n in near])
    sys.exit(0 if out['ok'] else 1)


if __name__ == '__main__':
    main()
