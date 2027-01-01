#!/usr/bin/env python3
"""
policy_trials.py의 step 기록(.steps.jsonl)을 분석한다(시스템 Python).

정책 루프 실측 주기(sim), 이미지 나이(sim),
wall 주기, 추종 오차 |state(k+1) − action(k)|. 비교용으로 학습 데이터(npz 디렉터리)의 같은 양도 계산한다.
사용: python3 analyze_policy_steps.py --steps a.steps.jsonl [--npz-dirs d1 d2] --out out.json
"""

import argparse
from collections import defaultdict
import glob
import json
import os

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--steps', required=True)
    ap.add_argument('--npz-dirs', nargs='*', default=[])
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    eps = defaultdict(list)
    for line in open(a.steps):
        r = json.loads(line)
        eps[r['goal_id']].append(r)
    dsim, dwall, late, age, track, skew = [], [], [], [], [], []
    for rs in eps.values():
        rs.sort(key=lambda r: r['k'])
        s = np.array([r['sim_ns'] for r in rs]) / 1e6
        w = np.array([r['wall_mono_ns'] for r in rs]) / 1e6
        dsim += np.diff(s).tolist()
        dwall += np.diff(w).tolist()
        late += [(r['sim_ns'] - r['tk_ns']) / 1e6 for r in rs]
        age += [(r['sim_ns'] - r['img_stamp_ns']) / 1e6 for r in rs]
        st = np.array([r['state'] for r in rs])
        ac = np.array([r['action'] for r in rs])
        track.append(np.abs(st[1:] - ac[:-1]))
        if 'state_latest' in rs[0]:
            skew.append(np.abs(np.array([r['state_latest'] for r in rs]) - st))
    track = np.concatenate(track)

    def q(x):
        x = np.asarray(x)
        return {
            'median': float(np.median(x)),
            'p05': float(np.percentile(x, 5)),
            'p95': float(np.percentile(x, 95)),
            'max': float(x.max()),
            'n': int(len(x)),
        }

    out = {
        'n_episodes': len(eps),
        'loop_period_sim_ms': q(dsim),
        'loop_period_wall_ms': q(dwall),
        'step_lateness_sim_ms': q(late),
        'image_age_sim_ms': q(age),
        'closed_loop_track_err_mean': track.mean(0).round(5).tolist(),
    }
    if skew:
        skew = np.concatenate(skew)
        out['state_latest_minus_state_mean_abs'] = skew.mean(0).round(5).tolist()
    if a.npz_dirs:
        tr = []
        for fn in sorted(f for d in a.npz_dirs for f in glob.glob(os.path.join(d, '*.npz'))):
            z = np.load(fn)
            tr.append(np.abs(z['state'][1:] - z['action'][:-1]))
        tr = np.concatenate(tr)
        out['train_track_err_mean'] = tr.mean(0).round(5).tolist()
    json.dump(out, open(a.out, 'w'), indent=1)
    print(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
