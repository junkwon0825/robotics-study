#!/usr/bin/env python3
"""
실험 E seed 분할 검사(시스템 Python). 학습 seed와 평가 seed가 겹치지 않는지, 배치가 같은 seed가 없는지 본다.

학습: 데이터셋 v5 episode 메타(see2pick_episodes.jsonl 또는 npz 메타 목록)의 seed.
평가: held-out 5500–5519, 학습 배치 평가 seed(--train-eval).
배치 비교는 큐브 1개 장면의 실제 배치(scene.layout_for(seed, 1))로 한다.
사용: python3 check_seed_split_e.py --train-meta <jsonl> --train-eval 5000:5010
"""

import argparse
import json
import math
import sys

sys.path.insert(0, __file__.rsplit('/see2pick_manipulation/', 1)[0] + '/see2pick_bringup')
from see2pick_bringup import scene  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--train-meta', required=True)
    ap.add_argument('--heldout', default='5500:5520')
    ap.add_argument('--train-eval', default='5000:5010')
    a = ap.parse_args()
    metas = [json.loads(x) for x in open(a.train_meta)]
    train = sorted({int(m['seed']) for m in metas})
    h0, h1 = (int(v) for v in a.heldout.split(':'))
    t0, t1 = (int(v) for v in a.train_eval.split(':'))
    held, tev = list(range(h0, h1)), list(range(t0, t1))
    lay = {s: next(iter(scene.layout_for(s, 1).items())) for s in set(train) | set(held)}
    near = min(
        (math.hypot(lay[h][1][0] - lay[t][1][0], lay[h][1][1] - lay[t][1][1]) * 1e3, h, t)
        for h in held
        for t in train
    )
    out = {
        'train_seeds': len(train),
        'train_range': [train[0], train[-1]],
        'heldout_in_train': sorted(set(held) & set(train)),
        'train_eval_not_in_train': sorted(set(tev) - set(train)),
        'colour_mismatch_meta_vs_scene': sum(
            1 for m in metas if f"{m['color']}_cube" != scene.one_cube_color(m['seed'])
        ),
        'nearest_heldout_to_train_mm': round(near[0], 1),
        'nearest_pair': near[1:],
        'heldout_colours': {c: sum(1 for h in held if lay[h][0] == c) for c in scene.CUBE_NAMES},
    }
    print(json.dumps(out))
    ok = (
        not out['heldout_in_train']
        and not out['train_eval_not_in_train']
        and out['colour_mismatch_meta_vs_scene'] == 0
    )
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
