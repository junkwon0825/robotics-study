#!/usr/bin/env python3
r"""
LeRobotDataset 여러 개를 하나로 합친다(lerobot venv).

영상은 다시 인코딩하지 않는다(LeRobot merge_datasets).
see2pick 메타(meta/see2pick_episodes.jsonl)도 같은 순서로 이어 붙이고 episode_index를 새 번호로 바꾼다.
합친 뒤 episode_seed 열과 메타 seed가 모든 episode에서 같은지 검사한다.

사용: ~/venvs/lerobot/bin/python merge_lerobot.py --roots <ds1> <ds2> --repo-ids r1 r2 \
      --out-root <out> --out-repo-id r
"""

import argparse
import json
import os

import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--roots', nargs='+', required=True)
    ap.add_argument('--repo-ids', nargs='+', required=True)
    ap.add_argument('--out-root', required=True)
    ap.add_argument('--out-repo-id', required=True)
    a = ap.parse_args()
    from lerobot.datasets.dataset_tools import merge_datasets
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    dss = [LeRobotDataset(r, root=p) for r, p in zip(a.repo_ids, a.roots)]
    metas = []
    for p in a.roots:
        for line in open(os.path.join(p, 'meta', 'see2pick_episodes.jsonl')):
            m = json.loads(line)
            m['source_root'] = os.path.basename(os.path.normpath(p))
            m['source_episode_index'] = m['episode_index']
            m['episode_index'] = len(metas)
            metas.append(m)
    merge_datasets(dss, output_repo_id=a.out_repo_id, output_dir=a.out_root)
    with open(os.path.join(a.out_root, 'meta', 'see2pick_episodes.jsonl'), 'w') as f:
        for m in metas:
            f.write(json.dumps(m) + '\n')
    ds = LeRobotDataset(a.out_repo_id, root=a.out_root)
    hf = ds.hf_dataset.with_format('numpy')
    epi = np.asarray(hf['episode_index'])
    seeds = np.asarray(hf['episode_seed']).reshape(-1)
    bad = [
        m['episode_index']
        for m in metas
        if set(seeds[epi == m['episode_index']].tolist()) != {m['seed']}
    ]
    print(
        json.dumps(
            {
                'episodes': ds.meta.total_episodes,
                'frames': ds.meta.total_frames,
                'meta_rows': len(metas),
                'seed_mismatch_episodes': bad[:10],
                'n_seed_mismatch': len(bad),
            }
        )
    )


if __name__ == '__main__':
    main()
