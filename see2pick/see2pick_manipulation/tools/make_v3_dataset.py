#!/usr/bin/env python3
"""
v1+v2 LeRobot 데이터셋에 observation.environment_state(3) = 검출 좌표(목표 큐브 추정 xyz)를 더해 v3를 만든다.

lerobot venv. 좌표는 detect_coords_offline.py 출력(npz 파일 이름별 프레임 배열)이다.
이미지·state·action은 그대로 복사된다(LeRobot dataset_tools.add_features). 영상은 다시 인코딩하지 않는다.
see2pick 메타(meta/see2pick_episodes.jsonl)도 복사한다.
사용: ~/venvs/lerobot/bin/python make_v3_dataset.py --src-root <v1v2> --src-repo-id r
      --coords coords.json --out-root <v3> --out-repo-id r3
5-3 v4: --onehot-target 이면 좌표 대신 목표 색 one-hot(red, green, blue; episode 메타의 color,
즉 과제 명령)을 넣는다.
add_features는 새 특징의 통계를 만들지 않으므로, 전체 프레임으로 min/max/mean/std/count/q01..q99를
계산해 meta/stats.json에 넣는다(5-2 v3에서 손으로 한 계산과 같은 정의).
"""

import argparse
import json
import os
import shutil

import numpy as np

KEY = 'observation.environment_state'
COLORS = ['red', 'green', 'blue']


def feature_stats(v):
    """프레임 전체로 계산한 통계(LeRobot stats.json 형식)."""
    st = {
        'min': v.min(0),
        'max': v.max(0),
        'mean': v.astype(np.float64).mean(0),
        'std': v.astype(np.float64).std(0),
        'count': np.array([len(v)]),
    }
    for q in (1, 10, 50, 90, 99):
        st[f'q{q:02d}'] = np.quantile(v, q / 100, axis=0)
    return {k: np.asarray(x).tolist() for k, x in st.items()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--src-root', required=True)
    ap.add_argument('--src-repo-id', required=True)
    ap.add_argument('--coords', default=None)
    ap.add_argument('--onehot-target', action='store_true')
    ap.add_argument('--out-root', required=True)
    ap.add_argument('--out-repo-id', required=True)
    a = ap.parse_args()
    from lerobot.datasets.dataset_tools import add_features
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    assert (a.coords is None) == a.onehot_target, '--coords 또는 --onehot-target 하나만'
    co = None if a.onehot_target else json.load(open(a.coords))['episodes']
    meta_path = os.path.join(a.src_root, 'meta', 'see2pick_episodes.jsonl')
    metas = {m['episode_index']: m for m in (json.loads(x) for x in open(meta_path))}
    ds = LeRobotDataset(a.src_repo_id, root=a.src_root)
    hf = ds.hf_dataset.with_format('numpy')
    epi = np.asarray(hf['episode_index'])
    fri = np.asarray(hf['frame_index'])
    vals = np.zeros((len(epi), 3), np.float32)
    for i, (e, f) in enumerate(zip(epi, fri)):
        if co is None:
            vals[i, COLORS.index(metas[int(e)]['color'])] = 1.0
            continue
        c = co[metas[int(e)]['npz']]
        assert len(c['xyz']) == int(metas[int(e)]['n_frames']), metas[int(e)]['npz']
        vals[i] = c['xyz'][int(f)]
    names = COLORS if co is None else ['x', 'y', 'z']
    info = {'dtype': 'float32', 'shape': [3], 'names': names}
    new = add_features(ds, {KEY: (vals, info)}, output_dir=a.out_root, repo_id=a.out_repo_id)
    shutil.copy(meta_path, os.path.join(a.out_root, 'meta', 'see2pick_episodes.jsonl'))
    sp = os.path.join(a.out_root, 'meta', 'stats.json')
    stats = json.load(open(sp))
    stats_from_tool = KEY in stats
    if not stats_from_tool:
        stats[KEY] = feature_stats(vals)
        json.dump(stats, open(sp, 'w'), indent=4)
    st = stats[KEY]
    print(
        json.dumps(
            {
                'frames': int(len(vals)),
                'episodes': int(new.meta.total_episodes),
                'stats_from_add_features': stats_from_tool,
                'mean': np.asarray(st['mean']).round(4).tolist() if st else None,
                'std': np.asarray(st['std']).round(4).tolist() if st else None,
            }
        )
    )


if __name__ == '__main__':
    main()
