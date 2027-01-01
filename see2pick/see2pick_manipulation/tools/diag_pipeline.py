#!/usr/bin/env python3
"""
학습·추론 일치 점검(lerobot venv). 5일차 블록 A.

1) 이미지: 같은 seed·색의 학습 데이터 프레임 0과, 폐루프에서 policy_server가 정책에 넣은 첫 입력(--dump-dir)을
   수치로 비교한다. 값 범위·dtype·shape, 평균 절대 차이(RGB 그대로 / R↔B 바꿈), 전처리 후 텐서 차이.
   참고 기준: 같은 seed의 학습 episode끼리(녹화 반복 사이) 프레임 0 차이.
2) 정규화: 전·후처리기의 통계(state·action mean/std, 이미지)를 데이터셋 stats.json과 비교.
3) |action − state|: 데이터셋 전체 관절별 평균.
4) 손실 곡선: 마지막 구간 기울기.

사용: ~/venvs/lerobot/bin/python diag_pipeline.py --ckpt <pretrained_model> --root <ds> --repo-id ...
        --dump-dir <dump> --loss-csv train_loss.csv --out diag.json
"""

import argparse
import csv
import glob
import json
import os

import numpy as np
import torch


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', required=True)
    ap.add_argument('--root', required=True)
    ap.add_argument('--repo-id', required=True)
    ap.add_argument('--dump-dir', required=True)
    ap.add_argument('--loss-csv', required=True)
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.factory import make_pre_post_processors
    from safetensors.torch import load_file

    cfg = PreTrainedConfig.from_pretrained(a.ckpt)
    cfg.device = 'cpu'
    pre, post = make_pre_post_processors(
        cfg,
        pretrained_path=a.ckpt,
        preprocessor_overrides={'device_processor': {'device': 'cpu'}},
        postprocessor_overrides={'device_processor': {'device': 'cpu'}},
    )
    meta_path = os.path.join(a.root, 'meta', 'see2pick_episodes.jsonl')
    metas = [json.loads(line) for line in open(meta_path)]
    ds = LeRobotDataset(a.repo_id, root=a.root)
    hf = ds.hf_dataset.with_format('numpy')
    epi = np.asarray(hf['episode_index'])
    first = {int(e): int(np.nonzero(epi == e)[0][0]) for e in np.unique(epi)}
    out = {'image': []}

    # 1) 이미지
    for fn in sorted(glob.glob(os.path.join(a.dump_dir, '*.npz'))):
        d = np.load(fn)
        seed, color = os.path.basename(fn)[4:-4].split('_')
        eps = [m['episode_index'] for m in metas if m['seed'] == int(seed) and m['color'] == color]
        if not eps:
            continue
        inf = d['img_in']  # [3,H,W] float 0–1 (서버가 정책에 넣은 값)
        rows = []
        for e in eps:
            it = ds[first[e]]
            tr = it['observation.images.top'].numpy()
            b = pre(
                {
                    'observation.images.top': it['observation.images.top'],
                    'observation.state': it['observation.state'],
                    'task': it['task'],
                }
            )
            trn = b['observation.images.top'].numpy()[0]
            rows.append(
                {
                    'episode_index': e,
                    'bag': metas[e]['bag'],
                    'mad_rgb': float(np.abs(tr - inf).mean()),
                    'mad_swapped_rb': float(np.abs(tr - inf[::-1]).mean()),
                    'mad_norm': float(np.abs(trn - d['img_norm'][0]).mean()),
                    'state_diff_max': float(
                        np.abs(it['observation.state'].numpy() - d['state']).max()
                    ),
                }
            )
        # 녹화 반복 사이 차이(참고 기준)
        trs = [ds[first[e]]['observation.images.top'].numpy() for e in eps]
        between = [
            float(np.abs(trs[i] - trs[j]).mean())
            for i in range(len(trs))
            for j in range(i + 1, len(trs))
        ]
        tr0 = ds[first[eps[0]]]['observation.images.top']
        out['image'].append(
            {
                'seed': int(seed),
                'color': color,
                'infer': {
                    'dtype': str(inf.dtype),
                    'shape': list(inf.shape),
                    'min': float(inf.min()),
                    'max': float(inf.max()),
                    'mean_rgb': inf.reshape(3, -1).mean(1).round(4).tolist(),
                },
                'train': {
                    'dtype': str(tr0.dtype),
                    'shape': list(tr0.shape),
                    'min': float(tr0.min()),
                    'max': float(tr0.max()),
                    'mean_rgb': tr0.numpy().reshape(3, -1).mean(1).round(4).tolist(),
                },
                'vs_train': rows,
                'between_train_episodes_mad_max': max(between) if between else None,
            }
        )

    # 2) 정규화 통계
    st_pre = {
        k: v.numpy().round(5).tolist()
        for k, v in load_file(
            glob.glob(
                os.path.join(a.ckpt, 'policy_preprocessor_step_*_normalizer_processor.safetensors')
            )[0]
        ).items()
    }
    st_post = {
        k: v.numpy().round(5).tolist()
        for k, v in load_file(
            glob.glob(
                os.path.join(
                    a.ckpt, 'policy_postprocessor_step_*_unnormalizer_processor.safetensors'
                )
            )[0]
        ).items()
    }
    dstats = json.load(open(os.path.join(a.root, 'meta', 'stats.json')))
    out['norm'] = {
        'pre_keys': sorted(st_pre),
        'post_keys': sorted(st_post),
        'pre_state_mean': st_pre.get('observation.state.mean'),
        'pre_state_std': st_pre.get('observation.state.std'),
        'post_action_mean': st_post.get('action.mean'),
        'post_action_std': st_post.get('action.std'),
        'dataset_state_mean': dstats['observation.state']['mean'],
        'dataset_state_std': dstats['observation.state']['std'],
        'dataset_action_mean': dstats['action']['mean'],
        'dataset_action_std': dstats['action']['std'],
        'pre_image_mean': np.array(st_pre.get('observation.images.top.mean'))
        .ravel()
        .round(4)
        .tolist(),
        'pre_image_std': np.array(st_pre.get('observation.images.top.std'))
        .ravel()
        .round(4)
        .tolist(),
        'use_imagenet_stats_in_train_config': True,
    }
    # 같은 값인지: 데이터셋 통계 = 정규화기 통계
    out['norm']['state_stats_equal_dataset'] = bool(
        np.allclose(
            st_pre['observation.state.mean'], dstats['observation.state']['mean'], atol=1e-5
        )
        and np.allclose(
            st_pre['observation.state.std'], dstats['observation.state']['std'], atol=1e-5
        )
    )
    out['norm']['action_stats_equal_dataset'] = bool(
        np.allclose(st_post['action.mean'], dstats['action']['mean'], atol=1e-5)
        and np.allclose(st_post['action.std'], dstats['action']['std'], atol=1e-5)
    )
    # 역정규화 검사: 정규화된 0 → action mean
    z = torch.zeros(1, 5)
    out['norm']['post_of_zero'] = post(z).numpy().round(5).tolist()

    # 3) |action − state|
    S, A = np.stack(hf['observation.state']), np.stack(hf['action'])
    d = np.abs(A - S)
    out['action_minus_state'] = {
        'mean_abs': d.mean(0).round(5).tolist(),
        'p95_abs': np.percentile(d, 95, axis=0).round(5).tolist(),
        'state_std': S.std(0).round(4).tolist(),
        'frac_frames_arm_moving_gt_0.01': float((d[:, :4].max(1) > 0.01).mean()),
        'n_frames': int(len(S)),
    }

    # 4) 손실
    L = list(csv.DictReader(open(a.loss_csv)))
    steps = np.array([float(r['step']) for r in L])
    loss = np.array([float(r['loss']) for r in L])

    def mean_in(lo, hi):
        m = (steps > lo) & (steps <= hi)
        return float(loss[m].mean())

    last = steps.max()
    out['loss'] = {
        'last_step': float(last),
        'last_loss': float(loss[-1]),
        'mean_last_2000': mean_in(last - 2000, last),
        'mean_prev_2000': mean_in(last - 4000, last - 2000),
        'mean_10k_12k': mean_in(10000, 12000),
    }
    out['loss']['rel_drop_last_2000'] = (
        1 - out['loss']['mean_last_2000'] / out['loss']['mean_prev_2000']
    )
    json.dump(out, open(a.out, 'w'), ensure_ascii=False, indent=1)
    print(json.dumps(out, ensure_ascii=False, indent=1)[:6000])


if __name__ == '__main__':
    main()
