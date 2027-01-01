#!/usr/bin/env python3
"""
학습한 정책의 오프라인 평가(lerobot venv): held-out episode에서 관절별 action MAE.

episode마다 policy.reset() 뒤, 프레임 순서대로 배포 때와 같은 select_action(행동 묶음 대기열)을
불러 나온 action을 데이터셋 action(다음 프레임 시각의 관절 목표)과 비교한다.
기준선: "지금 state를 그대로 목표로" (action = observation.state). 정책이 움직임을 배웠는지 비교용.
관측은 데이터셋 프레임이다(정책 출력이 다음 관측에 영향을 주지 않는 open-loop 평가).

사용: ~/venvs/lerobot/bin/python eval_policy_offline.py --ckpt <pretrained_model> --root <ds>
        --repo-id see2pick/omx_pick_sim_v1 --episodes-json heldout_eps.json --out mae.json
"""

import argparse
import json
import time

import numpy as np
import torch

NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', required=True)
    ap.add_argument('--root', required=True)
    ap.add_argument('--repo-id', required=True)
    ap.add_argument('--episodes-json', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--n-action-steps', type=int, default=None,
                    help='설정값 대신 쓸 n_action_steps(1 = 매 프레임 새로 예측)')
    ap.add_argument('--device', default='cuda' if torch.cuda.is_available() else 'cpu')
    a = ap.parse_args()
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.policies.factory import get_policy_class, make_pre_post_processors

    eps = json.load(open(a.episodes_json))
    cfg = PreTrainedConfig.from_pretrained(a.ckpt)
    cfg.device = a.device
    if a.n_action_steps:
        cfg.n_action_steps = a.n_action_steps
    policy = get_policy_class(cfg.type).from_pretrained(a.ckpt, config=cfg)
    policy.to(a.device).eval()
    pre, post = make_pre_post_processors(cfg, pretrained_path=a.ckpt)
    ds = LeRobotDataset(a.repo_id, root=a.root, episodes=eps)
    epi = np.asarray(ds.hf_dataset.with_format('numpy')['episode_index'])

    err_pol, err_hold, per_ep, infer = [], [], [], []
    for e in eps:
        idx = np.nonzero(epi == e)[0]
        policy.reset()
        if hasattr(pre, 'reset'):
            pre.reset()
        pe, he = [], []
        for i in idx:
            it = ds[int(i)]
            obs = {'observation.images.top': it['observation.images.top'],
                   'observation.state': it['observation.state'],
                   'task': it['task']}
            if 'observation.images.wrist' in cfg.input_features:
                obs['observation.images.wrist'] = it['observation.images.wrist']  # 실험 E2
            if 'observation.environment_state' in it:
                obs['observation.environment_state'] = it['observation.environment_state']
            t0 = time.monotonic()
            with torch.inference_mode():
                act = post(policy.select_action(pre(obs)))
            infer.append((time.monotonic() - t0) * 1e3)
            act = act.squeeze(0).cpu().float().numpy()
            gt = it['action'].numpy()
            pe.append(np.abs(act - gt))
            he.append(np.abs(it['observation.state'].numpy() - gt))
        pe, he = np.array(pe), np.array(he)
        err_pol.append(pe)
        err_hold.append(he)
        per_ep.append({'episode_index': int(e), 'frames': len(idx),
                       'mae_policy': pe.mean(0).round(5).tolist(),
                       'mae_hold': he.mean(0).round(5).tolist()})
        print(f'ep {e}: frames {len(idx)} MAE 정책 {np.round(pe.mean(0), 4).tolist()} '
              f'기준선 {np.round(he.mean(0), 4).tolist()}', flush=True)
    P, H = np.concatenate(err_pol), np.concatenate(err_hold)
    out = {
        'ckpt': a.ckpt, 'episodes': eps, 'n_episodes': len(eps), 'n_frames': int(len(P)),
        'joint_names': NAMES,
        'mae_policy': dict(zip(NAMES, P.mean(0).round(5).tolist())),
        'mae_hold_baseline': dict(zip(NAMES, H.mean(0).round(5).tolist())),
        'p95_policy': dict(zip(NAMES, np.percentile(P, 95, axis=0).round(5).tolist())),
        'infer_ms_median': float(np.median(infer)),
        'infer_ms_p95': float(np.percentile(infer, 95)),
        'device': a.device, 'n_action_steps': cfg.n_action_steps, 'per_episode': per_ep,
    }
    json.dump(out, open(a.out, 'w'), ensure_ascii=False, indent=1)
    print(json.dumps({k: out[k] for k in ('n_episodes', 'n_frames', 'mae_policy',
                                          'mae_hold_baseline', 'p95_policy', 'infer_ms_median')},
                     ensure_ascii=False))


if __name__ == '__main__':
    main()
