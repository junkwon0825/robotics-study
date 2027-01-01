#!/usr/bin/env python3
"""
변환 검증 2단계(lerobot venv): LeRobotDataset으로 다시 읽어 확인한다.

  - episode 수, 프레임 수, fps, 이미지 크기, state·action 범위(관절별 min/max), 성공 라벨 분포
  - npz ↔ 데이터셋 대조: 고른 episode의 state·action이 npz와 같은지(최대 차이),
    이미지는 비디오 압축 때문에 같지 않으므로 평균 절대 픽셀 차이(0~255)를 적는다
  - 그림: 고른 episode의 state·action 곡선, 프레임 몇 장

사용: ~/venvs/lerobot/bin/python check_lerobot_dataset.py --root <ds> --repo-id <id> \
        --npz-dirs <dir> ... --episodes 0 50 100 --fig-dir docs/media/lerobot
"""

import argparse
import glob
import json
import os

import numpy as np

NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', required=True)
    ap.add_argument('--repo-id', required=True)
    ap.add_argument('--npz-dirs', nargs='+', required=True)
    ap.add_argument('--episodes', nargs='+', type=int, default=[0, 1, 2])
    ap.add_argument('--fig-dir', required=True)
    a = ap.parse_args()
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    ds = LeRobotDataset(a.repo_id, root=a.root)
    info = json.load(open(os.path.join(a.root, 'meta', 'info.json')))
    metas = [json.loads(x) for x in open(os.path.join(a.root, 'meta', 'see2pick_episodes.jsonl'))]
    hf = ds.hf_dataset.with_format('numpy')
    st = np.stack(hf['observation.state'])
    ac = np.stack(hf['action'])
    ep = np.asarray(hf['episode_index'])
    print(f"codebase_version {info.get('codebase_version')}, episodes {ds.num_episodes}, "
          f'frames {ds.num_frames}, fps {ds.fps}')
    print('image shape', info['features']['observation.images.top']['shape'],
          'video info', info['features']['observation.images.top'].get('info'))
    lens = np.bincount(ep)
    print(f'frames/episode: min {lens.min()} 중앙값 {int(np.median(lens))} max {lens.max()}')
    for nm, arr in (('state', st), ('action', ac)):
        print(f'{nm} min', np.round(arr.min(0), 4).tolist(),
              'max', np.round(arr.max(0), 4).tolist())
    succ = [m['success'] for m in metas]
    es = np.asarray(hf['episode_success']).reshape(-1)
    ds_succ = [int(es[ep == i][0]) for i in range(ds.num_episodes)]
    print('성공 라벨(데이터셋 episode_success, episode별):',
          {v: ds_succ.count(v) for v in sorted(set(ds_succ))},
          '| meta와 같음:', ds_succ == [int(x) for x in succ])
    print('성공 라벨(meta):', {v: succ.count(v) for v in sorted(set(succ))},
          'detector:', {d: sum(1 for m in metas if m['detector'] == d)
                        for d in sorted({m['detector'] for m in metas})})
    npz = {os.path.basename(f): f for d in a.npz_dirs for f in glob.glob(os.path.join(d, '*.npz'))}
    os.makedirs(a.fig_dir, exist_ok=True)
    fig, axs = plt.subplots(len(a.episodes), 2, figsize=(12, 3.2 * len(a.episodes)), squeeze=False)
    for row, e in enumerate(a.episodes):
        m = metas[e]
        d = np.load(npz[m['npz']])
        sel = ep == e
        ds_st, ds_ac = st[sel], ac[sel]
        first = int(np.flatnonzero(sel)[0])
        diffs = []
        wdiffs = []
        for k in (0, len(ds_st) // 2, len(ds_st) - 1):
            it = ds[first + k]
            img = it['observation.images.top'].numpy().transpose(1, 2, 0) * 255.0
            diffs.append(float(np.abs(img - d['images'][k].astype(np.float32)).mean()))
            if 'observation.images.wrist' in it:  # 실험 E
                wi = it['observation.images.wrist'].numpy().transpose(1, 2, 0) * 255.0
                wdiffs.append(
                    float(np.abs(wi - d['images_wrist'][k].astype(np.float32)).mean()))
        print(f"ep {e} ({m['npz']}, seed {m['seed']} {m['color']} success {m['success']}): "
              f'frames ds {len(ds_st)} npz {len(d["state"])}, '
              f'state 최대 차이 {np.abs(ds_st - d["state"]).max():.2e}, '
              f'action 최대 차이 {np.abs(ds_ac - d["action"]).max():.2e}, '
              f'이미지 평균 절대 차이(0~255) {[round(x, 2) for x in diffs]}'
              + (f', 손목 {[round(x, 2) for x in wdiffs]}' if wdiffs else ''))
        t = np.arange(len(ds_st)) / ds.fps
        for j in range(5):
            axs[row, 0].plot(t, ds_st[:, j], label=NAMES[j])
            axs[row, 1].plot(t, ds_ac[:, j], label=NAMES[j])
        axs[row, 0].set_title(f"ep {e} seed {m['seed']} {m['color']} success={m['success']}: "
                              'observation.state')
        axs[row, 1].set_title('action (target at next frame)')
        for c in (0, 1):
            axs[row, c].set_xlabel('t [s] (sim)')
            axs[row, c].grid(alpha=0.3)
        axs[row, 0].legend(fontsize=7, ncol=5)
        # 프레임 4장
        f2, ax2 = plt.subplots(1, 4, figsize=(14, 2.8))
        for i, k in enumerate(np.linspace(0, len(ds_st) - 1, 4).astype(int)):
            img = ds[first + k]['observation.images.top'].numpy().transpose(1, 2, 0)
            ax2[i].imshow(img)
            ax2[i].set_title(f't={k / ds.fps:.1f}s')
            ax2[i].axis('off')
        f2.suptitle(f"ep {e} seed {m['seed']} {m['color']} success={m['success']}")
        f2.tight_layout()
        f2.savefig(os.path.join(a.fig_dir, f'ep{e:03d}_frames.png'), dpi=80)
        plt.close(f2)
    fig.tight_layout()
    fig.savefig(os.path.join(a.fig_dir, 'episodes_state_action.png'), dpi=80)
    print('그림:', a.fig_dir)


if __name__ == '__main__':
    main()
