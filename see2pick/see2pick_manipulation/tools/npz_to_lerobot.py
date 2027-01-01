#!/usr/bin/env python3
"""
episode npz(bag_to_episodes.py 출력) → LeRobotDataset. lerobot venv(~/venvs/lerobot)에서 실행한다.

형식은 손으로 쓰지 않고 LeRobot API(LeRobotDataset.create / add_frame / save_episode / finalize)로 만든다.
정의: docs/lerobot_dataset.md.

특징(features):
  observation.images.top  video  [480, 640, 3]  고정 카메라(RGB)
  observation.images.wrist video [240, 320, 3]  손목 카메라(RGB, 실험 E). npz에 images_wrist가 있을 때만
  observation.state       float32 [5]  joint1..4, gripper_left_joint  (τ_k에서 보간)
  action                  float32 [5]  τ_{k+1}의 관절 목표(팔 4: JTC reference, 그리퍼: 보낸 명령)
  episode_success         int64 [1]    평가 노드(실제 자세) 판정. 1 성공, 0 실패, -1 판정 불가
  episode_seed            int64 [1]
  task                    "pick the <color> cube"
episode 메타 전체(색, detector, 실패 이유, 컨트롤러 판정, bag 이름, goal_id)는
<root>/meta/see2pick_episodes.jsonl에 episode_index 순서로 쓴다.

사용:
  ~/venvs/lerobot/bin/python npz_to_lerobot.py --npz-dirs <dir> [<dir> ...] --root <out> \
      --repo-id see2pick/omx_pick_sim_v1 [--only-success]
"""

import argparse
import glob
import json
import os
import time

import numpy as np

NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--npz-dirs', nargs='+', required=True)
    ap.add_argument('--root', required=True)
    ap.add_argument('--repo-id', default='see2pick/omx_pick_sim_v1')
    ap.add_argument('--fps', type=int, default=10)
    ap.add_argument('--only-success', action='store_true')
    ap.add_argument('--crop-top', default='',
                    help='실험 F: 위 이미지 crop "top,left,h,w" (image_crop.py, 추론과 같은 함수)')
    ap.add_argument('--resize-top', default='', help='실험 F: crop 뒤 resize "H,W"')
    ap.add_argument('--no-wrist', action='store_true', help='손목 이미지를 넣지 않음')
    a = ap.parse_args()
    import importlib.util
    _sp = importlib.util.spec_from_file_location(
        'image_crop', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'image_crop.py'))
    ic = importlib.util.module_from_spec(_sp)
    _sp.loader.exec_module(ic)
    crop, resize = ic.parse(a.crop_top), ic.parse(a.resize_top)

    def top_img(x):
        return ic.crop_resize(x, crop, resize) if (crop or resize) else x
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    files = sorted(f for d in a.npz_dirs for f in glob.glob(os.path.join(d, '*.npz')))
    first = np.load(files[0])
    h, w, _ = top_img(first['images'][0]).shape
    features = {
        'observation.images.top': {'dtype': 'video', 'shape': [h, w, 3],
                                   'names': ['height', 'width', 'channels']},
        'observation.state': {'dtype': 'float32', 'shape': [5], 'names': NAMES},
        'action': {'dtype': 'float32', 'shape': [5], 'names': NAMES},
        'episode_success': {'dtype': 'int64', 'shape': [1], 'names': None},
        'episode_seed': {'dtype': 'int64', 'shape': [1], 'names': None},
    }
    wrist = 'images_wrist' in first.files and not a.no_wrist
    if wrist:
        hw, ww, _ = first['images_wrist'].shape[1:]
        features['observation.images.wrist'] = {'dtype': 'video', 'shape': [hw, ww, 3],
                                                'names': ['height', 'width', 'channels']}
    ds = LeRobotDataset.create(a.repo_id, fps=a.fps, features=features, root=a.root,
                               robot_type='open_manipulator_x_sim', use_videos=True)
    metas = []
    t0 = time.monotonic()
    for fn in files:
        d = np.load(fn)
        meta = json.loads(str(d['meta']))
        succ = {'1': 1, '0': 0}.get(str(meta['success']), -1)
        if a.only_success and succ != 1:
            continue
        task = f"pick the {meta['color']} cube"
        seed = int(meta['seed']) if meta.get('seed') is not None else -1
        for k in range(len(d['state'])):
            fr = {'observation.images.top': top_img(d['images'][k]),
                  'observation.state': d['state'][k],
                  'action': d['action'][k],
                  'episode_success': np.array([succ], np.int64),
                  'episode_seed': np.array([seed], np.int64),
                  'task': task}
            if wrist:
                fr['observation.images.wrist'] = d['images_wrist'][k]
            ds.add_frame(fr)
        ds.save_episode()
        meta['episode_index'] = len(metas)
        meta['npz'] = os.path.basename(fn)
        metas.append(meta)
        print(f"ep {meta['episode_index']:3d} {meta['npz']} frames {len(d['state'])} "
              f'success {succ}', flush=True)
    ds.finalize()
    with open(os.path.join(a.root, 'meta', 'see2pick_episodes.jsonl'), 'w') as f:
        for m in metas:
            f.write(json.dumps(m) + '\n')
    print(f'episodes {len(metas)}, {time.monotonic() - t0:.1f} s')


if __name__ == '__main__':
    main()
