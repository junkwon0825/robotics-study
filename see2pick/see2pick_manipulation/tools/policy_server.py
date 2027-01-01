#!/usr/bin/env python3
"""
학습한 LeRobot 정책(ACT)을 띄워 두고, 로컬 TCP로 관측을 받아 action을 돌려준다. lerobot venv에서 실행.

ROS 노드(시스템 Python, numpy 1.26)와 lerobot(numpy 2.5)을 한 프로세스에 섞지 않기 위해 나눴다.
주고받는 값은 bytes·list·str뿐이다(numpy 배열을 pickle하지 않는다: numpy 1↔2 호환 문제).

요청: {'cmd': 'reset'} | {'cmd': 'act', 'img': bytes(H*W*3 RGB uint8), 'h': H, 'w': W,
       'state': [5 floats], 'task': 'pick the red cube'}
응답: {'ok': True} | {'action': [5 floats], 'infer_ms': float}

사용: ~/venvs/lerobot/bin/python policy_server.py --ckpt <.../pretrained_model> [--port 5555]
      실험 F 블록 2: --n-action-steps 1 --temporal-ensemble-coeff 0.01 (ACT 원 논문 평가 방식,
      LeRobot ACTTemporalEnsembler). 지정하지 않으면 저장된 config 값 그대로다.
"""

import argparse
from multiprocessing.connection import Listener
import time

import numpy as np
import torch


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', required=True)
    ap.add_argument('--port', type=int, default=5555)
    ap.add_argument('--device', default='cuda' if torch.cuda.is_available() else 'cpu')
    ap.add_argument('--dump-dir', default=None,
                    help='episode마다 첫 요청의 원본 이미지·정책 입력 텐서(전처리 후)를 npz로 저장(진단용)')
    ap.add_argument('--n-action-steps', type=int, default=None,
                    help='저장된 config의 n_action_steps를 덮어씀(실행 설정, 가중치는 그대로)')
    ap.add_argument('--temporal-ensemble-coeff', type=float, default=None,
                    help='temporal ensembling 계수(예: 0.01). n_action_steps 1과 함께 쓴다')
    ap.add_argument('--crop-top', default='', help='실험 F: 위 이미지 crop "top,left,h,w"')
    ap.add_argument('--resize-top', default='', help='실험 F: crop 뒤 resize "H,W"')
    a = ap.parse_args()
    import importlib.util
    import os
    _sp = importlib.util.spec_from_file_location(
        'image_crop', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'image_crop.py'))
    ic = importlib.util.module_from_spec(_sp)
    _sp.loader.exec_module(ic)
    crop, resize = ic.parse(a.crop_top), ic.parse(a.resize_top)
    from lerobot.configs.policies import PreTrainedConfig
    from lerobot.policies.factory import get_policy_class, make_pre_post_processors

    cfg = PreTrainedConfig.from_pretrained(a.ckpt)
    cfg.device = a.device
    if a.n_action_steps is not None:
        cfg.n_action_steps = a.n_action_steps
    if a.temporal_ensemble_coeff is not None:
        cfg.temporal_ensemble_coeff = a.temporal_ensemble_coeff
    policy = get_policy_class(cfg.type).from_pretrained(a.ckpt, config=cfg)
    policy.to(a.device).eval()
    pre, post = make_pre_post_processors(cfg, pretrained_path=a.ckpt)
    print(f'정책 {cfg.type} 로드: {a.ckpt} ({a.device}) n_action_steps={cfg.n_action_steps} '
          f'temporal_ensemble_coeff={cfg.temporal_ensemble_coeff} chunk_size={cfg.chunk_size} '
          f'crop_top={crop} resize_top={resize}',
          flush=True)
    with Listener(('127.0.0.1', a.port), authkey=b'see2pick') as lis:
        while True:
            conn = lis.accept()
            print('연결', flush=True)
            dump_name = None
            try:
                while True:
                    req = conn.recv()
                    if req.get('cmd') == 'reset':
                        policy.reset()
                        pre.reset() if hasattr(pre, 'reset') else None
                        dump_name = req.get('name')
                        conn.send({'ok': True})
                        continue
                    t0 = time.monotonic()
                    img = np.frombuffer(req['img'], np.uint8).reshape(req['h'], req['w'], 3)
                    if crop or resize:
                        img = ic.crop_resize(img, crop, resize)
                    obs = {'observation.images.top':
                           torch.from_numpy(img.copy()).permute(2, 0, 1).float() / 255.0,
                           'observation.state': torch.tensor(req['state'], dtype=torch.float32),
                           'task': req['task']}
                    if req.get('img_wrist') is not None:
                        # 실험 E2: 손목 이미지(policy_trials가 위 카메라 스탬프에 가장 가까운 것을 짝지음)
                        wimg = np.frombuffer(req['img_wrist'], np.uint8).reshape(
                            req['h_wrist'], req['w_wrist'], 3)
                        obs['observation.images.wrist'] = (
                            torch.from_numpy(wimg.copy()).permute(2, 0, 1).float() / 255.0)
                    if req.get('env_state') is not None:
                        # 5-2: 검출 좌표 입력 정책(v3). 값은 policy_trials가 /cube_estimates에서 만든다.
                        obs['observation.environment_state'] = torch.tensor(
                            req['env_state'], dtype=torch.float32)
                    with torch.inference_mode():
                        batch = pre(obs)
                        if a.dump_dir and dump_name:
                            os.makedirs(a.dump_dir, exist_ok=True)
                            np.savez_compressed(
                                os.path.join(a.dump_dir, f'{dump_name}.npz'), img_raw=img,
                                img_in=obs['observation.images.top'].numpy(),
                                img_norm=batch['observation.images.top'].cpu().numpy(),
                                state=np.asarray(req['state'], np.float32),
                                state_norm=batch['observation.state'].cpu().numpy())
                            dump_name = None
                        act = policy.select_action(batch)
                        act = post(act)
                    conn.send({'action': act.squeeze(0).cpu().float().tolist(),
                               'infer_ms': (time.monotonic() - t0) * 1e3})
            except (EOFError, ConnectionResetError):
                print('연결 끊김', flush=True)


if __name__ == '__main__':
    main()
