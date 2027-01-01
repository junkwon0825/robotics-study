#!/usr/bin/env python3
"""
lerobot-train에 "학습 때만 observation.state 가우시안 노이즈"를 더해 실행한다(5-3 조건 D).

lerobot venv. 인자는 lerobot-train과 같다. 노이즈 크기는 환경 변수 STATE_NOISE_FRAC(f)로 정한다:
  sigma_j = f * std_j (std_j는 데이터셋 meta/stats.json의 observation.state 관절별 표준편차, 원 단위).
정규화 전 원 단위에 더하므로, 정규화 뒤에는 관절마다 표준편차 f인 노이즈와 같다.
학습 batch(기울기 계산 중)에만 더하고, 검증 batch(torch.no_grad)와 추론에는 더하지 않는다.
action·이미지·environment_state는 바꾸지 않는다. 노이즈 난수는 seed 고정(STATE_NOISE_SEED, 기본 1000).
"""

import json
import os
import sys

import torch

KEY = 'observation.state'


def _dataset_root(argv):
    for a in argv:
        if a.startswith('--dataset.root='):
            return a.split('=', 1)[1]
    raise SystemExit('--dataset.root=가 필요하다')


def main():
    frac = float(os.environ['STATE_NOISE_FRAC'])
    root = _dataset_root(sys.argv[1:])
    std = torch.tensor(json.load(open(os.path.join(root, 'meta', 'stats.json')))[KEY]['std'])
    sigma = frac * std
    gen = torch.Generator().manual_seed(int(os.environ.get('STATE_NOISE_SEED', '1000')))
    print(f'[state-noise] frac {frac} sigma {sigma.tolist()}', flush=True)

    from lerobot.scripts import lerobot_train as lt

    orig = lt._preprocess_dataset_batch
    count = {'train': 0, 'eval': 0}

    def noisy(batch, *args, **kw):
        if torch.is_grad_enabled() and KEY in batch:
            s = batch[KEY]
            n = torch.randn(s.shape, generator=gen) * sigma.to(s.dtype)
            batch[KEY] = s + n.to(s.device)
            count['train'] += 1
            if count['train'] in (1, 1000):
                print(
                    f'[state-noise] train batch {count["train"]} added, '
                    f'noise std {n.std(0).tolist()}',
                    flush=True,
                )
        else:
            count['eval'] += 1
        return orig(batch, *args, **kw)

    lt._preprocess_dataset_batch = noisy
    sys.argv = ['lerobot-train'] + sys.argv[1:]
    lt.main()
    print(
        f'[state-noise] batches with noise {count["train"]}, without {count["eval"]}', flush=True
    )


if __name__ == '__main__':
    main()
