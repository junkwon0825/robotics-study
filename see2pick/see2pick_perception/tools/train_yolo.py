#!/usr/bin/env python3
"""
큐브 데이터셋으로 Ultralytics nano 모델을 미세조정한다. venv Python으로 실행.

사용: ~/venvs/see2pick/bin/python train_yolo.py --data ~/see2pick_data/cubes_v1 \
          [--model yolo11n.pt] [--epochs 40] [--batch 16] [--imgsz 640]
결과: ~/see2pick_data/runs/yolo_cubes/ (weights/best.pt 등). 마지막에 버전·시간·val mAP·SHA-256 출력.
Gazebo를 끈 상태에서 실행한다(메모리).
"""

import argparse
import hashlib
import json
import os
import time


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', default='~/see2pick_data/cubes_v1')
    ap.add_argument('--model', default='yolo11n.pt')
    ap.add_argument('--epochs', type=int, default=40)
    ap.add_argument('--batch', type=int, default=16)
    ap.add_argument('--imgsz', type=int, default=640)
    ap.add_argument('--project', default='~/see2pick_data/runs')
    ap.add_argument('--name', default='yolo_cubes')
    ap.add_argument('--workers', type=int, default=4)
    a = ap.parse_args()
    import torch
    import ultralytics
    from ultralytics import YOLO
    data = os.path.expanduser(a.data)
    yaml_path = os.path.join(data, 'cubes.yaml')
    with open(yaml_path, 'w') as f:
        f.write(f'path: {data}\ntrain: train/images\nval: val/images\ntest: test/images\n'
                'names:\n  0: red_cube\n  1: green_cube\n  2: blue_cube\n')
    n = {s: len(os.listdir(os.path.join(data, s, 'images'))) for s in ('train', 'val', 'test')}
    print(f'ultralytics {ultralytics.__version__}, torch {torch.__version__}, '
          f'cuda {torch.cuda.is_available()} {torch.cuda.get_device_name(0)}')
    print(f'images: {n}')
    model = YOLO(a.model)
    t0 = time.monotonic()
    model.train(data=yaml_path, epochs=a.epochs, batch=a.batch, imgsz=a.imgsz,
                project=os.path.expanduser(a.project), name=a.name, exist_ok=True,
                device=0, workers=a.workers, seed=0, deterministic=True, plots=True,
                verbose=False)
    train_s = time.monotonic() - t0
    best = os.path.join(os.path.expanduser(a.project), a.name, 'weights', 'best.pt')
    val = YOLO(best).val(data=yaml_path, split='val', imgsz=a.imgsz, device=0, verbose=False,
                         plots=False)
    info = {
        'ultralytics': ultralytics.__version__, 'torch': torch.__version__,
        'model': a.model, 'images': n, 'imgsz': a.imgsz, 'epochs': a.epochs,
        'batch': a.batch, 'train_wall_s': round(train_s, 1),
        'val_mAP50': round(float(val.box.map50), 4),
        'val_mAP50_95': round(float(val.box.map), 4),
        'best_pt': best, 'best_pt_bytes': os.path.getsize(best), 'best_pt_sha256': sha256(best),
    }
    print(json.dumps(info, indent=1))
    with open(os.path.join(os.path.dirname(best), '..', 'train_summary.json'), 'w') as f:
        json.dump(info, f, indent=1)


if __name__ == '__main__':
    main()
