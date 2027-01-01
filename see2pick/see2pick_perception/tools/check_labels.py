#!/usr/bin/env python3
"""
YOLO 라벨을 이미지에 그려 눈으로 검증한다.

사용: python3 check_labels.py <split_dir> <out_dir> [--n 10] [--seed 0]
  split_dir: images/, labels/ 가 있는 디렉터리 (예: ~/see2pick_data/cubes_v1/train)
결과: out_dir/labelcheck_XX_<image>.png 와 10장을 이어 붙인 out_dir/labelcheck_grid.png
"""

import argparse
import os
import random

import cv2
import numpy as np

NAMES = ['red_cube', 'green_cube', 'blue_cube']
COLORS = [(0, 0, 255), (0, 200, 0), (255, 80, 0)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('split_dir')
    ap.add_argument('out_dir')
    ap.add_argument('--n', type=int, default=10)
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    split = os.path.expanduser(a.split_dir)
    imgs = sorted(os.listdir(os.path.join(split, 'images')))
    pick = random.Random(a.seed).sample(imgs, min(a.n, len(imgs)))
    os.makedirs(a.out_dir, exist_ok=True)
    tiles = []
    for i, name in enumerate(pick):
        img = cv2.imread(os.path.join(split, 'images', name))
        H, W = img.shape[:2]
        lbl = os.path.join(split, 'labels', os.path.splitext(name)[0] + '.txt')
        for line in open(lbl).read().split('\n'):
            if not line.strip():
                continue
            k, cx, cy, w, h = line.split()
            k = int(k)
            cx, cy, w, h = float(cx) * W, float(cy) * H, float(w) * W, float(h) * H
            p0 = (int(round(cx - w / 2)), int(round(cy - h / 2)))
            p1 = (int(round(cx + w / 2)), int(round(cy + h / 2)))
            cv2.rectangle(img, p0, p1, COLORS[k], 1)
            cv2.putText(img, NAMES[k], (p0[0], p0[1] - 3), cv2.FONT_HERSHEY_SIMPLEX, 0.35,
                        COLORS[k], 1, cv2.LINE_AA)
        cv2.putText(img, name, (5, 15), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
        cv2.imwrite(os.path.join(a.out_dir, f'labelcheck_{i:02d}_{name}'), img)
        tiles.append(cv2.resize(img[40:440, 80:560], (240, 200)))
    while len(tiles) % 5:
        tiles.append(np.zeros_like(tiles[0]))
    grid = np.vstack([np.hstack(tiles[r:r + 5]) for r in range(0, len(tiles), 5)])
    cv2.imwrite(os.path.join(a.out_dir, 'labelcheck_grid.png'), grid)
    print(f'{len(pick)} images → {a.out_dir}: ' + ', '.join(pick))


if __name__ == '__main__':
    main()
