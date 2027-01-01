#!/usr/bin/env python3
"""
색 검출과 YOLO를 같은 test 이미지(같은 seed)에서 비교: precision·recall(IoU ≥ 0.5).

정답은 데이터셋 라벨(큐브 실제 자세의 8개 꼭짓점 투영 박스)이다.
매칭: 클래스별로 점수 높은 예측부터, 아직 매칭되지 않은 같은 클래스 정답 중 IoU 최대(≥ thr)와 짝 → TP,
없으면 FP. 남은 정답은 FN.

사용 (venv Python, ROS 환경 source 후):
  ~/venvs/see2pick/bin/python eval_detectors.py --split ~/see2pick_data/cubes_v1/test \
      --weights ~/see2pick_data/runs/yolo_cubes/weights/best.pt \
      --out docs/data/stage4/detector_compare
"""

import argparse
import csv
import json
import os
import time

import cv2
import numpy as np
from see2pick_perception.color_detector import detect_colors
from see2pick_perception.geometry import iou

NAMES = ['red_cube', 'green_cube', 'blue_cube']


def load_gt(lbl_path, W, H):
    gts = []
    for line in open(lbl_path).read().split('\n'):
        if line.strip():
            k, cx, cy, w, h = line.split()
            cx, cy, w, h = float(cx) * W, float(cy) * H, float(w) * W, float(h) * H
            gts.append((NAMES[int(k)], (cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)))
    return gts


def match(preds, gts, thr):
    """반환: [(pred, gt_or_None, iou)], 매칭 안 된 gt 목록."""
    used = set()
    out = []
    for cls, score, box in sorted(preds, key=lambda p: -p[1]):
        best, best_iou = None, 0.0
        for j, (gcls, gbox) in enumerate(gts):
            if j in used or gcls != cls:
                continue
            v = iou(box, gbox)
            if v > best_iou:
                best, best_iou = j, v
        if best is not None and best_iou >= thr:
            used.add(best)
            out.append(((cls, score, box), gts[best], best_iou))
        else:
            out.append(((cls, score, box), None, best_iou))
    return out, [g for j, g in enumerate(gts) if j not in used]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--split', default='~/see2pick_data/cubes_v1/test')
    ap.add_argument('--weights', default='~/see2pick_data/runs/yolo_cubes/weights/best.pt')
    ap.add_argument('--out', default='docs/data/stage4/detector_compare')
    ap.add_argument('--thr', type=float, default=0.5)
    ap.add_argument('--conf', type=float, default=0.25)
    a = ap.parse_args()
    split = os.path.expanduser(a.split)
    from ultralytics import YOLO
    from see2pick_perception.yolo_detector import yolo_predict
    model = YOLO(os.path.expanduser(a.weights))
    yolo_predict(model, np.zeros((480, 640, 3), np.uint8), a.conf)  # warm-up
    yolo_predict(model, np.zeros((480, 640, 3), np.uint8), a.conf)
    detectors = {
        'color': lambda img: detect_colors(img),
        'yolo': lambda img: yolo_predict(model, img, a.conf),
    }
    os.makedirs(a.out, exist_ok=True)
    rows = open(os.path.join(a.out, 'matches.csv'), 'w', newline='')
    w = csv.writer(rows)
    w.writerow(['detector', 'image', 'pred_cls', 'score', 'x0', 'y0', 'x1', 'y1', 'tp', 'iou'])
    stats = {d: {'tp': 0, 'fp': 0, 'fn': 0, 'ious': [], 'ms': [],
                 'per_cls': {n: {'tp': 0, 'fp': 0, 'fn': 0} for n in NAMES}} for d in detectors}
    imgs = sorted(os.listdir(os.path.join(split, 'images')))
    for name in imgs:
        img = cv2.imread(os.path.join(split, 'images', name))
        H, W = img.shape[:2]
        gts = load_gt(os.path.join(split, 'labels', os.path.splitext(name)[0] + '.txt'), W, H)
        for d, fn in detectors.items():
            t0 = time.monotonic_ns()
            preds = fn(img)
            stats[d]['ms'].append((time.monotonic_ns() - t0) / 1e6)
            m, missed = match(preds, gts, a.thr)
            s = stats[d]
            for (cls, score, box), g, v in m:
                tp = g is not None
                s['tp' if tp else 'fp'] += 1
                s['per_cls'][cls]['tp' if tp else 'fp'] += 1
                if tp:
                    s['ious'].append(v)
                w.writerow([d, name, cls, f'{score:.4f}', *[f'{x:.2f}' for x in box], int(tp),
                            f'{v:.4f}'])
            for gcls, _ in missed:
                s['fn'] += 1
                s['per_cls'][gcls]['fn'] += 1
                w.writerow([d, name, '', '', '', '', '', '', 0, ''])
    rows.close()
    summary = {'images': len(imgs), 'iou_thr': a.thr, 'yolo_conf': a.conf,
               'weights': os.path.expanduser(a.weights)}
    for d, s in stats.items():
        tp, fp, fn = s['tp'], s['fp'], s['fn']
        ious, ms = np.array(s['ious']), np.array(s['ms'])
        summary[d] = {
            'tp': tp, 'fp': fp, 'fn': fn,
            'precision': round(tp / (tp + fp), 4) if tp + fp else None,
            'recall': round(tp / (tp + fn), 4) if tp + fn else None,
            'tp_iou_mean': round(float(ious.mean()), 4) if ious.size else None,
            'tp_iou_min': round(float(ious.min()), 4) if ious.size else None,
            'offline_ms_median': round(float(np.median(ms)), 2),
            'offline_ms_p95': round(float(np.percentile(ms, 95)), 2),
            'per_cls': s['per_cls'],
        }
    print(json.dumps(summary, indent=1))
    with open(os.path.join(a.out, 'summary.json'), 'w') as f:
        json.dump(summary, f, indent=1)


if __name__ == '__main__':
    main()
