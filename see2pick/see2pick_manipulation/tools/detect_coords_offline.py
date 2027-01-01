#!/usr/bin/env python3
"""
녹화 이미지(npz)에 색 검출기와 localizer를 오프라인으로 돌려 프레임마다 목표 큐브 추정 xyz를 만든다.

시스템 Python(cv2). 실시간 노드와 같은 함수를 쓴다:
  see2pick_perception.color_detector.detect_colors(bgr) → localizer.localize(dets, K, T, plane_z)
카메라 K와 자세는 scene.CAMERA_DEFAULTS(SDF 값)에서 계산한다(실시간 출력과의 대조:
    docs/data/day52/blockB/check_coords_vs_bag.py).
목표 색은 episode 메타(color)에서 온다. 실제 자세(/cube_truth)·배치는 입력에 쓰지 않는다.
검출 실패 프레임: 직전 유효 추정을 그대로 쓴다(hold). episode 시작부터 유효 추정이 없으면 DEFAULT_XYZ.
라벨 품질 확인용으로만, 처음 배치(scene.sample_layout(seed))와의 오차를 함께 적는다.
사용: python3 detect_coords_offline.py --npz-dirs d1 d2 .. --out coords.json
"""

import argparse
import glob
import json
import os
import sys

import cv2
import numpy as np

_here = os.path.dirname(os.path.abspath(__file__))
_src = os.path.join(_here, '..', '..')
sys.path.insert(0, os.path.join(_src, 'see2pick_perception'))
sys.path.insert(0, os.path.join(_src, 'see2pick_bringup'))
from see2pick_bringup import scene  # noqa: E402
from see2pick_perception import geometry as G  # noqa: E402
from see2pick_perception.color_detector import detect_colors  # noqa: E402
from see2pick_perception.localizer import CUBE_SIZE, localize  # noqa: E402

DEFAULT_XYZ = (scene.JOINT1_XY[0] + 0.17, scene.JOINT1_XY[1], CUBE_SIZE / 2.0)


def camera_model(c=scene.CAMERA_DEFAULTS):
    fx = scene.expected_fx(c['cam_width'], c['cam_hfov'])
    K = np.array([fx, 0, c['cam_width'] / 2.0, 0, fx, c['cam_height'] / 2.0, 0, 0, 1.0])
    T = G.camera_T_world_optical(
        c['cam_x'], c['cam_y'], c['cam_z'], c['cam_roll'], c['cam_pitch'], c['cam_yaw']
    )
    return K, T


def estimate_frame(rgb, color, K, T):
    """한 프레임(RGB uint8) → 목표 색 추정 xyz 또는 None."""
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    est = localize(detect_colors(bgr), K, T, CUBE_SIZE / 2.0)
    cls = f'{color}_cube'
    return np.asarray(est[cls][1], float) if cls in est else None


def hold_sequence(raw):
    """[xyz 또는 None] → (n,3) 배열, valid(n), 시작부터 없음 개수. 실패 프레임은 직전 값 유지."""
    out, valid, prev, n_default = [], [], None, 0
    for p in raw:
        if p is not None:
            prev = p
            valid.append(1)
        else:
            valid.append(0)
            if prev is None:
                n_default += 1
        out.append(prev if prev is not None else np.asarray(DEFAULT_XYZ))
    return np.array(out), np.array(valid), n_default


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--npz-dirs', nargs='+', required=True)
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    K, T = camera_model()
    res = {}
    errs, n_fail, n_def, n_all = [], 0, 0, 0
    for d in a.npz_dirs:
        for f in sorted(glob.glob(os.path.join(d, '*.npz'))):
            z = np.load(f, allow_pickle=True)
            meta = json.loads(str(z['meta']))
            raw = [estimate_frame(im, meta['color'], K, T) for im in z['images']]
            xyz, valid, nd = hold_sequence(raw)
            lay = scene.sample_layout(meta['seed'])[f"{meta['color']}_cube"]
            # 라벨 품질: 그리퍼를 닫기 전(큐브가 처음 위치에 있는 구간)의 유효 추정만 비교
            kc = np.nonzero(z['action'][:, 4] < 0.0)[0]
            kc = int(kc[0]) if len(kc) else len(xyz)
            e = [
                float(np.hypot(*(raw[k][:2] - np.asarray(lay[:2]))))
                for k in range(kc)
                if raw[k] is not None
            ]
            errs += e
            n_fail += int((valid == 0).sum())
            n_def += nd
            n_all += len(valid)
            res[os.path.basename(f)] = {
                'seed': meta['seed'],
                'color': meta['color'],
                'xyz': xyz.round(5).tolist(),
                'valid': valid.tolist(),
                'n_default': nd,
                'err_xy_before_close_mm_median': float(np.median(e) * 1e3) if e else None,
            }
    errs = np.array(errs) * 1e3
    summary = {
        'episodes': len(res),
        'frames': n_all,
        'frames_detection_failed': n_fail,
        'frames_default_used': n_def,
        'label_err_xy_mm_before_close': {
            'n': int(len(errs)),
            'median': float(np.median(errs)),
            'p95': float(np.percentile(errs, 95)),
            'max': float(errs.max()),
        },
        'camera_K': K.tolist(),
        'default_xyz': list(DEFAULT_XYZ),
    }
    json.dump({'summary': summary, 'episodes': res}, open(a.out, 'w'))
    print(json.dumps(summary, indent=1))


if __name__ == '__main__':
    main()
