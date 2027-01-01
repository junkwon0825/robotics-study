#!/usr/bin/env python3
"""
실험 F 블록 3: 위 카메라 작업대 영역 crop + resize.

학습 데이터 변환(npz_to_lerobot)과 폐루프 추론(policy_server)이
같은 함수를 쓴다(PIL bilinear, uint8 RGB HxWx3 입출력).

crop 상자 근거: 학습 v5 226개 + held-out 20개 큐브 처음 위치(±15 mm, z 0–0.10 m)를 위 카메라에 투영한 범위
u 104–520, v 200–386 px에 여백을 둔 (top 176, left 80, h 240, w 464). resize 360×696(1.5배).
"""

import numpy as np

CROP_TOP_DEFAULT = (176, 80, 240, 464)
RESIZE_TOP_DEFAULT = (360, 696)


def parse(s):
    """'176,80,240,464' → (176, 80, 240, 464). 빈 값이면 None."""
    if not s:
        return None
    return tuple(int(v) for v in s.split(','))


def crop_resize(img, crop, resize):
    """Crop 뒤 resize. img uint8 HxWx3, crop (top, left, h, w)|None, resize (H, W)|None."""
    from PIL import Image

    if crop is not None:
        t, x0, h, w = crop
        img = img[t:t + h, x0:x0 + w]
    if resize is not None:
        img = np.asarray(Image.fromarray(np.ascontiguousarray(img)).resize(
            (resize[1], resize[0]), Image.BILINEAR))
    return np.ascontiguousarray(img)
