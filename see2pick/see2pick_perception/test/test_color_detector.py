"""color_detector.detect_colors 테스트: 합성 이미지에 색 사각형을 그리고 박스를 확인."""

import cv2
import numpy as np
from see2pick_perception.color_detector import detect_colors


def test_detects_three_squares():
    img = np.full((120, 160, 3), 205, np.uint8)  # 회색 바닥 (Gazebo 바닥과 비슷한 값)
    cv2.rectangle(img, (10, 10), (29, 29), (13, 13, 217), -1)    # red (BGR)
    cv2.rectangle(img, (60, 50), (79, 69), (13, 178, 13), -1)    # green
    cv2.rectangle(img, (110, 80), (129, 99), (217, 25, 13), -1)  # blue
    dets = {c: b for c, _, b in detect_colors(img)}
    assert set(dets) == {'red_cube', 'green_cube', 'blue_cube'}
    assert dets['red_cube'] == (10.0, 10.0, 30.0, 30.0)
    assert dets['green_cube'] == (60.0, 50.0, 80.0, 70.0)
    assert dets['blue_cube'] == (110.0, 80.0, 130.0, 100.0)


def test_grey_only_gives_nothing():
    img = np.full((50, 50, 3), 128, np.uint8)
    assert detect_colors(img) == []
