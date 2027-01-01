"""image_conv.py: sensor_msgs/Image ↔ numpy 변환 테스트 (cv_bridge 없이)."""

import numpy as np
import pytest
from see2pick_perception.image_conv import image_to_numpy, numpy_to_image, to_bgr
from sensor_msgs.msg import Image
from std_msgs.msg import Header


def test_roundtrip_rgb8_keeps_header():
    arr = np.random.default_rng(0).integers(0, 256, (4, 5, 3), dtype=np.uint8)
    h = Header()
    h.stamp.sec, h.stamp.nanosec, h.frame_id = 12, 345, 'camera_optical_frame'
    msg = numpy_to_image(arr, 'rgb8', h)
    assert (msg.height, msg.width, msg.step) == (4, 5, 15)
    assert msg.header.stamp.sec == 12 and msg.header.frame_id == 'camera_optical_frame'
    np.testing.assert_array_equal(image_to_numpy(msg), arr)


def test_rgb_to_bgr_swaps_channels():
    arr = np.zeros((2, 2, 3), np.uint8)
    arr[..., 0] = 200  # R
    bgr = to_bgr(numpy_to_image(arr, 'rgb8'))
    assert bgr[0, 0, 2] == 200 and bgr[0, 0, 0] == 0


def test_row_padding_step():
    # step > width*channels (행 끝 패딩)인 이미지도 읽어야 한다
    msg = Image()
    msg.height, msg.width, msg.encoding, msg.step = 2, 3, 'mono8', 4
    msg.data = bytes([1, 2, 3, 99, 4, 5, 6, 99])
    np.testing.assert_array_equal(image_to_numpy(msg), [[1, 2, 3], [4, 5, 6]])


def test_bad_encoding():
    msg = Image()
    msg.height, msg.width, msg.encoding, msg.step = 1, 1, '32FC1', 4
    msg.data = bytes(4)
    with pytest.raises(ValueError):
        image_to_numpy(msg)
