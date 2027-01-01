"""
sensor_msgs/Image ↔ numpy 변환 (cv_bridge 대신).

cv_bridge(apt)는 NumPy 1.x로 빌드돼 있어, venv의 NumPy 2.x와 함께 import하면 깨진다(CARLA 작업에서 확인).
그래서 검출 노드는 이 모듈만 쓴다. 지원 인코딩: rgb8, bgr8, mono8, rgba8, bgra8.
"""

import numpy as np

_CHANNELS = {'rgb8': 3, 'bgr8': 3, 'mono8': 1, 'rgba8': 4, 'bgra8': 4}


def image_to_numpy(msg):
    """sensor_msgs/Image → (H, W, C) 또는 (H, W) uint8 배열. step(행 패딩)을 고려한다."""
    enc = msg.encoding.lower()
    if enc not in _CHANNELS:
        raise ValueError(f'지원하지 않는 인코딩: {msg.encoding}')
    c = _CHANNELS[enc]
    buf = np.frombuffer(bytes(msg.data) if not isinstance(msg.data, (bytes, bytearray))
                        else msg.data, dtype=np.uint8)
    rows = buf.reshape(msg.height, msg.step)[:, :msg.width * c]
    if c == 1:
        return rows.reshape(msg.height, msg.width).copy()
    return rows.reshape(msg.height, msg.width, c).copy()


def to_bgr(msg):
    """OpenCV용 BGR (H, W, 3) 배열로 변환."""
    arr = image_to_numpy(msg)
    enc = msg.encoding.lower()
    if enc == 'bgr8':
        return arr
    if enc == 'rgb8':
        return arr[:, :, ::-1].copy()
    if enc == 'rgba8':
        return arr[:, :, 2::-1].copy()
    if enc == 'bgra8':
        return arr[:, :, :3].copy()
    return np.repeat(arr[:, :, None], 3, axis=2)


def numpy_to_image(arr, encoding, header=None):
    """Numpy 배열 → sensor_msgs/Image. header를 주면 그대로 복사한다(stamp 전달)."""
    from sensor_msgs.msg import Image
    arr = np.ascontiguousarray(arr, dtype=np.uint8)
    msg = Image()
    if header is not None:
        msg.header = header
    msg.height, msg.width = arr.shape[0], arr.shape[1]
    c = 1 if arr.ndim == 2 else arr.shape[2]
    if _CHANNELS.get(encoding) != c:
        raise ValueError(f'채널 수 {c}와 인코딩 {encoding}가 맞지 않음')
    msg.encoding = encoding
    msg.is_bigendian = 0
    msg.step = msg.width * c
    msg.data = arr.tobytes()
    return msg


def depth_to_numpy(msg):
    """32FC1 깊이 sensor_msgs/Image → (H, W) float32 [m]. step·엔디안을 고려한다."""
    if msg.encoding.lower() != '32fc1':
        raise ValueError(f'깊이 인코딩이 32FC1이 아님: {msg.encoding}')
    dt = np.dtype('>f4' if msg.is_bigendian else '<f4')
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.step)
    return buf[:, :msg.width * 4].copy().view(dt).reshape(msg.height, msg.width).astype(np.float32)
