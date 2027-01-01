"""
lens_sim: 이상적(넓은 화각) 카메라 이미지 → 렌즈 왜곡 + 가우시안 노이즈를 입힌 "realistic" 이미지.

camera_model:=realistic에서만 쓴다(see2pick.launch.py). Gazebo ogre2는 SDF 렌즈 왜곡을 지원하지 않아
see2pick 쪽에서 카메라 모델을 흉내 낸다(scene.CAMERA_REALISTIC 주석).

입력:  /camera_wide/image (800×600, fx = 554.25 px, 왜곡 없음)
출력:  /camera/image (640×480, 같은 fx, OpenCV plumb_bob 왜곡 k1 k2 p1 p2 k3 + 노이즈),
       /camera/camera_info (공칭값: 이상적 카메라와 같은 K, D 없음 — 캘리브레이션 안 된 드라이버처럼)
헤더:  입력 header(stamp, frame_id)를 그대로 쓴다.
camera_info_yaml: 캘리브레이션 결과 파일(camera_calibration yaml 형식)을 주면 그 K·D·R·P를 낸다.
       실제 카메라 드라이버가 camera_info_url로 캘리브레이션 파일을 읽어 camera_info에 싣는 것과 같다.

왜곡 방법: 출력 화소 (u, v)마다 OpenCV 왜곡 모델의 역(cv2.undistortPoints, 반복 해법)으로 이상적
정규화 좌표를 구해, 원본 화소 (x·fx + cx_src, y·fy + cy_src)를 쌍선형 보간으로 가져온다.
맵은 처음 한 번만 만든다. 화소 중심 규약은 OpenCV와 같다(cx = (W - 1) / 2).
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from see2pick_bringup import scene
from see2pick_perception.image_conv import image_to_numpy, numpy_to_image
from sensor_msgs.msg import CameraInfo, Image


def distort_maps(out_w, out_h, fx, fy, src_w, src_h, D):
    """출력(왜곡된) 화소 → 원본(이상적) 화소 좌표 맵 (mapx, mapy) float32."""
    cxo, cyo = (out_w - 1) / 2.0, (out_h - 1) / 2.0
    cxs, cys = (src_w - 1) / 2.0, (src_h - 1) / 2.0
    K = np.array([[fx, 0, cxo], [0, fy, cyo], [0, 0, 1]], np.float64)
    u, v = np.meshgrid(np.arange(out_w, dtype=np.float64), np.arange(out_h, dtype=np.float64))
    pts = np.stack([u.ravel(), v.ravel()], 1).reshape(-1, 1, 2)
    crit = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 50, 1e-10)
    xn = cv2.undistortPointsIter(pts, K, np.asarray(D, np.float64), None, None, crit)
    xn = xn.reshape(out_h, out_w, 2)
    mapx = (xn[..., 0] * fx + cxs).astype(np.float32)
    mapy = (xn[..., 1] * fy + cys).astype(np.float32)
    return mapx, mapy


def load_calib_yaml(path):
    """camera_calibration yaml(ost.yaml 형식) → {'k','d','r','p','model'} (float 리스트)."""
    import yaml
    with open(path) as f:
        y = yaml.safe_load(f)
    return {'k': [float(v) for v in y['camera_matrix']['data']],
            'd': [float(v) for v in y['distortion_coefficients']['data']],
            'r': [float(v) for v in y['rectification_matrix']['data']],
            'p': [float(v) for v in y['projection_matrix']['data']],
            'model': y.get('distortion_model', 'plumb_bob')}


class LensSim(Node):

    def __init__(self):
        super().__init__('lens_sim')
        r = scene.CAMERA_REALISTIC
        for k in ('k1', 'k2', 'k3', 'p1', 'p2', 'noise_std'):
            self.declare_parameter(k, float(r[k]))
        self.declare_parameter('out_width', int(scene.CAMERA_DEFAULTS['cam_width']))
        self.declare_parameter('out_height', int(scene.CAMERA_DEFAULTS['cam_height']))
        self.declare_parameter('out_hfov', float(scene.CAMERA_DEFAULTS['cam_hfov']))
        self.declare_parameter('seed', 0)
        self.declare_parameter('camera_info_yaml', '')
        g = self.get_parameter
        self.D = [g('k1').value, g('k2').value, g('p1').value, g('p2').value, g('k3').value]
        self.sigma = float(g('noise_std').value) * 255.0
        self.W, self.H = int(g('out_width').value), int(g('out_height').value)
        self.fx = scene.expected_fx(self.W, float(g('out_hfov').value))
        self.rng = np.random.default_rng(int(g('seed').value))
        self.maps = None
        self.calib = None
        if g('camera_info_yaml').value:
            self.calib = load_calib_yaml(g('camera_info_yaml').value)
            self.get_logger().info(f"camera_info: {g('camera_info_yaml').value} "
                                   f"(K {self.calib['k']})")
        self.pub = self.create_publisher(Image, '/camera/image', 10)  # 브리지와 같은 reliable
        self.pub_info = self.create_publisher(CameraInfo, '/camera/camera_info', 10)
        self.create_subscription(Image, '/camera_wide/image', self.on_image,
                                 qos_profile_sensor_data)
        self.get_logger().info(f'lens_sim: D(k1,k2,p1,p2,k3)={self.D}, '
                               f'noise σ={self.sigma:.2f}/255, 출력 {self.W}x{self.H} '
                               f'fx {self.fx:.2f}')

    def info_msg(self, header):
        m = CameraInfo()
        m.header = header
        m.width, m.height = self.W, self.H
        if self.calib is not None:
            m.k, m.d, m.r, m.p = (self.calib[k] for k in ('k', 'd', 'r', 'p'))
            m.distortion_model = self.calib['model']
            return m
        cx, cy = self.W / 2.0, self.H / 2.0   # gz camera_info와 같은 공칭값
        m.k = [self.fx, 0.0, cx, 0.0, self.fx, cy, 0.0, 0.0, 1.0]
        m.p = [self.fx, 0.0, cx, 0.0, 0.0, self.fx, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        m.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        m.distortion_model = 'plumb_bob'
        m.d = [0.0] * 5
        return m

    def on_image(self, msg):
        src = image_to_numpy(msg)
        if self.maps is None:
            self.maps = distort_maps(self.W, self.H, self.fx, self.fx, msg.width, msg.height,
                                     self.D)
            self.get_logger().info(f'맵 생성: 원본 {msg.width}x{msg.height} → {self.W}x{self.H}')
        out = cv2.remap(src, self.maps[0], self.maps[1], cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        if self.sigma > 0:
            out = np.clip(out.astype(np.float32) +
                          self.rng.normal(0.0, self.sigma, out.shape).astype(np.float32),
                          0, 255).astype(np.uint8)
        self.pub.publish(numpy_to_image(out, msg.encoding, msg.header))
        self.pub_info.publish(self.info_msg(msg.header))


def main(args=None):
    rclpy.init(args=args)
    node = LensSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
