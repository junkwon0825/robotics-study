"""
localizer: 2D 검출 박스 → world 좌표 큐브 위치.

방법: 박스 중심 픽셀 (u, v) → camera_info(K)로 광학 프레임 광선 → TF(world ← camera_optical_frame)로
world 광선 → 책상 평면 z = plane_z(기본: 큐브 높이/2 = 0.015 m)과의 교점.

입력:  /detections (vision_msgs/Detection2DArray), /camera/camera_info, TF
출력:  /cube_estimates (vision_msgs/Detection3DArray, frame world, stamp = 검출 stamp = 이미지 stamp)
         results[0].hypothesis.class_id = 클래스, score = 2D 점수, pose = 추정 위치
       /cube_markers (visualization_msgs/MarkerArray, RViz용 큐브 + 글자)

출력 타입으로 Detection3DArray를 고른 이유: 클래스 이름·점수·자세를 한 메시지에 담는 표준 타입이고,
실제 자세 토픽(/cube_truth)과 같은 타입이라 비교 코드가 하나로 된다. PoseArray는 클래스를 담을 수 없다.
클래스마다 점수가 가장 높은 박스 하나만 쓴다(큐브는 색마다 하나).
"""

import copy
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from see2pick_perception import geometry as G
from sensor_msgs.msg import CameraInfo
import tf2_ros
from vision_msgs.msg import (Detection2DArray, Detection3D, Detection3DArray,
                             ObjectHypothesisWithPose)
from visualization_msgs.msg import Marker, MarkerArray

CUBE_SIZE = 0.03
RGB = {'red_cube': (0.9, 0.1, 0.1), 'green_cube': (0.1, 0.8, 0.1), 'blue_cube': (0.1, 0.2, 0.9)}


def localize(dets, K, T_world_cam, plane_z):
    """
    dets: [(class_id, score, (x0, y0, x1, y1))] → {class_id: (score, xyz(3,), (u, v))}.

    클래스마다 점수 최고 박스 하나. 평면과 만나지 않으면 뺀다.
    """
    fx, fy, cx, cy = G.intrinsics_from_K(K)
    best = {}
    for cls, score, box in dets:
        if cls not in best or score > best[cls][0]:
            best[cls] = (score, box)
    out = {}
    for cls, (score, (x0, y0, x1, y1)) in best.items():
        u, v = (x0 + x1) / 2.0, (y0 + y1) / 2.0
        p = G.pixel_to_plane(u, v, fx, fy, cx, cy, T_world_cam, plane_z)
        if p is not None:
            out[cls] = (score, p, (u, v))
    return out


class Localizer(Node):

    def __init__(self):
        super().__init__('localizer')
        self.declare_parameter('plane_z', CUBE_SIZE / 2.0)
        self.declare_parameter('world_frame', 'world')
        # timing_log: 콜백 처리 시간(monotonic)을 500건마다 로그(C++ localizer_cpp와 비교용, 기본 끔)
        self.declare_parameter('timing_log', False)
        # use_projection_matrix: 왜곡 보정(rectify)된 이미지의 검출을 받을 때 True.
        # rectify된 화소는 camera_info의 K가 아니라 P(새 카메라 행렬)로 투영된 것이다(image_proc 규약).
        self.declare_parameter('use_projection_matrix', False)
        self.use_p = bool(self.get_parameter('use_projection_matrix').value)
        self.timing = bool(self.get_parameter('timing_log').value)
        self.cb_us = []
        self.plane_z = float(self.get_parameter('plane_z').value)
        self.world = self.get_parameter('world_frame').value
        self.K = None
        self.T = None
        self.tf_buf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)
        self.pub = self.create_publisher(Detection3DArray, '/cube_estimates', 10)
        self.pub_mk = self.create_publisher(MarkerArray, '/cube_markers', 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.on_info, 10)
        self.create_subscription(Detection2DArray, '/detections', self.on_det, 10)

    def on_info(self, msg):
        if self.use_p:
            p = np.array(msg.p, dtype=float).reshape(3, 4)
            self.K = p[:, :3].ravel()
        else:
            self.K = np.array(msg.k, dtype=float)

    def camera_T(self, frame):
        if self.T is None or self.T[0] != frame:
            try:
                tf = self.tf_buf.lookup_transform(self.world, frame, Time())
            except tf2_ros.TransformException as e:
                self.get_logger().warn(f'TF {self.world}←{frame} 없음: {e}',
                                       throttle_duration_sec=5.0)
                return None
            t, q = tf.transform.translation, tf.transform.rotation
            self.T = (frame, G.make_T(G.quat_to_rot(q.x, q.y, q.z, q.w), [t.x, t.y, t.z]))
        return self.T[1]

    def on_det(self, msg):
        t0 = time.monotonic_ns()
        self._on_det(msg)
        if self.timing and self.K is not None and self.T is not None:
            self.cb_us.append((time.monotonic_ns() - t0) / 1e3)
            if len(self.cb_us) % 500 == 0:
                v = np.sort(self.cb_us)
                self.get_logger().info(
                    f'콜백 처리 시간 N={len(v)} 중앙값 {v[len(v) // 2]:.1f} us, '
                    f'p95 {v[int(0.95 * (len(v) - 1))]:.1f} us')

    def _on_det(self, msg):
        if self.K is None:
            return
        T = self.camera_T(msg.header.frame_id or 'camera_optical_frame')
        if T is None:
            return
        dets = []
        for d in msg.detections:
            if d.results:
                cx, cy = d.bbox.center.position.x, d.bbox.center.position.y
                w, h = d.bbox.size_x, d.bbox.size_y
                dets.append((d.results[0].hypothesis.class_id, d.results[0].hypothesis.score,
                             (cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2)))
        est = localize(dets, self.K, T, self.plane_z)
        out = Detection3DArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.world
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.append(clear)
        for i, (cls, (score, p, _)) in enumerate(sorted(est.items())):
            d = Detection3D()
            d.header = out.header
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id = cls
            h.hypothesis.score = float(score)
            h.pose.pose.position.x, h.pose.pose.position.y, h.pose.pose.position.z = map(
                float, p)
            h.pose.pose.orientation.w = 1.0
            d.results.append(h)
            d.bbox.center = copy.deepcopy(h.pose.pose)
            d.bbox.size.x = d.bbox.size.y = d.bbox.size.z = CUBE_SIZE
            out.detections.append(d)
            for k, typ in enumerate((Marker.CUBE, Marker.TEXT_VIEW_FACING)):
                m = Marker()
                m.header = out.header
                m.ns = 'cube_estimates'
                m.id = 2 * i + k
                m.type = typ
                m.pose = copy.deepcopy(h.pose.pose)  # 같은 객체를 쓰면 글자 높이 조정이 추정값을 바꾼다
                r, g, b = RGB.get(cls, (1.0, 1.0, 1.0))
                if typ == Marker.CUBE:
                    m.scale.x = m.scale.y = m.scale.z = CUBE_SIZE
                    m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 0.6
                else:
                    m.pose.position.z += 0.035
                    m.scale.z = 0.012
                    m.text = f'{cls.split("_")[0]}:x{p[0]:.3f},y{p[1]:.3f}'
                    m.color.r = m.color.g = m.color.b = m.color.a = 1.0
                markers.markers.append(m)
        self.pub.publish(out)
        self.pub_mk.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = Localizer()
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
