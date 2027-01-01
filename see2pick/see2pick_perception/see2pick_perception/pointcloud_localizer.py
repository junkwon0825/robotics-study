"""
pointcloud_localizer: RGB-D(깊이 + 색) → 점군 → world 좌표 큐브 위치. 처리부는 pointcloud.localize_cubes.

입력:  /camera_rgbd/depth_image (32FC1, m), /camera_rgbd/image (rgb8), /camera_rgbd/camera_info, TF
출력:  /cube_estimates_pc (vision_msgs/Detection3DArray, frame world, stamp = 깊이 stamp)
       class_id = 클래스, pose = 추정 중심. 기존 /cube_estimates(평면 가정 localizer)와 같은 형식.
launch: see2pick.launch.py use_rgbd:=true pointcloud_localizer:=true
"""

import math
import time

import message_filters
import numpy as np
import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from see2pick_perception import geometry as G
from see2pick_perception import pointcloud as PC
from see2pick_perception.image_conv import depth_to_numpy, to_bgr
from sensor_msgs.msg import CameraInfo, Image
import tf2_ros
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose


class PointcloudLocalizer(Node):

    def __init__(self):
        super().__init__('pointcloud_localizer')
        self.declare_parameter('world_frame', 'world')
        self.declare_parameter('leaf', PC.DEFAULTS['leaf'])
        self.declare_parameter('plane_thresh', PC.DEFAULTS['plane_thresh'])
        self.declare_parameter('cluster_tol', PC.DEFAULTS['cluster_tol'])
        self.declare_parameter('cube_size', PC.DEFAULTS['cube_size'])
        self.declare_parameter('top_method', PC.DEFAULTS['top_method'])
        # yaw: /cube_estimates_pc는 그대로 두고(자세 = 단위 쿼터니언), yaw를 넣은 같은 형식의 메시지를
        # 새 토픽 /cube_estimates_pc_yaw로 낸다. 'none'이면 내지 않는다.
        self.declare_parameter('yaw_method', 'minrect')
        self.world = self.get_parameter('world_frame').value
        self.K = None
        self.T = None
        self.tf_buf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)
        self.pub = self.create_publisher(Detection3DArray, '/cube_estimates_pc', 10)
        self.pub_yaw = self.create_publisher(Detection3DArray, '/cube_estimates_pc_yaw', 10)
        self.create_subscription(CameraInfo, '/camera_rgbd/camera_info', self.on_info, 10)
        sd = message_filters.Subscriber(self, Image, '/camera_rgbd/depth_image',
                                        qos_profile=qos_profile_sensor_data)
        sc = message_filters.Subscriber(self, Image, '/camera_rgbd/image',
                                        qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer([sd, sc], 5, 0.02)
        self.sync.registerCallback(self.on_rgbd)

    def on_info(self, msg):
        self.K = np.array(msg.k, dtype=float)

    def on_rgbd(self, depth_msg, color_msg):
        if self.K is None:
            return
        frame = depth_msg.header.frame_id or 'camera_optical_frame'
        if self.T is None:
            try:
                tf = self.tf_buf.lookup_transform(self.world, frame, Time())
            except tf2_ros.TransformException as e:
                self.get_logger().warn(f'TF 없음: {e}', throttle_duration_sec=5.0)
                return
            t, q = tf.transform.translation, tf.transform.rotation
            self.T = G.make_T(G.quat_to_rot(q.x, q.y, q.z, q.w), [t.x, t.y, t.z])
        t0 = time.monotonic()
        depth = depth_to_numpy(depth_msg)
        est, diag = PC.localize_cubes(
            depth, to_bgr(color_msg), self.K, self.T,
            leaf=float(self.get_parameter('leaf').value),
            plane_thresh=float(self.get_parameter('plane_thresh').value),
            cluster_tol=float(self.get_parameter('cluster_tol').value),
            cube_size=float(self.get_parameter('cube_size').value),
            top_method=str(self.get_parameter('top_method').value),
            keep_points=True)
        yaw_method = str(self.get_parameter('yaw_method').value)
        out = Detection3DArray()
        out.header.stamp = depth_msg.header.stamp
        out.header.frame_id = self.world
        for cls, p in sorted(est.items()):
            d = Detection3D()
            d.header = out.header
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id = cls
            h.hypothesis.score = 1.0
            pp = h.pose.pose
            pp.position.x, pp.position.y, pp.position.z = map(float, p)
            pp.orientation.w = 1.0
            d.results.append(h)
            d.bbox.center = pp
            d.bbox.size.x = d.bbox.size.y = d.bbox.size.z = float(
                self.get_parameter('cube_size').value)
            out.detections.append(d)
        if not rclpy.ok():   # launch 종료 중(context 무효)에는 발행하지 않는다
            return
        self.pub.publish(out)
        if yaw_method != 'none':
            oy = Detection3DArray()
            oy.header = out.header
            for d in out.detections:
                cls = d.results[0].hypothesis.class_id
                yaw = PC.estimate_yaw(diag.get(f'{cls}_top_pts'), yaw_method,
                                      float(self.get_parameter('cube_size').value))
                if yaw is None:
                    continue
                dy = Detection3D()
                dy.header = d.header
                h = ObjectHypothesisWithPose()
                h.hypothesis = d.results[0].hypothesis
                h.pose.pose.position = d.results[0].pose.pose.position
                h.pose.pose.orientation.z = math.sin(yaw / 2.0)
                h.pose.pose.orientation.w = math.cos(yaw / 2.0)
                dy.results.append(h)
                dy.bbox.center = h.pose.pose
                dy.bbox.size = d.bbox.size
                oy.detections.append(dy)
            self.pub_yaw.publish(oy)
        self.get_logger().info(f'{len(est)}개, {1e3 * (time.monotonic() - t0):.0f} ms, '
                               f'voxel {diag["n_voxel"]}', throttle_duration_sec=10.0)


def main(args=None):
    rclpy.init(args=args)
    node = PointcloudLocalizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
