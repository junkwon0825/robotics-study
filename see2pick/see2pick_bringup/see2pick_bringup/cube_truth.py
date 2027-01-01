"""
cube_truth: Gazebo의 큐브 실제 자세를 ROS 토픽 /cube_truth 로 내보낸다.

- 입력: gz-transport 토픽 /world/<world>/pose/info (gz.msgs.Pose_V, SceneBroadcaster가 발행)
  ROS 브리지를 거치지 않고 gz-transport Python 바인딩으로 직접 구독한다(이름 정보를 그대로 쓰기 위해).
- 출력: /cube_truth (vision_msgs/Detection3DArray, frame world)
  results[0].hypothesis.class_id = 큐브 이름, results[0].pose.pose = 실제 자세, bbox.size = 큐브 크기
  - localizer 출력과 같은 타입이라 비교 스크립트가 같은 코드로 읽는다.
- 선택: csv_path 파라미터를 주면 받은 자세를 CSV로 남긴다.
"""

import copy
import csv
import threading

from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
import rclpy
from rclpy.node import Node
from see2pick_bringup import scene
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose


class CubeTruth(Node):

    def __init__(self):
        super().__init__('cube_truth')
        self.declare_parameter('world', scene.WORLD_NAME)
        self.declare_parameter('rate', 10.0)
        self.declare_parameter('csv_path', '')
        world = self.get_parameter('world').value
        self.names = set(scene.CUBE_NAMES)
        self.lock = threading.Lock()
        self.latest = {}       # name -> (x, y, z, qx, qy, qz, qw)
        self.pub = self.create_publisher(Detection3DArray, '/cube_truth', 10)
        csv_path = self.get_parameter('csv_path').value
        self.csv = None
        if csv_path:
            self.csv_file = open(csv_path, 'w', newline='')
            self.csv = csv.writer(self.csv_file)
            self.csv.writerow(['sim_time', 'name', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'])
        self.gz = GzNode()
        topic = f'/world/{world}/pose/info'
        if not self.gz.subscribe(Pose_V, topic, self._on_pose_v):
            raise RuntimeError(f'gz subscribe 실패: {topic}')
        self.create_timer(1.0 / float(self.get_parameter('rate').value), self._publish)
        self.get_logger().info(f'구독: {topic} → /cube_truth')

    def _on_pose_v(self, msg):
        found = {}
        for p in msg.pose:
            if p.name in self.names:
                found[p.name] = (p.position.x, p.position.y, p.position.z,
                                 p.orientation.x, p.orientation.y, p.orientation.z,
                                 p.orientation.w)
        if found:
            with self.lock:
                self.latest.update(found)

    def _publish(self):
        with self.lock:
            latest = dict(self.latest)
        if not latest:
            return
        out = Detection3DArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'world'
        t = out.header.stamp.sec + out.header.stamp.nanosec * 1e-9
        for name in scene.CUBE_NAMES:
            if name not in latest:
                continue
            x, y, z, qx, qy, qz, qw = latest[name]
            d = Detection3D()
            d.header = out.header
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id = name
            h.hypothesis.score = 1.0
            h.pose.pose.position.x, h.pose.pose.position.y, h.pose.pose.position.z = x, y, z
            o = h.pose.pose.orientation
            o.x, o.y, o.z, o.w = qx, qy, qz, qw
            d.results.append(h)
            d.bbox.center = copy.deepcopy(h.pose.pose)
            d.bbox.size.x = d.bbox.size.y = d.bbox.size.z = scene.CUBE_SIZE
            out.detections.append(d)
            if self.csv:
                self.csv.writerow([f'{t:.3f}', name, x, y, z, qx, qy, qz, qw])
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CubeTruth()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.csv:
            node.csv_file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
