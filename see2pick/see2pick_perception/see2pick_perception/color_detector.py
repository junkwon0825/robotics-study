"""
color_detector: HSV 색 임계값으로 빨강·초록·파랑 큐브를 찾는다.

입력:  /camera/image (sensor_msgs/Image)
출력:  /detections (vision_msgs/Detection2DArray; class_id = red_cube | green_cube | blue_cube)
       /detections/image (sensor_msgs/Image, 박스를 그린 bgr8)
헤더:  입력 이미지 header(stamp = sim time)를 그대로 쓴다.
지연:  콜백 시작 → /detections 발행 직후까지 time.monotonic_ns (wall). latency_csv로 저장 가능.
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from see2pick_perception import detection_utils as du
from see2pick_perception.image_conv import numpy_to_image, to_bgr
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray

# OpenCV HSV: H 0~179, S/V 0~255. 빨강은 H가 0 근처와 179 근처 두 구간.
HSV_RANGES = {
    'red_cube': [((0, 120, 50), (8, 255, 255)), ((172, 120, 50), (179, 255, 255))],
    'green_cube': [((40, 120, 50), (85, 255, 255))],
    'blue_cube': [((100, 120, 50), (130, 255, 255))],
}


def detect_colors(bgr, min_area=20.0):
    """
    BGR 이미지 → [(class_id, score, (xmin, ymin, xmax, ymax)), ...]. 색마다 가장 큰 덩어리 1개.

    score = 덩어리 면적 / 외접 박스 면적 (0~1, 사각형에 가까울수록 1).
    """
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    dets = []
    for cls, ranges in HSV_RANGES.items():
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in ranges:
            mask |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            continue
        c = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(c)
        if area < min_area:
            continue
        x, y, w, h = cv2.boundingRect(c)
        score = float(min(1.0, area / float(w * h)))
        dets.append((cls, score, (float(x), float(y), float(x + w), float(y + h))))
    return dets


class ColorDetector(Node):

    def __init__(self):
        super().__init__('color_detector')
        self.declare_parameter('image_topic', '/camera/image')
        self.declare_parameter('min_area', 20.0)
        self.declare_parameter('publish_image', True)
        self.declare_parameter('latency_csv', '')
        self.min_area = float(self.get_parameter('min_area').value)
        self.pub_img = bool(self.get_parameter('publish_image').value)
        self.pub = self.create_publisher(Detection2DArray, '/detections', 10)
        self.pub_vis = self.create_publisher(Image, '/detections/image', 10)
        self.lat = du.LatencyRecorder(self.get_parameter('latency_csv').value, warmup=1,
                                      logger=self.get_logger())
        self.first = True
        self.create_subscription(Image, self.get_parameter('image_topic').value, self.on_image,
                                 qos_profile_sensor_data)
        self.get_logger().info('color_detector 시작')

    def on_image(self, msg):
        t0 = du.now_ns()
        bgr = to_bgr(msg)
        dets = detect_colors(bgr, self.min_area)
        self.pub.publish(du.to_detection_array(msg.header, dets))
        t1 = du.now_ns()
        if self.first:
            self.get_logger().info(f'첫 프레임 처리 {(t1 - t0) / 1e6:.2f} ms (cold)')
            self.first = False
        self.lat.add(t0, t1, msg.header.stamp)
        if self.pub_img:
            vis = du.draw_detections(bgr, dets)
            self.pub_vis.publish(numpy_to_image(vis, 'bgr8', msg.header))


def main(args=None):
    rclpy.init(args=args)
    node = ColorDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.lat.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
