"""
yolo_detector: Ultralytics YOLO로 큐브를 찾는다. color_detector와 입출력이 같다.

입력:  /camera/image (sensor_msgs/Image)
출력:  /detections (vision_msgs/Detection2DArray; class_id = red_cube | green_cube | blue_cube)
       /detections/image (박스를 그린 bgr8)
헤더:  입력 이미지 header(stamp = sim time)를 그대로 쓴다.

- 시작할 때 빈 이미지로 warm-up 추론 2회. 첫 추론(cold) 시간은 로그와 `<latency_csv>.cold.txt`에 따로 남긴다.
- 지연: 콜백 시작 → /detections 발행 직후 time.monotonic_ns(wall). warm-up 뒤 프레임만 통계에 쓴다.
- 이 노드는 venv(~/venvs/see2pick, PyTorch CUDA + Ultralytics) Python으로 실행해야 한다.
  venv를 켠 상태에서 `python -m colcon build`로 빌드하면 실행 스크립트 shebang이 venv Python이 된다.
"""

import os

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from see2pick_perception import detection_utils as du
from see2pick_perception.image_conv import numpy_to_image, to_bgr
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray


def yolo_predict(model, bgr, conf=0.25, imgsz=640, device=None):
    """YOLO 추론 → [(class_id, score, (xmin, ymin, xmax, ymax)), ...] (NMS 후 전부)."""
    res = model.predict(bgr, imgsz=imgsz, conf=conf, verbose=False, device=device)[0]
    names = res.names
    out = []
    if res.boxes is None:
        return out
    xyxy = res.boxes.xyxy.cpu().numpy()
    cls = res.boxes.cls.cpu().numpy().astype(int)
    sc = res.boxes.conf.cpu().numpy()
    for b, c, s in zip(xyxy, cls, sc):
        out.append((names[int(c)], float(s), tuple(float(v) for v in b)))
    return out


class YoloDetector(Node):

    def __init__(self):
        super().__init__('yolo_detector')
        self.declare_parameter('image_topic', '/camera/image')
        self.declare_parameter('weights', os.path.expanduser(
            '~/see2pick_data/runs/yolo_cubes/weights/best.pt'))
        self.declare_parameter('conf', 0.25)
        self.declare_parameter('imgsz', 640)
        self.declare_parameter('device', '0')
        self.declare_parameter('warmup', 2)
        self.declare_parameter('publish_image', True)
        self.declare_parameter('latency_csv', '')
        from ultralytics import YOLO  # venv에만 있는 패키지라 노드 안에서 import
        w = self.get_parameter('weights').value
        self.conf = float(self.get_parameter('conf').value)
        self.imgsz = int(self.get_parameter('imgsz').value)
        self.device = self.get_parameter('device').value
        import torch
        if str(self.device) != 'cpu' and not torch.cuda.is_available():
            # Docker 이미지(CPU PyTorch)·GPU 없는 PC: CUDA가 없으면 CPU로 돌린다
            self.get_logger().warn(f"CUDA 없음: device '{self.device}' 대신 'cpu'로 추론한다")
            self.device = 'cpu'
        self.pub_img = bool(self.get_parameter('publish_image').value)
        self.model = YOLO(w)
        # --- warm-up: 첫 추론은 CUDA 초기화·커널 준비 때문에 매우 느리다 ---
        dummy = np.zeros((480, 640, 3), np.uint8)
        cold = []
        for _ in range(int(self.get_parameter('warmup').value)):
            t0 = du.now_ns()
            yolo_predict(self.model, dummy, self.conf, self.imgsz, self.device)
            cold.append((du.now_ns() - t0) / 1e6)
        self.get_logger().info('warm-up 추론(ms): ' + ', '.join(f'{v:.1f}' for v in cold) +
                               f'  (첫 값 = cold, weights={w})')
        lat_csv = self.get_parameter('latency_csv').value
        if lat_csv:
            with open(lat_csv + '.cold.txt', 'w') as f:
                f.write('warmup_ms,' + ','.join(f'{v:.3f}' for v in cold) + '\n')
        self.lat = du.LatencyRecorder(lat_csv, warmup=0, logger=self.get_logger())
        self.pub = self.create_publisher(Detection2DArray, '/detections', 10)
        self.pub_vis = self.create_publisher(Image, '/detections/image', 10)
        self.create_subscription(Image, self.get_parameter('image_topic').value, self.on_image,
                                 qos_profile_sensor_data)

    def on_image(self, msg):
        t0 = du.now_ns()
        bgr = to_bgr(msg)
        dets = yolo_predict(self.model, bgr, self.conf, self.imgsz, self.device)
        self.pub.publish(du.to_detection_array(msg.header, dets))
        t1 = du.now_ns()
        self.lat.add(t0, t1, msg.header.stamp)
        if self.pub_img:
            vis = du.draw_detections(bgr, dets, 'Y:')
            self.pub_vis.publish(numpy_to_image(vis, 'bgr8', msg.header))


def main(args=None):
    rclpy.init(args=args)
    node = YoloDetector()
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
