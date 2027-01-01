"""검출 노드 공통: Detection2DArray 만들기, 박스 그리기, 지연 기록."""

import csv
import time

import cv2
import numpy as np

CLASS_NAMES = ['red_cube', 'green_cube', 'blue_cube']
CLASS_BGR = {'red_cube': (0, 0, 255), 'green_cube': (0, 200, 0), 'blue_cube': (255, 80, 0)}


def to_detection_array(header, dets):
    """
    dets: [(class_id, score, (xmin, ymin, xmax, ymax)), ...] → vision_msgs/Detection2DArray.

    header는 입력 이미지의 header를 그대로 쓴다(stamp = 입력 이미지 sim time).
    """
    from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
    out = Detection2DArray()
    out.header = header
    for cls, score, (x0, y0, x1, y1) in dets:
        d = Detection2D()
        d.header = header
        d.id = cls
        h = ObjectHypothesisWithPose()
        h.hypothesis.class_id = cls
        h.hypothesis.score = float(score)
        d.results.append(h)
        d.bbox.center.position.x = (x0 + x1) / 2.0
        d.bbox.center.position.y = (y0 + y1) / 2.0
        d.bbox.size_x = float(x1 - x0)
        d.bbox.size_y = float(y1 - y0)
        out.detections.append(d)
    return out


def from_detection_array(msg):
    """Detection2DArray → [(class_id, score, (xmin, ymin, xmax, ymax)), ...]."""
    dets = []
    for d in msg.detections:
        if not d.results:
            continue
        h = d.results[0].hypothesis
        cx, cy = d.bbox.center.position.x, d.bbox.center.position.y
        w, hh = d.bbox.size_x, d.bbox.size_y
        dets.append((h.class_id, h.score, (cx - w / 2, cy - hh / 2, cx + w / 2, cy + hh / 2)))
    return dets


def draw_detections(bgr, dets, label_prefix=''):
    img = bgr.copy()
    for cls, score, (x0, y0, x1, y1) in dets:
        color = CLASS_BGR.get(cls, (255, 255, 255))
        cv2.rectangle(img, (int(round(x0)), int(round(y0))), (int(round(x1)), int(round(y1))),
                      color, 2)
        cv2.putText(img, f'{label_prefix}{cls} {score:.2f}', (int(x0), max(12, int(y0) - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, color, 1, cv2.LINE_AA)
    return img


class LatencyRecorder:
    """
    이미지 수신 → /detections 발행까지 wall 시간(time.monotonic_ns) 기록.

    sim time(헤더 stamp)과 섞지 않는다. 처음 `warmup`개 프레임은 통계에서 뺀다.
    """

    def __init__(self, csv_path='', warmup=0, logger=None, report_every=200):
        self.samples_ms = []
        self.n = 0
        self.warmup = warmup
        self.logger = logger
        self.report_every = report_every
        self.f = None
        if csv_path:
            self.f = open(csv_path, 'w', newline='')
            self.w = csv.writer(self.f)
            self.w.writerow(['frame', 'stamp_sec', 'latency_ms', 'warm'])

    def add(self, t0_ns, t1_ns, stamp):
        ms = (t1_ns - t0_ns) / 1e6
        warm = self.n >= self.warmup
        if warm:
            self.samples_ms.append(ms)
        if self.f:
            self.w.writerow([self.n, f'{stamp.sec + stamp.nanosec * 1e-9:.3f}', f'{ms:.3f}',
                             int(warm)])
            self.f.flush()
        self.n += 1
        if self.logger and self.samples_ms and len(self.samples_ms) % self.report_every == 0:
            a = np.array(self.samples_ms)
            self.logger.info(f'latency warm N={a.size} median={np.median(a):.2f} ms '
                             f'p95={np.percentile(a, 95):.2f} ms')

    def close(self):
        if self.f:
            self.f.close()


def now_ns():
    return time.monotonic_ns()
