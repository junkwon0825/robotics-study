"""
sampler: seed마다 큐브를 다시 배치하고(gz set_pose) 평가 또는 데이터셋 저장을 한다.

Gazebo를 seed마다 다시 띄우지 않는다. 월드는 한 번 띄우고 큐브 3개만 옮긴다.
배치는 see2pick_bringup.scene.sample_layout(seed, r_max)과 같다(launch와 같은 함수,
r_max 파라미터 기본 scene.R_MAX).

모드
- eval:     /detections (stamp가 배치 완료 뒤인 첫 메시지)를 받아, 큐브 실제 자세를
            camera_info + TF로 투영한 박스(8개 꼭짓점)와 비교 → CSV
- dataset:  /camera/image 한 장 + YOLO 라벨(투영 박스, 색 검출 결과는 쓰지 않음) 저장
- localize: /cube_estimates (localizer 출력)와 실제 위치 비교 → CSV (5단계)

사용 예
  ros2 run see2pick_perception sampler --ros-args -p mode:=eval -p seeds:="1:21" \
      -p out:=docs/data/stage4/color_eval_seed1-20.csv
"""

import csv
import json
import math
import os
import threading
import time

import cv2
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node as GzNode
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from see2pick_bringup import scene
from see2pick_perception import geometry as G
from see2pick_perception.detection_utils import CLASS_NAMES, from_detection_array
from see2pick_perception.image_conv import to_bgr
from sensor_msgs.msg import CameraInfo, Image
import tf2_ros
from vision_msgs.msg import Detection2DArray, Detection3DArray


def stamp_sec(st):
    return st.sec + st.nanosec * 1e-9


def tf_to_T(tf):
    t, q = tf.transform.translation, tf.transform.rotation
    return G.make_T(G.quat_to_rot(q.x, q.y, q.z, q.w), [t.x, t.y, t.z])


def parse_seeds(s):
    """'1:21' → range(1, 21), '5,7,9' → [5, 7, 9]."""
    s = str(s)
    if ':' in s:
        a, b = s.split(':')
        return list(range(int(a), int(b)))
    return [int(x) for x in s.split(',') if x]


class Sampler(Node):

    def __init__(self):
        super().__init__('sampler')
        self.declare_parameter('mode', 'eval')
        self.declare_parameter('seeds', '1:21')
        self.declare_parameter('out', '')          # eval/localize: CSV 경로, dataset: 디렉터리
        self.declare_parameter('settle', 0.5)      # 배치 후 기다릴 sim 시간 [s]
        self.declare_parameter('timeout', 10.0)    # wall [s]
        self.declare_parameter('world', scene.WORLD_NAME)
        self.declare_parameter('save_vis', '')     # eval: 처음 몇 장 시각화를 저장할 디렉터리
        self.declare_parameter('n_vis', 0)
        self.declare_parameter('r_max', scene.R_MAX)  # 배치 반경 상한 (cubes_v1 재현: 0.24)
        self.mode = self.get_parameter('mode').value
        self.world = self.get_parameter('world').value

        self.lock = threading.Lock()
        self.truth = {}          # name -> (x,y,z,qx,qy,qz,qw)
        self.sim_now = 0.0
        self.cam_info = None
        self.last_img = None
        self.last_det = None
        self.last_est = None
        self.vis_img = {}        # stamp -> Image (eval 시각화용, 최근 몇 장)

        self.gz = GzNode()
        self.gz.subscribe(Pose_V, f'/world/{self.world}/pose/info', self._on_pose_v)
        self.gz.subscribe(WorldStatistics, f'/world/{self.world}/stats', self._on_stats)

        self.tf_buf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)
        self.create_subscription(CameraInfo, '/camera/camera_info', self._on_info, 10)
        self.create_subscription(Image, '/camera/image', self._on_img, qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, '/detections', self._on_det, 10)
        self.create_subscription(Detection3DArray, '/cube_estimates', self._on_est, 10)

    # ---------------- 콜백 ----------------
    def _on_pose_v(self, msg):
        found = {}
        for p in msg.pose:
            if p.name in scene.CUBE_NAMES:
                found[p.name] = (p.position.x, p.position.y, p.position.z, p.orientation.x,
                                 p.orientation.y, p.orientation.z, p.orientation.w)
        with self.lock:
            self.truth.update(found)

    def _on_stats(self, msg):
        with self.lock:
            self.sim_now = msg.sim_time.sec + msg.sim_time.nsec * 1e-9

    def _on_info(self, msg):
        self.cam_info = msg

    def _on_img(self, msg):
        with self.lock:
            self.last_img = msg
            if self.mode == 'eval' and int(self.get_parameter('n_vis').value) > 0:
                self.vis_img[stamp_sec(msg.header.stamp)] = msg
                if len(self.vis_img) > 30:
                    self.vis_img.pop(min(self.vis_img))

    def _on_det(self, msg):
        with self.lock:
            self.last_det = msg

    def _on_est(self, msg):
        with self.lock:
            self.last_est = msg

    # ---------------- 도구 ----------------
    def set_cube_poses(self, poses):
        """poses: {이름: (x, y, z, yaw)} → set_pose_vector 한 번으로 옮긴다. 실패하면 재시도."""
        req = Pose_V()
        for name, (x, y, z, yaw) in poses.items():
            p = req.pose.add()
            p.name = name
            p.position.x, p.position.y, p.position.z = x, y, z
            p.orientation.z = math.sin(yaw / 2)
            p.orientation.w = math.cos(yaw / 2)
        for _ in range(10):
            ok, rep = self.gz.request(f'/world/{self.world}/set_pose_vector', req, Pose_V,
                                      Boolean, 3000)
            if ok and rep.data:
                return True
            time.sleep(0.3)
        return False

    def wait_for(self, pred, timeout):
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            with self.lock:
                r = pred()
            if r:
                return r
            time.sleep(0.01)
        return None

    def camera_T(self):
        tf = self.tf_buf.lookup_transform('world', 'camera_optical_frame', Time(),
                                          timeout=rclpy.duration.Duration(seconds=5.0))
        return tf_to_T(tf)

    def place(self, seed):
        """Seed 배치로 큐브를 옮기고 정착을 기다린다. 반환: (layout, 배치 완료 sim 시각)."""
        layout = scene.sample_layout(seed, r_max=float(self.get_parameter('r_max').value))
        # 새 위치가 다른 큐브의 이전 위치와 겹쳐 밀리지 않도록, 먼저 모두 시야 밖으로 뺀다
        away = {n: (1.0 + 0.1 * k, 1.0, scene.CUBE_SIZE / 2, 0.0) for k, n in enumerate(layout)}
        if not (self.set_cube_poses(away) and self.set_cube_poses(layout)):
            raise RuntimeError(f'seed {seed}: set_pose_vector 실패')
        to = float(self.get_parameter('timeout').value)

        def arrived():
            if not all(n in self.truth for n in layout):
                return None
            err = max(math.hypot(self.truth[n][0] - p[0], self.truth[n][1] - p[1])
                      for n, p in layout.items())
            return self.sim_now if err < 0.002 else None
        t_set = self.wait_for(arrived, to)
        if t_set is None:
            raise RuntimeError(f'seed {seed}: 큐브가 목표 위치에 오지 않음')
        settle = float(self.get_parameter('settle').value)
        if self.wait_for(lambda: self.sim_now >= t_set + settle, to) is None:
            raise RuntimeError('sim 시간이 흐르지 않음')
        return layout, t_set + settle

    def truth_boxes(self, T_wo):
        fx, fy, cx, cy = G.intrinsics_from_K(self.cam_info.k)
        W, H = self.cam_info.width, self.cam_info.height
        with self.lock:
            truth = dict(self.truth)
        boxes = {}
        for n in scene.CUBE_NAMES:
            x, y, z, qx, qy, qz, qw = truth[n]
            corners = G.cube_corners((x, y, z), (qx, qy, qz, qw), scene.CUBE_SIZE)
            uv, Z = G.project_points(corners, T_wo, fx, fy, cx, cy)
            boxes[n] = (G.bbox_of_points(uv, W, H), truth[n], bool((Z > 0).all()))
        return boxes

    # ---------------- 모드 ----------------
    def run(self):
        seeds = parse_seeds(self.get_parameter('seeds').value)
        out = os.path.expanduser(self.get_parameter('out').value)
        if self.wait_for(lambda: self.cam_info is not None and self.truth and self.sim_now > 0,
                         30.0) is None:
            raise RuntimeError('camera_info / pose / stats 수신 없음 (시뮬레이션이 떠 있나?)')
        T_wo = self.camera_T()
        # TF 축 규약 점검: SDF 카메라 기본 자세로 계산한 T와 비교
        c = scene.CAMERA_DEFAULTS
        T_sdf = G.camera_T_world_optical(c['cam_x'], c['cam_y'], c['cam_z'], c['cam_roll'],
                                         c['cam_pitch'], c['cam_yaw'])
        self.get_logger().info(f'TF world←camera_optical_frame vs SDF 기본값 계산: '
                               f'max|ΔT| = {np.abs(T_wo - T_sdf).max():.2e}')
        getattr(self, f'run_{self.mode}')(seeds, out, T_wo)

    def run_eval(self, seeds, out, T_wo):
        os.makedirs(os.path.dirname(out) or '.', exist_ok=True)
        vis_dir = self.get_parameter('save_vis').value
        n_vis = int(self.get_parameter('n_vis').value)
        f = open(out, 'w', newline='')
        w = csv.writer(f)
        w.writerow(['seed', 'cls', 'tx', 'ty', 'tz', 'gt_x0', 'gt_y0', 'gt_x1', 'gt_y1',
                    'det', 'score', 'x0', 'y0', 'x1', 'y1', 'iou', 'det_stamp', 'n_det_total'])
        to = float(self.get_parameter('timeout').value)
        for i, seed in enumerate(seeds):
            layout, t_ready = self.place(seed)
            det = self.wait_for(lambda: self.last_det if (
                self.last_det is not None and
                stamp_sec(self.last_det.header.stamp) >= t_ready) else None, to)
            if det is None:
                self.get_logger().error(f'seed {seed}: /detections 없음')
                continue
            dets = from_detection_array(det)
            boxes = self.truth_boxes(T_wo)
            by_cls = {}
            for cls, score, box in dets:
                if cls not in by_cls or score > by_cls[cls][0]:
                    by_cls[cls] = (score, box)
            for n in scene.CUBE_NAMES:
                gt, tr, _ = boxes[n]
                row = [seed, n, f'{tr[0]:.5f}', f'{tr[1]:.5f}', f'{tr[2]:.5f}',
                       *[f'{v:.2f}' for v in gt]]
                if n in by_cls:
                    score, box = by_cls[n]
                    row += [1, f'{score:.3f}', *[f'{v:.2f}' for v in box],
                            f'{G.iou(gt, box):.4f}']
                else:
                    row += [0, '', '', '', '', '', '']
                row += [f'{stamp_sec(det.header.stamp):.3f}', len(dets)]
                w.writerow(row)
            f.flush()
            if vis_dir and i < n_vis:
                self._save_vis(vis_dir, seed, det, dets, boxes)
            self.get_logger().info(f'[{i + 1}/{len(seeds)}] seed {seed}: 검출 '
                                   f'{sorted(by_cls)}')
        f.close()

    def _save_vis(self, vis_dir, seed, det, dets, boxes):
        from see2pick_perception.detection_utils import draw_detections
        os.makedirs(vis_dir, exist_ok=True)
        with self.lock:
            img = self.vis_img.get(stamp_sec(det.header.stamp))
        if img is None:
            return
        bgr = draw_detections(to_bgr(img), dets)
        for n, (gt, _, _) in boxes.items():
            cv2.rectangle(bgr, (int(gt[0]), int(gt[1])), (int(gt[2]), int(gt[3])),
                          (255, 255, 255), 1)
        cv2.imwrite(os.path.join(vis_dir, f'eval_seed{seed}.png'), bgr)

    def run_dataset(self, seeds, out, T_wo):
        img_dir = os.path.join(out, 'images')
        lbl_dir = os.path.join(out, 'labels')
        os.makedirs(img_dir, exist_ok=True)
        os.makedirs(lbl_dir, exist_ok=True)
        meta = open(os.path.join(out, 'meta.csv'), 'a', newline='')
        mw = csv.writer(meta)
        if meta.tell() == 0:
            mw.writerow(['seed', 'image', 'stamp', 'cls', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw',
                         'x0', 'y0', 'x1', 'y1'])
        to = float(self.get_parameter('timeout').value)
        t0 = time.monotonic()
        for i, seed in enumerate(seeds):
            layout, t_ready = self.place(seed)
            img = self.wait_for(lambda: self.last_img if (
                self.last_img is not None and
                stamp_sec(self.last_img.header.stamp) >= t_ready) else None, to)
            if img is None:
                self.get_logger().error(f'seed {seed}: 이미지 없음')
                continue
            boxes = self.truth_boxes(T_wo)
            name = f'seed{seed:05d}'
            cv2.imwrite(os.path.join(img_dir, name + '.png'), to_bgr(img))
            W, H = img.width, img.height
            lines = []
            for n in scene.CUBE_NAMES:
                (x0, y0, x1, y1), tr, front = boxes[n]
                if not front or x1 - x0 < 2 or y1 - y0 < 2:
                    continue
                k = CLASS_NAMES.index(n)
                lines.append(f'{k} {(x0 + x1) / 2 / W:.6f} {(y0 + y1) / 2 / H:.6f} '
                             f'{(x1 - x0) / W:.6f} {(y1 - y0) / H:.6f}')
                mw.writerow([seed, name + '.png', f'{stamp_sec(img.header.stamp):.3f}', n,
                             *[f'{v:.6f}' for v in tr], *[f'{v:.2f}' for v in (x0, y0, x1, y1)]])
            with open(os.path.join(lbl_dir, name + '.txt'), 'w') as lf:
                lf.write('\n'.join(lines) + '\n')
            meta.flush()
            if (i + 1) % 50 == 0:
                el = time.monotonic() - t0
                self.get_logger().info(f'{i + 1}/{len(seeds)} 저장, {el:.0f} s 경과')
        meta.close()
        with open(os.path.join(out, f'gen_{seeds[0]}_{seeds[-1]}.json'), 'w') as jf:
            json.dump({'seeds': [seeds[0], seeds[-1]], 'n': len(seeds),
                       'wall_s': round(time.monotonic() - t0, 1)}, jf)

    def run_localize(self, seeds, out, T_wo):
        os.makedirs(os.path.dirname(out) or '.', exist_ok=True)
        f = open(out, 'w', newline='')
        w = csv.writer(f)
        w.writerow(['seed', 'cls', 'tx', 'ty', 'tz', 'found', 'ex', 'ey', 'ez', 'err_xy_mm',
                    'u', 'v', 'est_stamp'])
        to = float(self.get_parameter('timeout').value)
        fx, fy, cx, cy = G.intrinsics_from_K(self.cam_info.k)
        for i, seed in enumerate(seeds):
            layout, t_ready = self.place(seed)
            est = self.wait_for(lambda: self.last_est if (
                self.last_est is not None and
                stamp_sec(self.last_est.header.stamp) >= t_ready) else None, to)
            if est is None:
                self.get_logger().error(f'seed {seed}: /cube_estimates 없음')
                continue
            with self.lock:
                truth = dict(self.truth)
            got = {}
            for d in est.detections:
                if d.results:
                    got[d.results[0].hypothesis.class_id] = d
            for n in scene.CUBE_NAMES:
                tx, ty, tz = truth[n][:3]
                # u, v = 실제 큐브 중심의 투영 픽셀(검출 박스 중심이 아님). 위치별 오차 분석용.
                uv, _ = G.project_points([[tx, ty, tz]], T_wo, fx, fy, cx, cy)
                u, v = uv[0]
                row = [seed, n, f'{tx:.5f}', f'{ty:.5f}', f'{tz:.5f}']
                if n in got:
                    p = got[n].results[0].pose.pose.position
                    e = math.hypot(p.x - tx, p.y - ty) * 1000
                    row += [1, f'{p.x:.5f}', f'{p.y:.5f}', f'{p.z:.5f}', f'{e:.2f}']
                else:
                    row += [0, '', '', '', '']
                row += [f'{u:.1f}', f'{v:.1f}', f'{stamp_sec(est.header.stamp):.3f}']
                w.writerow(row)
            f.flush()
            self.get_logger().info(f'[{i + 1}/{len(seeds)}] seed {seed}: {sorted(got)}')
        f.close()


def main(args=None):
    rclpy.init(args=args)
    node = Sampler()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    rc = 0
    try:
        node.run()
    except Exception as e:  # noqa: BLE001  실패 원인을 로그로 남기고 종료 코드로 알린다
        node.get_logger().error(f'실패: {e}')
        rc = 1
    finally:
        ex.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(rc)


if __name__ == '__main__':
    main()
