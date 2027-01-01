"""
rgbd_capture: seed 배치(받침 높이 선택)로 큐브를 옮기고 RGB-D 한 프레임과 참값을 npz로 저장한다.

see2pick.launch.py use_rgbd:=true (받침을 쓰면 pedestals:=true)로 띄운 뒤 실행한다.
Gazebo는 다시 띄우지 않고 gz set_pose_vector로 큐브·받침만 옮긴다(sampler와 같은 방식).
같은 seed는 scene.sample_layout(seed)과 같은 xy·yaw다. 받침 높이 h > 0이면 세 큐브 모두 같은 높이
받침(pedestal_{h}mm_i) 위(z = h + 한 변/2)에 올린다.

저장(프레임마다 한 파일): color(rgbd, bgr), depth(32FC1 m), K_rgbd, K_cam(/camera), cam_bgr(/camera/image),
T_wo(world ← camera_optical_frame), truth(이름 → x y z qx qy qz qw), seed, ped_h, stamps.
points=1이면 /camera_rgbd/points, /points_dip(depth_image_proc) 첫 프레임 xyz도 저장.

예:
  python3 rgbd_capture.py --seeds 6000:6012 --ped 0 --out /tmp/cap
"""

import argparse
import math
import os
import threading
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node as GzNode
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from see2pick_bringup import scene
from see2pick_perception import geometry as G
from see2pick_perception.image_conv import depth_to_numpy, to_bgr
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
import tf2_ros


def st(s):
    return s.sec + s.nanosec * 1e-9


class Cap(Node):

    def __init__(self):
        super().__init__('rgbd_capture')
        self.yaw_random = False
        self.lock = threading.Lock()
        self.truth, self.sim_now, self.last = {}, 0.0, {}
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, f'/world/{scene.WORLD_NAME}/pose/info', self._pose)
        self.gz.subscribe(WorldStatistics, f'/world/{scene.WORLD_NAME}/stats', self._stats)
        self.tf_buf = tf2_ros.Buffer()
        self.tf_l = tf2_ros.TransformListener(self.tf_buf, self)
        for key, typ, topic in [('color', Image, '/camera_rgbd/image'),
                                ('depth', Image, '/camera_rgbd/depth_image'),
                                ('cam', Image, '/camera/image'),
                                ('info_rgbd', CameraInfo, '/camera_rgbd/camera_info'),
                                ('info_cam', CameraInfo, '/camera/camera_info'),
                                ('points', PointCloud2, '/camera_rgbd/points'),
                                ('points_dip', PointCloud2, '/points_dip')]:
            self.create_subscription(typ, topic, self._mk(key), qos_profile_sensor_data)

    def _mk(self, key):
        def cb(msg):
            with self.lock:
                self.last[key] = msg
        return cb

    def _pose(self, msg):
        with self.lock:
            for p in msg.pose:
                self.truth[p.name] = (p.position.x, p.position.y, p.position.z, p.orientation.x,
                                      p.orientation.y, p.orientation.z, p.orientation.w)

    def _stats(self, msg):
        with self.lock:
            self.sim_now = msg.sim_time.sec + msg.sim_time.nsec * 1e-9

    def set_poses(self, poses):
        req = Pose_V()
        for name, (x, y, z, yaw) in poses.items():
            p = req.pose.add()
            p.name = name
            p.position.x, p.position.y, p.position.z = x, y, z
            p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        for _ in range(10):
            ok, rep = self.gz.request(f'/world/{scene.WORLD_NAME}/set_pose_vector', req, Pose_V,
                                      Boolean, 3000)
            if ok and rep.data:
                return True
            time.sleep(0.3)
        return False

    def wait(self, pred, to=15.0):
        t_end = time.monotonic() + to
        while time.monotonic() < t_end:
            with self.lock:
                r = pred()
            if r:
                return r
            time.sleep(0.01)
        return None

    def place(self, seed, ped_h, settle=0.5):
        s = scene.CUBE_SIZE
        lay = scene.sample_layout(seed)
        away = {n: (1.0 + 0.1 * k, 1.0, s / 2, 0.0) for k, n in enumerate(lay)}
        peds = {}
        for k, (n, h) in enumerate(scene.PEDESTALS.items()):
            peds[n] = (scene.PEDESTAL_PARK_X, 0.3 * k, h / 2, 0.0)
        target = {}
        yaws = np.random.default_rng(100000 + seed).uniform(0.0, math.pi / 2, len(lay))
        for i, (n, (x, y, _, yaw)) in enumerate(lay.items()):
            if self.yaw_random:   # D3: yaw를 [0, 90°) 균등으로 (seed 고정)
                yaw = float(yaws[i])
            if ped_h > 0:
                pn = f'pedestal_{int(round(ped_h * 1000))}mm_{i}'
                peds[pn] = (x, y, ped_h / 2, 0.0)
            target[n] = (x, y, ped_h + s / 2, yaw)
        if not self.set_poses(away):
            raise RuntimeError('set_pose 실패(away)')
        if ped_h > 0 or any(n in self.truth for n in scene.PEDESTALS):
            if not self.set_poses(peds):
                raise RuntimeError('set_pose 실패(받침)')
        if not self.set_poses(target):
            raise RuntimeError('set_pose 실패(큐브)')

        def arrived():
            if not all(n in self.truth for n in target):
                return None
            e = max(math.dist(self.truth[n][:3], p[:3]) for n, p in target.items())
            return self.sim_now if e < 0.003 else None
        t_set = self.wait(arrived)
        if t_set is None:
            raise RuntimeError(f'seed {seed}: 큐브가 목표에 오지 않음')
        self.wait(lambda: self.sim_now >= t_set + settle)
        return lay, t_set + settle

    def grab(self, t_min, keys):
        def ready():
            ok = all(k in self.last and st(self.last[k].header.stamp) >= t_min for k in keys)
            return dict(self.last) if ok else None
        return self.wait(ready, 20.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', default='6000:6003')
    ap.add_argument('--ped', type=float, default=0.0, help='받침 높이 [m] (0, 0.02, 0.04)')
    ap.add_argument('--out', required=True)
    ap.add_argument('--points', type=int, default=0, help='1: 첫 프레임 점군도 저장')
    ap.add_argument('--tag', default='')
    ap.add_argument('--yaw_random', type=int, default=0,
                    help='1: 큐브 yaw를 [0, 90°) 균등 무작위로(rng seed = 100000 + seed)')
    a = ap.parse_args()
    lo, hi = map(int, a.seeds.split(':'))
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    node = Cap()
    node.yaw_random = bool(a.yaw_random)
    th = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    th.start()
    tf = node.tf_buf.lookup_transform('world', 'camera_optical_frame', Time(),
                                      timeout=rclpy.duration.Duration(seconds=10.0))
    t, q = tf.transform.translation, tf.transform.rotation
    T_wo = G.make_T(G.quat_to_rot(q.x, q.y, q.z, q.w), [t.x, t.y, t.z])
    for k, seed in enumerate(range(lo, hi)):
        t0 = time.monotonic()
        lay, t_min = node.place(seed, a.ped)
        keys = ['color', 'depth', 'cam', 'info_rgbd', 'info_cam']
        want_pts = a.points and k == 0
        if want_pts:
            keys += ['points'] + (['points_dip'] if 'points_dip' in node.last else [])
        m = node.grab(t_min, keys)
        if m is None:
            print(f'seed {seed}: 메시지 시간 초과', flush=True)
            continue
        with node.lock:
            truth = {n: node.truth[n] for n in scene.CUBE_NAMES}
        rec = {'color': to_bgr(m['color']), 'depth': depth_to_numpy(m['depth']),
               'cam_bgr': to_bgr(m['cam']),
               'K_rgbd': np.array(m['info_rgbd'].k), 'K_cam': np.array(m['info_cam'].k),
               'T_wo': T_wo, 'seed': seed, 'ped_h': a.ped,
               'truth_names': np.array(scene.CUBE_NAMES),
               'truth': np.array([truth[n] for n in scene.CUBE_NAMES]),
               'stamp_depth': st(m['depth'].header.stamp),
               'stamp_color': st(m['color'].header.stamp),
               'frame_depth': m['depth'].header.frame_id,
               'frame_color': m['color'].header.frame_id,
               'frame_info': m['info_rgbd'].header.frame_id}
        if want_pts:
            for key in ('points', 'points_dip'):
                if key in m:
                    pc = m[key]
                    xyz = point_cloud2.read_points_numpy(pc, field_names=('x', 'y', 'z'),
                                                         skip_nans=False)
                    rec[key] = xyz.astype(np.float32)
                    rec[key + '_frame'] = pc.header.frame_id
                    rec[key + '_hw'] = np.array([pc.height, pc.width])
        fn = os.path.join(a.out, f'{a.tag}seed{seed}_ped{int(round(a.ped * 1000))}.npz')
        np.savez_compressed(fn, **rec)
        print(f'seed {seed} ped {a.ped}: 저장 {fn} ({time.monotonic() - t0:.1f} s)', flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
