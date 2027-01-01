#!/usr/bin/env python3
"""
6단계 준비: 위에서 수직으로 내려가는 집기 자세(손가락 방향 = world −z)의 도달 가능 영역.

왜 /compute_ik만으로 안 되나:
  ROBOTIS open_manipulator_moveit_config의 kinematics.yaml이 `position_only_ik: True`라서
  /compute_ik는 자세(방향)를 무시하고 위치만 맞춘다. 그래서 "성공" = 수직 접근 가능이 아니다.

여기서 하는 일:
  1) 해석적 IK: 4자유도라 yaw = atan2(y, x−0.012)로 정해지고, 손목 피치 합 θ2+θ3+θ4 = π/2(아래).
     URDF 값(joint2 높이 0.0595, 링크 (0.024, 0.128), 0.124, 엔드이펙터 0.126)으로 2링크 IK를 풀고
     관절 한계(j2 ±1.5, j3 −1.5~1.4, j4 −1.7~1.97)를 검사한다.
  2) 해가 있으면 MoveIt /compute_fk로 end_effector_link 자세를 계산해, 목표 위치와의 거리와
     손가락 방향(EE x축)과 −z의 각도를 기록한다(내 기구학 모델이 MoveIt URDF 모델과 같은지 확인).
  3) 같은 점에 /compute_ik(위치만)도 불러 결과 코드를 함께 남긴다.

사용 (move_group 실행 중):
  python3 reach_check.py --seeds 2800:2830 --heights 0.015,0.030,0.065 --out docs/data/stage6_prep
  python3 reach_check.py --grid --heights 0.015,0.065 --out docs/data/stage6_prep
"""

import argparse
import csv
import math
import os

from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetPositionFK, GetPositionIK
import rclpy
from rclpy.node import Node
from see2pick_bringup import scene
from sensor_msgs.msg import JointState

J1 = (0.012, 0.0)
Z_J2 = 0.0595
L1X, L1Z = 0.024, 0.128
L1 = math.hypot(L1X, L1Z)
ALPHA = math.atan2(L1X, L1Z)
L2 = 0.124
L_EE = 0.126
LIM = {'j2': (-1.5, 1.5), 'j3': (-1.5, 1.4), 'j4': (-1.7, 1.97)}


def topdown_ik(x, y, z):
    """반환: [(j1, j2, j3, j4), ...] 관절 한계 안의 해(팔꿈치 위/아래), 없으면 []."""
    j1 = math.atan2(y - J1[1], x - J1[0])
    r = math.hypot(x - J1[0], y - J1[1])
    wx, wz = r, z + L_EE - Z_J2          # 손목(joint4) 위치, joint2 기준 평면 좌표
    d2 = wx * wx + wz * wz
    c = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if abs(c) > 1:
        return []
    sols = []
    for sgn in (1, -1):
        dlt = sgn * math.acos(c)          # a2 - a1 (수직축 기준 각)
        a1 = math.atan2(wx, wz) - math.atan2(L2 * math.sin(dlt), L1 + L2 * math.cos(dlt))
        a2 = a1 + dlt
        j2 = a1 - ALPHA
        j3 = a2 - math.pi / 2 - j2
        j4 = math.pi / 2 - j2 - j3
        if (LIM['j2'][0] <= j2 <= LIM['j2'][1] and LIM['j3'][0] <= j3 <= LIM['j3'][1]
                and LIM['j4'][0] <= j4 <= LIM['j4'][1]):
            sols.append((j1, j2, j3, j4))
    return sols


def topdown_pose(x, y, z):
    yaw = math.atan2(y - J1[1], x - J1[0])
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(math.pi / 4), math.sin(math.pi / 4)
    ps = PoseStamped()
    ps.header.frame_id = 'world'
    ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = x, y, z
    ps.pose.orientation.w = cy * cp
    ps.pose.orientation.x = -sy * sp
    ps.pose.orientation.y = cy * sp
    ps.pose.orientation.z = sy * cp
    return ps


class Reach(Node):

    def __init__(self):
        super().__init__('reach_check')
        self.ik_cli = self.create_client(GetPositionIK, '/compute_ik')
        self.fk_cli = self.create_client(GetPositionFK, '/compute_fk')
        for c in (self.ik_cli, self.fk_cli):
            if not c.wait_for_service(timeout_sec=30.0):
                raise RuntimeError('MoveIt 서비스 없음 (move_group 실행 필요)')

    def _call(self, cli, req):
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        return fut.result()

    def ik_position_only(self, x, y, z):
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name = 'arm'
        r.ik_link_name = 'end_effector_link'
        r.pose_stamped = topdown_pose(x, y, z)
        r.avoid_collisions = False
        r.timeout.nanosec = int(0.2 * 1e9)
        res = self._call(self.ik_cli, req)
        return res.error_code.val if res else -999

    def fk(self, q):
        req = GetPositionFK.Request()
        req.header.frame_id = 'world'
        req.fk_link_names = ['end_effector_link']
        js = JointState()
        js.name = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint',
                   'gripper_right_joint']
        js.position = list(q) + [0.0, 0.0]
        req.robot_state.joint_state = js
        res = self._call(self.fk_cli, req)
        if res is None or res.error_code.val != 1:
            return None
        p = res.pose_stamped[0].pose
        o = p.orientation
        # EE x축의 world z 성분 (아래면 −1)
        xz = 2 * (o.x * o.z - o.w * o.y)
        return (p.position.x, p.position.y, p.position.z, xz)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seeds', default='2800:2830')
    ap.add_argument('--grid', action='store_true')
    ap.add_argument('--heights', default='0.015,0.030,0.065')
    ap.add_argument('--out', default='docs/data/stage6_prep')
    ap.add_argument('--r-max', type=float, default=None,
                    help='배치 반경 상한(기본 scene.R_MAX). reach_seeds.csv(2026-12-19)는 0.24')
    a = ap.parse_args()
    heights = [float(h) for h in a.heights.split(',')]
    os.makedirs(a.out, exist_ok=True)
    rclpy.init()
    node = Reach()
    if a.grid:
        path = os.path.join(a.out, 'reach_grid.csv')
        pts = [(x / 1000, y / 1000, '', '') for x in range(0, 361, 10)
               for y in range(-300, 301, 10)]
    else:
        path = os.path.join(a.out, 'reach_seeds.csv')
        s0, s1 = a.seeds.split(':')
        pts = [(p[0], p[1], s, n) for s in range(int(s0), int(s1))
               for n, p in scene.sample_layout(
                   s, r_max=scene.R_MAX if a.r_max is None else a.r_max).items()]
    n_ok = {h: 0 for h in heights}
    max_pos_err = 0.0
    max_ang = 0.0
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['seed', 'cls', 'x', 'y', 'r_from_j1', 'z_ee', 'topdown_ok', 'n_sol',
                    'j1', 'j2', 'j3', 'j4', 'fk_pos_err_mm', 'fk_down_angle_deg',
                    'compute_ik_position_only_code'])
        for (x, y, s, n) in pts:
            r = math.hypot(x - J1[0], y - J1[1])
            for h in heights:
                sols = topdown_ik(x, y, h)
                code = node.ik_position_only(x, y, h)
                row = [s, n, f'{x:.4f}', f'{y:.4f}', f'{r:.4f}', h]
                if sols:
                    q = sols[0]
                    fk = node.fk(q)
                    if fk is None:
                        row += [0, len(sols), *[f'{v:.4f}' for v in q], '', '', code]
                    else:
                        e = math.dist(fk[:3], (x, y, h)) * 1000
                        ang = math.degrees(math.acos(max(-1.0, min(1.0, -fk[3]))))
                        max_pos_err = max(max_pos_err, e)
                        max_ang = max(max_ang, ang)
                        ok = e < 1.0 and ang < 1.0
                        n_ok[h] += ok
                        row += [int(ok), len(sols), *[f'{v:.4f}' for v in q], f'{e:.4f}',
                                f'{ang:.4f}', code]
                else:
                    row += [0, 0, '', '', '', '', '', '', code]
                w.writerow(row)
    print(f'{path}: points={len(pts)} ' +
          ', '.join(f'z={h}: top-down ok {n_ok[h]}/{len(pts)}' for h in heights) +
          f' | FK check max pos err {max_pos_err:.4f} mm, max angle {max_ang:.4f} deg')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
