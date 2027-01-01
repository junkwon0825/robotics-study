#!/usr/bin/env python3
"""
OM-X 그리퍼 손가락 사이 간격을 URDF 값과 손가락 메시(STL)로 계산한다.

URDF(open_manipulator_x_arm.urdf.xacro): gripper_left_joint 원점 link5 기준 (0.0817, +0.021, 0),
축 +y, 한계 -0.011 ~ 0.020 m. 오른쪽은 (0.0817, -0.021, 0), 축 -y, mimic ×1.
손가락 메시(gripper_left_palm.stl, 0.001 배율)에서 x 구간별 안쪽 면(y 최소)을 구해
간격 = 2 × (0.021 + q + 안쪽 면 y) 로 계산한다.

사용: python3 gripper_geometry.py [메시 디렉터리] [x 구간 폭 m, 기본 0.0025]
"""

import os
import struct
import sys

import numpy as np

MESH_DIR = os.path.expanduser(
    '~/see2pick_ws/src/open_manipulator/open_manipulator_description/meshes/open_manipulator_x')


def load_stl(p):
    d = open(p, 'rb').read()
    if d[:5] == b'solid' and b'facet' in d[:300]:
        v = [list(map(float, ln.split()[1:4])) for ln in d.decode().splitlines()
             if ln.strip().startswith('vertex')]
        return np.array(v)
    n = struct.unpack('<I', d[80:84])[0]
    a = np.frombuffer(d[84:84 + n * 50],
                      dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return a['v'].reshape(-1, 3).astype(float)


def main():
    mesh_dir = sys.argv[1] if len(sys.argv) > 1 else MESH_DIR
    v = load_stl(os.path.join(mesh_dir, 'gripper_left_palm.stl')) * 0.001
    print('left finger mesh bounds [m]: min', v.min(0).round(4), 'max', v.max(0).round(4))
    step = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0025
    print(f'x band step {step * 1000:.1f} mm (vertex-based: bands without vertices are skipped)')
    print('x band (finger frame) | x from link5 | inner face y | gap q=-0.010 (SRDF close) | '
          'q=-0.011 (limit) | q=0.019 (SRDF open) | finger-z range of inner-face vertices')
    for x0 in np.arange(0.0, 0.0675, step):
        m = (v[:, 0] >= x0) & (v[:, 0] < x0 + step)
        if not m.any():
            continue
        y_in = v[m, 1].min()
        zz = v[m][np.abs(v[m, 1] - y_in) < 0.0005][:, 2]
        gaps = [2 * (0.021 + q + y_in) * 1000 for q in (-0.010, -0.011, 0.019)]
        print(f'{x0 * 1000:5.1f}-{(x0 + step) * 1000:5.1f} mm | {0.0817 + x0:.4f} | '
              f'{y_in * 1000:+.1f} mm | {gaps[0]:.1f} mm | {gaps[1]:.1f} mm | {gaps[2]:.1f} mm | '
              f'{zz.min() * 1000:+.1f}..{zz.max() * 1000:+.1f} mm')
    print(f'finger tip (mesh max x) at link5 x = {0.0817 + v[:, 0].max():.4f} m')
    print('end_effector_link: link5 x = 0.126 m')


if __name__ == '__main__':
    main()
