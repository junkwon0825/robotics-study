#!/usr/bin/env python3
"""
rgbd_capture npz → C++ 과제(see2pick_cloud_cpp)가 읽을 수 있는 작은 프레임 파일.

프레임마다 3개 파일 (<name> = 파일 이름 앞부분):
  <name>_depth.f32   깊이 float32 little-endian, 행 우선 H×W [m]
  <name>_color.png   color(bgr) PNG (C++ 시험은 쓰지 않음, 확인용)
  <name>_meta.txt    'key 값...' 줄: width height K(9) T_wo(16, 행 우선) seed ped_h depth_noise
                     truth_<cube> x y z qx qy qz qw
                     ref_*: Python 기준 구현(pointcloud.py)의 중간 결과(C++ 시험 비교용)
사용: python3 export_frames.py OUT_DIR NOISE_STD file1.npz [file2.npz ...]
"""

import os
import sys

import cv2
import numpy as np
from see2pick_perception import pointcloud as PC


def main():
    out, noise = sys.argv[1], float(sys.argv[2])
    os.makedirs(out, exist_ok=True)
    for f in sys.argv[3:]:
        d = np.load(f)
        name = os.path.splitext(os.path.basename(f))[0] + (f'_noise{noise * 1000:g}mm'
                                                           if noise > 0 else '')
        depth = d['depth'].astype('<f4')
        depth.tofile(os.path.join(out, name + '_depth.f32'))
        cv2.imwrite(os.path.join(out, name + '_color.png'), d['color'])
        p = PC.DEFAULTS
        K, T = d['K_rgbd'], d['T_wo']
        pts, idx = PC.backproject(depth, K, p['z_min'], p['z_max'])
        pw = PC.transform(pts, T)
        m = PC.crop_box(pw, p['roi_lo'], p['roi_hi'])
        pv = PC.voxel_downsample(pw[m], p['leaf'])
        plane, inl = PC.fit_plane_ransac(pv, p['plane_thresh'], p['plane_iters'], p['seed'])
        lines = [f'width {depth.shape[1]}', f'height {depth.shape[0]}',
                 'K ' + ' '.join(f'{v:.10g}' for v in K),
                 'T_wo ' + ' '.join(f'{v:.10g}' for v in T.ravel()),
                 f'seed {int(d["seed"])}', f'ped_h {float(d["ped_h"]):g}',
                 f'depth_noise {noise:g}']
        for n, tr in zip(d['truth_names'], d['truth']):
            lines.append(f'truth_{n} ' + ' '.join(f'{v:.10g}' for v in tr))
        lines += [f'ref_z_min {p["z_min"]}', f'ref_z_max {p["z_max"]}',
                  f'ref_n_backproj {pts.shape[0]}',
                  'ref_backproj_mean ' + ' '.join(f'{v:.10g}' for v in pts.mean(axis=0)),
                  'ref_roi_lo ' + ' '.join(f'{v:g}' for v in p['roi_lo']),
                  'ref_roi_hi ' + ' '.join(f'{v:g}' for v in p['roi_hi']),
                  f'ref_n_roi {int(m.sum())}', f'ref_leaf {p["leaf"]}',
                  f'ref_n_voxel {pv.shape[0]}',
                  f'ref_plane_thresh {p["plane_thresh"]}',
                  'ref_plane ' + ' '.join(f'{v:.10g}' for v in plane),
                  f'ref_n_plane {int(inl.sum())}']
        with open(os.path.join(out, name + '_meta.txt'), 'w') as fh:
            fh.write('\n'.join(lines) + '\n')
        print(name, pts.shape[0], pv.shape[0], int(inl.sum()))


if __name__ == '__main__':
    main()
