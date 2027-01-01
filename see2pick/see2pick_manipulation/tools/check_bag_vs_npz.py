#!/usr/bin/env python3
"""
변환 검증 1단계(시스템 Python): bag 원값 ↔ episode npz 대조.

episode마다 몇 프레임을 골라
  - state: npz의 τ_k 시각 값 ↔ bag /joint_states에서 τ_k 바로 앞·뒤 메시지(보간 전 원값)
  - action(팔): npz ↔ bag /arm_controller/controller_state reference의 τ_{k+1} 앞·뒤 원값
  - 이미지: npz 프레임 ↔ bag에서 스탬프가 τ_k인 /camera/image (픽셀 완전 일치 여부)
를 출력한다. 보간값은 앞·뒤 원값 사이에 있어야 한다.

사용: python3 check_bag_vs_npz.py --bag <bag_dir> --npz <file.npz> [--frames 0 30 60]
"""

import argparse
import json

import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message

ARM = ['joint1', 'joint2', 'joint3', 'joint4']


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', required=True)
    ap.add_argument('--npz', required=True)
    ap.add_argument('--frames', nargs='+', type=int, default=[0, 30, 60, 90])
    a = ap.parse_args()
    d = np.load(a.npz)
    meta = json.loads(str(d['meta']))
    t0 = meta['sim_start_ns']
    tau = (np.round(d['tau'] * 1e9) + t0).astype(np.int64)
    ks = [k for k in a.frames if k < len(tau)]
    want = {int(tau[k]) for k in ks}
    # 실험 E: 손목 이미지도 짝지은 스탬프(tau_wrist)의 bag 메시지와 비트 단위로 비교한다
    has_w = 'images_wrist' in d.files
    tau_w = (np.round(d['tau_wrist'] * 1e9) + t0).astype(np.int64) if has_w else None
    want_w = {int(tau_w[k]) for k in ks} if has_w else set()
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    tp = ['/joint_states', '/arm_controller/controller_state', '/camera/image']
    if has_w:
        tp.append('/camera_wrist/image')
    r.set_filter(rosbag2_py.StorageFilter(topics=tp))
    cls = {t: get_message(types[t]) for t in tp}
    js, ref, imgs, wimgs = [], [], {}, {}
    lo, hi = t0 - 2_000_000_000, meta['sim_end_ns'] + 2_000_000_000
    while r.has_next():
        topic, data, tb = r.read_next()
        if not lo <= tb <= hi:
            continue
        m = deserialize_message(data, cls[topic])
        st = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        if topic == '/joint_states':
            dd = dict(zip(m.name, m.position))
            js.append((st, [dd[j] for j in ARM] + [dd['gripper_left_joint']]))
        elif topic == '/arm_controller/controller_state':
            dd = dict(zip(m.joint_names, m.reference.positions))
            ref.append((st, [dd[j] for j in ARM]))
        elif topic == '/camera_wrist/image':
            if st in want_w:
                a_ = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)
                a_ = a_[:, :m.width * 3].reshape(m.height, m.width, 3)
                wimgs[st] = a_[:, :, ::-1] if m.encoding == 'bgr8' else a_
        elif st in want:
            a_ = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)
            a_ = a_[:, :m.width * 3].reshape(m.height, m.width, 3)
            imgs[st] = a_[:, :, ::-1] if m.encoding == 'bgr8' else a_
    js.sort()
    ref.sort()

    def around(seq, t):
        ts = [s for s, _ in seq]
        i = int(np.searchsorted(ts, t))
        return seq[max(i - 1, 0)], seq[min(i, len(seq) - 1)]

    print(f"# {a.npz} seed {meta['seed']} {meta['color']} frames {len(tau)}")
    for k in ks:
        t = int(tau[k])
        (ta, qa), (tb_, qb) = around(js, t)
        s = d['state'][k]
        inside = all(min(x, y) - 1e-6 <= v <= max(x, y) + 1e-6 for v, x, y in zip(s, qa, qb))
        tn = int(tau[k + 1]) if k + 1 < len(tau) else t + 100_000_000
        (ra, rqa), (rb, rqb) = around(ref, tn)
        act = d['action'][k][:4]
        ins_a = all(min(x, y) - 1e-6 <= v <= max(x, y) + 1e-6 for v, x, y in zip(act, rqa, rqb))
        img_eq = bool(t in imgs and np.array_equal(imgs[t], d['images'][k]))
        w_txt = ''
        if has_w:
            tw = int(tau_w[k])
            w_eq = bool(tw in wimgs and np.array_equal(wimgs[tw], d['images_wrist'][k]))
            w_txt = f' | 손목 이미지 일치={w_eq} (τ 차 {(tw - t) / 1e6:.1f} ms)'
        print(f'k={k:3d} τ={(t - t0) / 1e9:6.3f}s state={np.round(s, 4).tolist()} '
              f'bag 앞 {np.round(qa, 4).tolist()} @{(ta - t0) / 1e9:.3f} '
              f'뒤 {np.round(qb, 4).tolist()} '
              f'@{(tb_ - t0) / 1e9:.3f} 사이={inside} | action팔={np.round(act, 4).tolist()} '
              f'ref 앞 {np.round(rqa, 4).tolist()} 뒤 {np.round(rqb, 4).tolist()} 사이={ins_a} '
              f'| 이미지 일치={img_eq}{w_txt}')


if __name__ == '__main__':
    main()
