#!/usr/bin/env python3
"""
집기 측정 bag(mcap) → episode별 중간 파일(npz). 시스템 Python(ROS 2 Jazzy)으로 실행한다.

LeRobot 데이터셋은 이 npz를 읽어 별도 venv(~/venvs/lerobot)의 `npz_to_lerobot.py`가 만든다
(ROS 메시지 모듈은 numpy 1.26 기준이고 lerobot은 numpy 2를 쓰므로 두 단계로 나눴다).
정의는 docs/lerobot_dataset.md에 있다. 요약:
  - episode = PickCube goal 1개: /pick/events 'start'의 sim_ns ~ 'end'의 sim_ns. 시간축은 모두 sim 시간.
  - 10 fps 격자 t_k = start + k/fps. 프레임 k의 이미지 = 스탬프가 t_k에 가장 가까운 /camera/image.
    그 이미지의 스탬프를 τ_k라 한다.
  - observation.state[k] = /joint_states의 joint1..4, gripper_left_joint를 τ_k에서 선형 보간.
  - action[k] = τ_{k+1}(다음 프레임 시각)의 관절 목표:
      팔 4개 = /arm_controller/controller_state.reference.positions를 τ_{k+1}에서 선형 보간,
      그리퍼 = τ_{k+1} 이전 마지막 /pick/gripper_cmd(없으면 episode 시작 때 그리퍼 관절값).
    마지막 프레임은 τ_{k+1}이 없으므로 τ_k + 1/fps를 쓴다.
  - 정책 입력에 쓰는 것은 image와 state뿐이다. /cube_truth는 읽지 않는다. 성공 라벨은 /pick/eval(평가 노드)에서.

사용:
  python3 bag_to_episodes.py --bag <bag_dir> --out <npz_dir> [--fps 10]
  출력: <npz_dir>/<tag>_<trial>.npz (images uint8 [N,H,W,3] RGB, state, action, t, tau, meta JSON)
실험 E: bag에 /camera_wrist/image가 있으면 프레임 k마다 스탬프가 τ_k(위 카메라 이미지 스탬프)에 가장 가까운
  손목 이미지를 짝지어 images_wrist, tau_wrist로 함께 저장한다. 두 카메라의 시각 차 최대값은 meta의
  wrist_offset_ms_max. state는 그대로 τ_k에서 보간한다(실시간 정책 노드와 같은 규칙).
"""

import argparse
import bisect
import json
import os

import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message

ARM = ['joint1', 'joint2', 'joint3', 'joint4']
GRIP = 'gripper_left_joint'
TOPICS = ['/joint_states', '/camera/image', '/arm_controller/controller_state',
          '/pick/gripper_cmd', '/pick/events', '/pick/eval', '/pick/trial', '/camera_wrist/image']


def stamp_ns(h):
    return h.stamp.sec * 1_000_000_000 + h.stamp.nanosec


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in TOPICS if t in types]))
    cls = {t: get_message(types[t]) for t in TOPICS if t in types}
    js_t, js_q = [], []
    ref_t, ref_q = [], []
    img_t, img = [], []
    wimg_t, wimg = [], []
    grip_t, grip_v = [], []
    events, evals, trials = [], {}, {}
    while reader.has_next():
        topic, data, t_bag = reader.read_next()
        m = deserialize_message(data, cls[topic])
        if topic == '/joint_states':
            d = dict(zip(m.name, m.position))
            if all(j in d for j in ARM + [GRIP]):
                js_t.append(stamp_ns(m.header))
                js_q.append([d[j] for j in ARM] + [d[GRIP]])
        elif topic == '/arm_controller/controller_state':
            d = dict(zip(m.joint_names, m.reference.positions))
            if all(j in d for j in ARM):
                ref_t.append(stamp_ns(m.header))
                ref_q.append([d[j] for j in ARM])
        elif topic == '/camera/image':
            img_t.append(stamp_ns(m.header))    # 메모리: 1차는 스탬프만, 쓰는 프레임만 2차에 읽는다
        elif topic == '/camera_wrist/image':
            wimg_t.append(stamp_ns(m.header))
        elif topic == '/pick/gripper_cmd':
            grip_t.append(t_bag)                # --use-sim-time 녹화: 받은 시각이 sim 시간
            grip_v.append(m.data)
        elif topic == '/pick/events':
            events.append(json.loads(m.data))
        elif topic == '/pick/eval':
            e = json.loads(m.data)
            evals[e['goal_id']] = e
        elif topic == '/pick/trial':
            r = json.loads(m.data)
            trials[r.get('goal_id', '')] = r
    order = np.argsort(js_t)
    js = (np.asarray(js_t)[order], np.asarray(js_q)[order])
    order = np.argsort(ref_t)
    ref = (np.asarray(ref_t)[order], np.asarray(ref_q)[order])
    return js, ref, (img_t, img), (grip_t, grip_v), events, evals, trials, (wimg_t, wimg)


def load_images(path, topic, stamps):
    """2차 읽기: topic에서 header 스탬프가 stamps에 있는 이미지 메시지만 {스탬프: 메시지}로."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    cls = get_message(types[topic])
    want, out = {int(s) for s in stamps}, {}
    while reader.has_next():
        _, data, _ = reader.read_next()
        m = deserialize_message(data, cls)
        s = stamp_ns(m.header)
        if s in want and s not in out:
            out[s] = m
    return out


def interp(ts, vs, t):
    """vs(ts)를 시각 t에서 열마다 선형 보간(범위 밖은 끝값)."""
    return np.array([np.interp(t, ts, vs[:, j]) for j in range(vs.shape[1])])


def decode(m):
    a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * 3]
    a = a.reshape(m.height, m.width, 3)
    if m.encoding == 'bgr8':
        a = a[:, :, ::-1]
    elif m.encoding != 'rgb8':
        raise ValueError(f'지원하지 않는 encoding {m.encoding}')
    return np.ascontiguousarray(a)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--fps', type=float, default=10.0)
    ap.add_argument('--detector', default=None,
                    help='메타의 검출기 이름. 없으면 bag 태그의 첫 토큰(yolo_r1 → yolo). '
                         '5일차 v2 태그(v2_color_4200)에서 "v2"가 되어 추가함')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    tag = os.path.basename(os.path.normpath(a.bag))
    js, ref, (img_t, _), (grip_t, grip_v), events, evals, trials, (wimg_t, _) = read_bag(a.bag)
    img_t = np.asarray(img_t)
    wimg_t = np.asarray(wimg_t)
    has_wrist = len(wimg_t) > 1
    dt = int(round(1e9 / a.fps))
    starts = {e['goal_id']: e for e in events if e['event'] == 'start'}
    ends = [e for e in events if e['event'] == 'end' and e['goal_id'] in starts]
    # 필요한 이미지 스탬프를 먼저 모은 뒤 그 프레임만 읽는다(bag 전체 이미지를 메모리에 두지 않음)
    need, wneed = set(), set()
    for e_end in ends:
        t0, t1 = starts[e_end['goal_id']]['sim_ns'], e_end['sim_ns']
        for tk in np.arange(t0, t1 + 1, dt):
            i = int(np.clip(np.searchsorted(img_t, tk), 1, len(img_t) - 1))
            i = i if abs(img_t[i] - tk) < abs(img_t[i - 1] - tk) else i - 1
            need.add(int(img_t[i]))
            if has_wrist:
                j = int(np.clip(np.searchsorted(wimg_t, img_t[i]), 1, len(wimg_t) - 1))
                j = j if abs(wimg_t[j] - img_t[i]) < abs(wimg_t[j - 1] - img_t[i]) else j - 1
                wneed.add(int(wimg_t[j]))
    imgs = load_images(a.bag, '/camera/image', need)
    wimgs = load_images(a.bag, '/camera_wrist/image', wneed) if has_wrist else {}
    summary = []
    for e_end in ends:
        gid = e_end['goal_id']
        t0, t1 = starts[gid]['sim_ns'], e_end['sim_ns']
        grid = np.arange(t0, t1 + 1, dt)
        idx = []
        for tk in grid:
            i = int(np.clip(np.searchsorted(img_t, tk), 1, len(img_t) - 1))
            idx.append(i if abs(img_t[i] - tk) < abs(img_t[i - 1] - tk) else i - 1)
        tau = img_t[idx]
        tau_next = np.append(tau[1:], tau[-1] + dt)
        state = np.stack([interp(js[0], js[1], t) for t in tau]).astype(np.float32)
        arm_act = np.stack([interp(ref[0], ref[1], t) for t in tau_next])
        g0 = interp(js[0], js[1], t0)[4]
        g_act = []
        for t in tau_next:
            j = bisect.bisect_right(grip_t, t) - 1
            g_act.append(grip_v[j] if j >= 0 and grip_t[j] >= t0 - 1_000_000_000 else g0)
        action = np.concatenate([arm_act, np.asarray(g_act)[:, None]], 1).astype(np.float32)
        images = np.stack([decode(imgs[int(img_t[i])]) for i in idx])
        extra = {}
        if has_wrist:
            widx = []
            for t in tau:
                i = int(np.clip(np.searchsorted(wimg_t, t), 1, len(wimg_t) - 1))
                widx.append(i if abs(wimg_t[i] - t) < abs(wimg_t[i - 1] - t) else i - 1)
            tau_w = wimg_t[widx]
            extra = {'images_wrist': np.stack([decode(wimgs[int(wimg_t[i])]) for i in widx]),
                     'tau_wrist': (tau_w - t0) / 1e9}
        tr = trials.get(gid, {})
        ev = evals.get(gid, {})
        meta = {'goal_id': gid, 'bag': tag, 'trial': tr.get('trial'), 'seed': tr.get('seed'),
                'color': tr.get('color'), 'label': tr.get('label'),
                'detector': a.detector or (tag.split('_')[0] if tag else ''),
                'success': ev.get('truth_success', ''),     # 평가 노드(실제 자세) 판정
                'ctrl_success': int(e_end.get('reason', 'x') == ''),
                'failure_reason': e_end.get('reason', ''),
                'sim_start_ns': int(t0), 'sim_end_ns': int(t1), 'n_frames': len(grid),
                'img_offset_ms_max': float(np.max(np.abs(tau - grid)) / 1e6)}
        if has_wrist:
            meta['wrist_offset_ms_max'] = float(np.max(np.abs(tau_w - tau)) / 1e6)
        fn = os.path.join(a.out, f"{tag}_{int(tr.get('trial', len(summary))):03d}.npz")
        np.savez_compressed(fn, images=images, state=state, action=action,
                            t=(grid - t0) / 1e9, tau=(tau - t0) / 1e9, meta=json.dumps(meta),
                            **extra)
        summary.append(meta)
        print(f"{os.path.basename(fn)} seed {meta['seed']} {meta['color']} frames {len(grid)} "
              f"success {meta['success']} reason {meta['failure_reason']!r} "
              f"img_offset_max {meta['img_offset_ms_max']:.1f} ms", flush=True)
    with open(os.path.join(a.out, f'{tag}_summary.json'), 'w') as f:
        json.dump(summary, f, indent=1)


if __name__ == '__main__':
    main()
