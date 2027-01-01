#!/usr/bin/env python3
"""
폐루프 episode 하나를 짧은 mp4로 만든다(시스템 Python, ROS 2 rosbag2_py + ffmpeg). 실험 E 실패 유형별 영상.

/pick/events의 start–end(sim 시각) 사이의 /camera/image(와 있으면 /camera_wrist/image, 같은 스탬프)를
가로로 이어 붙여 sim 시간 기준 fps로 쓴다(기본 5 fps, 실제 속도). 위 카메라는 절반 크기로 줄인다.
사용: python3 bag_to_clip.py --bag <bag> --goal-id <id> --out clip.mp4 [--fps 5]
"""

import argparse
import json
import subprocess

import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message


def stamp_ns(m):
    return m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec


def to_rgb(m):
    a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)
    a = a[:, :m.width * 3].reshape(m.height, m.width, 3)
    return a[:, :, ::-1] if m.encoding == 'bgr8' else a


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', required=True)
    ap.add_argument('--goal-id', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--fps', type=float, default=5.0)
    a = ap.parse_args()
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    topics = [t for t in ('/pick/events', '/camera/image', '/camera_wrist/image') if t in types]
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    cls = {t: get_message(types[t]) for t in topics}
    t0 = t1 = None
    top, wrist = {}, {}
    step = int(1e9 / a.fps)
    while r.has_next():
        topic, data, _ = r.read_next()
        m = deserialize_message(data, cls[topic])
        if topic == '/pick/events':
            e = json.loads(m.data)
            if e.get('goal_id') == a.goal_id:
                if e['event'] == 'start':
                    t0 = e['sim_ns']
                elif e['event'] == 'end':
                    t1 = e['sim_ns']
            continue
        if t0 is None or (t1 is not None and stamp_ns(m) > t1):
            continue
        st = stamp_ns(m)
        if st >= t0:
            (top if topic == '/camera/image' else wrist)[st] = m
        if t1 is not None:
            break
    if t0 is None:
        raise SystemExit(f'goal {a.goal_id} 없음')
    t1 = t1 or max(top)
    frames = []
    for tk in range(t0, t1 + 1, step):
        ks = [k for k in top if k <= tk]
        if not ks:
            continue
        k = max(ks)
        im = to_rgb(top[k])[::2, ::2]
        if wrist:
            wk = min(wrist, key=lambda w: abs(w - k))
            im = np.concatenate([im, to_rgb(wrist[wk])], axis=1)
        frames.append(im)
    h, w, _ = frames[0].shape
    cmd = ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
           '-s', f'{w}x{h}', '-r', str(a.fps), '-i', '-', '-c:v', 'libx264',
           '-pix_fmt', 'yuv420p', '-crf', '28', a.out]
    p = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    for f in frames:
        p.stdin.write(np.ascontiguousarray(f).tobytes())
    p.stdin.close()
    p.wait()
    print(json.dumps({'out': a.out, 'frames': len(frames), 'sim_s': (t1 - t0) / 1e9,
                      'wrist': bool(wrist)}))


if __name__ == '__main__':
    main()
