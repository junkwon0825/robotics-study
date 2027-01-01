#!/usr/bin/env python3
"""
Gazebo RTF 측정 (3단계와 같은 두 방법).

A) /world/<w>/stats 의 real_time_factor 샘플 평균/최소/최대
B) 벽시계 duration초 동안 sim_time 증가량 / 벽시계 경과
그리고 같은 시간 동안 주요 프로세스 CPU%(ps, 16코어 기준 합 1600%)를 함께 출력한다.

사용: python3 measure_rtf.py [--world see2pick] [--duration 30] [--label 설명] [--csv out.csv]
"""

import argparse
import csv
import os
import subprocess
import threading
import time

from gz.msgs10.world_stats_pb2 import WorldStatistics
from gz.transport13 import Node


def cpu_snapshot(duration):
    """Pidstat 대신 /proc/<pid>/stat 두 번 읽어 구간 CPU%를 계산."""
    pat = ['gz sim', 'rviz2', 'parameter_bridge', 'color_detector', 'yolo_detector',
           'localizer', 'move_group', 'cube_truth']

    def read():
        out = {}
        for pid in os.listdir('/proc'):
            if not pid.isdigit():
                continue
            try:
                cmd = open(f'/proc/{pid}/cmdline', 'rb').read().replace(b'\0', b' ').decode()
                st = open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()
                out[pid] = (cmd, int(st[11]) + int(st[12]))
            except (OSError, IndexError):
                continue
        return out
    a = read()
    t0 = time.monotonic()
    time.sleep(duration)
    b = read()
    dt = time.monotonic() - t0
    hz = os.sysconf('SC_CLK_TCK')
    res = {}
    for pid, (cmd, tb) in b.items():
        if pid not in a:
            continue
        key = next((p for p in pat if p in cmd), None)
        if key is None:
            continue
        if key == 'gz sim':
            key = 'gz sim gui' if ' -g' in cmd or 'gui' in cmd else 'gz sim server'
        res[key] = res.get(key, 0.0) + 100.0 * (tb - a[pid][1]) / hz / dt
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--world', default='see2pick')
    ap.add_argument('--duration', type=float, default=30.0)
    ap.add_argument('--label', default='')
    ap.add_argument('--csv', default='')
    a = ap.parse_args()
    samples = []
    lock = threading.Lock()

    def cb(msg):
        with lock:
            st = msg.sim_time.sec + msg.sim_time.nsec * 1e-9
            samples.append((time.monotonic(), st, msg.real_time_factor))

    n = Node()
    n.subscribe(WorldStatistics, f'/world/{a.world}/stats', cb)
    time.sleep(1.0)
    with lock:
        samples.clear()
    cpu = {}
    th = threading.Thread(target=lambda: cpu.update(cpu_snapshot(a.duration)))
    th.start()
    th.join()
    with lock:
        s = list(samples)
    if len(s) < 2:
        print('stats 샘플 없음')
        return
    rtf = [x[2] for x in s]
    wall = s[-1][0] - s[0][0]
    sim = s[-1][1] - s[0][1]
    mean = sum(rtf) / len(rtf)
    print(f'[{a.label}] A) stats N={len(rtf)} mean={mean:.4f} min={min(rtf):.4f} '
          f'max={max(rtf):.4f}')
    print(f'[{a.label}] B) sim {sim:.3f} s / wall {wall:.3f} s = {sim / wall:.4f}')
    print(f'[{a.label}] CPU% (16 cores = 1600%): ' +
          ', '.join(f'{k} {v:.0f}' for k, v in sorted(cpu.items(), key=lambda kv: -kv[1])))
    gl = subprocess.run(['bash', '-c', 'echo ${GALLIUM_DRIVER:-default}'],
                        capture_output=True, text=True).stdout.strip()
    if a.csv:
        new = not os.path.exists(a.csv)
        with open(a.csv, 'a', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(['label', 'gallium_driver', 'n_stats', 'rtf_mean', 'rtf_min',
                            'rtf_max', 'sim_s', 'wall_s', 'rtf_simwall', 'cpu'])
            w.writerow([a.label, gl, len(rtf), f'{mean:.4f}', f'{min(rtf):.4f}',
                        f'{max(rtf):.4f}', f'{sim:.3f}', f'{wall:.3f}', f'{sim / wall:.4f}',
                        ';'.join(f'{k}={v:.0f}' for k, v in cpu.items())])


if __name__ == '__main__':
    main()
