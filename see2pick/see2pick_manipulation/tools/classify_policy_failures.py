#!/usr/bin/env python3
"""
폐루프 정책 실패 장면 분류(시스템 Python, ROS 2 rosbag2_py). 5일차.

실제 자세(/cube_truth)는 여기서 사후 분석에만 쓴다(정책 입력이 아니다).

기준값(스크립트 시연): 학습 데이터 npz에서 그리퍼가 닫히기 시작한 프레임(gripper_left_joint < 0)의
end_effector_link 위치(FK) − 큐브 처음 위치(평가 CSV truth_x0/y0/z0)를 모아 중앙값·p95를 낸다.

정책 episode마다(bag의 /joint_states, /cube_truth, /pick/events + 평가 CSV):
  t_c = 그리퍼 관절값이 처음 0 아래로 내려간 시각(닫기 시작)
  분류(순서대로 첫 번째로 맞는 것, 기준은 실행 전에 정함):
    성공                 : truth_success = 1
    멈춤·진동            : 닫지 않음 + EE 이동 거리 합 < 0.10 m 또는 EE가 큐브 xy 30 mm 안에 한 번도 오지 않고
                           끝 2 s 동안 관절 변화 합 < 0.05 rad (제자리)
    접근 위치 빗나감(닫지 않음): 닫지 않음 + EE가 큐브 xy 30 mm 안에 한 번도 오지 않음
    그리퍼 닫힘 시점(닫지 않음): 닫지 않음 + EE가 큐브 xy 30 mm 안에 왔음
    하강 중 충돌         : t_c 전에 큐브가 처음 위치에서 xy 10 mm 넘게 밀림
    접근 위치 빗나감     : t_c의 xy 오차(EE − 큐브 − 기준 중앙값) > xy_tol
    그리퍼 닫힘 시점     : t_c의 높이 오차(같은 식) > z_tol (너무 높거나 낮은 곳에서 닫음)
    들기 중 놓침         : max_rise_m > 0.01 (들렸다가 끝에 기준 아래)
    기타                 : 나머지(위치·높이는 맞는데 들리지 않음)
  xy_tol, z_tol = max(기준 p95 오차 × 2, 10 mm)

사용: python3 classify_policy_failures.py --bag <bag> --eval <eval.csv>
      --ref-npz-dirs d1 .. --ref-evals e1.csv ..
        --out out.csv
"""

import argparse
import csv
import glob
import importlib.util
import json
import math
import os

import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message

_spec = importlib.util.spec_from_file_location(
    'ik',
    os.path.join(
        os.path.dirname(os.path.abspath(__file__)), '..', 'see2pick_manipulation', 'ik.py'
    ),
)
ik = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ik)

ARM = ['joint1', 'joint2', 'joint3', 'joint4']
GRIP = 'gripper_left_joint'


def stamp_ns(h):
    return h.stamp.sec * 1_000_000_000 + h.stamp.nanosec


def read(path):
    r = rosbag2_py.SequentialReader()
    r.open(
        rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', '')
    )
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    topics = ['/joint_states', '/cube_truth', '/pick/events']
    r.set_filter(rosbag2_py.StorageFilter(topics=topics))
    cls = {t: get_message(types[t]) for t in topics}
    js_t, js_q, cube, ev = [], [], {}, []
    while r.has_next():
        topic, data, _ = r.read_next()
        m = deserialize_message(data, cls[topic])
        if topic == '/joint_states':
            d = dict(zip(m.name, m.position))
            if all(j in d for j in ARM + [GRIP]):
                js_t.append(stamp_ns(m.header))
                js_q.append([d[j] for j in ARM] + [d[GRIP]])
        elif topic == '/cube_truth':
            t = stamp_ns(m.header)
            for det in m.detections:
                h = det.results[0]
                p = h.pose.pose.position
                cube.setdefault(h.hypothesis.class_id, []).append((t, p.x, p.y, p.z))
        else:
            ev.append(json.loads(m.data))
    o = np.argsort(js_t)
    return (
        np.asarray(js_t)[o],
        np.asarray(js_q)[o],
        {k: np.asarray(sorted(v)) for k, v in cube.items()},
        ev,
    )


def reference(npz_dirs, eval_csvs):
    truth = {}
    for fn in eval_csvs:
        for r in csv.DictReader(open(fn)):
            truth[r['goal_id']] = (
                float(r['truth_x0']),
                float(r['truth_y0']),
                float(r['truth_z0']),
            )
    off = []
    for fn in sorted(f for d in npz_dirs for f in glob.glob(os.path.join(d, '*.npz'))):
        z = np.load(fn)
        meta = json.loads(str(z['meta']))
        if str(meta['success']) != '1' or meta['goal_id'] not in truth:
            continue
        k = np.nonzero(z['state'][:, 4] < 0.0)[0]
        if not len(k):
            continue
        x, y, zz, _ = ik.fk(z['state'][k[0], :4])
        c = truth[meta['goal_id']]
        off.append((x - c[0], y - c[1], zz - c[2]))
    off = np.array(off)
    med = np.median(off, 0)
    dxy = np.hypot(off[:, 0] - med[0], off[:, 1] - med[1])
    dz = np.abs(off[:, 2] - med[2])
    return {
        'n': int(len(off)),
        'median_offset_m': med.round(4).tolist(),
        'xy_err_p95_m': float(np.percentile(dxy, 95)),
        'z_err_p95_m': float(np.percentile(dz, 95)),
        'xy_err_max_m': float(dxy.max()),
        'z_err_max_m': float(dz.max()),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', required=True)
    ap.add_argument('--eval', required=True)
    ap.add_argument('--ref-npz-dirs', nargs='+', required=True)
    ap.add_argument('--ref-evals', nargs='+', required=True)
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    ref = reference(a.ref_npz_dirs, a.ref_evals)
    xy_tol = max(2 * ref['xy_err_p95_m'], 0.010)
    z_tol = max(2 * ref['z_err_p95_m'], 0.010)
    med = ref['median_offset_m']
    js_t, js_q, cube, ev = read(a.bag)
    starts = {e['goal_id']: e for e in ev if e['event'] == 'start'}
    ends = {e['goal_id']: e for e in ev if e['event'] == 'end'}
    rows = []
    for r in csv.DictReader(open(a.eval)):
        gid = r['goal_id']
        t0, t1 = starts[gid]['sim_ns'], ends[gid]['sim_ns']
        m = (js_t >= t0) & (js_t <= t1)
        T, Q = js_t[m], js_q[m]
        ee = np.array([ik.fk(q[:4])[:3] for q in Q])
        c = cube[r['cls']]
        cm = (c[:, 0] >= t0) & (c[:, 0] <= t1)
        C = c[cm]
        c0 = C[0, 1:]
        dist_xy = np.hypot(ee[:, 0] - c0[0] - med[0], ee[:, 1] - c0[1] - med[1])
        came_near = bool((dist_xy < 0.030).any())
        travel = float(np.linalg.norm(np.diff(ee, axis=0), axis=1).sum())
        tail = T >= t1 - 2_000_000_000
        tail_motion = float(np.abs(np.diff(Q[tail, :4], axis=0)).sum())
        kc = np.nonzero(Q[:, 4] < 0.0)[0]
        row = {
            'goal_id': gid,
            'cls': r['cls'],
            'truth_success': r['truth_success'],
            'rise_m': r['rise_m'],
            'max_rise_m': r['max_rise_m'],
            'min_xy_dist_mm': f'{dist_xy.min() * 1e3:.1f}',
            'ee_travel_m': f'{travel:.3f}',
            'tail2s_joint_motion_rad': f'{tail_motion:.3f}',
            'closed': int(len(kc) > 0),
            't_close_s': '',
            'xy_err_mm': '',
            'z_err_mm': '',
            'cube_push_mm': '',
        }
        if len(kc):
            tc = T[kc[0]]
            e = ee[kc[0]]
            cb = C[C[:, 0] <= tc]
            push = float(np.hypot(cb[:, 1] - c0[0], cb[:, 2] - c0[1]).max()) if len(cb) else 0.0
            cc = cb[-1, 1:] if len(cb) else c0
            xy_err = math.hypot(e[0] - cc[0] - med[0], e[1] - cc[1] - med[1])
            z_err = e[2] - cc[2] - med[2]
            row.update(
                {
                    't_close_s': f'{(tc - t0) / 1e9:.2f}',
                    'xy_err_mm': f'{xy_err * 1e3:.1f}',
                    'z_err_mm': f'{z_err * 1e3:.1f}',
                    'cube_push_mm': f'{push * 1e3:.1f}',
                }
            )
        if r['truth_success'] == '1':
            k = '성공'
        elif not len(kc):
            if travel < 0.10 or (not came_near and tail_motion < 0.05):
                k = '멈춤·진동'
            elif not came_near:
                k = '접근 위치 빗나감(닫지 않음)'
            else:
                k = '그리퍼 닫힘 시점(닫지 않음)'
        elif push > 0.010:
            k = '하강 중 충돌'
        elif xy_err > xy_tol:
            k = '접근 위치 빗나감'
        elif abs(z_err) > z_tol:
            k = '그리퍼 닫힘 시점'
        elif float(r['max_rise_m']) > 0.01:
            k = '들기 중 놓침'
        else:
            k = '기타'
        row['class'] = k
        rows.append(row)
    with open(a.out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    counts = {}
    for row in rows:
        counts[row['class']] = counts.get(row['class'], 0) + 1
    summ = {
        'reference': ref,
        'xy_tol_mm': xy_tol * 1e3,
        'z_tol_mm': z_tol * 1e3,
        'n': len(rows),
        'counts': counts,
    }
    json.dump(
        summ, open(os.path.splitext(a.out)[0] + '_summary.json', 'w'), ensure_ascii=False, indent=1
    )
    print(json.dumps(summ, ensure_ascii=False))


if __name__ == '__main__':
    main()
