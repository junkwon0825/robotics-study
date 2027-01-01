#!/usr/bin/env python3
"""
실험 F 블록 1: 폐루프 episode의 멈춤 구간 측정(사후 분석, 시스템 Python + rosbag2_py).

실제 자세(/cube_truth)는 여기서 분석에만 쓴다(정책 입력이 아니다).

멈춤 구간(실행 전에 정함, 작업 일지(비공개) 실험 F 블록 0):
  step 기록(10 Hz)의 팔 action(joint1–4) step 간 변화 최대값 < --still-rad(0.005)인 마지막 연속 구간
  (episode 끝까지). --min-steps(10) 미만이면 멈춤 없음.
거리: 멈춤 구간의 /joint_states → FK end_effector_link − 목표 큐브(/cube_truth) − 기준 오프셋
  (classify_policy_failures.reference와 같은 시연 중앙값). 멈춤 구간 가운데 시점 값을 episode 값으로 쓴다.
그리퍼: 멈춤 구간의 정책 그리퍼 action(step 기록)과 관절값.
사후 분석(블록 1 실행 뒤 추가): 위 정의로는 멈춤 구간이 0개였다(chunk 경계마다 action이 뛴다).
  그래서 episode 끝 --tail-s(3) 초 구간의 같은 거리(중앙값·최소·EE xy 흔들림)와 chunk 경계 action 점프를
  tail_* 열로 함께 낸다. near_* 열: episode 중 EE가 큐브 처음 위치(분류기와 같은 기준)에 xy로 가장 가까웠던
  순간의 z 오차·EE 속도·그리퍼 action과 xy 10 mm 안에 머문 시간.

사용: python3 stall_analysis.py --bag <bag> --eval <eval.csv> --steps <steps.jsonl[.gz]>
        --ref-npz-dirs d1 .. --ref-evals e1.csv .. --out out.csv [--grip-trace out.json]
"""

import argparse
import csv
import gzip
import importlib.util
import json
import math
import os

import numpy as np

_here = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location(
    'classify_policy_failures', os.path.join(_here, 'classify_policy_failures.py')
)
cpf = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(cpf)


def load_steps(path):
    op = gzip.open if path.endswith('.gz') else open
    by = {}
    with op(path, 'rt') as f:
        for line in f:
            s = json.loads(line)
            by.setdefault(s['goal_id'], []).append(s)
    for v in by.values():
        v.sort(key=lambda s: s['k'])
    return by


def stall_segment(steps, still_rad, min_steps):
    act = np.array([s['action'][:4] for s in steps])
    if len(act) < 2:
        return None
    d = np.abs(np.diff(act, axis=0)).max(axis=1)  # d[i]: step i → i+1
    i = len(d)
    while i > 0 and d[i - 1] < still_rad:
        i -= 1
    # 구간은 step i .. 마지막 step
    if len(act) - i < min_steps:
        return None
    return i


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', required=True)
    ap.add_argument('--eval', required=True)
    ap.add_argument('--steps', required=True)
    ap.add_argument('--ref-npz-dirs', nargs='+', required=True)
    ap.add_argument('--ref-evals', nargs='+', required=True)
    ap.add_argument('--still-rad', type=float, default=0.005)
    ap.add_argument('--min-steps', type=int, default=10)
    ap.add_argument('--tail-s', type=float, default=3.0)
    ap.add_argument('--out', required=True)
    ap.add_argument('--grip-trace', default=None, help='episode별 그리퍼 action·EE z 시간열 json')
    a = ap.parse_args()
    ref = cpf.reference(a.ref_npz_dirs, a.ref_evals)
    med = ref['median_offset_m']
    js_t, js_q, cube, ev = cpf.read(a.bag)
    starts = {e['goal_id']: e for e in ev if e['event'] == 'start'}
    ends = {e['goal_id']: e for e in ev if e['event'] == 'end'}
    steps = load_steps(a.steps)
    rows, traces = [], {}
    for r in csv.DictReader(open(a.eval)):
        gid = r['goal_id']
        t0, t1 = starts[gid]['sim_ns'], ends[gid]['sim_ns']
        m = (js_t >= t0) & (js_t <= t1)
        T, Q = js_t[m], js_q[m]
        closed = bool((Q[:, 4] < 0.0).any())
        st = steps.get(gid, [])
        c = cube[r['cls']]
        C = c[(c[:, 0] >= t0) & (c[:, 0] <= t1)]
        row = {'goal_id': gid, 'seed': st[0]['seed'] if st else '', 'cls': r['cls'],
               'truth_success': r['truth_success'], 'closed': int(closed),
               'n_steps': len(st), 'stall': 0}
        i = stall_segment(st, a.still_rad, a.min_steps) if st else None
        ga = np.array([s['action'][4] for s in st]) if st else np.zeros(0)
        tk = np.array([s['tk_ns'] for s in st]) if st else np.zeros(0)
        ee_all = np.array([cpf.ik.fk(q[:4])[:3] for q in Q])
        traces[gid] = {
            'seed': row['seed'], 'closed': int(closed), 'stall_start_k': i,
            't_s': ((tk - t0) / 1e9).round(2).tolist(), 'grip_action': ga.round(5).tolist(),
            'js_t_s': ((T[::5] - t0) / 1e9).round(2).tolist(),
            'ee_z': ee_all[::5, 2].round(4).tolist(), 'grip_q': Q[::5, 4].round(5).tolist(),
        }
        if len(st):
            c0 = C[0, 1:]
            dxy = np.hypot(ee_all[:, 0] - c0[0] - med[0], ee_all[:, 1] - c0[1] - med[1])
            kn = int(np.argmin(dxy))
            k2 = min(kn + 5, len(T) - 1)
            k1 = max(kn - 5, 0)
            sp = np.linalg.norm(ee_all[k2] - ee_all[k1]) / max((T[k2] - T[k1]) / 1e9, 1e-9)
            js_dt = np.median(np.diff(T)) / 1e9 if len(T) > 1 else 0.0
            sn = int(np.argmin(np.abs(tk - T[kn])))
            row.update({
                'near_t_s': f'{(T[kn] - t0) / 1e9:.2f}',
                'near_xy_err_mm': f'{dxy[kn] * 1e3:.1f}',
                'near_z_err_mm': f'{(ee_all[kn, 2] - c0[2] - med[2]) * 1e3:.1f}',
                'near_ee_speed_mm_s': f'{sp * 1e3:.1f}',
                'near_grip_action': f'{ga[sn]:.4f}',
                'near_within10mm_s': f'{(dxy < 0.010).sum() * js_dt:.2f}',
            })
            tw = (T >= t1 - int(a.tail_s * 1e9)) & (T <= t1)
            cb = C[C[:, 0] <= t1 - int(a.tail_s * 1e9)]
            cc = cb[-1, 1:] if len(cb) else C[0, 1:]
            ex = ee_all[tw]
            xy_t = np.hypot(ex[:, 0] - cc[0] - med[0], ex[:, 1] - cc[1] - med[1])
            z_t = ex[:, 2] - cc[2] - med[2]
            act = np.array([s['action'][:4] for s in st])
            ka = tk >= t1 - int(a.tail_s * 1e9)
            dd = np.abs(np.diff(act[ka], axis=0)).max(axis=1) if ka.sum() > 1 else np.zeros(1)
            row.update({
                'tail_xy_err_median_mm': f'{np.median(xy_t) * 1e3:.1f}',
                'tail_xy_err_min_mm': f'{xy_t.min() * 1e3:.1f}',
                'tail_z_err_median_mm': f'{np.median(z_t) * 1e3:.1f}',
                'tail_ee_z_median_m': f'{np.median(ex[:, 2]):.4f}',
                'tail_ee_xy_std_mm': f'{np.hypot(*ex[:, :2].std(0)) * 1e3:.1f}',
                'tail_action_step_max_rad': f'{dd.max():.3f}',
                'tail_action_step_median_rad': f'{np.median(dd):.4f}',
                'tail_grip_action_median': f'{np.median(ga[ka]):.4f}',
                'tail_grip_action_min': f'{ga[ka].min():.4f}',
                'tail_grip_action_max': f'{ga[ka].max():.4f}',
                'tail_grip_q_median': f'{np.median(Q[tw, 4]):.4f}',
            })
        if i is not None:
            ts, te = tk[i], tk[-1]
            tm = (ts + te) // 2
            k = int(np.argmin(np.abs(T - tm)))
            e = ee_all[k]
            cb = C[C[:, 0] <= T[k]]
            cc = cb[-1, 1:] if len(cb) else C[0, 1:]
            win = (T >= ts) & (T <= te)
            xy_win = np.hypot(ee_all[win, 0] - cc[0] - med[0], ee_all[win, 1] - cc[1] - med[1])
            gs = ga[i:]
            row.update({
                'stall': 1,
                'stall_start_s': f'{(ts - t0) / 1e9:.2f}',
                'stall_len_s': f'{(te - ts) / 1e9:.2f}',
                'xy_err_mm':
                    f'{math.hypot(e[0] - cc[0] - med[0], e[1] - cc[1] - med[1]) * 1e3:.1f}',
                'z_err_mm': f'{(e[2] - cc[2] - med[2]) * 1e3:.1f}',
                'ee_z_m': f'{e[2]:.4f}',
                'xy_err_min_in_stall_mm': f'{xy_win.min() * 1e3:.1f}' if win.any() else '',
                'grip_action_median': f'{np.median(gs):.4f}',
                'grip_action_min': f'{gs.min():.4f}',
                'grip_action_max': f'{gs.max():.4f}',
                'grip_q_median': f'{np.median(Q[win, 4]):.4f}' if win.any() else '',
            })
        rows.append(row)
    keys = []
    for row in rows:
        for k2 in row:
            if k2 not in keys:
                keys.append(k2)
    with open(a.out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    if a.grip_trace:
        json.dump(traces, open(a.grip_trace, 'w'))
    nc = [x for x in rows if not x['closed']]
    ns = [x for x in nc if x['stall']]
    xy = [float(x['xy_err_mm']) for x in ns]
    txy = [float(x['tail_xy_err_median_mm']) for x in nc if 'tail_xy_err_median_mm' in x]
    print(json.dumps({'n': len(rows), 'not_closed': len(nc), 'not_closed_with_stall': len(ns),
                      'xy_err_median_mm': float(np.median(xy)) if xy else None,
                      'tail_xy_err_median_of_not_closed_mm':
                          float(np.median(txy)) if txy else None,
                      'ref_xy_p95_mm': ref['xy_err_p95_m'] * 1e3}))


if __name__ == '__main__':
    main()
