#!/usr/bin/env python3
"""
실험 F 블록 1: 스크립트 시연(학습 npz)의 그리퍼 단계 통계.

시연 그리퍼 action은 세 값이다: 0.019(열림) → 0.010(대기 위치 도착 뒤) → −0.010(바닥에서 닫기).
episode마다:
  frac_*      : 그리퍼 action이 각 값인 프레임 비율
  hover_s     : 0.010이 처음 나온 프레임 → 팔 action이 아래로 움직이기 시작한 프레임(대기 정지 구간)
  descend_s   : 하강 시작 → −0.010이 처음 나온 프레임
  arrive_to_close_s : 0.010 처음 → −0.010 처음
  관측 변화(연속 프레임 평균 절대 차, 0–255 / rad): 대기 정지 구간, 하강 구간, 접근 이동 구간 각각
  pre_close_grip : 닫기 직전 n 프레임의 그리퍼 action
사용: python3 demo_phase_stats.py --npz-dirs d1 .. --out out.json [--n-pre 5] [--frames-out f.npz]
"""

import argparse
import glob
import importlib.util
import json
import os

import numpy as np

_spec = importlib.util.spec_from_file_location(
    'ik',
    os.path.join(
        os.path.dirname(os.path.abspath(__file__)), '..', 'see2pick_manipulation', 'ik.py'
    ),
)
ik = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ik)


def mad(x):
    """연속 프레임 평균 절대 차(프레임 쌍마다), 정수 이미지면 0–255."""
    if len(x) < 2:
        return []
    return np.abs(np.diff(x.astype(np.float32), axis=0)).reshape(len(x) - 1, -1).mean(1).tolist()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--npz-dirs', nargs='+', required=True)
    ap.add_argument('--n-pre', type=int, default=5)
    ap.add_argument('--fps', type=float, default=10.0)
    ap.add_argument('--out', required=True)
    ap.add_argument('--frames-out', default=None, help='대표 손목 프레임(닫기 직전) 몇 개 저장')
    a = ap.parse_args()
    files = sorted(f for d in a.npz_dirs for f in glob.glob(os.path.join(d, '*.npz')))
    per, pre_vals = [], []
    diffs = {p: {'top': [], 'wrist': [], 'state': []} for p in ('hover', 'descend', 'approach')}
    frames = []
    n_frames = {'open': 0, 'pre': 0, 'close': 0, 'other': 0}
    for fn in files:
        z = np.load(fn)
        meta = json.loads(str(z['meta']))
        if str(meta['success']) != '1':
            continue
        g = z['action'][:, 4]
        n_frames['open'] += int(np.isclose(g, 0.019, atol=1e-4).sum())
        n_frames['pre'] += int(np.isclose(g, 0.010, atol=1e-4).sum())
        n_frames['close'] += int(np.isclose(g, -0.010, atol=1e-4).sum())
        n_frames['other'] += int(len(g) - sum(np.isclose(g, v, atol=1e-4).sum()
                                              for v in (0.019, 0.010, -0.010)))
        kp = np.nonzero(np.isclose(g, 0.010, atol=1e-4))[0]
        kc = np.nonzero(g < 0)[0]
        if not len(kp) or not len(kc):
            continue
        k_pre, k_close = int(kp[0]), int(kc[0])
        az = np.array([ik.fk(q[:4])[2] for q in z['action']])
        # 하강 시작: 0.010 뒤 action EE z가 대기 높이보다 1 mm 넘게 낮아진 첫 프레임
        zh = az[k_pre]
        kd = k_pre + int(np.argmax(az[k_pre:k_close + 1] < zh - 0.001))
        # 접근 이동 구간: action 팔이 움직이는(step 변화 > 0.005 rad) 0.019 구간
        da = np.abs(np.diff(z['action'][:, :4], axis=0)).max(1)
        mov = [i for i in range(k_pre) if da[i] > 0.005]
        seg = {'hover': (k_pre, kd), 'descend': (kd, k_close),
               'approach': (mov[0], mov[-1] + 1) if mov else (0, 0)}
        for name, (s, e) in seg.items():
            if e - s >= 2:
                diffs[name]['top'] += mad(z['images'][s:e])
                if 'images_wrist' in z.files:
                    diffs[name]['wrist'] += mad(z['images_wrist'][s:e])
                diffs[name]['state'] += np.abs(np.diff(z['state'][s:e], axis=0)).max(1).tolist()
        pre_vals += g[max(0, k_close - a.n_pre):k_close].tolist()
        per.append({'file': os.path.basename(fn), 'n': int(len(g)),
                    'hover_s': (kd - k_pre) / a.fps, 'descend_s': (k_close - kd) / a.fps,
                    'arrive_to_close_s': (k_close - k_pre) / a.fps,
                    'close_frame_frac': float((g < 0).mean())})
        if a.frames_out and len(frames) < 6 and 'images_wrist' in z.files:
            frames.append((os.path.basename(fn), z['images_wrist'][max(0, k_close - 1)],
                           z['images_wrist'][k_pre], z['images'][max(0, k_close - 1)]))

    def q(v):
        v = np.asarray(v, float)
        if not len(v):
            return None
        return {'n': int(len(v)), 'median': float(np.median(v)),
                'p05': float(np.percentile(v, 5)), 'p95': float(np.percentile(v, 95)),
                'min': float(v.min()), 'max': float(v.max())}

    tot = sum(n_frames.values())
    out = {
        'n_episodes': len(per),
        'n_frames': tot,
        'frame_frac': {k: v / tot for k, v in n_frames.items()},
        'hover_s': q([p['hover_s'] for p in per]),
        'descend_s': q([p['descend_s'] for p in per]),
        'arrive_to_close_s': q([p['arrive_to_close_s'] for p in per]),
        f'pre_close_{a.n_pre}_grip_action': q(pre_vals),
        'pre_close_grip_values': {str(round(v, 4)): int(c) for v, c in
                                  zip(*np.unique(np.round(pre_vals, 4), return_counts=True))},
        'consecutive_diff': {p: {k: q(v) for k, v in d.items()} for p, d in diffs.items()},
        'episodes': per,
    }
    json.dump(out, open(a.out, 'w'), ensure_ascii=False, indent=1)
    if a.frames_out and frames:
        np.savez_compressed(a.frames_out, names=np.array([f[0] for f in frames]),
                            wrist_pre_close=np.stack([f[1] for f in frames]),
                            wrist_hover=np.stack([f[2] for f in frames]),
                            top_pre_close=np.stack([f[3] for f in frames]))
    print(json.dumps({k: out[k] for k in ('n_episodes', 'n_frames', 'frame_frac', 'hover_s',
                                          'descend_s', 'arrive_to_close_s',
                                          'pre_close_grip_values')}, ensure_ascii=False))
    for p, d in out['consecutive_diff'].items():
        print(p, {k: (round(v['median'], 4) if v else None) for k, v in d.items()})


if __name__ == '__main__':
    main()
