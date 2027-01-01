#!/usr/bin/env python3
"""
7단계 측정 분석: run_trials.py의 runs CSV + pick_evaluator의 eval CSV → 요약(텍스트).

- 성공률(실제 자세 판정) + Wilson 95% 신뢰구간
- 실패 분류(컨트롤러 이유 코드별 횟수, 대표 사례 = 각 코드의 첫 회차), 컨트롤러 판정과 실제 판정이 다른 회차
- 단계별 소요 시간(wall), 위치 추정 오차, 이미지 수신 → 첫 팔 명령 지연(회차별 + 중앙값), MoveIt 대체 경로 사용 수
- 그리퍼와 큐브 yaw 차이(0~45°, 4자유도라 그리퍼 방향은 위치로 정해짐)

사용: python3 analyze_trials.py --runs runs_yolo.csv --eval eval_yolo.csv [--out summary.txt]
"""

import argparse
import csv
import math
import statistics as st

J1_X = 0.012


def wilson(k, n, z=1.959964):
    """Wilson 점수 구간 (k 성공 / n)."""
    if n == 0:
        return (math.nan, math.nan)
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return (c - h, c + h)


def rel_yaw_deg(x, y, cube_yaw_deg):
    """그리퍼 yaw(atan2(y, x − 0.012))와 큐브 yaw의 차이를 90° 대칭으로 접어 0~45°로."""
    g = math.degrees(math.atan2(y, x - J1_X))
    d = (cube_yaw_deg - g) % 90.0
    return min(d, 90.0 - d)


def q(vals, p):
    s = sorted(vals)
    if not s:
        return math.nan
    k = (len(s) - 1) * p
    lo, hi = math.floor(k), math.ceil(k)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def fmt_stats(vals, unit=''):
    if not vals:
        return '미측정'
    return (f'N={len(vals)} 중앙값 {st.median(vals):.2f}{unit} 평균 {st.mean(vals):.2f} '
            f'p95 {q(vals, 0.95):.2f} 최소 {min(vals):.2f} 최대 {max(vals):.2f}'
            + (f' 표준편차 {st.stdev(vals):.2f}' if len(vals) > 1 else ''))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--runs', required=True)
    ap.add_argument('--eval', required=True)
    ap.add_argument('--out', default='')
    a = ap.parse_args()
    runs = list(csv.DictReader(open(a.runs)))
    ev = {r['goal_id']: r for r in csv.DictReader(open(a.eval))}
    lines = []
    P = lines.append
    rows = []
    for r in runs:
        e = ev.get(r['goal_id'], {})
        rows.append((r, e))
    n_all = len(rows)
    if n_all == 0:
        raise SystemExit(f'{a.runs}: 회차가 없다')
    n_unk = sum(1 for _, e in rows if e.get('truth_success', '') == '')
    n = n_all - n_unk
    k = sum(1 for _, e in rows if e.get('truth_success') == '1')
    P(f'# {a.runs} + {a.eval}')
    if n:
        lo, hi = wilson(k, n)
        P(f'성공(실제 자세: 5 cm 들어 2 s 유지 후 상승 ≥ 0.045 m): {k}/{n} = {k / n:.3f}, '
          f'Wilson 95% CI [{lo:.3f}, {hi:.3f}]')
    if n_unk:
        P(f'판정 불가(실제 자세 없음·평가 행 없음): {n_unk}회 (성공률 분모에서 뺌)')
    kc = sum(1 for r, _ in rows if r['success'] == '1')
    P(f'컨트롤러 자체 판정 성공: {kc}/{n_all}')
    mism = [(r, e) for r, e in rows if (r['success'] == '1') != (e.get('truth_success') == '1')]
    P(f'컨트롤러 판정 ≠ 실제 판정: {len(mism)}건 '
      + ', '.join(f"seed {r['seed']} {r['color']} (ctrl {r['success']}, truth "
                  f"{e.get('truth_success', '?')}, rise {e.get('rise_m', '')})" for r, e in mism))
    P('')
    P('## 실패 분류 (컨트롤러 이유 코드)')
    codes = {}
    for r, e in rows:
        if r['success'] != '1':
            codes.setdefault(r['failure_reason'] or '(없음)', []).append((r, e))
    if not codes:
        P('실패 없음')
    for c, lst in sorted(codes.items(), key=lambda kv: -len(kv[1])):
        r, e = lst[0]
        seeds = ', '.join(x['seed'] for x, _ in lst)
        P(f"- {c}: {len(lst)}회 (seed {seeds}). 대표: seed {r['seed']} "
          f"{r['color']} 목표 ({r['target_x']}, {r['target_y']}) yaw {r['target_yaw_deg']}°, "
          f"notes: {e.get('notes', '') or '-'}")
    P('')
    P('## 그리퍼–큐브 yaw 차이 (0~45°)')
    for lab, sel in (('성공', '1'), ('실패', '0')):
        v = [rel_yaw_deg(float(r['target_x']), float(r['target_y']), float(r['target_yaw_deg']))
             for r, e in rows if (e.get('truth_success') == '1') == (sel == '1')]
        P(f'{lab}: {fmt_stats(v, "°")}')
    P('')
    P('## 위치 추정 오차 (컨트롤러가 쓴 중앙값 xy − goal 시작 때 실제 xy) [mm]')
    P(fmt_stats([float(e['est_err_mm']) for _, e in rows if e.get('est_err_mm')], ' mm'))
    P('')
    P('## 지연 (wall, time.monotonic_ns)')
    li = [float(e['latency_img_to_cmd_ms']) for _, e in rows if e.get('latency_img_to_cmd_ms')]
    P(f'이미지 수신 → 첫 팔 명령: {fmt_stats(li, " ms")}')
    per_trial = [f"{r['seed']}:{e.get('latency_img_to_cmd_ms') or '-'}" for r, e in rows]
    P('회차별 [ms]: ' + ', '.join(per_trial))
    lg = [float(e['latency_goal_to_cmd_ms']) for _, e in rows if e.get('latency_goal_to_cmd_ms')]
    P(f'goal 수락 → 첫 팔 명령: {fmt_stats(lg, " ms")}')
    pm = [float(e['plan_ms_approach']) for _, e in rows
          if e.get('plan_ms_approach') not in ('', 'nan')]
    P(f'MoveIt 대기 자세 계획 시간: {fmt_stats(pm, " ms")}')
    P('')
    P('## 단계별 소요 시간 (wall, s)')
    for ph in ('detect', 'approach', 'descend', 'grasp', 'lift', 'hold'):
        vals = [float(e[f't_{ph}_s']) for _, e in rows if e.get(f't_{ph}_s')]
        P(f"{ph}: {fmt_stats(vals, ' s')}")
    dur = [float(e['duration_s']) for _, e in rows if e.get('duration_s')]
    P(f"goal 전체(duration_s): {fmt_stats(dur, ' s')}")
    P('')
    nf = sum(int(e.get('n_fjt') or 0) for _, e in rows)
    nfg = sum(1 for _, e in rows if int(e.get('n_fjt') or 0) > 0)
    P(f'MoveIt 대체 경로(FJT 직접) 사용: 이동 {nf}번, goal {nfg}개')
    out = '\n'.join(lines)
    print(out)
    if a.out:
        with open(a.out, 'w') as f:
            f.write(out + '\n')


if __name__ == '__main__':
    main()
