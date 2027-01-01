"""
집기 판단에 쓰는 순수 함수들 (ROS 의존 없음, pytest 대상).

- 색 이름 정규화, 최근 N프레임 중앙값
- 그리퍼 닫힘 판정: /joint_states의 gripper_left_joint 값으로 "쥠 / 빈 손"을 가른다.
  GripperCommand 결과의 reached_goal은 다 닫히기 전에 True가 오므로(3단계 기록) 쓰지 않는다.
- 실패 분류: 단계별 결과 → 실패 이유 코드 하나
"""

import math
import statistics

COLORS = {'red': 'red_cube', 'green': 'green_cube', 'blue': 'blue_cube'}
FAILURE_CODES = ('not_detected', 'unreachable_ik', 'plan_failed', 'empty_grasp', 'dropped',
                 'timeout')


def normalize_color(color):
    """'red' / 'RED' / 'red_cube' → 'red_cube'. 모르는 색이면 None."""
    c = (color or '').strip().lower()
    if c in COLORS:
        return COLORS[c]
    if c in COLORS.values():
        return c
    return None


def median_xyz(samples):
    """성분별 중앙값: samples [(x, y, z), ...] → (x, y, z). 비어 있으면 None."""
    if not samples:
        return None
    return tuple(statistics.median(s[i] for s in samples) for i in range(3))


def spread_mm(samples):
    """중앙값에서 가장 먼 표본까지의 xy 거리 [mm] (추정이 흔들리는지 보는 값)."""
    m = median_xyz(samples)
    if m is None:
        return math.nan
    return max(1000.0 * math.hypot(s[0] - m[0], s[1] - m[1]) for s in samples)


def gripper_holding(q, empty_q):
    """
    gripper_left_joint 값 q로 쥐었는지 판단한다.

    q가 empty_q 이하면(닫힘 끝까지 갔으면) 손가락 사이에 아무것도 없다 → False.
    블록 1 측정(physics step 1 ms): 30 mm 큐브를 쥐면 −0.0088 ~ −0.0005, 빈 손은 −0.0100.
    q가 NaN(아직 joint_states 없음)이면 False.
    """
    if q is None or math.isnan(q):
        return False
    return q > empty_q


def classify_failure(detected, ik_ok, plan_ok, grasp_holding, hold_holding, timed_out):
    """
    단계 결과 → 실패 이유 코드("" = 성공). 앞 단계 실패가 우선한다.

    각 인자는 True/False, 또는 그 단계까지 가지 못했으면 None이다.
    timed_out은 어느 단계에서든 시간 초과가 났는지를 뜻하고, 다른 실패보다 먼저 보고한다.
    """
    if timed_out:
        return 'timeout'
    for ok, code in ((detected, 'not_detected'), (ik_ok, 'unreachable_ik'),
                     (plan_ok, 'plan_failed'), (grasp_holding, 'empty_grasp'),
                     (hold_holding, 'dropped')):
        if ok is None or not ok:
            return code
    return ''


def joint_move_time(q0, q1, max_vel, scale, min_time=0.5):
    """관절 공간 직선 이동 시간 [s]: 가장 많이 움직이는 관절 / (max_vel × scale)."""
    d = max(abs(a - b) for a, b in zip(q0, q1))
    return max(min_time, d / (max_vel * scale))
