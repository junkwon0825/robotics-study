"""pick_logic.py: 색 이름, 중앙값, 그리퍼 닫힘 판정, 실패 분류."""

import math

import pytest
from see2pick_manipulation import pick_logic as L


def test_normalize_color():
    assert L.normalize_color('red') == 'red_cube'
    assert L.normalize_color(' Blue ') == 'blue_cube'
    assert L.normalize_color('green_cube') == 'green_cube'
    assert L.normalize_color('yellow') is None
    assert L.normalize_color('') is None


def test_median_ignores_outlier():
    pts = [(0.10, 0.0, 0.015), (0.101, 0.001, 0.015), (0.5, 0.5, 0.015), (0.099, -0.001, 0.015),
           (0.100, 0.0, 0.015)]
    m = L.median_xyz(pts)
    assert m == pytest.approx((0.100, 0.0, 0.015))
    assert L.median_xyz([]) is None
    assert L.spread_mm(pts) == pytest.approx(1000 * math.hypot(0.4, 0.5))


@pytest.mark.parametrize('q,holding', [
    (-0.0100, False),   # 빈 손: 닫힘 끝 (블록 1, 20 mm 큐브·빈 손)
    (-0.0093, False),   # 임계값과 같으면 빈 손
    (-0.0088, True),    # 30 mm 큐브를 30° 어긋나게 쥔 경우의 최솟값 (블록 1)
    (-0.0071, True),    # 30 mm 큐브 정렬 (블록 1)
    (-0.0005, True),    # 대각선으로 쥠 (블록 1, 45°)
    (math.nan, False),  # joint_states 없음
    (None, False),
])
def test_gripper_holding(q, holding):
    assert L.gripper_holding(q, -0.0093) is holding


def test_classify_failure_order():
    T = True
    assert L.classify_failure(T, T, T, T, T, False) == ''
    assert L.classify_failure(False, None, None, None, None, False) == 'not_detected'
    assert L.classify_failure(T, False, None, None, None, False) == 'unreachable_ik'
    assert L.classify_failure(T, T, False, None, None, False) == 'plan_failed'
    assert L.classify_failure(T, T, T, False, None, False) == 'empty_grasp'
    assert L.classify_failure(T, T, T, T, False, False) == 'dropped'
    # 들기 경로 실패는 쥔 뒤라도 plan_failed (컨트롤러가 plan_ok=False로 둔다)
    assert L.classify_failure(T, T, False, T, None, False) == 'plan_failed'
    # 시간 초과는 어느 단계에서든 timeout
    assert L.classify_failure(T, T, None, None, None, True) == 'timeout'
    assert set(L.FAILURE_CODES) >= {'not_detected', 'unreachable_ik', 'plan_failed',
                                    'empty_grasp', 'dropped', 'timeout'}


def test_joint_move_time():
    assert L.joint_move_time([0, 0, 0, 0], [1.5, 0, 0, 0], 5.0, 0.3) == pytest.approx(1.0)
    assert L.joint_move_time([0, 0, 0, 0], [0.01, 0, 0, 0], 5.0, 0.3) == 0.5
