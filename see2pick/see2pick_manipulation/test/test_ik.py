"""ik.py: 해석적 수직 IK ↔ 정기구학 왕복, 관절 한계, 기울인 자세, 수직 직선."""

import math

import pytest
from see2pick_manipulation import ik


@pytest.mark.parametrize('x,y,z', [(0.18, 0.0, 0.026), (0.15, 0.10, 0.065), (0.20, -0.12, 0.03),
                                   (0.142, 0.0, 0.015)])
def test_topdown_roundtrip(x, y, z):
    sols = ik.topdown_ik(x, y, z)
    assert sols
    for q in sols:
        fx, fy, fz, pitch = ik.fk(q)
        assert math.dist((fx, fy, fz), (x, y, z)) < 1e-9
        assert pitch == pytest.approx(math.pi / 2, abs=1e-9)   # 손가락이 아래
        assert ik.within_limits(q)


def test_out_of_reach_returns_empty():
    assert ik.topdown_ik(0.40, 0.0, 0.03) == []          # 팔 길이 밖
    assert ik.topdown_ik(0.012 + 0.230, 0.0, 0.076) == []  # 높고 먼 곳은 수직 불가


def test_pitched_zero_equals_topdown():
    for (x, y, z) in [(0.18, 0.0, 0.03), (0.15, -0.1, 0.06)]:
        a, b = ik.pitched_ik(x, y, z, 0.0), ik.topdown_ik(x, y, z)
        assert len(a) == len(b)
        for qa, qb in zip(a, b):
            assert qa == pytest.approx(qb, abs=1e-9)


def test_min_tilt_reaches_far_high_point():
    x, y, z = 0.1439, -0.1575, 0.076                     # dev seed 4102 blue의 들기 끝점
    assert ik.topdown_ik(x, y, z) == []
    q, t = ik.ik_min_tilt(x, y, z, math.radians(20))
    assert q is not None and 0 < t <= math.radians(20)
    fx, fy, fz, pitch = ik.fk(q)
    assert math.dist((fx, fy, fz), (x, y, z)) < 1e-9
    assert pitch == pytest.approx(math.pi / 2 - t, abs=1e-9)
    assert ik.ik_min_tilt(x, y, z, 0.0) == (None, None)


def test_vertical_line_is_vertical_and_continuous():
    qs = ik.vertical_line(0.18, 0.05, 0.065, 0.026, step=0.005)
    assert qs is not None and len(qs) == 9               # 39 mm / 5 mm → 8 구간
    zs = [ik.fk(q)[2] for q in qs]
    assert zs[0] == pytest.approx(0.065) and zs[-1] == pytest.approx(0.026)
    for q in qs:
        fx, fy, _, _ = ik.fk(q)
        assert math.hypot(fx - 0.18, fy - 0.05) < 1e-9
    for a, b in zip(qs, qs[1:]):
        assert max(abs(u - v) for u, v in zip(a, b)) < 0.1  # 점 사이 관절 변화가 작다
    assert ik.line_max_tilt(qs) < 1e-9
