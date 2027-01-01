"""합성 hand-eye: 참값 X를 5가지 방법이 복원하는지, 회전축 한 축뿐인 자세 집합에서 오차가 커지는지."""

import numpy as np
import pytest
from see2pick_perception import handeye as HE

X_TRUE = HE.make_T(HE.rotvec_to_R([0.1, 0.5, -0.2]), [0.07, 0.0, 0.05])
T_B_T = HE.make_T(HE.rotvec_to_R([0, 0, 0.3]), [0.25, 0.02, 0.0])


@pytest.mark.parametrize('method', list(HE.METHODS))
def test_recovers_X_noise_free(method):
    rng = np.random.default_rng(0)
    Tg, Tc = HE.synth_pairs(X_TRUE, T_B_T, 15, rng)
    dt, dr = HE.errors(HE.solve(Tg, Tc, method), X_TRUE)
    assert dt < 0.1 and dr < 0.01, (dt, dr)


@pytest.mark.parametrize('method', list(HE.METHODS))
def test_recovers_X_with_rot_noise(method):
    """T_b_g 회전 노이즈 σ 0.1°: 정확하진 않지만 복원(오차 상한은 느슨하게)."""
    rng = np.random.default_rng(1)
    Tg, Tc = HE.synth_pairs(X_TRUE, T_B_T, 20, rng)
    Tg = [HE.perturb_rot(T, 0.1, rng) for T in Tg]
    dt, dr = HE.errors(HE.solve(Tg, Tc, method), X_TRUE)
    assert dt < 10.0 and dr < 1.0, (dt, dr)


@pytest.mark.parametrize('method', list(HE.METHODS))
def test_single_axis_rotation_is_worse(method):
    """
    회전축이 한 축(z)뿐이면 X의 그 축 방향 평행이동이 정해지지 않는다(AX = XB 퇴화).

    같은 노이즈(σ 0.1°)에서 전축 회전 자세보다 평행이동 오차가 커야 한다.
    """
    rng = np.random.default_rng(2)
    Tg, Tc = HE.synth_pairs(X_TRUE, T_B_T, 20, rng)
    Tg = [HE.perturb_rot(T, 0.1, rng) for T in Tg]
    full = HE.errors(HE.solve(Tg, Tc, method), X_TRUE)[0]
    Tg1, Tc1 = HE.synth_pairs(X_TRUE, T_B_T, 20, rng, axis=[0, 0, 1])
    Tg1 = [HE.perturb_rot(T, 0.1, rng) for T in Tg1]
    single = HE.errors(HE.solve(Tg1, Tc1, method), X_TRUE)[0]
    # 퇴화 자세에서는 방법에 따라 해가 NaN이 되기도 한다(Park, 이번 seed). NaN도 '실패'로 본다.
    assert (not np.isfinite(single)) or single > full, (single, full)
