"""geometry.py 순수 함수 테스트. 손계산 값과 비교한다."""

import math

import numpy as np
import pytest
from see2pick_perception import geometry as G

FX = FY = 554.2546
CX, CY = 320.0, 240.0


def straight_down_T(x=0.20, y=0.0, z=0.60):
    """Launch 기본 카메라: (x, y, z), pitch=+pi/2 (아래를 봄)."""
    return G.camera_T_world_optical(x, y, z, 0.0, math.pi / 2, 0.0)


def test_rpy_matches_known_rotation():
    # yaw 90도: x축 → y축
    R = G.rpy_to_rot(0, 0, math.pi / 2)
    np.testing.assert_allclose(R @ [1, 0, 0], [0, 1, 0], atol=1e-12)
    # pitch +90도: x축 → -z (아래)
    R = G.rpy_to_rot(0, math.pi / 2, 0)
    np.testing.assert_allclose(R @ [1, 0, 0], [0, 0, -1], atol=1e-12)


def test_quat_rot_roundtrip():
    q = (0.0, 0.0, math.sin(0.3), math.cos(0.3))  # yaw 0.6
    np.testing.assert_allclose(G.quat_to_rot(*q), G.rpy_to_rot(0, 0, 0.6), atol=1e-12)


def test_optical_axes_straight_down():
    """
    아래를 보는 카메라의 광학 축.

    광학 z(시선)=world -z, 광학 x(이미지 오른쪽)=world -y, 광학 y(이미지 아래)=world -x
    (손으로 그린 축 그림과 같은 결과).
    """
    R = straight_down_T()[:3, :3]
    np.testing.assert_allclose(R[:, 2], [0, 0, -1], atol=1e-12)
    np.testing.assert_allclose(R[:, 0], [0, -1, 0], atol=1e-12)
    np.testing.assert_allclose(R[:, 1], [-1, 0, 0], atol=1e-12)


def test_project_point_below_camera_is_principal_point():
    uv, Z = G.project_points([[0.20, 0.0, 0.0]], straight_down_T(), FX, FY, CX, CY)
    np.testing.assert_allclose(uv[0], [CX, CY], atol=1e-9)
    assert Z[0] == pytest.approx(0.60)


def test_project_point_hand_computed():
    # world (0.30, 0.10, 0.015): 광학 X = -(y-0) = -0.10, 광학 Y = -(x-0.20) = -0.10,
    # Z = 0.60-0.015 = 0.585.  u = 554.2546*(-0.10/0.585)+320 = 225.256..., v 같은 값 - 80 차이
    uv, Z = G.project_points([[0.30, 0.10, 0.015]], straight_down_T(), FX, FY, CX, CY)
    u_hand = FX * (-0.10 / 0.585) + CX
    v_hand = FY * (-0.10 / 0.585) + CY
    assert uv[0, 0] == pytest.approx(u_hand, abs=1e-9)
    assert uv[0, 1] == pytest.approx(v_hand, abs=1e-9)
    assert u_hand == pytest.approx(225.2556, abs=1e-3)
    assert v_hand == pytest.approx(145.2556, abs=1e-3)


def test_pixel_to_ray_center_and_corner():
    np.testing.assert_allclose(G.pixel_to_ray(CX, CY, FX, FY, CX, CY), [0, 0, 1])
    d = G.pixel_to_ray(CX + FX, CY, FX, FY, CX, CY)  # 45도 오른쪽
    np.testing.assert_allclose(d, [1 / math.sqrt(2), 0, 1 / math.sqrt(2)], atol=1e-12)


def test_ray_plane_hand_computed():
    p = G.ray_plane_z([0, 0, 1.0], [0.6, 0, -0.8], 0.2)  # s = 1.0 → (0.6, 0, 0.2)
    np.testing.assert_allclose(p, [0.6, 0, 0.2], atol=1e-12)
    assert G.ray_plane_z([0, 0, 1], [1, 0, 0], 0.0) is None      # 평행
    assert G.ray_plane_z([0, 0, 1], [0, 0, 1], 0.0) is None      # 뒤쪽


def test_pixel_to_plane_inverts_projection_straight_down():
    T = straight_down_T()
    P = np.array([0.30, 0.10, 0.015])
    uv, _ = G.project_points([P], T, FX, FY, CX, CY)
    est = G.pixel_to_plane(uv[0, 0], uv[0, 1], FX, FY, CX, CY, T, 0.015)
    np.testing.assert_allclose(est, P, atol=1e-9)


def test_pixel_to_plane_inverts_projection_tilted_camera():
    # 기울어진 카메라(roll/pitch/yaw 모두 0이 아님)에서도 투영 ↔ 역투영이 맞는지
    T = G.camera_T_world_optical(-0.1, 0.2, 0.5, 0.1, 1.0, -0.4)
    rng = np.random.default_rng(0)
    for _ in range(20):
        P = np.array([rng.uniform(0.1, 0.3), rng.uniform(-0.15, 0.15), 0.015])
        uv, Z = G.project_points([P], T, FX, FY, CX, CY)
        assert Z[0] > 0
        est = G.pixel_to_plane(uv[0, 0], uv[0, 1], FX, FY, CX, CY, T, 0.015)
        np.testing.assert_allclose(est, P, atol=1e-9)


def test_cube_corners_and_bbox():
    c = G.cube_corners((0, 0, 0), (0, 0, 0, 1), 0.03)
    assert c.shape == (8, 3)
    np.testing.assert_allclose(c.min(axis=0), [-0.015] * 3)
    # 45도 회전하면 xy 외접 범위가 sqrt(2)배
    q = (0, 0, math.sin(math.pi / 8), math.cos(math.pi / 8))
    c = G.cube_corners((0, 0, 0), q, 0.03)
    assert c[:, 0].max() == pytest.approx(0.015 * math.sqrt(2))
    assert G.bbox_of_points(np.array([[-5, 3], [700, 20]]), 640, 480) == (0, 3, 640, 20)


def test_iou():
    assert G.iou((0, 0, 10, 10), (0, 0, 10, 10)) == pytest.approx(1.0)
    assert G.iou((0, 0, 10, 10), (5, 0, 15, 10)) == pytest.approx(50 / 150)
    assert G.iou((0, 0, 1, 1), (2, 2, 3, 3)) == 0.0


def test_localize_picks_best_per_class_and_hand_value():
    from see2pick_perception.localizer import localize
    K = [FX, 0, CX, 0, FY, CY, 0, 0, 1]
    T = straight_down_T()
    # 박스 중심이 주점(320, 240) → 카메라 바로 아래 (0.20, 0, plane_z)
    dets = [('red_cube', 0.9, (310, 230, 330, 250)), ('red_cube', 0.5, (0, 0, 10, 10))]
    est = localize(dets, K, T, 0.015)
    score, p, (u, v) = est['red_cube']
    assert score == 0.9 and (u, v) == (320.0, 240.0)
    np.testing.assert_allclose(p, [0.20, 0.0, 0.015], atol=1e-12)
    # 손계산: u = 320 + 100 → 광학 X/Z = 100/fx, Z = 0.585 → world y = -0.585*100/fx
    est = localize([('blue_cube', 1.0, (410, 230, 430, 250))], K, T, 0.015)
    np.testing.assert_allclose(est['blue_cube'][1], [0.20, -0.585 * 100 / FX, 0.015], atol=1e-12)
