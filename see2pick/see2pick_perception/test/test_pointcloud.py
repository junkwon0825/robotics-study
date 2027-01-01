"""pointcloud.py(3D 비전 Python 기준 구현) 시험: 참값을 아는 합성 데이터."""

import numpy as np
from see2pick_perception import geometry as G
from see2pick_perception import pointcloud as PC


def test_backproject_known_pixel():
    depth = np.full((3, 4), 2.0, np.float32)
    K = [100, 0, 1, 0, 100, 1, 0, 0, 1]
    pts, idx = PC.backproject(depth, K, 0.1, 5.0)
    assert pts.shape == (12, 3)
    np.testing.assert_allclose(pts[3], [0.04, -0.02, 2.0])
    np.testing.assert_allclose(pts[5], [0.0, 0.0, 2.0])
    assert list(idx) == list(range(12))


def test_backproject_skips_invalid():
    depth = np.array([[np.nan, 0.05, 1.0, np.inf]], np.float32)
    pts, idx = PC.backproject(depth, [10, 0, 1, 0, 10, 0, 0, 0, 1], 0.1, 2.0)
    assert list(idx) == [2]
    np.testing.assert_allclose(pts[0], [0.1, 0.0, 1.0])


def test_voxel_mean_and_negative_floor():
    pts = np.array([[0.2, 0.2, 0.2], [0.4, 0.6, 0.8], [-0.5, 0.5, 0.5]])
    out, lab = PC.voxel_downsample(pts, 1.0, np.array([1, 1, 2], np.int8))
    order = np.argsort(out[:, 0])
    np.testing.assert_allclose(out[order], [[-0.5, 0.5, 0.5], [0.3, 0.4, 0.5]])
    assert list(lab[order]) == [2, 1]


def test_ransac_plane_with_outliers():
    g = np.stack(np.meshgrid(np.arange(20) * 0.01, np.arange(20) * 0.01), -1).reshape(-1, 2)
    plane = np.c_[g, np.full(len(g), 0.02)]
    out = np.c_[np.arange(100) * 0.003, np.full(100, 0.1), 0.05 + 0.001 * (np.arange(100) % 7)]
    (a, b, c, d), inl = PC.fit_plane_ransac(np.r_[plane, out], 0.002, 200, 1)
    assert inl.sum() == 400 and inl[:400].all()
    assert abs(abs(c) - 1.0) < 1e-6
    assert abs(c * 0.02 + d) < 1e-6


def test_cluster_two_blobs_and_noise():
    a = np.stack(np.meshgrid(*[np.arange(5) * 0.005] * 3), -1).reshape(-1, 3)
    b = np.stack(np.meshgrid(*[np.arange(3) * 0.005] * 3), -1).reshape(-1, 3) + [0.1, 0, 0]
    pts = np.r_[a, b, [[0.5, 0.5, 0.5]]]
    cl = PC.euclidean_cluster(pts, 0.006, 2)
    assert [len(c) for c in cl] == [125, 27]
    assert sorted(cl[1])[0] == 125


def _render_scene(cube_xyz, size=0.03, cam_z=0.6, W=640, H=480, f=554.25):
    """위에서 내려다보는 카메라로 탁자(z 0) + 큐브(축 정렬) 깊이 영상을 광선 추적으로 만든다."""
    K = np.array([f, 0, W / 2, 0, f, H / 2, 0, 0, 1.0])
    T = G.make_T(np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1.0]]), [0.2, 0.0, cam_z])
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    ray = np.stack([(u - W / 2) / f, (v - H / 2) / f, np.ones_like(u, float)], -1)
    rw = ray @ T[:3, :3].T            # world 방향, 광학 z 1당
    o = T[:3, 3]
    depth = (o[2] - 0.0) / -rw[..., 2]  # 탁자
    color = np.full((H, W, 3), 200, np.uint8)
    for (cx, cy, cz), bgr in zip(cube_xyz, [(0, 0, 220), (0, 200, 0), (220, 30, 0)]):
        top = cz + size / 2
        t = (o[2] - top) / -rw[..., 2]
        px, py = o[0] + t * rw[..., 0], o[1] + t * rw[..., 1]
        hit = (abs(px - cx) <= size / 2) & (abs(py - cy) <= size / 2) & (t < depth)
        depth[hit] = t[hit]
        color[hit] = bgr
    return depth.astype(np.float32), color, K, T


def test_localize_cubes_synthetic_top_faces():
    cubes = [(0.15, -0.05, 0.015), (0.22, 0.08, 0.035), (0.27, -0.12, 0.055)]
    depth, color, K, T = _render_scene(cubes)
    est, diag = PC.localize_cubes(depth, color, K, T)
    assert set(est) == set(PC.CLASS_NAMES)
    for name, c in zip(PC.CLASS_NAMES, cubes):
        err = np.linalg.norm(est[name] - np.array(c))
        assert err < 0.002, (name, est[name], c)


def test_top_face_methods_noise_bias():
    """가우시안 z 노이즈(σ 2 mm) 윗면: p95는 위로 치우치고, median·plane은 참값 근처."""
    rng = np.random.default_rng(1)
    xy = rng.uniform(-0.015, 0.015, (400, 2))
    z = 0.030 + rng.normal(0.0, 0.002, 400)
    c = np.column_stack([xy, z])
    p = dict(PC.DEFAULTS)
    tops = {}
    for m in ('p95', 'median', 'plane'):
        p['top_method'] = m
        tops[m], band = PC.top_face(c, p)
        assert band.shape[0] > 0
    assert tops['p95'] - 0.030 > 0.002
    assert abs(tops['median'] - 0.030) < 0.0005
    assert abs(tops['plane'] - 0.030) < 0.001


def test_yaw_icp_recovers_square_yaw():
    """3 mm 격자로 샘플한 정사각형 윗면(yaw 5~80°): minAreaRect 초기값 ICP가 90° 접은 오차 1° 안."""
    rng = np.random.default_rng(3)
    errs = []
    for deg in (5.0, 20.0, 37.0, 52.0, 80.0):
        th = np.radians(deg)
        R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
        g = PC.square_model(0.03, 0.003)
        xy = g @ R.T + [0.2, 0.05] + rng.normal(0, 0.0003, g.shape)
        est, _ = PC.yaw_icp(xy, 0.03, PC.yaw_min_rect(xy))
        errs.append(float(PC.fold90(np.degrees(est) - deg)))
    assert max(errs) < 1.0, errs


def test_fold90():
    assert np.allclose(PC.fold90([0, 89, 91, 45, -10, 135]), [0, 1, 1, 45, 10, 45])


def test_estimate_yaw_methods():
    """estimate_yaw: minrect·icp가 20° 정사각형 윗면을 1° 안으로, none·점 부족은 None."""
    th = np.radians(20.0)
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    xy = PC.square_model(0.03, 0.003) @ R.T
    pts = np.column_stack([xy, np.full(len(xy), 0.03)])
    for m in ('minrect', 'icp'):
        assert PC.fold90(np.degrees(PC.estimate_yaw(pts, m)) - 20.0) < 1.0
    assert PC.estimate_yaw(pts, 'none') is None
    assert PC.estimate_yaw(pts[:3], 'minrect') is None
