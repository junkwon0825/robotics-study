"""scene.py: seed 배치 재현성·간격·범위, 월드 SDF, fx 계산."""

import math
import xml.etree.ElementTree as ET

from see2pick_bringup import scene


def test_layout_deterministic_and_valid():
    for seed in range(200):
        a = scene.sample_layout(seed)
        assert a == scene.sample_layout(seed)
        assert list(a) == scene.CUBE_NAMES
        pts = list(a.values())
        for i, (x, y, z, yaw) in enumerate(pts):
            r = math.hypot(x - scene.JOINT1_XY[0], y - scene.JOINT1_XY[1])
            assert scene.R_MIN - 1e-9 <= r <= scene.R_MAX + 1e-9
            assert z == scene.CUBE_SIZE / 2
            for (x2, y2, _, _) in pts[i + 1:]:
                assert math.hypot(x - x2, y - y2) >= scene.MIN_SPACING


def test_world_sdf_parses_and_has_cubes_camera():
    root = ET.fromstring(scene.make_world_sdf(scene.sample_layout(0)))
    names = [m.get('name') for m in root.iter('model')]
    assert {'red_cube', 'green_cube', 'blue_cube', 'overhead_camera'} <= set(names)
    plugins = [p.get('filename') for p in root.iter('plugin')]
    assert 'gz-sim-sensors-system' in plugins


def test_expected_fx():
    assert abs(scene.expected_fx(640, 1.0472) - 554.2545) < 1e-3


def test_realistic_source_and_checkerboard_sdf():
    # 넓은 화각 원본은 640×480·60°와 초점거리가 같아야 한다(lens_sim이 같은 fx로 자른다)
    src = scene.REALISTIC_SOURCE
    assert abs(scene.expected_fx(src['cam_width'], src['cam_hfov']) -
               scene.expected_fx(640, 1.0472)) < 1e-3
    cam = dict(scene.CAMERA_DEFAULTS, **src)
    root = ET.fromstring(scene.make_world_sdf(scene.sample_layout(0), cam,
                                              cam_topic='camera_wide/image', checkerboard=True))
    assert root.find('.//sensor/topic').text == 'camera_wide/image'
    assert int(root.find('.//camera/image/width').text) == 800
    names = [m.get('name') for m in root.iter('model')]
    assert 'checkerboard' in names
    pts = scene.checker_corners_local()
    assert len(pts) == (scene.CHECKER_COLS - 1) * (scene.CHECKER_ROWS - 1)
    assert abs(sum(p[0] for p in pts)) < 1e-9 and abs(sum(p[1] for p in pts)) < 1e-9
