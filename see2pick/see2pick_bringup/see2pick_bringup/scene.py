"""
see2pick 장면 정의: 큐브 무작위 배치(seed)와 월드 SDF 생성.

이 모듈은 ROS에 의존하지 않는 순수 Python이다. launch(월드 파일 생성), 데이터셋 생성기,
평가 스크립트가 같은 함수를 써서 "seed → 큐브 배치"가 항상 같게 한다.

좌표계: Gazebo/ROS `world` (x 앞, y 왼쪽, z 위). OM-X 베이스는 world 원점에 있다.
"""

import math
import random

# ---------------------------------------------------------------------------
# 큐브
# ---------------------------------------------------------------------------
CUBE_NAMES = ['red_cube', 'green_cube', 'blue_cube']
CUBE_RGB = {
    'red_cube': (0.85, 0.05, 0.05),
    'green_cube': (0.05, 0.70, 0.05),
    'blue_cube': (0.05, 0.10, 0.85),
}
# 한 변 길이 [m]. 그리퍼 손끝 간격(URDF/메시에서 계산, docs/stage6_prep.md)을 보고 정했다.
CUBE_SIZE = 0.03
CUBE_MASS = 0.02  # [kg]
CUBE_MU = 1.0     # 큐브 충돌면 마찰계수(ODE mu, mu2). 그리퍼 쪽(ROBOTIS 모델)은 건드리지 않는다.

# 물리 step [s]. ROBOTIS empty_world.sdf는 0.005(update rate 500, real_time_factor 1).
# update rate는 2.5/step으로 둔다(0.005 → 500으로 ROBOTIS와 같고, 0.001 → 2500; 실제 속도는 RTF 1로 제한).
# 2026-12-20 6단계 블록 1: 0.005에서는 30 mm 큐브가 들어 올린 뒤 그리퍼에서 미끄러져 0/5,
# 0.001에서는 5/5 → 기본값을 0.001로 바꿨다(docs/stage6_report.md 1절). 4·5단계 측정은 0.005였다.
PHYSICS_STEP = 0.001

# 6단계 잡기 물리 시험용 고정 배치(layout:=grasp_test): 시험 큐브(red) 하나만 팔 앞에 두고
# 나머지 둘은 팔이 지나가지 않는 뒤쪽에 둔다.
GRASP_TEST_XY = (0.18, 0.0)

# 배치 범위: joint1 축(x=0.012, y=0) 기준 극좌표.
# r 상한 0.21 m: 접근 전 대기 높이(z 0.065)에서 수직 자세가 있는 경계 0.214 m(해석적 IK + MoveIt FK,
# docs/stage6_prep.md) 안쪽. 2026-12-20에 0.24에서 바꿨다.
# 주의: 데이터셋 cubes_v1(seed 1000-3099)과 5단계 1차 측정(seed 2800-2829)은 R_MAX 0.24로 만들었다.
#       같은 seed라도 배치가 달라지므로, 그것을 재현하려면 R_MAX_V1을 r_max로 넘긴다.
JOINT1_XY = (0.012, 0.0)
R_MIN, R_MAX = 0.13, 0.21
R_MAX_V1 = 0.24
THETA_MAX = math.radians(60.0)
MIN_SPACING = 0.06  # 큐브 중심 사이 최소 거리 [m]

# ---------------------------------------------------------------------------
# 카메라 (기본값; launch 인자로 바꿀 수 있다)
# ---------------------------------------------------------------------------
CAMERA_DEFAULTS = {
    'cam_x': 0.20,
    'cam_y': 0.0,
    'cam_z': 0.60,
    'cam_roll': 0.0,
    'cam_pitch': math.pi / 2,  # +x(카메라 시선)를 아래(-z)로
    'cam_yaw': 0.0,
    'cam_width': 640,
    'cam_height': 480,
    'cam_hfov': 1.0472,  # 60 deg
    'cam_rate': 15.0,
}

# "realistic" 위 카메라(2026-12-23): 렌즈 왜곡(OpenCV Brown/plumb_bob: k1 k2 p1 p2 k3) + 가우시안 노이즈.
# 기본(camera_model:=ideal)은 지금까지와 같은 이상적 카메라다. 아래 값이 정답이다.
# 구현: ogre2 렌더러는 SDF <distortion>을 지원하지 않고(gz 경고 "ImageBrownDistortionModel is not
# supported in ogre2") 이 환경에서 SDF <noise>도 이미지에 나타나지 않았다(docs/data/ros2depth/block2/ogre_test).
# 그래서 realistic에서는 Gazebo가 같은 초점거리의 넓은 화각 이미지(REALISTIC_SOURCE)를 렌더링하고,
# see2pick_perception lens_sim 노드가 OpenCV 모델 그대로 왜곡·노이즈를 입혀 640×480 /camera/image를 낸다.
# 계수의 정규화 좌표 규약은 OpenCV와 같다(x = (u - cx) / fx, 화소 중심 규약 cx = (W - 1) / 2).
# noise_std는 화소 값 0~1 기준 표준편차다(0.01 → 8비트 약 2.55).
CAMERA_REALISTIC = {
    'noise_std': 0.01,
    'k1': -0.20,
    'k2': 0.08,
    'k3': 0.0,
    'p1': 0.002,
    'p2': -0.001,
}
# 왜곡 전 원본: fx가 640×480·hfov 60°와 같고(554.25 px) 가장자리 여유가 있는 800×600.
REALISTIC_SOURCE = {'cam_width': 800, 'cam_height': 600,
                    'cam_hfov': 2.0 * math.atan(400.0 / (320.0 / math.tan(1.0472 / 2.0)))}

# 캘리브레이션용 체커보드: 9×7칸(내부 코너 8×6), 한 칸 25 mm, 흰 테두리 1칸.
CHECKER_COLS, CHECKER_ROWS, CHECKER_SQUARE = 9, 7, 0.025
CHECKER_PARK = (1.5, 0.0, 0.005, 0.0, 0.0, 0.0)  # 시야 밖 대기 자세 (x y z roll pitch yaw)
# ChArUco 보드(E2, charuco:=true): 6×4칸, 칸 40 mm, 마커 30 mm, DICT_4X4_50. 텍스처 평면.
CHARUCO_COLS, CHARUCO_ROWS, CHARUCO_SQUARE, CHARUCO_MARKER = 6, 4, 0.040, 0.030
CHARUCO_DICT = 'DICT_4X4_50'
CHARUCO_PX_PER_M = 4000          # 텍스처 해상도(4 px/mm)
CHARUCO_PARK = (1.5, 0.6, 0.001, 0.0, 0.0, 0.0)
CHARUCO_PNG = '/tmp/see2pick_charuco.png'

WORLD_NAME = 'see2pick'

# 3D 비전(2026-12-24): 큐브를 올릴 받침 상자. 이름 → 높이 [m]. 윗면 한 변 PEDESTAL_SIDE.
# 색은 책상과 비슷한 회색(색 검출에 걸리지 않는 채도 0). 큐브 3개를 각각 올릴 수 있게 높이마다 3개.
PEDESTAL_SIDE = 0.05
PEDESTALS = {f'pedestal_{h_mm}mm_{i}': h_mm / 1000.0 for h_mm in (20, 40) for i in range(3)}
PEDESTAL_PARK_X = 1.2  # 시야 밖 대기 위치 x [m]


def pedestal_sdf(name, height, k=0, side=PEDESTAL_SIDE):
    """받침 상자(정적 아님, 무거움). 시야 밖 (PEDESTAL_PARK_X, 0.3 k)에 둔다."""
    return f"""
    <model name='{name}'>
      <pose>{PEDESTAL_PARK_X} {0.3 * k:.3f} {height / 2:.4f} 0 0 0</pose>
      <link name='link'>
        <inertial><mass>2.0</mass>
          <inertia><ixx>0.001</ixx><iyy>0.001</iyy><izz>0.001</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <collision name='collision'>
          <geometry><box><size>{side} {side} {height}</size></box></geometry>
        </collision>
        <visual name='visual'>
          <geometry><box><size>{side} {side} {height}</size></box></geometry>
          <material><ambient>0.6 0.6 0.6 1</ambient><diffuse>0.6 0.6 0.6 1</diffuse>
            <specular>0.1 0.1 0.1 1</specular></material>
        </visual>
      </link>
    </model>"""


def rgbd_sensor_sdf(c, depth_noise_std=0.0, topic='camera_rgbd'):
    """
    rgbd_camera 센서 SDF(위 카메라와 같은 링크·화각·해상도).

    gz-sensors RgbdCameraSensor는 <topic>/image, /depth_image(32FC1, m), /camera_info, /points를 낸다.
    깊이 노이즈는 <camera><noise>(gaussian, mean 0, stddev σ)로 넣는다.
    """
    noise = ''
    if depth_noise_std > 0:
        noise = (f"""
            <noise><type>gaussian</type><mean>0</mean>"""
                 f"""<stddev>{depth_noise_std}</stddev></noise>""")
    return f"""
        <sensor name='rgbd_camera' type='rgbd_camera'>
          <gz_frame_id>camera_optical_frame</gz_frame_id>
          <camera>
            <horizontal_fov>{c['cam_hfov']}</horizontal_fov>
            <image>
              <width>{int(c['cam_width'])}</width>
              <height>{int(c['cam_height'])}</height>
              <format>R8G8B8</format>
            </image>
            <clip><near>0.05</near><far>5.0</far></clip>
            <depth_camera><clip><near>0.05</near><far>5.0</far></clip></depth_camera>{noise}
          </camera>
          <always_on>1</always_on>
          <update_rate>{c['cam_rate']}</update_rate>
          <visualize>false</visualize>
          <topic>{topic}</topic>
        </sensor>"""


def sample_layout(seed, names=CUBE_NAMES, r_min=R_MIN, r_max=R_MAX,
                  theta_max=THETA_MAX, min_spacing=MIN_SPACING, max_tries=10000,
                  size=CUBE_SIZE):
    """
    seed로 큐브 배치를 만든다. 반환: {이름: (x, y, z, yaw)}.

    같은 seed는 항상 같은 배치를 준다(random.Random(seed) 사용, 전역 난수 상태와 무관).
    """
    rng = random.Random(int(seed))
    placed = {}
    tries = 0
    for name in names:
        while True:
            tries += 1
            if tries > max_tries:
                raise RuntimeError(f'seed {seed}: 배치 실패 (min_spacing이 너무 큼)')
            # 면적이 균일하도록 r은 sqrt 분포로 뽑는다
            r = math.sqrt(rng.uniform(r_min ** 2, r_max ** 2))
            th = rng.uniform(-theta_max, theta_max)
            x = JOINT1_XY[0] + r * math.cos(th)
            y = JOINT1_XY[1] + r * math.sin(th)
            if all(math.hypot(x - px, y - py) >= min_spacing
                   for (px, py, _, _) in placed.values()):
                break
        yaw = rng.uniform(-math.pi / 4, math.pi / 4)  # 정육면체는 90도 대칭
        placed[name] = (x, y, size / 2.0, yaw)
    return placed


def one_cube_color(seed):
    """
    큐브 1개 장면(실험 E)의 큐브 색을 seed로 정한다(배치 난수와 다른 난수열).

    random.Random(seed * 1000003 + 17)의 첫 choice. 같은 seed는 항상 같은 색이다.
    """
    return random.Random(int(seed) * 1000003 + 17).choice(CUBE_NAMES)


def layout_for(seed, n_cubes=3, r_max=R_MAX, size=CUBE_SIZE):
    """
    배치를 만든다. n_cubes=3이면 sample_layout 그대로(기존 장면).

    n_cubes=1이면 one_cube_color(seed)의 큐브 하나만, 위치는 sample_layout(seed)의 그 큐브 위치다.
    그래서 위치 분포가 기존 장면의 그 색 큐브와 같고, sample_layout(seed)[색]을 쓰는 분석 도구가
    그대로 맞다. 나머지 두 큐브는 실행기가 시야·작업 영역 밖(x 1.0 m 이상)으로 치운다.
    """
    full = sample_layout(seed, r_max=r_max, size=size)
    if int(n_cubes) == 3:
        return full
    if int(n_cubes) != 1:
        raise ValueError('n_cubes는 1 또는 3')
    c = one_cube_color(seed)
    return {c: full[c]}


def grasp_test_layout(size=CUBE_SIZE, yaw=0.0):
    """잡기 시험 배치: red를 GRASP_TEST_XY에, green·blue는 팔 뒤쪽(x<0)에 둔다."""
    x, y = GRASP_TEST_XY
    return {'red_cube': (x, y, size / 2.0, yaw),
            'green_cube': (-0.15, 0.20, size / 2.0, 0.0),
            'blue_cube': (-0.15, -0.20, size / 2.0, 0.0)}


def _cube_sdf(name, pose, size=CUBE_SIZE, mass=CUBE_MASS, mu=CUBE_MU):
    x, y, z, yaw = pose
    r, g, b = CUBE_RGB[name]
    i = mass * size * size / 6.0
    return f"""
    <model name='{name}'>
      <pose>{x:.6f} {y:.6f} {z:.6f} 0 0 {yaw:.6f}</pose>
      <link name='link'>
        <inertial>
          <mass>{mass}</mass>
          <inertia><ixx>{i:.3e}</ixx><iyy>{i:.3e}</iyy><izz>{i:.3e}</izz>
            <ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
        <collision name='collision'>
          <geometry><box><size>{size} {size} {size}</size></box></geometry>
          <surface><friction><ode><mu>{mu}</mu><mu2>{mu}</mu2></ode></friction></surface>
        </collision>
        <visual name='visual'>
          <geometry><box><size>{size} {size} {size}</size></box></geometry>
          <material>
            <ambient>{r} {g} {b} 1</ambient>
            <diffuse>{r} {g} {b} 1</diffuse>
            <specular>0.1 0.1 0.1 1</specular>
          </material>
        </visual>
      </link>
    </model>"""


def checker_corners_local(cols=CHECKER_COLS, rows=CHECKER_ROWS, square=CHECKER_SQUARE):
    """
    체커보드 내부 코너의 보드 좌표(보드 중심 원점, 윗면 z=0) (N,3) 리스트.

    순서: OpenCV findChessboardCorners(패턴 (cols-1, rows-1))와 맞추기 쉽게 행 우선
    (y가 큰 행부터, 행 안에서는 x가 작은 것부터). 실제 대응은 검출 결과로 다시 맞춘다.
    """
    pts = []
    for j in range(rows - 1):
        for i in range(cols - 1):
            x = (i + 1 - cols / 2.0) * square
            y = (rows / 2.0 - (j + 1)) * square
            pts.append((x, y, 0.0))
    return pts


def checkerboard_sdf(name='checkerboard', cols=CHECKER_COLS, rows=CHECKER_ROWS,
                     square=CHECKER_SQUARE, pose=CHECKER_PARK, thickness=0.004):
    """
    체커보드 모델 SDF(정적, 충돌 없음). 흰 판(테두리 1칸) 위에 검은 칸을 0.5 mm 띄워 올린다.

    모델 원점 = 보드 중심, 윗면(검은 칸 바로 아래)이 원점 z = 0이 되도록 판을 -thickness/2에 둔다.
    (0, 0) 칸(x가 가장 작고 y가 가장 큰 칸)은 검정이다.
    """
    w, h = (cols + 2) * square, (rows + 2) * square
    vis = [f"""
        <visual name='plate'>
          <pose>0 0 {-thickness / 2:.6f} 0 0 0</pose>
          <geometry><box><size>{w:.4f} {h:.4f} {thickness}</size></box></geometry>
          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>
            <specular>0 0 0 1</specular></material>
        </visual>"""]
    for j in range(rows):
        for i in range(cols):
            if (i + j) % 2:
                continue
            x = (i + 0.5 - cols / 2.0) * square
            y = (rows / 2.0 - (j + 0.5)) * square
            vis.append(f"""
        <visual name='b_{i}_{j}'>
          <pose>{x:.5f} {y:.5f} 0.00025 0 0 0</pose>
          <geometry><box><size>{square:.4f} {square:.4f} 0.0005</size></box></geometry>
          <material><ambient>0 0 0 1</ambient><diffuse>0 0 0 1</diffuse>
            <specular>0 0 0 1</specular></material>
        </visual>""")
    px, py, pz, rr, rp, ry = pose
    return f"""
    <model name='{name}'>
      <static>true</static>
      <pose>{px} {py} {pz} {rr} {rp} {ry}</pose>
      <link name='link'>{''.join(vis)}
      </link>
    </model>"""


def charuco_board():
    """cv2 ChArUco 보드 객체(scene 상수). cv2는 이 함수를 부를 때만 import한다."""
    import cv2
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, CHARUCO_DICT))
    return cv2.aruco.CharucoBoard_create(CHARUCO_COLS, CHARUCO_ROWS, CHARUCO_SQUARE,
                                         CHARUCO_MARKER, d)


def write_charuco_png(path=CHARUCO_PNG):
    """보드 이미지를 정확히 (칸 수 × 칸 크기) 크기로 그린다(여백 0). 반환 path."""
    import cv2
    w = int(round(CHARUCO_COLS * CHARUCO_SQUARE * CHARUCO_PX_PER_M))
    h = int(round(CHARUCO_ROWS * CHARUCO_SQUARE * CHARUCO_PX_PER_M))
    img = charuco_board().draw((w, h), marginSize=0, borderBits=1)
    cv2.imwrite(path, img)
    return path


def charuco_sdf(name='charuco', pose=CHARUCO_PARK, png=CHARUCO_PNG):
    """
    텍스처 평면 ChArUco 모델(정적, 충돌 없음). 모델 원점 = 보드 중심, 윗면 z = 0.

    평면 크기는 보드 이미지와 같다(여백 0). 흰 테두리 판(+1 cm)을 0.2 mm 아래에 둔다.
    """
    w, h = CHARUCO_COLS * CHARUCO_SQUARE, CHARUCO_ROWS * CHARUCO_SQUARE
    px, py, pz, rr, rp, ry = pose
    return f"""
    <model name='{name}'>
      <static>true</static>
      <pose>{px} {py} {pz} {rr} {rp} {ry}</pose>
      <link name='link'>
        <visual name='margin'>
          <pose>0 0 -0.0002 0 0 0</pose>
          <geometry><plane><normal>0 0 1</normal>
            <size>{w + 0.02:.4f} {h + 0.02:.4f}</size></plane></geometry>
          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>
            <specular>0 0 0 1</specular></material>
        </visual>
        <visual name='board'>
          <geometry><plane><normal>0 0 1</normal><size>{w:.4f} {h:.4f}</size></plane></geometry>
          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>
            <specular>0 0 0 1</specular>
            <pbr><metal><albedo_map>{png}</albedo_map><roughness>1</roughness>
              <metalness>0</metalness></metal></pbr></material>
        </visual>
      </link>
    </model>"""


def make_world_sdf(layout, cam=None, world_name=WORLD_NAME, size=CUBE_SIZE, mass=CUBE_MASS,
                   mu=CUBE_MU, step=PHYSICS_STEP, cam_topic='camera/image', checkerboard=False,
                   rgbd=False, depth_noise_std=0.0, pedestals=False, charuco=False):
    """
    큐브 배치(layout)와 카메라 파라미터로 월드 SDF 문자열을 만든다.

    rgbd: True면 같은 카메라 링크에 rgbd_camera 센서를 하나 더 둔다(3D 비전, 기본 False).
      gz 토픽 camera_rgbd/{image, depth_image, camera_info, points}. 화각·해상도는 위 카메라와 같다.
      기존 /camera/image 센서는 그대로 두어 기존 파이프라인이 바뀌지 않는다.
    depth_noise_std: rgbd 깊이 가우시안 노이즈 σ [m] (0이면 노이즈 블록을 넣지 않는다).
    pedestals: True면 받침 상자(PEDESTALS)를 시야 밖에 둔다(실행기가 set_pose로 옮김).
    cam_topic: 위 카메라 gz 토픽(realistic에서는 'camera_wide/image', lens_sim이 받는다).
    checkerboard: True면 캘리브레이션용 체커보드를 시야 밖(CHECKER_PARK)에 둔다.
    """
    c = dict(CAMERA_DEFAULTS)
    if cam:
        c.update(cam)
    cubes = ''.join(_cube_sdf(n, p, size, mass, mu) for n, p in layout.items())
    if checkerboard:
        cubes += checkerboard_sdf()
    if charuco:
        write_charuco_png()
        cubes += charuco_sdf()
    if pedestals:
        cubes += ''.join(pedestal_sdf(n, h, k) for k, (n, h) in enumerate(PEDESTALS.items()))
    rgbd_sensor = rgbd_sensor_sdf(c, depth_noise_std) if rgbd else ''
    return f"""<?xml version='1.0'?>
<sdf version='1.10'>
  <world name='{world_name}'>
    <!-- plugins: ROBOTIS empty_world.sdf 와 같은 값 + Sensors. physics step은 PHYSICS_STEP -->
    <physics name='1ms' type='ignored'>
      <max_step_size>{step}</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>{round(2.5 / step)}</real_time_update_rate>
    </physics>
    <plugin name='gz::sim::systems::Physics' filename='gz-sim-physics-system'/>
    <plugin name='gz::sim::systems::UserCommands' filename='gz-sim-user-commands-system'/>
    <plugin name='gz::sim::systems::SceneBroadcaster' filename='gz-sim-scene-broadcaster-system'/>
    <plugin name='gz::sim::systems::Contact' filename='gz-sim-contact-system'/>
    <plugin name='gz::sim::systems::Sensors' filename='gz-sim-sensors-system'>
      <render_engine>ogre2</render_engine>
    </plugin>
    <gravity>0 0 -9.8</gravity>
    <scene>
      <ambient>0.5 0.5 0.5 1</ambient>
      <background>0.7 0.7 0.7 1</background>
      <shadows>false</shadows>
    </scene>
    <light name='sun' type='directional'>
      <pose>0 0 10 0 0 0</pose>
      <cast_shadows>false</cast_shadows>
      <intensity>1</intensity>
      <direction>-0.3 0.1 -0.9</direction>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
    </light>
    <model name='ground_plane'>
      <static>true</static>
      <link name='link'>
        <collision name='collision'>
          <geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>
        </collision>
        <visual name='visual'>
          <geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>
          <material>
            <ambient>0.8 0.8 0.8 1</ambient>
            <diffuse>0.8 0.8 0.8 1</diffuse>
            <specular>0.1 0.1 0.1 1</specular>
          </material>
        </visual>
      </link>
    </model>
    <model name='overhead_camera'>
      <static>true</static>
      <pose>{c['cam_x']} {c['cam_y']} {c['cam_z']}
            {c['cam_roll']} {c['cam_pitch']} {c['cam_yaw']}</pose>
      <link name='link'>
        <sensor name='camera' type='camera'>
          <gz_frame_id>camera_optical_frame</gz_frame_id>
          <camera>
            <horizontal_fov>{c['cam_hfov']}</horizontal_fov>
            <image>
              <width>{int(c['cam_width'])}</width>
              <height>{int(c['cam_height'])}</height>
              <format>R8G8B8</format>
            </image>
            <clip><near>0.05</near><far>5.0</far></clip>
          </camera>
          <always_on>1</always_on>
          <update_rate>{c['cam_rate']}</update_rate>
          <visualize>false</visualize>
          <topic>{cam_topic}</topic>
        </sensor>{rgbd_sensor}
      </link>
    </model>
{cubes}
  </world>
</sdf>
"""


def expected_fx(width, hfov):
    """SDF 화각으로 계산한 초점거리 [px]: fx = width / (2 tan(hfov/2))."""
    return width / (2.0 * math.tan(hfov / 2.0))
