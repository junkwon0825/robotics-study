# 공부 노트 · 블록 1: RGB-D 카메라와 깊이 확인 (2026-12-24, 시뮬레이션)

## 개념
- **RGB-D 카메라**는 화소마다 색(RGB)과 깊이(D)를 같이 준다. Gazebo `rgbd_camera` 센서는 한 자세에서
  color, depth(32FC1, 단위 m), camera_info, points(PointCloud2)를 낸다.
- **깊이 값의 뜻**: 32FC1 depth는 카메라 중심에서 점까지의 거리(range)가 아니라 **광학 축 방향 거리 z**다.
  그래서 탁자처럼 광학 축에 수직인 평면은 영상 전체에서 같은 깊이를 가진다.
- **광학 프레임 규약**(REP 103 좌표 + REP 105 프레임 이름 관례, `_optical_frame` 접미사):
  +z 시선, +x 오른쪽(u 증가), +y 아래(v 증가). 일반 링크(`camera_link`)는 +x 앞, +y 왼쪽, +z 위.
- **정렬(registration)**: color와 depth가 같은 화소 격자·같은 광학 프레임이면 화소 (u, v)의 색과
  깊이가 같은 3D 점을 가리킨다. 실제 RGB-D(예: RealSense)는 두 센서가 떨어져 있어 정렬이 필요하다.
  Gazebo rgbd_camera는 한 자세에서 렌더링하므로 원래 정렬돼 있다.

## 핵심 수식
- 투영: u = fx·x/z + cx, v = fy·y/z + cy (광학 프레임 점 (x, y, z)).
- 역투영(back-projection): x = (u − cx)·z/fx, y = (v − cy)·z/fy, z = depth(u, v).
- fx = W / (2·tan(hfov/2)) = 640 / (2·tan 30°) = 554.25 px.
- 깊이 참값: 큐브 윗면 중심 p_w = (x, y, z_c + s/2), p_o = T_ow·p_w, 참 깊이 = p_o.z.

## 코드 위치
- 센서 SDF: `see2pick_bringup/see2pick_bringup/scene.py`의 `rgbd_sensor_sdf()`. `make_world_sdf(rgbd=…, depth_noise_std=…, pedestals=…)`
- launch 인자: `see2pick.launch.py`의 `use_rgbd`(기본 false), `depth_noise_std`(기본 0), `pedestals`, `pointcloud_localizer`
- 브리지: `/camera_rgbd/{image, depth_image, camera_info, points}`
- 캡처: `see2pick_perception/tools/rgbd_capture.py`. 분석: `tools/analyze_3d.py`. 프레임 확인 결과: `docs/data/3d_vision/frame_check.txt`

## 이번 수치 예 (시뮬레이션)
- **깊이 측정과 참값** (윗면 중심 화소, 노이즈 0)
  - N=156: 카메라 높이 0.45/0.60/0.75 m × 받침 0~40 mm, 참 깊이 범위 0.380~0.720 m.
  - |측정 − 참값| 최대는 1.7×10⁻⁷ m(0.00017 mm)였다. Gazebo는 이상적 깊이를 렌더링한다.
- **깊이 노이즈 σ = 2 mm**
  - 탁자 영역 화소 11,200개(노이즈 있는 프레임 − 없는 프레임)의 표준편차는 1.998 mm로, 설정값대로 들어갔다.
  - 큐브 윗면 화소 N=72: 평균 오차 0.195 mm, 95% CI [−0.279, 0.671]. 0을 포함하므로 치우침은 확인하지 못했다.
- **정렬**
  - color, depth, camera_info, points의 header.frame_id는 모두 `camera_optical_frame`이다.
  - 참 윗면 중심을 투영한 화소의 color는 108/108개 모두 그 큐브의 색이었다(예: red_cube BGR 56/56/211).
  - rgbd color와 기존 `/camera/image`는 화소 1.3%가 다르다(평균 |차이| 0.18/255).
- **depth_image_proc 비교** (`point_cloud_xyz_node`): 같은 화소 307,200개에서 내 back-projection과 max |차이| 2.8×10⁻⁸ m로 일치했다.
- **주의할 발견: gz `/camera_rgbd/points`**
  - frame_id는 `camera_optical_frame`인데, 좌표는 **camera_link 규약**(x 시선, y 왼쪽, z 위)이었다.
    - 광학 규약으로 읽으면 max |차이|가 0.95 m다.
    - camera_link 규약으로 읽으면 0.54 mm다.
  - 그래서 이 점군을 TF로 바로 쓰면 틀린다. 이 프로젝트는 depth에서 직접 back-projection하고, gz points는 쓰지 않는다.
  - 남은 0.54 mm는 0.5 px × 0.6 m / 554 px = 0.54 mm와 같다. gz가 화소 중심을 반 화소 다르게 잡는다는 **가설**과 맞는다.
- **시각**: 같은 캡처에서 depth stamp 17.200 s, color stamp 17.267 s로 한 프레임(1/15 s) 차이가 났다. 큐브가 멈춰 있어 이번 측정에는 영향이 없다.
