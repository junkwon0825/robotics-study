# see2pick

ROS 2 Jazzy + Gazebo Harmonic + MoveIt 2 시뮬레이션에서 OpenMANIPULATOR-X가 고정 카메라로 큐브를 찾아
위치를 추정하고, 지정한 색의 큐브를 집어 드는 학습 프로젝트 (WSL2 배포판 `ros2-jazzy`, Ubuntu 24.04).
1~7단계(환경, ROS 2 기초, OM-X + MoveIt, 검출, 좌표 변환, 집기, 측정)까지 했다.

단계별 보고서는 `docs/`에 있다. 문서에 나오는 `docs/data/` 원자료와 release(데이터셋·가중치)는 공개하지 않았다.

## 패키지
| 패키지 | 내용 |
|---|---|
| `see2pick_basics` | 퍼블리셔/서브스크라이버/서비스 연습 (1~2단계) |
| `see2pick_control` | `move_joints`(FollowJointTrajectory + GripperCommand), `moveit_goal`(MoveGroup), `park_arm`(큐브 배치 영역 위에서 팔을 치움, 이미지에 팔 일부는 보임), `tools/`(그리퍼 간격·IK 도달 확인) |
| `see2pick_bringup` | seed 배치 월드(큐브 3개 + 위에서 보는 카메라), 한 번에 띄우는 launch, `cube_truth`(실제 자세), RViz 설정 |
| `see2pick_perception` | `color_detector`, `yolo_detector`, `localizer`(픽셀 → world 평면 교점), `sampler`(seed 재배치 평가·데이터셋), `tools/`(측정·학습·분석) |
| `see2pick_cloud_cpp` | point cloud 처리 C++ 연습 뼈대(C1~C5, 아직 비어 있음). 과제: `docs/study/cpp_exercises.md` |
| `see2pick_interfaces` | `PickCube.action` (goal: color / result: success, failure_reason, duration_s, motion_path, detail_json / feedback: phase) |
| `see2pick_manipulation` | `pick_controller`(PickCube 액션 서버: 인식 위치 → 해석적 IK → MoveIt 계획·충돌 검사·실행 → 그리퍼 판정), `pick`(CLI), `pick_evaluator`(실제 자세로 판정·CSV, 제어에는 관여 안 함), `config/pick.yaml`, `tools/`(잡기 물리 시험, 측정 실행·분석) |

## 설치
```bash
bash scripts/setup.sh            # apt-get upgrade는 기본으로 하지 않는다. 하려면 SEE2PICK_UPGRADE=1 bash scripts/setup.sh
cd ~/see2pick_ws/src
git clone -b jazzy https://github.com/ROBOTIS-GIT/open_manipulator.git
(cd open_manipulator && git checkout 17efe42bd1df178fa44d49c43250fc4304343dbb)
cd ~/see2pick_ws && rosdep install --from-paths src --ignore-src -y -r
```
YOLO용 Python 환경(시스템 Python에는 pip 설치하지 않음):
```bash
python3 -m venv --system-site-packages ~/venvs/see2pick
source ~/venvs/see2pick/bin/activate
pip install "numpy<2" torch torchvision ultralytics "setuptools<80"
```

## 빌드
venv를 켠 상태에서 `python -m colcon`으로 빌드해야 `yolo_detector` 실행 스크립트가 venv Python을 쓴다.
(학원 노트북에서는 see2pick_perception만 이렇게 빌드했고 나머지 패키지는 시스템 `colcon`으로 빌드했다. venv가 `--system-site-packages`라 아래처럼 전부 venv로 빌드해도 될 것으로 보지만, 그렇게 해 보지는 않았다.)
병렬 수는 제한한다(16 GB에서 무제한 병렬 빌드가 55분 걸린 기록, 단계 1 설치 기록).
```bash
cd ~/see2pick_ws
source /opt/ros/jazzy/setup.bash
source ~/venvs/see2pick/bin/activate
MAKEFLAGS=-j4 python -m colcon build --symlink-install --parallel-workers 2
source install/setup.bash
```

## 실행
렌더링 환경 변수: `source scripts/env.sh` (기본 d3d12 GPU 렌더링, `SEE2PICK_RENDER=llvmpipe`면 CPU 렌더링).
```bash
source ~/see2pick_ws/src/see2pick/scripts/env.sh
# OM-X + 큐브 3개 + 카메라 + 색 검출 + 위치 추정 + RViz (seed로 배치 변경)
ros2 launch see2pick_bringup see2pick.launch.py seed:=0 detector:=color localizer:=true
# YOLO 검출 (가중치 경로 기본값 ~/see2pick_data/runs/yolo_cubes/weights/best.pt)
ros2 launch see2pick_bringup see2pick.launch.py detector:=yolo localizer:=true
# GUI 없이
ros2 launch see2pick_bringup see2pick.launch.py gui:=false rviz:=false
# CPU 렌더링(llvmpipe)으로 실행하려면
SEE2PICK_RENDER=llvmpipe source ~/see2pick_ws/src/see2pick/scripts/env.sh
# 데이터셋 cubes_v1과 같은 배치(R_MAX 0.24)로 띄우려면
ros2 launch see2pick_bringup see2pick.launch.py seed:=2800 r_max:=0.24
```

집기 데모 (Gazebo·카메라·검출·위치 추정·RViz·MoveIt·pick_controller를 한 번에):
```bash
ros2 launch see2pick_bringup demo.launch.py detector:=yolo          # 터미널 1 (move_group은 12 s 뒤 시작)
ros2 run see2pick_manipulation pick --color red                     # 터미널 2
```
직접 해 볼 것은 `docs/learn/hands_on.md`, 개념 정리는 `docs/learn/stage6_7_concepts.md`.

![집기 데모 한 장면](docs/media/stage7_demo_frame_t30s.png)

주요 토픽: `/camera/image`, `/camera/camera_info`, `/detections`(vision_msgs/Detection2DArray),
`/detections/image`, `/cube_estimates`(vision_msgs/Detection3DArray), `/cube_markers`, `/cube_truth`(평가 전용),
`/pick/events`(pick_controller → pick_evaluator). 액션: `/pick_cube`.

## 재현 (Docker)
ROS 2 Jazzy, Gazebo, MoveIt, ROBOTIS(커밋 17efe42)와 see2pick을 한 이미지로 묶었다. PyTorch는 CPU 빌드이고 렌더링은 llvmpipe다.
자세한 내용(구성, 빌드 시간·크기, 컨테이너 집기 결과)은 `docs/reproducibility.md`에 있다.
```bash
sudo docker build -f docker/Dockerfile -t see2pick:latest .
sudo docker volume create see2pick_data
# YOLO 가중치(runs/yolo_cubes/weights/best.pt)는 공개하지 않았다. 직접 학습해 see2pick_data 볼륨에 넣거나,
# 아래 명령의 yolo를 color로 바꾸면 가중치 없이 돈다.
mkdir -p out && sudo docker run --rm -v see2pick_data:/root/see2pick_data -v "$PWD/out":/out see2pick:latest \
  /ws/src/see2pick/scripts/measure_run.sh docker_smoke yolo 4200:4203 /out 0   # headless 집기 3회
```

## 검증 기준 (학원 노트북 시뮬레이션 값)
조건: i7-13620H, RTX 4060 Laptop 8 GB, WSL2. Gazebo Harmonic, physics step 1 ms. 노이즈·왜곡 없는 이상적 카메라. YOLO는 같은 분포로 학습. 큐브 30 mm, 배치 반경 0.13–0.21 m.

| 기준 | 값 | 조건 | 출처 |
|---|---|---|---|
| 집기 성공률 (5 cm 들어 2 s 유지, 실제 자세 판정) | YOLO **29/30 = 0.967** (Wilson 95% CI 0.833–0.994), 색 28/30 = 0.933 (CI 0.787–0.982). 유지 판정 수정 후 YOLO 다시 30회: 28/30 = 0.933 | seed 4000–4029, headless d3d12, 조건마다 1회 실행 | `docs/stage7_report.md` |
| 위치 추정 오차 | 집을 때 쓴 추정(5프레임 중앙값): YOLO 중앙값 0.68 / 최대 0.92 mm (N=30). 5단계 단독 측정(R_MAX 0.21): YOLO 평균 0.65 / 최대 1.09 mm, 색 0.71 / 1.30 mm (N=90) | 큐브 중심 평면 z 0.015 교점 | `docs/stage7_report.md`, `docs/stage5_report.md` 2-1절 |
| 인식 지연 (이미지 → `/cube_estimates`) | YOLO 중앙값 25.17 / p95 27.41 ms, 색 2.81 / 3.23 ms (N=1,000) | 5단계 측정, headless llvmpipe | `docs/stage5_report.md` 5절 |
| 전체 지연 (이미지 수신 → 첫 팔 명령) | YOLO 중앙값 **69.1 ms** (p95 82.1, N=30), 색 46.7 ms (p95 56.3, N=29) | 검출 + 위치 추정 + IK + planning scene + MoveIt 계획 포함, wall(monotonic) | `docs/stage7_report.md` 2절 |

- 실제 실패는 모두 유지 중 그리퍼 안 미끄러짐이었다(수정 전 YOLO 1회, 색 2회, 수정 후 YOLO 2회). 컨트롤러가 관절값으로 판단한 "떨어뜨림"은 실제 성공인 경우가 있었다(자세한 것은 보고서 3절).
- 시뮬레이션이 실시간보다 느리다(유지 2 s(sim)가 wall 약 4.1 s). 그래서 goal 전체 시간 중앙값 17.9 s(wall)는 실제 로봇 시간이 아니다.

## 결과 요약 (학원 노트북, 2026-12-19~20)
**단서: 노이즈·왜곡 없는 이상적 시뮬레이션 카메라(SDF에 `<noise>`·`<distortion>` 없음), 학습·시험이 같은 분포(같은 장면·배치 규칙에서 seed만 다름)에서의 결과다.**
- 큐브 검출(test 300장, 큐브 900개): 색 검출·YOLO11n 둘 다 정밀도·재현율 1.0, 박스 IoU 평균 0.9427(색) / 0.9866(YOLO). `docs/stage4_report.md`
- 위치 추정 오차(N=90): 색 평균 0.72 mm, YOLO 평균 0.65 mm(R_MAX 0.24). R_MAX 0.21에서는 0.71 / 0.65 mm. `docs/stage5_report.md`
- 인식 지연(이미지 → /cube_estimates, N=1,000): 색 중앙값 2.81 ms, YOLO 25.17 ms. 같은 보고서 5절
- 잡기 물리 시험: 30 mm 큐브는 physics step 5 ms에서 0/5, 1 ms에서 5/5 → 기본 1 ms. `docs/stage6_report.md` 1절
- 집기 성공률·지연: 위 검증 기준 표, `docs/stage7_report.md`
- 모두 조건별 1회 측정이다. 실제 카메라·실제 물체 성능을 뜻하지 않는다.

## 외부 저장소 (이 저장소 밖)
- `~/see2pick_ws/src/open_manipulator` — ROBOTIS-GIT/open_manipulator, jazzy 브랜치 (수정하지 않음)
- `~/see2pick_data/` — 데이터셋과 학습 결과(가중치). git에 넣지 않는다. 공개하지 않았다. `see2pick_perception`의 `sampler`(dataset 모드)와 `tools/train_yolo.py`로 다시 만든다.
