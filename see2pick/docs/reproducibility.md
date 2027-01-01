# 재현 (Docker) — 3~4일차 블록 4

모든 수치는 학원 노트북에서 측정했다. 환경은 WSL2 `ros2-jazzy`, 배포판 안에 설치한 Docker Engine 29.1.3(apt `docker.io`)이고, 2026-12-21에 쟀다.

## 1. 이미지 구성

| 층 | 내용 |
|---|---|
| 기반 | `ros:jazzy` (`ros@sha256:72ddfbf080e5aa3f12270626523dbfd8f38a2becb494ef19d40850196bf33adb`) |
| apt | ros-gz, MoveIt 2, vision-msgs, ros-gz-image, rosbag2 mcap, OpenCV, matplotlib, colcon. `apt-get upgrade`는 하지 않는다 |
| ROBOTIS | `ROBOTIS-GIT/open_manipulator`를 커밋 `17efe42`으로 고정해 소스에서 빌드한다. 코드는 수정하지 않는다. 확인용 파일은 `/ws/ROBOTIS_COMMIT.txt`다 |
| 나머지 의존성 | `rosdep install`. `realsense2_description`은 쓰지 않아 건너뛴다 |
| Python | `/opt/venv`(`--system-site-packages`): torch 2.16.0+cpu, torchvision 0.29.2, numpy 1.26.4, ultralytics 8.4.249, opencv-python 4.11.0.86 |
| see2pick | 패키지 6개. 빌드는 `colcon build --packages-up-to see2pick_bringup see2pick_manipulation see2pick_control open_manipulator_bringup open_manipulator_moveit_config`(8개 패키지)이다 |
| 실행 스크립트 | `scripts/`, `docker/`. 빌드 뒤에 복사하므로 스크립트만 바꾸면 빌드 층을 다시 만들지 않는다 |

이미지 안 주요 패키지 버전은 호스트와 같다: gz-ros2-control 1.2.20, moveit-core 2.12.4, ros-gz-sim 1.0.25, Gazebo Sim 8.15.0.

**PyTorch는 CPU 빌드를 쓴다.** 이유는 셋이다.
1. GPU가 없는 PC와 CI에서도 같은 이미지가 돌아야 한다.
2. WSL2 Docker에서 GPU를 쓰려면 nvidia-container-toolkit 설치와 설정이 따로 필요하다. 이번 작업에서는 그 설정을 바꾸지 않았다.
3. CUDA wheel은 수 GB라 이미지가 훨씬 커진다.

CPU에서는 YOLO 추론이 느리다. 컨테이너 안 warm-up 두 번째 추론은 27.8 ms였다. 호스트 CUDA 값과 비교하지 않는다.
YOLO 노드는 CUDA가 없으면 경고를 남기고 `cpu`로 바꾼다(`yolo_detector.py`). 호스트(CUDA)에서는 동작이 그대로다.

## 2. 빌드 시간·크기

| 항목 | 값 |
|---|---|
| 첫 빌드(기반 이미지 내려받기 포함, 캐시 없음) | 533 s. apt 층이 316.8 s, rosdep 45.3 s, venv 29.8 s, colcon 6.5 s, 내보내기 90.7 s |
| 소스 바꾼 뒤 다시 빌드(rosdep 층부터 다시) | 120 s |
| 이미지 크기 | 디스크 7.54 GB, 내용(압축) 1.69 GB(`docker image ls`) |

LeRobot 변환이 같은 시각에 돌고 있었으므로 빌드 시간은 참고값이다.

## 3. 빌드·실행

```bash
# 빌드 (저장소 루트에서)
sudo docker build -f docker/Dockerfile -t see2pick:latest .

# YOLO 가중치는 공개하지 않았다. 직접 학습한 best.pt를 볼륨의 runs/yolo_cubes/weights/에 넣는다.
sudo docker volume create see2pick_data

# headless(llvmpipe) 집기 3회: seed 4200–4202, YOLO
mkdir -p out
sudo docker run --rm -v see2pick_data:/root/see2pick_data -v "$PWD/out":/out see2pick:latest \
  /ws/src/see2pick/scripts/measure_run.sh docker_smoke yolo 4200:4203 /out 0
python3 see2pick_manipulation/tools/analyze_trials.py --runs out/runs_docker_smoke.csv --eval out/eval_docker_smoke.csv
```

- 가중치 SHA-256은 `fc64fbf5a42f6cd252e6fd0a676e5d28c8a726bf345df547ed6cf06c7cb3581b`이다.
- 색 검출만 쓰면 가중치가 필요 없다. `measure_run.sh ... color ...`로 실행한다.
- 출력 파일은 root 소유로 생긴다(컨테이너가 root로 돈다).

## 4. 컨테이너 안 집기 결과 (2026-12-21 12:05)

조건: 시뮬레이션, 이상적 카메라, CPU 렌더링(llvmpipe), CPU YOLO. LeRobot 변환(영상 인코딩)이 같은 시각에 돌았다.

| 항목 | 값 |
|---|---|
| 성공(실제 자세) | 3/3 = 1.000, Wilson 95% CI [0.439, 1.000] |
| 컨트롤러 판정 | 3/3 |
| 이미지 → 첫 팔 명령 중앙값 | 100.5 ms (N=3, 최소 85.9, 최대 123.3) |
| goal 전체 중앙값 | 21.76 s (N=3) |
| run 전체(launch ~ 정리) | 133 s |

원자료: `docs/data/day34/block4/`. CSV의 wall 시각은 컨테이너 시간대(UTC)라 03:05로 적혀 있다(= 12:05 KST). 빌드 시간·크기·CI 시간의 출력 원문은 `docs/data/day34/block4/build_and_ci_output.txt`에 있다.

첫 시도는 3/3 `not_detected`였다. YOLO 노드 기본값 `device='0'`(CUDA)이 CPU torch에서 예외를 냈기 때문이다. 위 CPU 대체를 넣은 뒤 다시 쟀다.

## 5. CI와의 관계

CI(`.github/workflows/ci.yml`)는 이 이미지를 쓰지 않는다. `ros:jazzy`에 필요한 apt만 설치하고, 빌드·단위 시험·launch_testing(use_moveit False)·flake8·pep257만 돌린다.
Gazebo·MoveIt 집기 시험은 위 3절 명령으로 손으로 돌린다. 로컬 실행(`ros:jazzy` 컨테이너, 저장소 읽기 전용 마운트) 결과는 53 tests, 0 failures, 2 skipped였다. 시간은 apt 63 s, build 6 s, test 4 s였다.

### GitHub Actions 실행 (5일차 블록 C, 2026-12-21)

토큰에 `workflow` 범위가 생겨(`gh auth status`의 Token scopes에 `workflow`) `day34-block5`를 main에 병합해 push했다.
시각은 GitHub API의 job·step `started_at`/`completed_at`(UTC, 초 단위)이다. runner는 GitHub 호스팅 `ubuntu-24.04`, 컨테이너 `ros:jazzy`.

| 실행 | run id | 결과 | job 전체 | 컨테이너 준비 | build and test 단계 | apt 캐시 |
|---|---|---|---|---|---|---|
| 첫 실행 (merge day34-block5) | 50752553508 | success, 53 tests, 0 errors, 0 failures, 2 skipped | 96 s (07:35:40–07:37:16) | 29 s | 48 s (apt 내려받기 39.3 MB + 226 MB, colcon build 14.2 s, test 9.84 s) | 없음(Cache not found) → 끝에 저장(9 s) |
| 두 번째 (문서 커밋 1개, 캐시 적용) | 50752934057 | success, 53 tests, 0 errors, 0 failures, 2 skipped | 83 s (07:38:23–07:39:46) | 23 s | 45 s (apt 내려받기 39.3 MB만, colcon build 15.8 s, test 8.63 s) | 적중(215 MB 복원 5 s), 저장 안 함 |

- 캐시로 줄어든 시간은 job 전체 13 s(96 → 83 s)다. 그중 9 s는 첫 실행 끝의 캐시 저장이 없어진 몫이다.
  - 226 MB 내려받기는 건너뛰었지만 복원에 5 s가 들었다. 남은 39.3 MB는 `apt-get update`의 목록이라 캐시 대상이 아니다.
  - build and test 단계는 48 → 45 s로 거의 같다. 대부분이 패키지 설치(dpkg)와 빌드·시험이기 때문이다.
- 실행 1번씩이다. GitHub 호스팅 runner의 시간은 실행마다 달라질 수 있다.

원자료: `docs/data/day5/blockC/ci_runs.txt`.
