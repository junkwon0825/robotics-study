# 4단계 보고서: 큐브 검출 — 색 임계값(4-A) 대 YOLO(4-B)

- 측정 환경: 학원 노트북(i7-13620H 16스레드, RAM 16 GB, RTX 4060 Laptop 8 GB), Windows + WSL2 `ros2-jazzy`
  (Ubuntu 24.04), ROS 2 Jazzy, Gazebo Harmonic(gz-sim 8). 날짜 2026-12-19.
- 모든 숫자의 출처: `docs/data/stage4/` (아래 각 표에 파일 이름). 요약 출력은 `summary_block1.txt`, `summary_block2.txt`.
- 시뮬레이션 장면이 쉽다: 회색 단색 바닥, 고정 조명, 고정 카메라, 큐브 3개가 서로 떨어져 있음(최소 0.06 m).
  아래 결과는 이 장면에서의 값이고 실제 카메라·실제 물체 성능을 뜻하지 않는다.
- **단서: 노이즈·왜곡 없는 이상적 시뮬레이션 카메라(SDF에 `<noise>`·`<distortion>` 없음), 학습·시험이 같은 분포(같은 장면·배치 규칙에서 seed만 다름)에서의 결과다.**

## 1. 구성

| 항목 | 내용 |
|---|---|
| 카메라 | 640×480, 수평 화각 60°, 15 Hz, world (0.20, 0, 0.60)에서 바로 아래를 봄 |
| 색 검출 (`color_detector`) | HSV 임계값, 색마다 가장 큰 덩어리 1개의 외접 박스 |
| YOLO (`yolo_detector`) | Ultralytics YOLO11n 미세조정, conf 0.25, imgsz 640, GPU. 시작 시 빈 이미지로 warm-up 2회 |
| 출력 (둘 다 같음) | `/detections` vision_msgs/Detection2DArray (class_id `red_cube`/`green_cube`/`blue_cube`), `/detections/image` |
| 선택 | `ros2 launch see2pick_bringup see2pick.launch.py detector:=color` 또는 `detector:=yolo` |

## 2. 데이터셋 (`see2pick_perception/sampler mode:=dataset`)

| 분할 | seed 범위 | 이미지 | 라벨 박스 | 생성 시간(wall) |
|---|---|---|---|---|
| train | 1000–2499 | 1,500 | 4,500 | 964.9 s |
| val | 2500–2799 | 300 | 900 | 210.9 s |
| test | 2800–3099 | 300 | 900 | 199.8 s |

- 위치: `~/see2pick_data/cubes_v1/{train,val,test}/{images,labels}` (저장소 밖), 전체 51,365,962 bytes(`du -sb`, 생성 직후 이미지+라벨+meta. 학습이 만든 labels.cache·cubes.yaml을 더하면 51,883,824).
  생성 시간은 각 분할의 `gen_*.json`.
- 장면: seed마다 큐브 3개의 위치·yaw(±45°)를 바꾼다(`see2pick_bringup/scene.py::sample_layout`, launch와 같은 함수).
  Gazebo는 한 번만 띄우고(headless, llvmpipe) `set_pose_vector`로 큐브만 옮긴 뒤 sim 0.5 s 정착 후 이미지 1장 저장.
  팔은 `park_arm` 자세(큐브 배치 영역 위에서 치운 자세). **이미지에는 팔 일부가 보이고, 가까운 큐브를 일부 가리는 경우가 있다**
  (예: seed 2804 green, `docs/media/stage5_03_worst_cases_seed2804_2825.png`). 라벨은 가림과 상관없이 전체 투영 박스다.
- **라벨은 색 검출 결과를 쓰지 않았다.** Gazebo의 큐브 실제 자세(`/world/see2pick/pose/info`)로 8개 꼭짓점을 만들고
  camera_info(K)와 TF(world←camera_optical_frame)로 투영한 축정렬 박스다.
- 라벨 검증: 무작위 10장에 라벨을 그려 눈으로 확인했다(`docs/media/stage4_labelcheck/`, 이어 붙인 그림 `labelcheck_grid.png`).
  박스가 큐브 윗면과 보이는 옆면을 함께 감싸고, 어긋난 장면은 없었다. 투영 코드를 고칠 필요가 없었다.
- 다시 만들기: 작업 기록(비공개) 4절.

## 3. 학습 (`see2pick_perception/tools/train_yolo.py`, Gazebo를 끈 상태)

| 항목 | 값 |
|---|---|
| 모델 | `yolo11n.pt`에서 시작 (YOLO11n, 2,597,537 parameters, 6.4 GFLOPs — 학습 로그) |
| 버전 | Ultralytics 8.4.249, PyTorch 2.16.0+cu132 (venv `~/venvs/see2pick`, numpy 1.26.4) |
| 이미지 | train 1,500 / val 300 (test 300은 학습·검증에 쓰지 않음) |
| 해상도·epoch·batch | 640, 40, 16 (seed 0, deterministic) |
| 학습 시간 | 348.9 s (wall) |
| val mAP50 / mAP50-95 | 1.0 / 0.9989 |
| 가중치 | `~/see2pick_data/runs/yolo_cubes/weights/best.pt`, 5,495,002 bytes, SHA-256 `fc64fbf5a42f6cd252e6fd0a676e5d28c8a726bf345df547ed6cf06c7cb3581b` (git에 넣지 않음) |

출처: `docs/data/stage4/yolo_train_summary.json`(학습 스크립트가 쓴 파일의 사본).
val mAP가 거의 1인 것은 장면이 쉽고 train/val이 같은 분포에서 나왔기 때문으로 보인다(다른 분포로 시험하지 않음). 일반화 성능을 뜻하지 않는다.

## 4. 비교 (같은 test seed 2800–3099, 300장, 큐브 900개)

| 항목 | 색 검출 | YOLO11n | 출처 |
|---|---|---|---|
| precision (IoU ≥ 0.5) | 1.0 (TP 900, FP 0) | 1.0 (TP 900, FP 0) | `detector_compare/summary.json` |
| recall (IoU ≥ 0.5) | 1.0 (FN 0) | 1.0 (FN 0) | 같음 |
| TP 박스 IoU 평균 / 최소 | 0.9427 / 0.8138 | 0.9866 / 0.8982 | 같음 |
| warm 지연 중앙값 / p95 (라이브 노드, N=1,000) | 2.43 ms / 2.62 ms | 24.64 ms / 26.06 ms | `latency_color_live.csv`, `latency_yolo_live.csv` |
| cold 첫 처리 | 5.46 ms (첫 이미지 프레임) | 676.7 ms (warm-up 1회차, 빈 이미지) | 로그, `latency_yolo_live.csv.cold.txt` |
| 오프라인 추론 중앙값 / p95 (test 300장 연속, Gazebo 끔) | 0.98 ms / 1.09 ms | 6.85 ms / 7.77 ms | `detector_compare/summary.json` |

그림: `docs/media/stage4_04_color_vs_yolo.png` — (a) 라이브 warm 지연 분포, (b) test TP 박스 IoU 분포.

측정 조건:
- precision/recall은 저장된 test 이미지에 두 검출 함수를 같은 코드로 돌린 결과다(`tools/eval_detectors.py`).
  정답과의 매칭은 클래스별로 점수 순 greedy, IoU ≥ 0.5.
- 라이브 지연: Gazebo headless(llvmpipe) + 브리지 + 검출 노드 하나. 노드 안에서 이미지 콜백 시작 → `/detections`
  발행 직후를 `time.monotonic_ns`로 잰 wall 시간(sim time과 섞지 않음). 박스 그림 이미지 발행은 포함하지 않음.
  색 검출은 첫 프레임을 cold로 따로 두고 다음 1,000 프레임, YOLO는 warm-up 2회 뒤 첫 1,000 프레임.
- 각 조건 1회 측정이다(N은 프레임 수). 같은 조건 반복 측정으로 실행 간 분산은 내지 않았다.

해석 (위 단서 조건에서):
- 이 장면에서는 두 방법 모두 놓치거나 잘못 잡은 큐브가 없다. 차이는 박스 정밀도(YOLO가 IoU 평균 0.044 높음)와
  지연(색 검출이 약 10배 빠름)이다. 색 검출 박스가 투영 박스보다 평균 약 1 px 작다(블록 1, seed 1–20:
  폭 −1.12 px, 높이 −1.13 px). 어두운 옆면 일부가 HSV 임계값 밖으로 빠지는 것으로 보인다(미검증).
- YOLO 라이브 지연은 처음 약 80 프레임이 15 ms 미만이고 그 뒤로 약 25 ms에 머문다
  (`summary_block2.txt`: <15 ms 82개, 인덱스 1–82). 오프라인 연속 추론은 6.85 ms다. Gazebo 렌더링을
  d3d12(GPU)로 옮겨 Gazebo CPU를 줄여도 라이브 중앙값은 24.77 ms로 같았다(`latency_yolo_live_d3d12.csv`).
  원인 후보: 11 Hz 간헐 부하에서 GPU 클럭이 내려감, ROS 콜백 스레드의 Python 오버헤드. 확인하지 않았다(집 PC에서 nvidia-smi 클럭과 같이 볼 항목).
- 이 장면에서 YOLO를 쓸 이유는 아직 약하다. 배경·조명·가림이 바뀌는 장면이나 색이 같은 물체를 구분해야 할 때 다시 비교해야 의미가 있다.

## 5. 한계
- 카메라: 노이즈·렌즈 왜곡·모션 블러가 없는 이상적 시뮬레이션 카메라다. camera_info의 왜곡 계수도 0이다.
- 분포: train(seed 1000–2499), val(2500–2799), test(2800–3099)는 같은 장면·조명·배치 규칙에서 seed만 다르다.
  test 성능(P = R = 1.0, mAP50 1.0)은 분포 밖 일반화를 뜻하지 않는다.
- **팔 가림**: `park_arm` 자세 [3.0, −1.0, 0.7, 0.3]에서도 팔 일부가 카메라 이미지 아래쪽에 보이고, 가까운 큐브를 일부 가리는 경우가 있다.
  - 확인된 예: seed 2804 green(이미지 (336, 295) 부근, `docs/media/stage5_03_worst_cases_seed2804_2825.png` 왼쪽).
    색 검출 박스가 가려진 쪽을 잃어 5단계 위치 오차가 1.79 mm(색 최대)였고, 같은 큐브의 YOLO 오차는 0.63 mm였다.
  - 데이터셋 라벨은 가림과 상관없이 실제 자세 8꼭짓점의 전체 투영 박스다. 그래서 가려진 큐브에서는 색 검출 IoU가 낮게,
    YOLO는 가린 부분까지 추정하도록 학습된다. 가림이 있는 이미지 수는 세지 않았다(미측정).
  - 고치려면 팔을 이미지 밖으로 치우는 park 자세로 바꾸고 데이터셋·학습·평가를 다시 해야 한다(하지 않음, 작업 기록(비공개) 4절 2번).
- 배치 반경: 데이터셋은 R_MAX 0.24 m로 만들었다. 2026-12-20부터 기본값은 0.21 m다(재현은 `r_max:=0.24`).
- 측정 횟수: 각 조건 1회(4절 측정 조건).

## 6. 완료 기준 확인
- `detector:=yolo`로 launch → RViz `/detections/image`에 YOLO 박스(라벨 앞에 `Y:`): `docs/media/stage4_05_rviz_yolo_d3d12.png`
- `detector:=color`: `docs/media/stage4_01_rviz_detections_llvmpipe.png`
- 비교표: 위 4절
