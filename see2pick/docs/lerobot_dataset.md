# LeRobot 데이터셋: 스크립트 정책 집기 시연 (see2pick-lerobot-v1)

**조건**:
- 학원 노트북(i7-13620H, RTX 4060 Laptop 8 GB), WSL2.
- Gazebo Harmonic 시뮬레이션, physics step 1 ms, 노이즈·왜곡 없는 이상적 카메라.
- 시연은 사람이 아니라 `pick_controller`(스크립트 정책: 인식 → 해석적 IK → MoveIt)가 만든 것이다.
- 실제 로봇 데이터가 아니다.

## 1. 정의 (변환 전에 정함)

| 항목 | 정의 | 이유 |
|---|---|---|
| episode | PickCube goal 1개. `/pick/events`의 `start` sim 시각 ~ `end` sim 시각 | run_trials 1회 = goal 1개. 장면 재배치·팔 park는 episode 밖이다(실험 준비) |
| 시간축 | 모두 sim 시간(`/clock`, 메시지 header stamp). bag은 `--use-sim-time`으로 녹화 | 시뮬레이션이 실시간보다 느려 wall 시간으로는 동작 속도가 왜곡된다. 지연 측정(wall, monotonic)과 섞지 않는다 |
| fps | 10 | 카메라는 sim 시간으로 15 Hz(블록 0에서 확인, 1,159장 / 77.3 s)다. wall 기준으로는 9–11 Hz로 들어왔다. 10 fps 격자에 가장 가까운 이미지를 쓰면 격자와의 차이가 최대 33 ms다 |
| 프레임 k의 시각 | 격자 t_k = start + k/10 s에 스탬프가 가장 가까운 `/camera/image`의 스탬프 τ_k. 이미지는 bag 전체에서 찾으므로 프레임 0의 τ가 start보다 최대 33 ms 앞설 수 있다. LeRobot `timestamp`는 k/10(명목값) | 이미지와 관절값이 같은 순간을 가리키게 한다 |
| `observation.images.top` | 고정 카메라 원본 640×480 RGB(`/camera/image`). LeRobot이 비디오로 인코딩 | 정책 입력 |
| `observation.state` [5] | joint1..4, gripper_left_joint. `/joint_states`를 τ_k에서 선형 보간 | 정책 입력. 측정값이다 |
| `action` [5] | **τ_{k+1}(다음 프레임 시각)의 관절 목표**. 팔 4개는 `/arm_controller/controller_state`의 `reference.positions`(JTC가 그 순간 따라가는 목표)를 τ_{k+1}에서 보간한다. 그리퍼는 τ_{k+1} 시각 또는 그 이전의 마지막 `/pick/gripper_cmd`다(명령 시각은 bag 수신 시각, `--use-sim-time`이라 sim). 그런 명령이 없거나 episode 시작 1 s 전보다 오래된 것이면, 시작 시각 t0에서 보간한 그리퍼 **측정값**을 쓴다. 그래서 스크립트 시연에서는 첫 열기 명령 전까지 그리퍼 action이 약 0.019(측정값)이다. 마지막 프레임은 τ_k + 0.1 s 값이다 | 아래 "action 선택 이유" |
| `episode_success` [1] | 평가 노드(`pick_evaluator`, 실제 자세) 판정. 1 성공, 0 실패, −1 판정 불가 | 공정성 규칙: 실제 자세는 성공 라벨에만 쓴다. 정책 입력에는 넣지 않는다 |
| `episode_seed` [1] | 배치 seed | 학습·평가 분할과 같은 seed 비교용 |
| task | `pick the <color> cube` | 목표 색은 goal 입력이다. **정정(5-3)**: ACT는 이 문자열을 입력으로 쓰지 않는다. 목표 색은 정책에 전달되지 않았다(7절) |
| episode 메타 | `meta/see2pick_episodes.jsonl`: seed, color, detector, success, ctrl_success, failure_reason, bag, goal_id, sim 시작·끝 | LeRobot 표준 열 밖의 정보 |

**action 선택 이유 (궤적 끝점이 아니라 그 시각의 목표)**:
- 스크립트 정책은 단계마다 궤적 하나(대기 자세까지 수 초, 하강 2 s)를 보낸다.
  - 궤적 끝점을 action으로 하면 한 단계 동안 action이 상수다. 그러면 "어디로 갈지"만 있고 "지금 얼마나 움직일지"가 없다.
  - 10 Hz 폐루프 정책이 그대로 따라 하면 끝점으로 한 번에 점프하는 명령이 된다.
- JTC `reference`는 컨트롤러가 그 순간 따라가는 보간된 목표다.
  - 다음 프레임 시각의 reference는 "0.1 s 뒤에 있어야 할 관절 위치"다.
  - 10 Hz로 관절 목표를 보내는 정책의 출력과 뜻이 같다.
- state(측정값)와 action(목표)의 차이에는 추종 오차가 들어 있다. 그리퍼는 연속 목표가 없으므로(GripperCommand) 보낸 명령 값을 그대로 쓴다.

**공정성**: 변환 코드는 `/cube_truth`를 읽지 않는다(`bag_to_episodes.py`의 TOPICS). 성공 라벨은 평가 노드가 낸 `/pick/eval`에서 온다.

## 2. 만드는 방법

```bash
# 1) 측정 + 녹화 (run 1번 = seed 30개, bag 1개)
scripts/measure_run.sh yolo_r1 yolo 4000:4030 <out> 1
# 2) bag → episode npz (시스템 Python, ROS 2)
python3 see2pick_manipulation/tools/bag_to_episodes.py --bag <out>/bags/yolo_r1 --out <npz>
# 3) npz → LeRobotDataset (lerobot venv: numpy 2·torch 2.15라 see2pick venv와 분리)
~/venvs/lerobot/bin/python see2pick_manipulation/tools/npz_to_lerobot.py --npz-dirs <npz> --root <ds> --repo-id see2pick/omx_pick_sim_v1
# 4) 검증
python3 see2pick_manipulation/tools/check_bag_vs_npz.py --bag <bag> --npz <npz 파일>
~/venvs/lerobot/bin/python see2pick_manipulation/tools/check_lerobot_dataset.py --root <ds> --repo-id ... --npz-dirs <npz> --fig-dir docs/media/lerobot
```

- 두 단계로 나눈 이유: ROS 2 Jazzy 메시지 모듈은 시스템 numpy 1.26 기준이고, lerobot 0.7.1은 numpy 2.5·torch 2.15를 설치한다.
- `pip install --dry-run lerobot`으로 see2pick venv의 numpy·torch를 바꾸는 것을 확인했다. 그래서 별도 venv `~/venvs/lerobot`을 만들었다.

## 3. 버전·녹화 설정
- lerobot 0.7.1 (`lerobot[dataset,training]`), 데이터셋 형식 `codebase_version` v3.0, torch 2.15.0+cu132, numpy 2.5.5.
- bag: mcap, `--storage-preset-profile zstd_fast`, `--use-sim-time`.
  - 압축 없이 집기 3회를 녹화하면 1.0 GiB였고, 같은 bag을 zstd_fast로 바꾸면 26.8 MiB였다(메시지 96,800개 그대로).

## 4. 결과 (2026-12-21)

**원자료**: 3~4일차 블록 1의 반복 측정 6 run(yolo_r1–r3, color_r1–r3, seed 4000–4029)이다. 녹화 확인용 abrec1(5회)은 넣지 않았다.

| 항목 | 값 |
|---|---|
| episode | 180 (yolo 90, color 90) |
| 성공 라벨(실제 자세) | 1: 175, 0: 5 (yolo 4002 × 3, color 4009 × 2). 판정 불가 0 |
| 프레임 | 20,931. episode당 최소 110, 중앙값 116, 최대 125 (10 fps, 약 11–12.5 s sim) |
| 이미지와 격자의 차이 | 최대 33 ms (모든 run). 카메라 15 Hz의 반 주기 이내 |
| 비디오 | AV1, yuv420p, 640×480, crf 30 (LeRobot 0.7.1 기본) |
| 크기 | 54 MB (videos 52 MB, parquet 1.4 MB). tar.gz 52,304,043 bytes |
| 변환 시간 | bag → npz 2분 29초(180 episode), npz → LeRobot 34분 01초(영상 인코딩, 같은 시각에 Docker 빌드가 돌았음) |
| episode 순서 | npz 파일 이름순이다(color_r1, color_r2, color_r3, yolo_r1, ...). 대응표는 `meta/see2pick_episodes.jsonl`(사본 `docs/data/day34/block2/`) |
| release | `see2pick-lerobot-v1`(비공개): `see2pick-lerobot-v1.tar.gz`, SHA-256 `495825a2a6401702f3c2672753ed964a4bc5c1a930cdf9607e6e80a7ddd954c9`. 다시 내려받아 `sha256sum -c` OK |

### 검증
1. **bag ↔ npz** (`check_bag_vs_npz.py`, 3 episode × 프레임 4개). 대상은 yolo_r1 4000, color_r2 4009(실패 episode), yolo_r3 4002(실패 episode)다.
   - state는 τ_k 앞뒤 `/joint_states` 값 사이에 있다.
   - action 팔 4개는 τ_{k+1} 앞뒤 `reference` 값 사이에 있다.
   - 이미지는 bag의 해당 이미지와 바이트가 같다. 12/12 프레임 모두 통과했다.
2. **npz ↔ LeRobotDataset** (`check_lerobot_dataset.py`, `LeRobotDataset`으로 다시 읽음, episode 0·33·179).
   - 프레임 수가 같다. state·action 최대 차이는 0이다.
   - 이미지 평균 절대 차이는 채널별 0.11–0.24(0~255)다. AV1 손실 압축 때문이다.
3. **성공 라벨**: 데이터셋 열 `episode_success`와 meta jsonl이 180개 모두 같다.
4. **그림**: `docs/media/lerobot/episodes_state_action.png`(episode 3개의 state·action), `ep000/033/179_frames.png`(0, 4, 8, 12 s 이미지).
   - action이 state보다 한 프레임 앞서 같은 모양으로 움직인다. 시작 자세는 park [3.0, −1.0, 0.7, 0.3]이다.

### 녹화 사고와 복구
- 블록 1에서 녹화 프로세스가 run 끝에 멈추지 않아 bag 하나에 뒤 run들이 이어서 기록되었다(`docs/day34_repeat_report.md` 4절).
- `tools/split_bag_runs.py`로 파일 순서상 첫 run만 떼어 낸 bag을 변환에 썼다. 떼어 낸 bag마다 `/pick/trial` label은 자기 run 30개뿐이었다.
- 위 bag ↔ npz 검사는 떼어 낸 bag으로 했다.

### 한계
- 시연이 스크립트 정책 하나에서 나왔다. 같은 seed 30개를 검출기 2개 × 3번 반복했으므로 장면 배치는 30가지뿐이다.
- 실패 episode가 5개뿐이고 모두 "들었다가 미끄러짐"이다.
- 시뮬레이션, 이상적 카메라라는 조건 그대로다.


---

## 5. 데이터셋 v2 (5일차 블록 B, 2026-12-21)

목적: 정책 실험에서 학습 배치 수를 늘리기 위해 v1에 없는 배치로 시연을 더 모은다(`docs/policy_report.md` 7절).
정의(1절)·변환 스크립트·녹화 토픽·fps는 v1과 같다.

| 항목 | 값 |
|---|---|
| seed | 4200–4359 (160개, 배치 160가지). run 4개(40개씩), seed마다 1회 녹화 |
| 시연 | 스크립트 정책, **color 검출기만**(이유: 작업 일지(비공개) 5일차 블록 B) |
| seed 분할 검사 | 녹화 전에 `tools/check_seed_split.py`로 검사했다. v2 ∩ v1(4000–4029) = ∅, v2 ∩ 폐루프 평가(4030–4049) = ∅. 겹친 목록을 넣으면 실패하는 것도 확인했다. 결과 `docs/data/day5/blockB/seed_split.json` |
| 녹화 시간 | 17:52–19:03 (wall, 160 episode) |
| 성공 라벨(실제 자세) | 1: 156, 0: 4 (plan_failed 3: seed 4239, 4244, 4252 / 들었다가 미끄러짐 1: seed 4339 green, 끝 상승 0.0378). 판정 불가 0 |
| 프레임 | 18,708. episode당 최소 39(plan_failed), 중앙값 119, 최대 126 |
| 이미지와 격자의 차이 | 최대 33 ms (모든 run, `docs/data/day5/blockB/v2_color_*_summary.json`) |
| 비디오 | AV1, yuv420p, 640×480, crf 30 (v1과 같음) |
| 변환 시간 | bag → npz는 녹화와 겹쳐 돌렸다. npz → LeRobot은 run별 4개 프로세스로 병렬 실행해 493.5–508.7 s(19:07–19:16)였고, 합치기(`merge_lerobot.py`, LeRobot `merge_datasets`, 다시 인코딩 없음)에 5 s가 들었다 |
| 크기 | 50 MB. tar.gz 48,459,898 bytes |
| release | `see2pick-lerobot-v2`(비공개): `see2pick-lerobot-v2.tar.gz`, SHA-256 `9b87adcea2931ae127e14c8807bebb08a5b334a81572b67e48d2794f395c1121`. 다시 내려받아 `sha256sum -c` OK |
| v1+v2 합본 | `omx_pick_sim_v1v2`(340 episode, 39,639 프레임; episode 0–179 = v1 그대로, 180–339 = v2). release에는 넣지 않았다. 두 tar.gz를 풀고 `merge_lerobot.py --roots v1 v2`로 다시 만든다 |

**검증** (`docs/data/day5/blockB/`):
1. bag ↔ npz(`check_bag_vs_npz.py`): 4 episode × 4 프레임이 모두 통과했다(state, action 팔, 이미지 바이트). 대상은 4200, 4278, 4359(성공)와 4339(실패 episode, 검토 지적 뒤 추가)다.
2. npz ↔ LeRobotDataset(`check_lerobot_dataset.py`, episode 0·79·159): 프레임 수가 같고 state·action 최대 차이는 0이다. 이미지 평균 절대 차이는 0.11–0.23(0~255)이다. 성공 라벨이 meta와 160개 모두 같다. 그림은 `docs/media/lerobot/v2/`.
3. 합본: episode마다 `episode_seed` 열과 메타 seed가 같다(340/340). v1 부분의 episode 번호가 그대로다(0–179).

**메타데이터 정정**: `bag_to_episodes.py`가 검출기 이름을 bag 태그 첫 토큰에서 가져와 v2 npz 메타에 "v2"로 적혔다.
- 데이터셋의 `meta/see2pick_episodes.jsonl`에서는 "color"로 고쳤다(`detector_note` 열에 적음).
- 이미지·state·action에는 영향이 없다. 코드에는 `--detector` 인자를 추가했다.

**한계**: v1과 같다(스크립트 정책 하나의 시연, 시뮬레이션, 이상적 카메라). v2는 배치마다 1회라 같은 배치의 반복이 없다(v1은 6회).

## 6. 데이터셋 v3 (5-2, 2026-12-22): + 목표 큐브 검출 좌표
- v1 + v2 합본(340 ep, 39,639 프레임)에 `observation.environment_state` [3]을 더했다.
  - 값은 목표 색 큐브의 검출 xyz(색 검출 → localizer, 실시간 노드와 같은 함수)다.
  - 검출 실패 프레임은 직전 유효 값을 유지한다.
- 이미지·state·action은 v1 + v2와 같다.
- 자세한 내용: `docs/policy_report.md` 9.1. 원자료와 검증: `docs/data/day52/blockB/`. release `see2pick-lerobot-v3`.

## 7. 데이터셋 v4 (5-3, 2026-12-22): + 목표 색 one-hot (과제 조건 입력)
| 항목 | 정의 | 이유 |
|---|---|---|
| `observation.environment_state` [3] | 목표 색 one-hot, names `red`, `green`, `blue`. episode 메타의 `color`, 즉 pick goal로 받은 과제 명령에서 온다. 한 episode 안에서 상수다 | ACT는 `task` 문자열을 입력으로 쓰지 않는다. 그래서 과제 조건(어느 큐브)을 숫자 입력으로 넣었다 |
| 그 외 | v1 + v2와 같다(이미지·state·action 차이 0, `docs/data/day53/block1/check_v4_equals_v1v2.txt`) | 입력 하나만 바꾼 비교 |
| 정규화 통계 | 전체 프레임의 min, max, mean, std, count, q01–q99(`make_v3_dataset.py`가 계산) | LeRobot `add_features`는 새 특징의 통계를 만들지 않는다 |

- 만들기: `~/venvs/lerobot/bin/python see2pick_manipulation/tools/make_v3_dataset.py --src-root <v1v2> --src-repo-id see2pick/omx_pick_sim_v1v2 --onehot-target --out-root <v4> --out-repo-id see2pick/omx_pick_sim_v4`
- release: `see2pick-lerobot-v4`.
- **공정성**:
  - 목표 색은 실제 자세가 아니라 과제 명령이다. 스크립트 정책도 같은 goal의 `color`를 받는다.
  - 폐루프에서는 `policy_trials.py --goal-onehot`이 pick goal의 color를 one-hot으로 보낸다. `/cube_truth`는 읽지 않는다.

### 과제 조건 입력 원칙 (5-3에서 정함)
1. **정책이 결정에 필요한 정보를 입력으로 받는지 먼저 확인한다.**
   - 이 과제에는 장면에 큐브가 3개 있고, 어느 큐브를 집을지는 명령이 정한다.
   - 3~4일차 정의는 목표 색을 `task` 문자열에만 넣었다(1절 표 "목표 색은 goal 입력이다"). 그런데 ACT는 그 문자열을 쓰지 않는다. 그래서 학습된 정책은 목표를 알 수 없었다.
   - 이것은 5-2에서 `input_features`를 확인하며 드러났다(`docs/policy_report.md` 8.0, 11.1).
2. **조건 입력은 과제 명령에서 오는 값만 쓴다.** 목표 색(명령)은 써도 된다. 실제 자세·배치는 쓰지 않는다.
3. **조건이 데이터에서 다른 입력과 중복되지 않게 수집한다.**
   - v1·v2는 배치(seed)마다 목표 색이 1개뿐이다(학습 181 배치 모두, `docs/data/day53/block1/check_onehot_redundancy.txt`). 그래서 학습 데이터에서는 이미지만으로 목표가 정해진다.
   - 조건 입력을 쓰게 하려면 같은 배치에서 목표 색을 바꾼 시연이 필요하다. 아직 수집하지 않았다.

## 8. 데이터셋 v5 (실험 E, 2026-12-22): 큐브 1개 장면 + 손목 카메라
| 항목 | 정의 | 이유 |
|---|---|---|
| 장면 | 큐브 1개. 색은 `scene.one_cube_color(seed)`, 위치는 `scene.sample_layout(seed)`의 그 색 큐브 자리다. 나머지 두 큐브는 x ≥ 1.0 m로 치운다 | "어느 큐브" 문제를 없애고 "어디"만 시험한다. 위치 분포는 3큐브 장면과 같다 |
| `observation.images.top` | v1–v4와 같은 위 카메라 [480, 640, 3] | E1 입력 |
| `observation.images.wrist` | 손목 카메라 [240, 320, 3]. link5에서 x 0.07, z 0.05 m, pitch 0.56 rad, hfov 1.396, 15 Hz. 각 프레임 τ_k에 스탬프가 가장 가까운 손목 이미지를 짝짓는다(차 최대 0.0 ms) | E2 입력(E1은 같은 데이터에서 위 이미지만 쓴다) |
| state, action, 라벨 | v1과 같은 정의 | 입력만 바꾼 비교 |
| seed | 학습 5000–5229(성공 226 episode, 26,840 프레임). held-out 평가 5500–5519, 분석 5520–5539는 별도 데이터셋 `omx_pick_sim_v5_analysis`(20 episode) | 겹침 0을 코드로 확인(`docs/data/expE/block2/checks/seed_split_e.txt`) |

- 만들기:
  - 녹화: `WRIST=1 N_CUBES=1 scripts/measure_run.sh ...`. 스크립트는 `docs/data/expE/block2/record_v5.sh`다.
  - 변환: `bag_to_episodes.py`(손목 짝짓기) → `npz_to_lerobot.py --only-success`(손목 키 자동 추가) → `merge_lerobot.py`. 스크립트는 `convert_v5.sh`다.
- 검증(`docs/data/expE/block2/checks/`):
  - bag ↔ npz 16 프레임: 위·손목 이미지가 bit 단위로 일치한다.
  - LeRobot 재읽기: state·action 차이 0. 영상 압축 차이는 위 0.06–0.20, 손목 0.59–0.82(0–255)다.
- 한계: held-out 큐브 위치에서 가장 가까운 학습 위치까지의 거리는 중앙값 5.3 mm(최대 14.2 mm)다. 3큐브 장면의 새 배치보다 학습 분포에 가깝다.
- release: `see2pick-lerobot-v5`.
