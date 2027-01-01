# 6단계 보고서: 잡기 물리 시험과 집기 노드

환경: 학원 노트북(i7-13620H 16스레드, RTX 4060 Laptop 8 GB), WSL2 `ros2-jazzy`, Gazebo Harmonic(gz-sim 8),
ROS 2 Jazzy, ROBOTIS open_manipulator 17efe42(수정하지 않음). 2026-12-20. 모든 값은 이 노트북의 시뮬레이션 값이다.
원자료: `docs/data/stage6/`.

## 1. 큐브 크기·잡기 물리 시험 (블록 1)

### 방법 (`see2pick_manipulation/tools/grasp_test.py`)
- 장면: `ros2 launch see2pick_bringup see2pick.launch.py layout:=grasp_test cube_size:=<s> physics_step:=<dt> gui:=false rviz:=false detector:=none`
  - red_cube 하나를 (0.18, 0.0)에 둔다(joint1 축에서 0.168 m). 나머지 두 큐브는 팔 뒤쪽 (−0.15, ±0.20)에 둔다.
- 한 회차의 순서:
  1. 그리퍼를 연다(0.019).
  2. 대기 높이 z 0.065 m의 수직 자세로 간다.
  3. 큐브를 같은 자리에 다시 놓는다(gz `set_pose`, yaw 0 = 손가락 면과 평행). 1.5 s 기다린다.
  4. 해석적 IK 점(5 mm 간격)으로 end_effector_link z 0.026 m까지 수직으로 2 s 동안 내려간다.
  5. 그리퍼를 닫는다(−0.010, max_effort 1.0). 1.5 s 기다린다.
  6. 0.05 m를 2 s 동안 수직으로 올린다. 2 s 유지한다.
- 관절 목표는 `/arm_controller/follow_joint_trajectory`와 `/gripper_controller/gripper_cmd`로 직접 보냈다. MoveIt은 쓰지 않았다.
- 판정은 Gazebo 실제 자세로 한다. 이 시험은 물리 확인용이라 큐브 위치를 실제 자세로 놓는다. 집기 노드는 이 값을 쓰지 않는다.
  - 들기 성공: 유지가 끝났을 때 큐브 z 상승이 0.045 m 이상.
  - 미끄러짐: 유지 중 2 mm 넘게 내려가거나, 상승이 5–45 mm.
  - 닫힘 끝: `/joint_states`의 gripper_left_joint ≤ −0.0095.
- 큐브 질량·마찰은 내 월드 SDF(`scene.py`)에서만 바꿨다. ROBOTIS 그리퍼 모델은 그대로 두었다(손가락 충돌면 마찰은 지정되지 않아 기본값).

### 결과 (`docs/data/stage6/grasp_summary.txt`, 회차별 CSV `grasp_*.csv`)

| 조건 (크기, physics step, mu, 질량, 큐브 yaw) | N | 들기 성공 | 미끄러짐 | 닫힘 끝 | 유지 후 gripper_left_joint | 상승 [m] |
|---|---|---|---|---|---|---|
| 0.030, 5 ms, 1.0, 0.02 kg, 0° | 5 | 0 | 5 | 5 | −0.0100 | −0.002 ~ 0.033 |
| 0.025, 5 ms, 1.0, 0.02 kg, 0° | 5 | 1 | 5 | 5 | −0.0100 | 0.041 ~ 0.046 |
| 0.020, 5 ms, 1.0, 0.02 kg, 0° | 5 | 0 | 0 | 5 | −0.0100 | 0 (닿지 않음) |
| 0.030, 5 ms, **5.0**, 0.02 kg, 0° | 3 | 0 | 3 | 3 | −0.0100 | −0.002 ~ 0.035 |
| 0.030, 5 ms, 1.0, **0.01 kg**, 0° | 3 | 1 | 2 | 3 | −0.0100 | 0.041 ~ 0.045 |
| 0.030, **2 ms**, 1.0, 0.02 kg, 0° | 5 | 5 | 0 | 0 | −0.0100 | 0.048 ~ 0.049 (유지 중 0.6–1.4 mm 하강) |
| **0.030, 1 ms, 1.0, 0.02 kg, 0°** | 5 | **5** | 0 | 0 | −0.0077 ~ −0.0071 | 0.0500 |
| 0.025, 1 ms, 1.0, 0.02 kg, 0° | 5 | 5 | 0 | 0 | −0.0098 ~ −0.0097 | 0.0499 |
| 0.020, 1 ms, 1.0, 0.02 kg, 0° | 5 | 0 | 0 | 5 | −0.0100 | 0 (닿지 않음) |
| 0.030, 1 ms, 1.0, 0.02 kg, **30°** | 5 | 2 | 3 | 0 | −0.0088 ~ −0.0053 | 0.038 ~ 0.051 |
| 0.030, 1 ms, 1.0, 0.02 kg, **45°** | 5 | 5 | 0 | 0 | −0.0016 ~ −0.0005 | 0.0500 |
| (참고) 0.030, 1 ms, update rate 1000 | 3 | 3 | 0 | 0 | −0.0077 ~ −0.0070 | 0.0500 |

- 5 ms(ROBOTIS 월드 값)에서는 어느 크기도 5/5가 되지 않았다.
  - 30 mm 큐브는 처음에 0.060–0.063 m까지 올라가지만, 2 s 유지 중에 손가락 사이로 빠져 떨어진다.
  - 그리퍼 관절은 큐브를 쥔 상태에서도 −0.0100(닫힘 끝)까지 간다. 손가락 충돌 메시가 큐브를 약 4 mm 파고드는 것으로 보인다(관찰. 접촉 깊이는 측정하지 않았다).
- 마찰 5.0은 효과가 없었다(3회). 두 면의 마찰계수 중 작은 값(손가락 쪽 기본값)이 쓰이는 것으로 보이며, 엔진 소스는 확인하지 않았다.
  질량을 반으로 줄이면 3회 중 1회 성공했다.
- 1 ms에서는 30 mm 큐브가 5/5로 들렸고 미끄러짐이 없었다.
  - 쥔 상태의 관절값은 −0.0071 ~ −0.0077로, 계산한 접촉 위치(stage6_prep 4절, z 0.025–0.030에서 −0.0060)보다 1–2 mm 더 닫힌다.
  - 큐브가 없을 때의 −0.0100과 구별되므로 `/joint_states`로 "빈 손" 판정을 할 수 있다.
- 2 ms도 5/5로 들렸다. 닫은 직후 값(−0.0077 근처)으로는 빈 손과 구별된다. 그러나 유지 중 0.6–1.4 mm 미끄러졌고, 유지 끝 관절값이 빈 손과 같은 −0.0100이 되어 유지 중 판정을 할 수 없다. 그래서 미끄러짐이 없는 1 ms를 골랐다.
  (2026-12-20 독립 검토 지적으로 고침. 처음에는 "빈 손 판정을 할 수 없다"고 잘못 적었다.)
- 20 mm 큐브는 닫힘 끝(−0.010)에서도 손가락이 닿지 않았다. 계산과 맞는다: 끝 돌출부가 닿는 q는 0.010 − 0.021 = −0.011(관절 하한).
- 큐브 yaw가 손가락 면과 30° 어긋나면 2/5만 들렸다. 나머지 3회는 쥔 채 3.8–4.2 cm만 올라가고 큐브가 1.5–10.5° 기울었다.
  45°(대각선으로 쥠)는 5/5였다. 4자유도 팔은 손목 roll이 없어서 그리퍼 방향이 위치로 정해진다. 무작위 배치(큐브 yaw ±45°)에서는 이것이 실패 원인이 될 수 있다(블록 3에서 확인).

### RTF 비용 (GUI + RViz + 카메라 + 색 검출, d3d12, 30 s 1회씩)

| physics step | stats RTF 평균 / 최소 | sim/wall | gz server CPU | 출처 |
|---|---|---|---|---|
| 5 ms (4단계) | 0.9996 / 0.9927 | 1.0000 | 53 % | `docs/data/stage4/rtf.csv` |
| 2 ms | 0.9988 / 0.9057 | 1.0000 | 106 % | `docs/data/stage6/rtf_step2ms.csv` |
| 1 ms | 0.9185 / 0.5455 | 0.8978 | 154 % | `docs/data/stage6/rtf_step1ms.csv` |

### 결정
- 큐브 크기는 0.030 m를 그대로 둔다. 1 ms에서 5/5이므로 결정 규칙("0.030 m가 5/5면 그대로")에 맞는다. 데이터셋·YOLO는 다시 만들지 않는다.
- `scene.PHYSICS_STEP` 기본값을 0.005에서 0.001로 바꿨다. launch 인자 `physics_step`으로 바꿀 수 있다.
  - 대가: RTF 0.90(sim/wall). 시뮬레이션이 실제보다 약 10 % 느리게 간다.
  - 4·5단계의 측정과 데이터셋은 0.005로 만들었다. 큐브는 정지해 있고 렌더링 설정은 같다. 하지만 step이 바뀐 상태에서 인식 결과를 다시 재지는 않았다.
- 마찰 1.0과 질량 0.02 kg은 바꾸지 않는다. 바꾼 값(5.0, 0.01 kg)은 효과가 없거나 부족했다.
- 빈 손 판정 임계값은 −0.0093으로 정했다. 쥐었을 때 가장 많이 닫힌 값 −0.0088(yaw 30°)과 빈 손 −0.0100 사이다.

## 2. 집기 노드 (블록 2)

### 구성
| 패키지 | 파일 | 역할 |
|---|---|---|
| see2pick_interfaces (ament_cmake) | `action/PickCube.action` | goal `color`. result `success`, `failure_reason`, `duration_s`(지시 항목). 기록용으로 `motion_path`, `detail_json`을 더했다. feedback `phase` |
| see2pick_manipulation | `pick_controller.py` | PickCube 액션 서버 `/pick_cube` |
| | `ik.py` | 해석적 수직 IK, 기울인 자세 IK, 정기구학, 수직 직선 |
| | `pick_logic.py` | 중앙값, 그리퍼 닫힘 판정, 실패 분류 등 순수 함수 |
| | `pick_client.py` | CLI. `ros2 run see2pick_manipulation pick --color red` |
| | `pick_evaluator.py` | 실제 자세로 성공 판정, CSV 기록. 제어에는 관여하지 않는다 |
| | `config/pick.yaml` | 파라미터 |
| | `tools/run_trials.py` | 7단계 측정 실행기 |
| see2pick_bringup | `launch/demo.launch.py` | 한 번에 띄운다: see2pick.launch.py(Gazebo, 카메라, 검출, 위치 추정, RViz) + MoveIt move_group(12 s 뒤) + pick_controller [+ pick_evaluator] |

### pick_controller 흐름
1. **detect**: goal을 받은 뒤 새로 들어온 `/cube_estimates`에서 목표 색이 든 프레임 5개를 모아 x, y, z 중앙값을 낸다. 5 s 안에 모이지 않으면 `not_detected`.
2. **IK**: `ik.vertical_line`으로 대기 z 0.065 → 잡기 z(추정 z + 0.011 = 0.026) 하강 점과 들기(+0.05) 점을 만든다.
   - 잡기 높이는 항상 수직이다.
   - 대기·들기 높이에서 수직 해가 없으면 손가락을 최대 20°까지 바깥으로 기울인다(`max_tilt_deg`).
   - 해가 없으면 `unreachable_ik`.
3. **planning scene**: `/apply_planning_scene`으로 책상(윗면 z −0.002, 1 m × 1 m)을 넣는다. 목표가 아닌 큐브 둘은 인식 위치에 30 mm 상자로 넣는다(yaw는 모름, 축 정렬).
4. **approach**: 대기 자세 관절값을 MoveIt `/move_action`(plan_only, OMPL)으로 계획하고 `/execute_trajectory`로 실행한다. 그다음 그리퍼를 연다(0.010).
5. **descend**: 수직 하강 점마다 MoveIt `/check_state_validity`로 충돌 검사를 한 뒤 `/execute_trajectory`로 실행한다. 충돌이면 `plan_failed`.
6. **grasp**: 그리퍼를 닫고(−0.010) 1.5 s(sim) 기다린다. `/joint_states`의 gripper_left_joint ≤ −0.0093이면 `empty_grasp`.
7. **lift**: 수직으로 0.05 m 올린다(5와 같은 방식). **hold**: 2 s(sim) 동안 그리퍼 관절의 최솟값이 −0.0093 이하로 가면 `dropped`(6단계 당시 규칙). 7단계에서 "유지 끝 값 ≤ −0.0099"로 바꿨다(`docs/stage7_report.md` 3절).
- MoveIt 계획이나 실행이 실패하면, 같은 관절 목표를 `/arm_controller/follow_joint_trajectory`로 직접 보낸다. 이때 `motion_path`에 `fjt`가 남는다.
- goal 전체 시간이 90 s(wall)를 넘으면 `timeout`.
- 공정성 규칙: pick_controller는 `/cube_estimates`와 `/joint_states`만 구독한다. `/cube_truth`와 gz 토픽은 평가 노드와 실험 준비(run_trials의 장면 초기화)에서만 쓴다.

### 개발 중 고친 것 (개발용 seed 4100–4105, 측정용 4000–4029와 겹치지 않음)
| 1차 (그리퍼 열림 0.019, 수직만) | 원인 | 고친 것 |
|---|---|---|
| seed 4100 red `plan_failed` | 하강 충돌 검사 실패. 옆 파랑 큐브가 손가락 벌어지는 방향 68 mm 거리에 있었다(접촉 이름은 기록하지 않았다) | 집기 전 열림을 0.019 → 0.010으로(간격 약 62 mm, 큐브 대각선 42 mm보다 넓다). 접촉 이름을 notes에 남기게 함 |
| seed 4102 blue `unreachable_ik` | 들기 끝점 z 0.076이 대기 높이 0.065보다 높아, r 0.205 m에서 수직 해가 없다 | 대기·들기에 기울기 허용(최대 20°). 이 경우 1°면 된다 |

1차 결과 4/6 → 고친 뒤 seed 4100–4111 12/12 성공(실제 자세 판정, `docs/data/stage6/dev2_eval_seed4100-4111.csv`).
- 위치 추정 오차는 최대 0.97 mm였다.
- 지연 중앙값: 이미지 수신 → 첫 팔 명령 66.9 ms, MoveIt 대기 자세 계획 24.6 ms.
- goal 전체 시간 중앙값은 21.3 s(wall)다.
- 이 값들은 개발용 seed에서 1회 실행한 값이다. 측정값은 7단계 보고서(`docs/stage7_report.md`)에 있다.

### 완료 기준 확인
- `ros2 launch see2pick_bringup demo.launch.py detector:=yolo`(GUI + RViz) 다음에 `ros2 run see2pick_manipulation pick --color red` →
  `success=True failure_reason='' duration_s=20.16 motion_path=approach:moveit,descend:moveit,lift:moveit` (seed 4103).
  - 그림: `docs/media/stage6_01_gazebo_before_seed4103.png`, `stage6_02_gazebo_hold_red_seed4103.png`(유지 중 빨강 큐브가 그리퍼에 있음), `stage6_03_rviz_hold_red_seed4103.png`(유지 중에는 빨강이 팔에 가려 `/cube_estimates`에서 빠짐).
  - 이 캡처 실행에는 평가 노드를 띄우지 않았다. 실제 자세 판정 기록은 같은 launch에 `evaluator:=true`를 붙인 seed 3100 red(`demo1_eval_seed3100_red.csv`, 상승 0.0500 m)와 위 dev2 12회에 있다.
- 시험: `colcon test --packages-select see2pick_manipulation` → 22 passed.
  - pytest: `test_ik.py`(IK↔FK 왕복, 한계, 기울기, 수직 직선), `test_pick_logic.py`(닫힘 판정, 실패 분류, 중앙값)
  - launch_testing `test_action_server_launch.py`: 시뮬레이션 없이 pick_controller만 띄운다. goal이 수락되고 `not_detected`로 끝나며, 모르는 색은 거부되는지 본다.
  - flake8, pep257

### 관찰
- 데모 실행 중 RTF가 크게 떨어진다. 큐브를 쥐고 있는 동안(GUI + RViz + YOLO + MoveIt, physics step 1 ms) 15 s 측정에서 sim/wall 0.4062였다.
  - gz server CPU는 135 %였다. 접촉 계산 비용으로 보이며, 원인은 확인하지 않았다.
  - 그래서 wall 기준 단계 시간이 sim 기준보다 길다. 유지 2 s(sim)가 wall로 약 4.8 s다.
- 한 번은 GUI 시작 때 Gazebo GUI와 RViz가 d3d12 OpenGL 문맥을 만들다 죽었다(`QOpenGLContext::create`). 다시 띄우자 정상이었다. 재현하지 못했다.
