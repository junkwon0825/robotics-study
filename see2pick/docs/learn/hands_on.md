# 직접 해 보기 5가지 (6~7단계)

1–5번 명령은 2026-12-20 노트북에서 실제로 돌려 확인했다(headless, seed 4103). 출력 예시는 그때 값이다.

준비(모든 터미널 공통):
```bash
source /opt/ros/jazzy/setup.bash && source ~/see2pick_ws/install/setup.bash
source ~/see2pick_ws/src/see2pick/scripts/env.sh      # d3d12 렌더링
```
끝나면 터미널 1에서 Ctrl+C 하고, 남은 프로세스를 확인한다: `pgrep -af 'gz sim|rviz2|move_group'` (있으면 `pkill -f 'gz sim'` 등)

---

## 1. 데모 띄우고 pick 명령 한 번
터미널 1:
```bash
ros2 launch see2pick_bringup demo.launch.py detector:=yolo seed:=4103 evaluator:=true
```
- 예상: Gazebo 창, RViz 창이 뜬다. RViz 왼쪽 Detections 패널에 `Y:red_cube 0.96` 같은 박스가, 3D 뷰에 큐브 마커와 좌표 글자가 보인다.
  약 15 s 뒤 터미널에 `You can start planning now!`(move_group)와 `pick_cube 액션 서버 준비`가 나온다.

터미널 2:
```bash
ros2 run see2pick_manipulation pick --color red
```
- 예상 출력: `phase: detect` → `approach` → `descend` → `grasp` → `lift` → `hold` → `done`,
  마지막 줄 `success=True failure_reason='' duration_s=2x.xx motion_path=approach:moveit,descend:moveit,lift:moveit`.
- 확인: Gazebo에서 빨강 큐브가 그리퍼에 들려 있다. 터미널 1의 pick_evaluator 줄 `red_cube: truth_success=1 rise=0.05xx`
  (실제 자세로 5 cm 들었는지), 기록 파일 `~/see2pick_pick_eval.csv`.
- 다음 pick을 바로 보내면, approach 단계에서 그리퍼를 열 때 쥐고 있던 큐브가 대기 높이에서 떨어진다(다른 큐브 위에 떨어질 수 있다).
  깨끗하게 다시 하려면 launch를 다시 띄우거나 6번(run_trials)을 쓴다.

## 2. 액션을 ros2 CLI로 직접 다루기
```bash
ros2 action list -t
#   /pick_cube [see2pick_interfaces/action/PickCube]  ← 내가 만든 액션
#   /arm_controller/follow_joint_trajectory [control_msgs/action/FollowJointTrajectory]
#   /gripper_controller/gripper_cmd [control_msgs/action/GripperCommand]
#   /move_action [moveit_msgs/action/MoveGroup], /execute_trajectory [...]
ros2 interface show see2pick_interfaces/action/PickCube     # goal / result / feedback 세 부분
ros2 action info /pick_cube                                  # 서버 1개(pick_controller), 클라이언트 수
ros2 action send_goal --feedback /pick_cube see2pick_interfaces/action/PickCube "{color: green}"
```
- 예상: `Goal accepted with ID: ...`, feedback으로 `phase: detect` ... , 마지막에 `Result: success: true ... motion_path: ...`
  (`detail_json` 안에 추정 위치, 단계별 시간, 계획 시간이 들어 있다).
- 1번에서 이미 빨강을 쥐고 있다면 launch를 다시 띄운 뒤 해 본다.
- 일부러 `"{color: yellow}"`를 보내면 `Goal was rejected.` (goal_callback에서 거부).

## 3. 파라미터 바꿔 보기: z_pre (대기 높이)
```bash
ros2 param get /pick_controller z_pre          # Double value is: 0.065
ros2 param set /pick_controller z_pre 0.09     # 실행 중 바꾸기 (다음 goal부터 적용)
ros2 run see2pick_manipulation pick --color blue
```
- 예상: approach 단계에서 팔이 더 높이 멈춘 뒤 내려간다. descend 시간이 같아도 이동 거리가 길어 더 빨리 내려간다.
- `pick --color blue --detail`로 보면 `tilt_deg.pre`가 나온다. 먼 큐브는 높은 대기 높이에서 수직 해가 없어 손가락을 바깥으로
  기울인 대기 자세를 쓰므로 0이 아닐 수 있다(`ik.ik_min_tilt`). 2026-12-20 확인: seed 4103 green(r 약 0.16 m), z_pre 0.09 → 성공, tilt 0.
- 영구히 바꾸려면 `see2pick_manipulation/config/pick.yaml`을 고치고 launch를 다시 띄운다(symlink 설치라 다시 빌드할 필요 없음).
- `ros2 param set /pick_controller z_pre 0.30`처럼 닿지 않는 값을 넣으면 `failure_reason='unreachable_ik'`.

## 4. 노드 구조 보기
```bash
rqt_graph            # Nodes/Topics (all) 로 바꾸면 전체 그래프
ros2 node info /pick_controller
```
- 확인할 것: `/pick_controller`의 Subscribers에 `/cube_estimates`, `/joint_states`(+ sim 시간용 `/clock`)만 있고 `/cube_truth`는 없다
  (공정성 규칙: 실제 자세는 제어에 쓰지 않음). `/cube_truth`는 `/pick_evaluator`만 구독한다.
- Action Clients: `/move_action`, `/execute_trajectory`, `/arm_controller/follow_joint_trajectory`,
  `/gripper_controller/gripper_cmd`. Action Servers: `/pick_cube`.
- 흐름: `/camera/image` → yolo_detector → `/detections` → localizer → `/cube_estimates` → pick_controller →
  MoveIt(`/move_action`, `/execute_trajectory`) → arm_controller(ros2_control) → Gazebo.

## 5. 실패 상황 일부러 만들기
(a) 빈 손(empty_grasp): 큐브를 치운 뒤 그 자리로 집으러 가게 하면 좋겠지만 인식 결과가 없어진다. 대신 잡기 높이를 올려
손가락이 큐브에 닿지 않게 한다:
```bash
ros2 param set /pick_controller grasp_z_offset 0.045    # 잡기 높이 0.06 → 손끝 약 0.039 (큐브 윗면 0.03보다 위)
ros2 run see2pick_manipulation pick --color red
```
- 예상: `success=False failure_reason='empty_grasp' ... motion_path=approach:moveit,descend:moveit`
  (2026-12-20 seed 4103에서 확인). gripper_left_joint가 −0.0100까지 닫혀 −0.0093 이하이기 때문이다.
  `ros2 topic echo /joint_states --field position`으로 마지막 값을 확인한다. 되돌리기: `... grasp_z_offset 0.011`.

(b) 인식 실패(not_detected): 검출기 없이 띄운다.
```bash
ros2 launch see2pick_bringup demo.launch.py detector:=none        # 터미널 1 (다시 띄우기)
ros2 run see2pick_manipulation pick --color red                    # 약 5 s 뒤 not_detected
```

(c) MoveIt 대체 경로: move_group 없이 컨트롤러만 쓰게 한다.
```bash
ros2 param set /pick_controller use_moveit false
ros2 run see2pick_manipulation pick --color blue    # motion_path=approach:fjt,descend:fjt,lift:fjt (2026-12-20 확인: 성공)
```
- 이 경우 충돌 검사 없이 FollowJointTrajectory로 바로 보낸다. 되돌리기: `use_moveit true`.

## 6. (참고) 여러 번 측정하기
```bash
ros2 launch see2pick_bringup demo.launch.py detector:=yolo gui:=false rviz:=false evaluator:=true eval_csv:=$HOME/eval.csv
python3 ~/see2pick_ws/src/see2pick/see2pick_manipulation/tools/run_trials.py --seeds 4000:4006 --out $HOME/runs.csv
python3 ~/see2pick_ws/src/see2pick/see2pick_manipulation/tools/analyze_trials.py --runs $HOME/runs.csv --eval $HOME/eval.csv
```
run_trials는 회차마다 팔을 park로 보내고 큐브를 seed 배치로 다시 놓는다(Gazebo set_pose. 실험 준비이고 제어 입력이 아님).
