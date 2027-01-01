# 6~7단계 개념 정리 (내 코드 기준)

줄 번호는 이 문서를 만든 커밋 기준이다(파일이 바뀌면 어긋날 수 있다. `grep -n`으로 다시 찾으면 된다).
경로는 저장소 루트(`~/see2pick_ws/src/see2pick`) 기준.

---

## 1. 액션 서버·클라이언트와 커스텀 인터페이스

**무엇**: 액션은 "오래 걸리는 요청"을 위한 통신이다. 서비스처럼 요청 → 결과지만, 중간에 feedback을 받고 취소할 수 있다.
내부적으로는 서비스 3개(goal 보내기, 결과 받기, 취소)와 토픽 2개(feedback, 상태)로 이루어진다.

**내 코드**
- 인터페이스 정의 `see2pick_interfaces/action/PickCube.action`: `---`로 goal / result / feedback 세 부분을 나눈다.
  goal은 `color`, result는 `success, failure_reason, duration_s, motion_path, detail_json`, feedback은 `phase`다.
- 인터페이스 패키지는 **ament_cmake**여야 한다. `rosidl_generate_interfaces`가 .action에서 Python·C++ 코드를 만들기 때문이다
  (`see2pick_interfaces/CMakeLists.txt`, `package.xml`의 `<member_of_group>rosidl_interface_packages`).
  Python 노드 패키지(ament_python)는 이것을 `<depend>`로 쓴다.
- 서버: `ActionServer(self, PickCube, 'pick_cube', self._execute, goal_callback=..., ...)`
  — `see2pick_manipulation/see2pick_manipulation/pick_controller.py:117`
  - `goal_callback`(`_on_goal`)에서 모르는 색이거나 이미 실행 중이면 `REJECT`한다
    — `see2pick_manipulation/see2pick_manipulation/pick_controller.py:350`
  - 실행 콜백 `_run`에서 단계마다 `gh.publish_feedback(PickCube.Feedback(phase=...))`를 보내고, 끝나면 `gh.succeed()`나
    `gh.abort()`를 부른 뒤 Result를 반환한다 — `see2pick_manipulation/see2pick_manipulation/pick_controller.py:371`
- 클라이언트: `see2pick_manipulation/see2pick_manipulation/pick_client.py`
  - `send_goal_async(goal, feedback_callback=...)` → goal handle(수락 여부) → `get_result_async()`
    — `see2pick_manipulation/see2pick_manipulation/pick_client.py:35`
- pick_controller는 자신도 액션 **클라이언트**다. MoveIt `/move_action`, `/execute_trajectory`,
  컨트롤러 `/arm_controller/follow_joint_trajectory`, `/gripper_controller/gripper_cmd`를 부른다
  — `see2pick_manipulation/see2pick_manipulation/pick_controller.py:106`
- **콜백 그룹과 실행기**: 액션 실행 콜백 안에서 다른 액션의 결과를 기다리려면, 그동안 다른 콜백(구독, 응답)이 돌아야 한다.
  그래서 `MultiThreadedExecutor`와 `ReentrantCallbackGroup`을 쓰고, 기다릴 때는 `future.done()`을 돌며 확인한다
  (`_wait_future`) — `see2pick_manipulation/see2pick_manipulation/pick_controller.py:155`.
  싱글 스레드에서 콜백 안에서 `spin_until_future_complete`를 부르면 교착된다.

**확인**: `ros2 action list -t`, `ros2 interface show see2pick_interfaces/action/PickCube`, `ros2 action send_goal --feedback ...`
(`docs/learn/hands_on.md` 2번)

---

## 2. MoveIt planning scene과 충돌 물체

**무엇**: MoveIt은 로봇 모델(URDF·SRDF)에 "월드 충돌 물체"를 더한 planning scene에서 계획한다. 물체는
`CollisionObject`(모양·자세·ADD/REMOVE)로 넣는다. move_group이 scene을 들고 있고, `/apply_planning_scene` 서비스로 바꾼다.

**내 코드** (`update_scene`) — `see2pick_manipulation/see2pick_manipulation/pick_controller.py:209`
- 책상은 1 m × 1 m × 0.02 m 상자로 넣는다. 윗면이 z −0.002다(`table_top_z`). 로봇 베이스 바닥(z 0)과 딱 붙으면 시작 상태가 충돌로 판정될 수 있어 2 mm 내렸다.
- 목표가 아닌 큐브는 인식 위치(`/cube_estimates` 중앙값)에 30 mm 상자로 넣는다. yaw를 모르므로 축 정렬 상자다.
- 실수에서 배운 것: 없는 물체를 `REMOVE`하면 apply 전체가 실패한다(`success=False`). 그래서 넣어 둔 id만 지운다(`self.scene_ids`).
- 점 하나가 충돌인지 검사하는 서비스는 `/check_state_validity`다(`line_ok`). 충돌이면 접촉한 두 물체 이름이 `res.contacts`에 온다
  — `see2pick_manipulation/see2pick_manipulation/pick_controller.py:303`
- 계획 요청(`move_to`): `MoveGroup` 액션에 관절 목표(`JointConstraint` 4개)와 `plan_only=True`를 보낸다.
  받은 궤적은 `/execute_trajectory`로 실행한다. 계획과 실행을 나눈 이유는 "첫 팔 명령" 시각과 계획 시간을 따로 재기 위해서다
  — `see2pick_manipulation/see2pick_manipulation/pick_controller.py:269`
- MoveIt이 실패하면 대체 경로로 같은 관절 목표를 FollowJointTrajectory로 직접 보낸다(충돌 검사 없음).
  측정 90회(YOLO·색·수정 후 YOLO 30회씩)에서 대체 경로를 쓴 적은 없다(`docs/stage7_report.md`).

---

## 3. 해석적 IK와 4자유도 제약

**무엇**: IK(역기구학)는 "손끝을 이 위치·방향에 두려면 관절을 몇 도로?"를 푸는 것이다. OM-X는 팔 관절이 4개(yaw 1 + 피치 3)라
6자유도(위치 3 + 방향 3)를 다 맞출 수 없다.
- joint1(yaw)은 목표 위치로 정해진다: `j1 = atan2(y, x − 0.012)` (joint1 축이 x 0.012에 있음).
  그래서 **그리퍼가 큐브를 잡는 방향(손가락이 벌어지는 축)도 위치로 정해진다.** 큐브 yaw에 맞춰 돌릴 손목 roll이 없다.
- 손가락이 아래를 보려면 피치 합 `j2 + j3 + j4 = π/2`. 남은 j2, j3은 평면 2링크 문제(코사인 법칙)다.

**내 코드** `see2pick_manipulation/see2pick_manipulation/ik.py`
- `topdown_ik` — `see2pick_manipulation/see2pick_manipulation/ik.py:82`: 팔꿈치 두 해 중 관절 한계 안의 해
- `pitched_ik` — `see2pick_manipulation/see2pick_manipulation/ik.py:35`: 손가락을 수직에서 tilt만큼 바깥으로
  기울인 해. 높고 먼 곳(들기 끝점 z 0.076, r 0.205 m)은 수직 해가 없어 개발 중 `unreachable_ik`가 났다. 이것을 1° 기울여 풀었다.
- `vertical_line` — `see2pick_manipulation/see2pick_manipulation/ik.py:121`: 5 mm 간격 IK 점 = 손끝이
  수직 직선으로 내려가는 궤적. MoveIt 관절 공간 계획은 중간 경로가 직선이라는 보장이 없다. ROBOTIS 설정은
  `position_only_ik: True`라 MoveIt의 Cartesian 경로는 방향을 무시한다. 그래서 직접 만든 점을 MoveIt으로 충돌 검사만 하고 실행한다.
- `fk` — `see2pick_manipulation/see2pick_manipulation/ik.py:110`: 시험에서 IK↔FK 왕복 확인(`test/test_ik.py`).
  MoveIt `/compute_fk`와 위치 오차 0.0000 mm로 일치(`docs/stage6_prep.md` 2절).

**측정과의 연결**: 그리퍼–큐브 yaw 차이가 클수록(45°는 대각선) 잡는 면이 달라진다. 블록 1 시험에서 30°는 2/5, 45°는 5/5였다.

---

## 4. ros2_control 컨트롤러

**무엇**: ros2_control은 하드웨어(여기서는 Gazebo의 `gz_ros2_control/GazeboSimSystem`)와 컨트롤러를 잇는 틀이다.
- 하드웨어 인터페이스: 관절마다 command interface(여기서는 position)와 state interface(position, velocity, effort)를 낸다.
  ROBOTIS `open_manipulator_x_position.ros2_control.xacro`.
- 컨트롤러(ROBOTIS `hardware_controller_manager.yaml`):
  - `joint_state_broadcaster`: 모든 state interface를 `/joint_states`로 발행
  - `arm_controller`(JointTrajectoryController): `/arm_controller/follow_joint_trajectory` 액션으로 시간이 붙은 관절 궤적을 받아 보간하며 따라간다
  - `gripper_controller`(GripperActionController, position): `/gripper_controller/gripper_cmd` 액션으로 목표 위치를 받는다
- MoveIt은 `moveit_controllers.yaml`에 적힌 이 두 액션으로 궤적을 보낸다. 결국 MoveIt도 이 컨트롤러의 클라이언트다.

**내 코드**
- 대체 경로 `_fjt` — `see2pick_manipulation/see2pick_manipulation/pick_controller.py:252`: `JointTrajectoryPoint(positions, time_from_start)`
  여러 개. 시간은 궤적 시작 기준 상대값이다.
- 그리퍼 `grip` — `see2pick_manipulation/see2pick_manipulation/pick_controller.py:343`
- 잡기 물리 시험 `see2pick_manipulation/tools/grasp_test.py`: MoveIt 없이 컨트롤러만 쓴다.

**시뮬레이션에서 배운 것**: Gazebo position 명령은 내부에서 관절 속도 명령으로 바뀐다. 그래서 그리퍼는 목표(−0.010)를 향해 계속 밀고,
손가락 메시가 큐브를 파고든다. physics step 5 ms에서는 큐브가 미끄러져 빠졌고, 1 ms로 줄이자 잡혔다(`docs/stage6_report.md` 1절).

---

## 5. 그리퍼 판정을 /joint_states로 하는 이유

- `GripperCommand` 결과의 `reached_goal`은 다 닫히기 전에 True가 온다(3단계에서 확인). 그래서 "잡았는가"의 근거가 될 수 없다.
- 실제 관절 위치는 `/joint_states`의 `gripper_left_joint`다. 큐브가 손가락 사이에 있으면 닫힘 끝(−0.010)까지 가지 못한다.
  - 블록 1: 30 mm 큐브를 쥐면 −0.0088 ~ −0.0005(큐브 yaw에 따라 다름, 0°에서는 −0.0077 ~ −0.0071), 빈 손은 −0.0100이었다. 임계값 −0.0093으로 둘을 가른다
    (`pick_logic.gripper_holding` — `see2pick_manipulation/see2pick_manipulation/pick_logic.py:43`).
- 한계(7단계에서 드러남): 들고 유지하는 동안 손가락이 큐브를 계속 파고들어 관절값이 −0.0093을 넘어간다.
  실제로는 들고 있는데 "떨어뜨림(dropped)"으로 판정한 경우가 YOLO 30회 중 4회였다. 고친 내용과 전·후 비교는
  `docs/stage7_report.md` 3절에 있다.
- 실제 로봇에서도 같은 생각을 쓴다(전류·위치로 잡힘 판정). 시뮬레이션의 접촉 모델이 다르면 임계값을 다시 재야 한다.

---

## 6. ground truth를 평가에만 쓰는 이유

- Gazebo는 큐브의 실제 자세를 안다(`/cube_truth`, `see2pick_bringup/see2pick_bringup/cube_truth.py`).
  이것을 제어에 쓰면 인식이 틀려도 집기가 성공하므로, "카메라로 보고 집는다"는 시스템을 측정하는 것이 아니게 된다.
- 그래서 역할을 나눴다.
  - pick_controller가 구독하는 것: `/cube_estimates`, `/joint_states`(그리고 sim 시간용 `/clock`)
    — `see2pick_manipulation/see2pick_manipulation/pick_controller.py:99`
  - pick_evaluator만 `/cube_truth`를 구독한다. 실제 자세로 성공(5 cm 들어 2 s 유지)과 위치 오차를 기록한다
    — `see2pick_manipulation/see2pick_manipulation/pick_evaluator.py:54`
  - run_trials의 gz `set_pose_vector`는 회차 사이에 장면을 다시 놓는 실험 준비다. 큐브 위치를 컨트롤러에 넘기지 않는다.
- 확인 방법: `ros2 node info /pick_controller`에 `/cube_truth`가 없다. 코드 검색: `grep -n cube_truth see2pick_manipulation/see2pick_manipulation/pick_controller.py` → 주석 1줄뿐이다.
- 독립 검토(작업 기록(비공개) 6~7단계 절)에서도 이 규칙을 확인했다.
- 컨트롤러 자체 판정(그리퍼 관절)과 실제 판정이 다를 수 있다. 실제로 7단계에서 달랐고, 그래서 성공률은 실제 판정으로 보고한다.
