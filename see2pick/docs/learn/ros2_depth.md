# ROS 2 심화: C++·lifecycle·composition, 카메라 캘리브레이션, ros2_control (학습 문서)

2026-12-23에 돌린 ROS 2 심화 실험을 개념별로 정리한 문서다. **모든 수치는 시뮬레이션(Gazebo Harmonic) 또는 mock 하드웨어 기준이다.**
실제 로봇·실제 카메라·실제 모터로 잰 값은 하나도 없다. 수치 원본은 `docs/data/ros2depth/block{1,2,3}/` (비공개)이다.

개념마다 네 칸으로 적는다: **무엇 / 왜 실로봇에서 중요한가 / 우리 코드 어디 / 직접 돌려 볼 명령**.
직접 해 보기 5가지는 맨 끝에 있다.

준비(모든 명령 공통):
```bash
source /opt/ros/jazzy/setup.bash && source ~/see2pick_ws/install/setup.bash
```

---

## 1. rclcpp로 같은 노드 다시 쓰기 (Python → C++)

- **무엇**: Python localizer(검출 2D bbox + camera_info + TF → 바닥 평면 z = 0.015 m와 광선의 교점 = 큐브 3D 위치)를 같은 토픽·파라미터·출력으로 C++에 다시 구현했다.
  - 계산 부분(`localizer_core`)은 ROS와 떼어 순수 함수로 두었다. gtest로 Python 결과와 비교할 수 있게 하려는 것이다.
- **왜 실로봇에서 중요한가**: 실로봇은 카메라 30–90 Hz, 제어 100 Hz–1 kHz로 돈다. Python 콜백은 GIL·인터프리터 오버헤드 때문에 지연 꼬리(p95)가 길다.
  - 같은 결과를 내는지(등가성) 먼저 증명해야 바꿔 끼울 수 있다. 숫자가 다르면 "빨라졌다"는 의미가 없다.
- **우리 코드 어디**:
  - 계산: `see2pick_cpp/src/localizer_core.cpp`. `pixel_to_ray`, `ray_plane_z`, `localize`(클래스별 최고 점수 하나).
  - 노드: `see2pick_cpp/src/localizer_node.cpp`.
  - 원래 Python: `see2pick_perception/see2pick_perception/localizer.py`.
- **결과**(시뮬레이션 bag 재생):
  - 790개 메시지, 추정 1,980쌍에서 |xyz 차| 최대 3.9e-17 m. 1,793쌍은 비트까지 같았다.
  - gtest `MatchesPythonGolden`(허용 1e-6 m): 최대 1.0e-16 m.
  - 처리 시간(콜백 시작 → 발행 끝, N = 3000): Python 중앙값 996 µs(p95 1,713), C++ 168 µs(p95 306).
- **직접 돌려 볼 명령**:
  ```bash
  colcon test --packages-select see2pick_cpp --event-handlers console_direct+
  ros2 launch see2pick_bringup demo.launch.py localizer:=cpp      # 집기 데모를 C++ localizer로
  ```

## 2. Lifecycle(관리형) 노드

- **무엇**: 노드가 상태 기계를 가진다. 상태와 전이는 아래와 같다.
  ```
                 configure            activate
  [unconfigured] ────────▶ [inactive] ────────▶ [active]
        ▲   ◀──────── cleanup   │  ◀──────── deactivate
        │                       │
        └──── shutdown ─────────┴──────────── shutdown ──▶ [finalized]
   (on_error → unconfigured 또는 finalized)
  ```
  - configure에서 자원(파라미터, TF 버퍼, camera_info 구독, 퍼블리셔)을 만든다. 우리 노드는 처리할 입력(`/detections`) 구독만 activate에서 만든다.
  - activate에서 발행을 켠다. `LifecyclePublisher`는 inactive일 때 publish해도 나가지 않는다.
  - deactivate에서 다시 멈추고, cleanup에서 자원을 놓는다.
- **왜 실로봇에서 중요한가**: 실로봇은 켜는 순서가 중요하다(카메라 → 위치 추정 → 제어). "준비는 됐지만 아직 명령을 내지 않는" 상태가 필요하다.
  - 고장이 나면 노드를 죽이지 않고 deactivate → cleanup → configure로 다시 올릴 수 있다.
  - Nav2·ros2_control 하드웨어 컴포넌트가 이 모델을 쓴다. 8절의 MockOmxSystem도 같은 on_configure/on_activate를 가진다.
- **우리 코드 어디**: `see2pick_cpp/src/localizer_node.cpp`.
  - `on_configure`(61행), `on_activate`(80행, 퍼블리셔 활성 + `/detections` 구독 생성), `on_deactivate`(93행, 구독 해제), `on_cleanup`(123행), `on_shutdown`(130행).
  - `autostart` 파라미터를 켜면 시작하자마자 configure → activate한다(launch에서 편하게 쓰려고).
- **결과**: `docs/data/ros2depth/block1/lifecycle_demo_standalone.txt`에 실제 명령과 출력이 있다.
  - 상태별 3 s 동안 `/cube_estimates` 수: unconfigured 0, inactive 0, active 31, 다시 inactive 0.
  - 컨테이너 안에서도 같은 양상이었다(0, 0, 28, 0; `lifecycle_demo_container.txt`). active 수 차이는 재생 bag의 3 s 창 위치 차이다.
- **직접 돌려 볼 명령**:
  ```bash
  ros2 launch see2pick_cpp localizer_cpp.launch.py autostart:=false
  ros2 lifecycle get /localizer_cpp            # unconfigured [1]
  ros2 lifecycle set /localizer_cpp configure  # → inactive
  ros2 lifecycle set /localizer_cpp activate   # → active
  ros2 lifecycle list /localizer_cpp           # 지금 가능한 전이
  ```

## 3. Composition(컴포넌트)과 intra-process 통신

- **무엇**: 노드를 실행 파일이 아니라 공유 라이브러리(컴포넌트)로 만든다. 그러면 `component_container` 프로세스 하나에 여러 노드를 올릴 수 있다.
  - 같은 프로세스 안이면 `use_intra_process_comms: true`로 메시지를 DDS(직렬화 → 소켓 → 역직렬화) 대신 포인터로 넘긴다.
  - `std::unique_ptr`로 publish하면 복사도 없다.
- **왜 실로봇에서 중요한가**: 카메라 이미지(수 MB)나 점구름을 노드 사이에 넘길 때, 직렬화·복사가 지연과 CPU의 큰 부분이다.
  - 한 프로세스에 묶으면 지연이 줄고 예측 가능해진다. 대가는 한 노드가 죽으면 같은 컨테이너가 다 죽는다는 점이다.
- **우리 코드 어디**:
  - 등록: `see2pick_cpp/src/localizer_node.cpp:268` `RCLCPP_COMPONENTS_REGISTER_NODE`.
  - unique_ptr 발행: 같은 파일 198, 250행.
  - 측정용 상대 노드: `see2pick_cpp/src/latency_driver.cpp`.
  - launch: `see2pick_cpp/launch/localizer_cpp.launch.py`(mode standalone|container, intra true|false).
- **결과**(왕복 지연 = 검출 발행 → 추정 수신, 한 번에 하나만 보냄, monotonic, 조건마다 N = 1000 × 3회):

  | 조건 | 중앙값 µs | p95 µs |
  |---|---|---|
  | Python 단독 프로세스 | 3,076 | 4,512 |
  | C++ 단독 프로세스 | 1,725 | 2,906 |
  | C++ 컨테이너, intra off | 801 | 1,744 |
  | C++ 컨테이너, intra on | 581 | 1,110 |

  - 같은 컨테이너여도 intra off면 rclcpp가 DDS(rmw) 경로로 보낸다. 직렬화·역직렬화는 그대로 하고, 전송은 DDS 구현의 같은 프로세스 최적화(Fast DDS intraprocess delivery)를 탈 수 있다.
  - 그래서 1,725 → 801 µs는 "프로세스를 합친 효과"(실행기·스케줄링·프로세스 간 전송), 801 → 581 µs가 "intra-process 효과"(직렬화 생략)로 나눠 읽는다.
  - intra-process 조건: 같은 프로세스·같은 Context, 양쪽 노드 모두 `use_intra_process_comms`, QoS는 volatile + keep_last. 복사 없음은 구독자가 하나이고 unique_ptr로 발행할 때다(구독자가 여럿이면 복사가 생긴다).
  - 원본: `docs/data/ros2depth/block1/latency_summary.txt`.
- **직접 돌려 볼 명령**:
  ```bash
  ros2 launch see2pick_cpp latency.launch.py impl:=cpp mode:=container intra:=true n:=1000
  ros2 component list        # 컨테이너 안 노드 목록
  ```

## 4. QoS (짧게)

- **무엇**: 구독·발행마다 신뢰성(reliable / best_effort), 보관 깊이(depth), 내구성(volatile / transient_local)을 정한다. 구독 쪽이 발행 쪽보다 강한 것을 요구하면(예: 구독 reliable ↔ 발행 best_effort, 구독 transient_local ↔ 발행 volatile) 연결되지 않는다. depth는 호환성과 무관하다.
- **왜 실로봇에서 중요한가**: 카메라는 오래된 프레임보다 최신 프레임이 중요하다(best_effort, depth 1–5가 흔함).
  - TF static·robot_description은 늦게 온 구독자도 받아야 한다(transient_local).
  - 무선 링크에서는 reliable 재전송이 지연을 키운다.
- **우리 코드 어디**: `lens_sim`의 `/camera/image`는 reliable depth 10이다(image_proc rectify와 검출기가 기본 QoS로 받게). TF static은 transient_local(tf2_ros 기본).

## 5. 카메라 내부 파라미터(intrinsic) 캘리브레이션

- **무엇**: 핀홀 모델 K = [[fx, 0, cx], [0, fy, cy], [0, 0, 1]]과 렌즈 왜곡 D를 찾는다.
  - D는 plumb_bob: 방사 k1, k2, k3와 접선 p1, p2.
  - 크기를 아는 체커보드를 여러 자세로 찍고, 코너의 이미지 위치와 3D 위치의 관계에서 최소제곱으로 푼다.
  - 품질은 재투영 오차(RMS px)로 본다.
- **왜 실로봇에서 중요한가**: 실제 렌즈는 가장자리에서 수십 px 휠 수 있다. 이 실험의 시뮬레이션 렌즈 모델(realistic)에서는 최대 41.5 px였다.
  - 왜곡을 무시하면 이미지 가장자리 물체의 3D 위치가 cm 단위로 틀린다. 드라이버가 주는 camera_info는 보통 공칭값이거나 D = 0이다.
- **우리 코드 어디**:
  - 렌즈 왜곡·노이즈를 흉내 낸 시뮬레이션 카메라: `see2pick_perception/see2pick_perception/lens_sim.py`.
    - Gazebo ogre2는 SDF `<distortion>`을 무시해서, 이 노드가 넓은 화각 원본에 OpenCV 왜곡과 노이즈를 입힌다.
  - 체커보드 이동·촬영: `see2pick_perception/tools/calib_capture.py`(gz `set_pose` 서비스).
  - 풀이: `see2pick_perception/tools/calib_solve.py`. ROS `camera_calibration`의 `MonoCalibrator`를 헤드리스로 호출하고 OpenCV `calibrateCamera`도 돌린다.
- **결과**(시뮬레이션, 25장):
  - 정답 fx = fy = 554.25, cx 319.5, cy 239.5, D (−0.20, 0.08, 0.002, −0.001, 0).
  - ROS 결과 K 554.08 / 553.75 / 319.45 / 239.13, D −0.2024 / 0.0969 / 0.0018 / −0.0011 / −0.0303.
  - OpenCV RMS 0.114 px.
  - 왜곡장 오차(정답 모델 대비, 640×480 격자): ROS 중앙값 0.41 px, 최대 1.63. 보정 안 하면 중앙값 7.3, 최대 41.5.
- **배운 것 두 가지**:
  1. **화소 중심 규약**: Gazebo camera_info는 cx = W/2 = 320인데, OpenCV 규약(화소 (0,0)의 중심 = 0)에서 같은 광학 중심은 319.5다.
     - 이 0.5 px가 체커보드 투영에서 평균 0.5 px 어긋남으로 보였다. 바닥에서는 0.5 × 0.585 m / 554.25 ≈ 0.53 mm다.
  2. **cornerSubPix 창 크기**: 반경 5 px로는 fx가 550.27(−4 px)로 틀렸다. camera_calibration 규칙(코너 간격의 절반)으로는 554.01이었다. 코너 검출 정밀도가 결과를 지배한다.
- **직접 돌려 볼 명령**: 직접 해 보기 3번.

## 6. 외부 파라미터(extrinsic)와 solvePnP

- **무엇**: 카메라가 world(또는 로봇 base)에 대해 어디 있고 어떻게 기울었는지(회전 R, 이동 t)다.
  - solvePnP는 알려진 3D 점(체커보드 코너의 world 좌표)과 그 이미지 위치, K·D로 카메라 자세를 푼다.
  - 실로봇에서는 hand–eye 캘리브레이션(로봇이 보드를 들거나 손목 카메라)으로 확장한다.
- **왜 실로봇에서 중요한가**: 집기 위치 = 카메라 자세 × 광선이다. 카메라 자세 1°는 0.6 m 거리에서 바닥 약 10 mm다.
  - 내부 파라미터가 틀리면 PnP도 같이 틀린다.
- **우리 코드 어디**: `see2pick_perception/tools/calib_solve.py`의 solvePnP 부분(214행 근처).
- **결과**(25자세, 정답 자세 대비):
  - 값은 25자세의 중앙값이다(`calib_real_stdout.txt`).
  - 캘리브레이션 K·D(OpenCV 결과) 사용: 0.42 mm / 0.048°(최대 0.94 mm / 0.150°).
  - 공칭 K + D = 0 가정: 28.0 mm / 3.41°(최대 50.7 mm / 4.92°). 왜곡을 무시하면 가장자리 코너가 안쪽으로 몰려, PnP가 보드를 더 멀리 있다고 푼다.

## 7. 보정(rectify)과 위치 추정 오차가 집기에 미치는 영향

- **무엇**: `image_proc` rectify는 camera_info의 D·K·R·P로 왜곡을 펴서 `image_rect`를 낸다.
  - 펴진 이미지의 내부 행렬은 K가 아니라 P의 왼쪽 3×3이다. 그래서 localizer에 `use_projection_matrix`를 더했다.
- **왜 실로봇에서 중요한가**: 검출기(YOLO·색)는 펴진 이미지를 가정하는 경우가 많다. 펴진 이미지에 K를 쓰면 틀린다(이번 데이터에서 P의 fx는 517.4, K는 554.1).
- **결과**(seed 2800–2829, 큐브 90개, 시뮬레이션):

  | 조건 | 평균 mm | p95 | 최대 |
  |---|---|---|---|
  | (i) 이상적 카메라 + 공칭 파라미터 | 0.80 | 1.15 | 2.24 |
  | (ii) realistic + 공칭 파라미터 가정 | 0.93 | 2.17 | 3.51 |
  | (iii) realistic + 캘리브레이션 + rectify | 1.74 | 2.39 | 2.63 |

  - (ii)는 가장자리에서 나빠진다(이미지 중심에서 먼 1/3 평균 1.53 mm, 나머지 0.63 mm).
  - (iii)은 퍼짐(1차 보정 뒤 잔차 RMS 0.49 mm, (ii) 0.92)이 가장 작다. 그러나 평균 치우침이 (−1.45, −0.66) mm로 크다.
    - 원인 분해: 치우침 벡터·잔차는 `docs/data/ros2depth/block2/loc_bias.py` 출력이다. 아래 성분 나누기(+0.53 mm, 약 −0.94/−0.55 mm)는 그 값과 카메라 기하에서 손으로 뺀 추정이다(따로 재지 않음). localizer가 bbox 중심을 큐브 중심으로 쓰는 모델 치우침(약 −0.9, −0.55 mm)이 있었다.
    - (i)·(ii)는 공칭 cx 320의 +0.53 mm 오차가 그것을 우연히 일부 상쇄하고 있었다. 캘리브레이션이 상쇄를 없애 모델 치우침이 드러났다.
  - 집기 20회씩(seed 4000–4019): (ii) 실제 판정 20/20, (iii) 20/20. mm 수준 오차는 이 집게(열림 ±19 mm)·장면에서 성공을 가르지 않았다.

## 8. ros2_control: controller_manager, 하드웨어 인터페이스, read/write 루프

- **무엇**: ros2_control은 "컨트롤러"(JTC 같은 알고리즘)와 "하드웨어 인터페이스"(드라이버)를 공유 메모리 인터페이스로 잇는 틀이다.
  - 하드웨어는 `SystemInterface` 플러그인으로 만들고 URDF `<ros2_control>` 태그로 고른다.
  - 같은 컨트롤러·MoveIt 설정이 Gazebo(`gz_ros2_control`), mock, 실제 모터(`dynamixel_hardware_interface`)에서 그대로 돈다.
  - controller_manager는 한 스레드에서 고정 주기로 아래 루프를 돈다.
  ```
   ┌──────────── controller_manager 한 주기 (update_rate, 예 100 Hz = 10 ms) ────────────┐
   │                                                                                     │
   │  hardware.read()   ── 모터/엔코더 → state interface (joint*/position, velocity)       │
   │        │                                                                            │
   │        ▼                                                                            │
   │  controller.update() ── JTC: 궤적 보간 → command interface (joint*/position)         │
   │   (joint_state_broadcaster는 state를 /joint_states로 발행)                           │
   │        │                                                                            │
   │        ▼                                                                            │
   │  hardware.write()  ── command interface → 모터 명령 (여기서는 가상 모터 대기열)        │
   │                                                                                     │
   └──────────── 다음 주기까지 sleep_until (절대 시각) ──────────────────────────────────┘
   MoveIt move_group ──FollowJointTrajectory 액션──▶ arm_controller(JTC)
  ```
  - 하드웨어 컴포넌트도 lifecycle을 가진다: on_init → on_configure → on_activate → (read/write 반복) → on_deactivate.
- **왜 실로봇에서 중요한가**: 실제 모터에는 통신 지연(버스·USB), 응답 시정수(내부 PID), 위치 한계, 엔코더 분해능이 있다.
  - 제어 주기가 흔들리면(지터) 궤적 추종이 나빠진다.
  - mock으로 이 효과를 먼저 재 보면, 실제 모터에서 허용 오차·주기·속도 배율을 어떻게 잡을지 감이 생긴다.
- **우리 코드 어디**:
  - 플러그인: `see2pick_hw/src/mock_omx_system.cpp`(`VirtualMotor`가 지연·클리핑·1차 지연·양자화), 등록 `see2pick_hw/mock_omx_system.xml`.
  - URDF: `see2pick_hw/urdf/omx_mock_hw.urdf.xacro`. ROBOTIS 팔 매크로만 include하고 ros2_control 태그는 우리 것이다.
  - launch: `see2pick_hw/launch/mock_hw.launch.py`. 컨트롤러 설정: `see2pick_hw/config/mock_controllers.yaml`.
  - 시험: `see2pick_hw/test/test_mock_omx_system.cpp`. ResourceManager로 실제 로드하고 read/write를 손으로 돌린다.
  - 측정: `see2pick_hw/scripts/hw_trials.py`, `jitter_stats.py`, `docs/data/ros2depth/block3/run_grid.sh`, `run_jitter.sh`.
- **결과**(mock 하드웨어; 100 Hz, MoveIt 배율 0.5, 자세 5개 왕복 = 움직이는 동작 8개):
  - 지연 0 / 2 / 5주기(τ 0): 추종 최대 오차 중앙값 0.001 / 0.037 / 0.092 rad. 모두 MoveIt 성공이고, 끝 오차는 같다(궤적 끝에서 속도 0).
  - JTC 목표 판정: 궤적 끝에서 관절마다 |오차| < goal(0.02 rad)이고 속도 < `stopped_velocity_tolerance`(0.05)여야 하며, 끝난 뒤 goal_time(0.5 s) 안에 들어와야 한다.
  - 시정수 τ 0.05 / 0.2 / 0.5 s(지연 0): 추종 오차 0.081 / 0.296 / 0.536 rad, 끝 오차 0.003 / 0.014 / 0.128 rad.
  - τ 0.5에서는 지연과 상관없이 움직인 8동작 모두 실패했다. JTC가 궤적 끝 0.5 s 뒤에도 0.02 rad 안에 못 들어와 `GOAL_TOLERANCE_VIOLATED`로 중단했고, MoveIt은 CONTROL_FAILED였다.
  - 제어 주기 지터(WSL2, RT 아님): 평균 주기는 정확하다. |주기 − 목표| p99는 100 Hz 252 µs, 1 kHz 51 µs였고, 최대는 0.3–2.7 ms였다.
  - 원본: `docs/data/ros2depth/block3/grid_summary.txt`, `jitter.csv`.
- **직접 돌려 볼 명령**: 직접 해 보기 4·5번.

## 9. 실제 모터로 가면 무엇이 바뀌나

- 컨트롤러·MoveIt 쪽은 그대로 두고 하드웨어 쪽이 바뀐다. URDF `<plugin>`이 `dynamixel_hardware_interface/DynamixelHardware`가 되고, ROBOTIS 설정에는 그 외에 effort 상태 인터페이스, 모터별 gpio 파라미터(ID, PID 게인, Profile), 포트·통신 속도가 이미 있다.
  - ROBOTIS xacro에는 `use_mock_hardware`로 `mock_components/GenericSystem`을 쓰는 경로도 이미 있다. 그것은 명령을 그대로 상태로 돌려주는 mock이고, 우리 MockOmxSystem은 지연·응답·양자화를 더한 것이다.
  - see2pick mock 설정에 넣은 JTC goal 허용 오차는 ROBOTIS yaml에 없다. 실제 모터에 쓸 때는 따로 정해야 한다.
- read/write가 실제 통신이 된다. 1 Mbps 버스에서 모터 5개 sync read/write에 수 ms가 들 수 있다. 그것이 곧 "지연 n주기"이고, update_rate 상한을 정한다.
- 시정수는 모터 내부 PID 게인·Profile Velocity/Acceleration(ROBOTIS xacro의 gpio param)으로 정해진다. 그래서 JTC goal 허용 오차와 goal_time을 실제 응답에 맞춰 잡아야 한다.
- 안전: on_activate에서 명령을 현재 위치로 맞추는 것(우리 mock도 한다)은 켜는 순간 튀는 것을 막는다. 실제 드라이버는 토크 켜기·끄기, 오류 상태 처리(read/write가 `return_type::ERROR`를 내면 on_error를 거쳐 UNCONFIGURED 또는 FINALIZED로 간다)가 더 있다.
- 실시간성: PREEMPT_RT 커널, SCHED_FIFO 권한, CPU 격리. 이번 측정은 RT 없이 WSL2였다.
- 이번에 하지 않은 것: 실제 모터, 토크·전류 인터페이스, 하드웨어 오류 주입, 비동기(async) 하드웨어 컴포넌트.

---

## 직접 해 보기 5가지

모두 2026-12-23 노트북에서 돌려 확인한 명령이다. 출력 예시는 그때 값이다(시뮬레이션·mock).

### 1. C++ localizer lifecycle 손으로 돌리기
```bash
ros2 launch see2pick_cpp localizer_cpp.launch.py autostart:=false &
ros2 lifecycle nodes                          # /localizer_cpp
ros2 lifecycle get /localizer_cpp             # unconfigured [1]
ros2 lifecycle set /localizer_cpp configure   # Transitioning successful
ros2 lifecycle set /localizer_cpp activate
ros2 lifecycle get /localizer_cpp             # active [3]
ros2 lifecycle set /localizer_cpp deactivate
```
- 예상: 각 전이마다 노드 로그에 `on_configure: ...`, `on_activate: 퍼블리셔 활성, /detections 구독 시작`이 나온다.
- 해 볼 것: inactive 상태에서 `ros2 topic hz /cube_estimates`를 켜 두고 검출을 흘려 보낸다(데모나 bag 재생). 발행이 없다가 activate 순간 시작된다.
- 전체 기록 예: `docs/data/ros2depth/block1/lifecycle_demo_standalone.txt`.

### 2. 컨테이너와 intra-process 지연 재기
```bash
ros2 launch see2pick_cpp latency.launch.py impl:=cpp mode:=standalone n:=1000 label:=sa
ros2 launch see2pick_cpp latency.launch.py impl:=cpp mode:=container intra:=false n:=1000 label:=c0
ros2 launch see2pick_cpp latency.launch.py impl:=cpp mode:=container intra:=true n:=1000 label:=c1
```
- 예상: 끝에 `RESULT label=... median_us ... p95_us ...`. 노트북 값은 중앙값 약 1,700 / 800 / 600 µs였다.
- 해 볼 것: `impl:=py`로 Python localizer와 비교한다(약 3,100 µs). 컨테이너가 떠 있을 때 `ros2 component list`.

### 3. 렌즈 왜곡 시뮬레이션 카메라와 캘리브레이션
```bash
# 촬영: Gazebo headless(realistic 카메라 + 체커보드)를 띄우고 체커보드를 30자세로 옮기며 저장, 끝나면 Gazebo를 끈다
bash ~/see2pick_ws/src/see2pick/docs/data/ros2depth/block2/capture.sh /tmp/cap realistic 30 0
# 풀기: ROS camera_calibration(헤드리스) + OpenCV, 정답 왜곡과 비교
python3 ~/see2pick_ws/src/see2pick/see2pick_perception/tools/calib_solve.py --dir /tmp/cap --out /tmp/calib.json \
  --truth-D=-0.20,0.08,0.002,-0.001,0
```
- 예상: 첫 줄 `검출 25/30  OpenCV RMS 0.114 px`, 그 아래 K·D 비교, 왜곡장 오차, PnP 오차. 공칭값 가정 PnP 오차는 수십 mm다.
- 해 볼 것: `--subpix-win 5`로 다시 풀어 fx가 얼마나 틀어지는지 본다(노트북 550.27).
  - `capture.sh`의 두 번째 인자를 `ideal`로 찍어 풀면 화소 중심 0.5 px 규약 차이가 보인다.
- 노트북 결과: `docs/data/ros2depth/block2/calib_real_stdout.txt`.

### 4. mock 하드웨어로 MoveIt 돌리고 인터페이스 보기
```bash
ros2 launch see2pick_hw mock_hw.launch.py delay_cycles:=5 time_constant:=0.05 &
ros2 control list_hardware_components      # MockOmxSystem, plugin see2pick_hw/MockOmxSystem, active, 100 Hz
ros2 control list_hardware_interfaces      # joint1..4, gripper_left_joint: position [claimed], position·velocity state
ros2 control list_controllers              # joint_state_broadcaster, arm_controller, gripper_controller active
python3 ~/see2pick_ws/src/see2pick/see2pick_hw/scripts/hw_trials.py --label try --out /tmp/try.csv
```
- 예상: `[try] P1->P2 code 1 wall 1.5x s track max 0.1xx end 0.00xx`가 8줄 더 나온다.
- 해 볼 것: `time_constant:=0.5`로 다시 띄우면 `code -4`가 나오고, launch 터미널에 `GOAL_TOLERANCE_VIOLATED`가 보인다.
  - `see2pick_hw/config/mock_controllers.yaml`의 `goal_time`을 2.0으로 늘리면 어떻게 되는지 본다(symlink 설치라 다시 빌드할 필요 없음).

### 5. 제어 주기를 바꿔 지터 보기
```bash
ros2 launch see2pick_hw mock_hw.launch.py moveit:=false update_rate:=1000 timing_csv:=/tmp/t1000.csv
# 30 s 뒤 Ctrl+C (on_deactivate가 CSV를 쓴다: "타이밍 저장: /tmp/t1000.csv")
python3 ~/see2pick_ws/src/see2pick/see2pick_hw/scripts/jitter_stats.py /tmp/t1000.csv 1000
```
- 예상 한 줄: `1000,2xxxx,1.0000,1x.x,3.x,5x.x,...`(평균 주기 1.0000 ms, p99 편차 수십 µs).
- 해 볼 것: 다른 터미널에서 CPU 부하(`stress-ng --cpu 16`, 설치 필요)를 주고 다시 잰다. 꼬리(최대)가 어떻게 바뀌는지 본다.
