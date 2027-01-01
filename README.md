# 로봇 공부 (robotics-study)

ROS 2와 로봇 팔 조작을 처음 공부하며 만든 시뮬레이션 프로젝트 두 개를 모았다. 실제 로봇에서는 돌려 보지 않았다.

| 폴더 | 무엇을 배웠나 | 도구 | 결과 (시뮬레이션) |
|---|---|---|---|
| [`see2pick/`](see2pick/README.md) | ROS 2 기초부터 카메라로 큐브를 찾아 집기까지 | ROS 2 Jazzy, Gazebo Harmonic, MoveIt 2, YOLO11n | 집기 성공 YOLO 87/90, 색 검출 88/90 |
| [`peg_in_hole/`](peg_in_hole/README.md) | 시연 데이터로 로봇 팔을 학습시켜 막대를 구멍에 넣기 (ROS 2는 쓰지 않음) | MuJoCo, LeRobot ACT | 학습 분포 38/50, 배치 영역 1.2배 21/50 |

## see2pick

![Gazebo와 RViz에서 큐브를 집는 장면](see2pick/docs/media/stage7_demo_frame_t30s.png)

- 집기 성공률은 seed 30개를 3번 반복해 시뮬레이터의 실제 자세로 판정했다. 카메라는 노이즈와 왜곡이 없는 이상적 조건이다. [측정 보고서](see2pick/docs/day34_repeat_report.md)
- 모방학습(ACT) 시험은 성공 1/20으로 실패했다. [원인 분석](see2pick/docs/policy_report.md)
- C++ 노드, lifecycle, 카메라 캘리브레이션, ros2_control 정리: [ROS 2 심화](see2pick/docs/learn/ros2_depth.md)
- RGB-D 카메라, point cloud 위치 추정, hand-eye 캘리브레이션, 큐브 회전 추정: [3D 비전 결과](see2pick/docs/3d_vision/PROGRESS.md)
- C++ point cloud 과제(`see2pick_cloud_cpp`)는 아직 뼈대만 있어서 시험 13개 중 12개가 실패한다. 직접 채울 연습용이다.

ROS 2 작업 공간에 연결하려면 링크를 건다. 문서와 스크립트가 `~/see2pick_ws/src/see2pick` 경로를 쓴다.

```bash
git clone https://github.com/junkwon0825/robotics-study.git ~/robotics-study
mkdir -p ~/see2pick_ws/src
ln -s ~/robotics-study/see2pick ~/see2pick_ws/src/see2pick
```

## peg_in_hole

![막대를 구멍에 넣는 장면](peg_in_hole/docs/figures/frame_01_id_100000_success_t6s.png)

- 실패 41건 중 37건은 구멍 위 정렬 오차였다. [결과 리포트](peg_in_hole/docs/REPORT.md)
- 학습 곡선과 실패 장면: [`peg_in_hole/docs/figures/`](peg_in_hole/docs/figures)

![시험 결과 분포](peg_in_hole/docs/figures/test_outcomes.png)
