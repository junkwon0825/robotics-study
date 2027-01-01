#!/bin/bash
# CI 본체(ros:jazzy 컨테이너 안에서 실행). GitHub Actions와 로컬 docker에서 같은 스크립트를 쓴다.
#   docker run --rm -v "$PWD":/ws/src/see2pick -w /ws ros:jazzy bash /ws/src/see2pick/scripts/ci.sh
# 하는 것: 필요한 apt 패키지만 설치 → see2pick 패키지 colcon build →
#   colcon test(단위 시험 + launch_testing 액션 서버 시험(use_moveit False, Gazebo 없음) + flake8·pep257)
# 하지 않는 것: Gazebo·MoveIt 집기 시험(시간·GPU 문제로 CI 밖, docs/reproducibility.md)
set -eo pipefail
SRC=${SEE2PICK_SRC:-/ws/src/see2pick}
WS=$(dirname "$(dirname "$SRC")")
t0=$(date +%s)
export DEBIAN_FRONTEND=noninteractive
apt-get update
apt-get install -y --no-install-recommends \
  ros-jazzy-vision-msgs ros-jazzy-moveit-msgs ros-jazzy-control-msgs \
  ros-jazzy-launch-testing-ros ros-jazzy-ament-cmake-pytest \
  ros-jazzy-ament-flake8 ros-jazzy-ament-pep257 ros-jazzy-ament-copyright \
  ros-jazzy-xacro ros-jazzy-tf2-ros \
  ros-jazzy-rclcpp-lifecycle ros-jazzy-rclcpp-components ros-jazzy-ament-cmake-gtest libeigen3-dev \
  ros-jazzy-hardware-interface ros-jazzy-pluginlib ros-jazzy-ros2-control-test-assets \
  python3-opencv python3-pytest python3-colcon-common-extensions
t1=$(date +%s)
source /opt/ros/jazzy/setup.bash
cd "$WS"
# Gazebo·MoveIt·ROBOTIS가 필요한 실행 의존성은 빌드·시험에 쓰지 않으므로 설치하지 않는다.
colcon build --packages-select see2pick_interfaces see2pick_manipulation see2pick_perception \
  see2pick_control see2pick_bringup see2pick_basics see2pick_cpp see2pick_hw --event-handlers console_cohesion+
t2=$(date +%s)
source install/setup.bash
colcon test --packages-select see2pick_interfaces see2pick_manipulation see2pick_perception \
  see2pick_control see2pick_bringup see2pick_basics see2pick_cpp see2pick_hw --event-handlers console_direct+ \
  --return-code-on-test-failure
colcon test-result --verbose
t3=$(date +%s)
echo "CI 시간 [s]: apt $((t1 - t0)), build $((t2 - t1)), test $((t3 - t2)), 합계 $((t3 - t0))"
