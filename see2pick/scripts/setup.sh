#!/usr/bin/env bash
# see2pick 개발 환경 설치 스크립트 (Ubuntu 24.04 / WSL2 전용 배포판 ros2-jazzy 기준)
#
# 설치 항목:
#   - ROS 2 Jazzy Desktop      (ros-jazzy-desktop)
#   - Gazebo Harmonic + 브리지  (ros-jazzy-ros-gz)
#   - MoveIt 2                  (ros-jazzy-moveit)
#   - colcon, rosdep 등 개발 도구 (ros-dev-tools)
#
# 멱등성(idempotent): 몇 번을 다시 실행해도 같은 결과로 오류 없이 끝나도록,
# 각 단계는 "이미 되어 있으면 건너뛴다" 형태로 작성했다.
#
# 사용법: bash scripts/setup.sh
#   SEE2PICK_UPGRADE=1 bash scripts/setup.sh  -> 3단계에서 apt-get upgrade -y도 실행(기본은 하지 않음)
set -euo pipefail

log() { printf '\n\033[1;34m[setup]\033[0m %s\n' "$*"; }

ROS_DISTRO_NAME=jazzy
export DEBIAN_FRONTEND=noninteractive

# --- 0. 기본 확인 -----------------------------------------------------------
. /etc/os-release
if [[ "${VERSION_CODENAME}" != "noble" ]]; then
  echo "Ubuntu 24.04(noble)에서만 지원합니다. 현재: ${PRETTY_NAME}" >&2
  exit 1
fi

# --- 1. 로케일(UTF-8) -------------------------------------------------------
# ROS 2 도구는 UTF-8 로케일을 전제로 한다.
log "1/6 로케일 확인"
if ! locale -a 2>/dev/null | grep -qi '^en_US\.utf8$'; then
  sudo apt-get update
  sudo apt-get install -y locales
  sudo locale-gen en_US en_US.UTF-8
fi
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8

# --- 2. ROS 2 apt 저장소 등록 ------------------------------------------------
# 공식 문서 방식: ros2-apt-source 패키지가 저장소 주소와 서명 키를 함께 설치한다.
log "2/6 ROS 2 apt 저장소 등록"
sudo apt-get update
sudo apt-get install -y software-properties-common curl ca-certificates
if ! grep -qs '^Components:.*universe' /etc/apt/sources.list.d/ubuntu.sources; then
  sudo add-apt-repository -y universe
fi
if ! dpkg -s ros2-apt-source >/dev/null 2>&1; then
  ver=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
        | grep -F '"tag_name"' | awk -F'"' '{print $4}')
  tmpdeb=$(mktemp --suffix=.deb)
  curl -fL -o "$tmpdeb" \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.${VERSION_CODENAME}_all.deb"
  sudo apt-get install -y "$tmpdeb"
  rm -f "$tmpdeb"
else
  echo "ros2-apt-source 이미 설치됨 - 건너뜀"
fi

# --- 3. 패키지 설치 ---------------------------------------------------------
# apt-get install은 이미 설치된 패키지에 대해 아무것도 하지 않으므로 그대로 멱등하다.
log "3/6 ROS 2 / Gazebo / MoveIt / 개발 도구 설치"
sudo apt-get update
# 시스템 전체 업그레이드는 기본으로 하지 않는다. 필요할 때만 SEE2PICK_UPGRADE=1.
if [ "${SEE2PICK_UPGRADE:-0}" = "1" ]; then
  sudo apt-get upgrade -y
else
  echo "apt-get upgrade 건너뜀 (실행하려면 SEE2PICK_UPGRADE=1)"
fi
sudo apt-get install -y \
  ros-${ROS_DISTRO_NAME}-desktop \
  ros-${ROS_DISTRO_NAME}-ros-gz \
  ros-${ROS_DISTRO_NAME}-moveit \
  ros-dev-tools \
  python3-colcon-common-extensions \
  python3-rosdep

# --- 3b. 4~5단계(인식) 추가 패키지 ------------------------------------------
# vision_msgs(검출 메시지), ros_gz_image(이미지 브리지 대안), OpenCV/matplotlib(검출·그림), venv(YOLO용).
# 2026-12-19 `apt-get install -s` 결과: 신규 4개(python3-venv 관련), 업그레이드 0개.
log "3b/6 인식 단계 패키지 설치"
sudo apt-get install -y \
  ros-${ROS_DISTRO_NAME}-vision-msgs \
  ros-${ROS_DISTRO_NAME}-ros-gz-image \
  python3-opencv \
  python3-matplotlib \
  python3-pytest \
  python3-venv \
  ros-${ROS_DISTRO_NAME}-depth-image-proc \
  libeigen3-dev

# --- 4. rosdep 초기화 -------------------------------------------------------
# rosdep init은 두 번째 실행 시 "이미 존재" 오류를 내므로 파일 유무로 건너뛴다.
log "4/6 rosdep 초기화"
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
else
  echo "rosdep 이미 초기화됨 - 건너뜀"
fi
rosdep update --rosdistro "${ROS_DISTRO_NAME}"

# --- 5. 셸 환경 설정 (~/.bashrc) ---------------------------------------------
# 같은 줄이 이미 있으면 추가하지 않는다.
log "5/6 ~/.bashrc 설정"
add_line() { grep -qxF "$1" ~/.bashrc || echo "$1" >> ~/.bashrc; }
add_line "source /opt/ros/${ROS_DISTRO_NAME}/setup.bash"
add_line "[ -f ~/see2pick_ws/install/setup.bash ] && source ~/see2pick_ws/install/setup.bash"
add_line "source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash"

# --- 6. 정리 ----------------------------------------------------------------
log "6/6 apt 캐시 정리"
sudo apt-get clean

log "완료. 새 터미널을 열거나 'source ~/.bashrc' 후 사용하세요."
