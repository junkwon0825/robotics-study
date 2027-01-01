# see2pick 재현 환경: ROS 2 Jazzy + Gazebo Harmonic + MoveIt 2 + OpenMANIPULATOR-X(ROBOTIS, 커밋 고정) + see2pick
#
# 빌드 (저장소 루트에서):  docker build -f docker/Dockerfile -t see2pick:latest .
# 실행·집기 시험: docs/reproducibility.md
#
# PyTorch는 CPU 빌드를 쓴다(이유: docs/reproducibility.md 1절).
#   - GPU 없는 PC·CI에서도 같은 이미지가 돌아야 한다.
#   - WSL2 Docker에서 GPU를 쓰려면 nvidia-container-toolkit 설정이 따로 필요하다.
#   - CUDA wheel은 수 GB라 이미지가 커진다.
# YOLO 가중치는 이미지에 넣지 않는다. see2pick_data 볼륨의 runs/yolo_cubes/weights/best.pt를 쓴다.
FROM ros:jazzy

ARG ROBOTIS_COMMIT=17efe42
ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=jazzy \
    SEE2PICK_WS=/ws

# 1) apt: Gazebo 브리지, MoveIt, 인식·그림 도구, 캘리브레이션·rectify(ROS 2 심화 블록 2), 빌드 도구. (apt-get upgrade는 하지 않는다)
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz ros-jazzy-moveit ros-jazzy-vision-msgs ros-jazzy-ros-gz-image \
      ros-jazzy-rosbag2-storage-mcap ros-jazzy-image-proc ros-jazzy-camera-calibration \
      ros-jazzy-depth-image-proc libeigen3-dev \
      python3-opencv python3-matplotlib python3-pytest python3-venv python3-pip \
      python3-colcon-common-extensions git curl ca-certificates mesa-utils \
    && rm -rf /var/lib/apt/lists/*

# 2) ROBOTIS open_manipulator: 커밋 고정, 코드 수정 없이 소스 빌드(필요한 패키지만)
WORKDIR /ws/src
RUN git clone https://github.com/ROBOTIS-GIT/open_manipulator.git \
    && cd open_manipulator && git checkout ${ROBOTIS_COMMIT} \
    && git log --oneline -1 > /ws/ROBOTIS_COMMIT.txt

# 3) see2pick 소스
COPY see2pick_basics /ws/src/see2pick/see2pick_basics
COPY see2pick_bringup /ws/src/see2pick/see2pick_bringup
COPY see2pick_control /ws/src/see2pick/see2pick_control
COPY see2pick_cpp /ws/src/see2pick/see2pick_cpp
COPY see2pick_hw /ws/src/see2pick/see2pick_hw
COPY see2pick_interfaces /ws/src/see2pick/see2pick_interfaces
COPY see2pick_manipulation /ws/src/see2pick/see2pick_manipulation
COPY see2pick_perception /ws/src/see2pick/see2pick_perception

# 4) rosdep으로 나머지 의존성(dynamixel_hardware_interface, gz_ros2_control 등)
RUN apt-get update && rosdep update --rosdistro jazzy \
    && rosdep install --from-paths /ws/src --ignore-src -y --rosdistro jazzy \
         --skip-keys "realsense2_description" \
    && rm -rf /var/lib/apt/lists/*

# 5) YOLO용 venv(시스템 패키지 보이게 = rclpy·cv_bridge 사용). numpy 1.26으로 고정(ROS 메시지 모듈과 맞춤)
RUN python3 -m venv --system-site-packages /opt/venv \
    && /opt/venv/bin/pip install --no-cache-dir \
         --index-url https://download.pytorch.org/whl/cpu torch==2.16.0 torchvision==0.29.2 \
    && /opt/venv/bin/pip install --no-cache-dir numpy==1.26.4 ultralytics==8.4.249 \
         opencv-python==4.11.0.86 colcon-common-extensions

# 6) 빌드: venv Python으로 colcon을 돌려 see2pick_perception 실행 스크립트가 venv Python을 쓰게 한다
WORKDIR /ws
RUN . /opt/ros/jazzy/setup.sh && . /opt/venv/bin/activate \
    && MAKEFLAGS=-j4 python -m colcon build --parallel-workers 2 \
         --packages-up-to see2pick_bringup see2pick_manipulation see2pick_control see2pick_hw \
           open_manipulator_bringup open_manipulator_moveit_config \
         --cmake-args -DBUILD_TESTING=OFF \
    && rm -rf build log

# 7) 실행 스크립트(빌드와 무관하므로 마지막에 복사: 바꿔도 위 층을 다시 빌드하지 않는다)
COPY scripts /ws/src/see2pick/scripts
COPY docker /ws/src/see2pick/docker
ENV SEE2PICK_RENDER=llvmpipe
COPY docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
