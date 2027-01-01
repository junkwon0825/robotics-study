#!/bin/bash
# 컨테이너 시작: ROS·작업공간·venv를 켠다. 렌더링은 CPU(llvmpipe, GPU 없음).
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
source /opt/venv/bin/activate
export GALLIUM_DRIVER=llvmpipe LIBGL_ALWAYS_SOFTWARE=1
exec "$@"
