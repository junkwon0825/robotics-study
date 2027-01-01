"""
launch 파일: 여러 노드를 명령 한 번으로 함께 실행한다.

터미널 3개에서 ros2 run을 각각 치는 대신:
    ros2 launch see2pick_basics basics.launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """ros2 launch가 이 함수를 호출해서 '무엇을 실행할지' 목록을 받아 간다."""
    return LaunchDescription([
        # package: 패키지 이름, executable: setup.py entry_points에 등록한 이름
        Node(package='see2pick_basics', executable='publisher',
             parameters=[{'rate_hz': 2.0}], output='screen'),
        Node(package='see2pick_basics', executable='subscriber', output='screen'),
        Node(package='see2pick_basics', executable='service', output='screen'),
    ])
