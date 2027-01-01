"""
see2pick 데모를 한 번에 띄운다.

see2pick.launch.py(Gazebo·카메라·검출·위치 추정·RViz)
+ MoveIt move_group(ROBOTIS open_manipulator_x_moveit.launch.py, RViz 없이)
+ pick_controller(PickCube 액션 서버) [+ pick_evaluator(실제 자세 판정·CSV)].

  ros2 launch see2pick_bringup demo.launch.py detector:=yolo
  (다른 터미널) ros2 run see2pick_manipulation pick --color red

move_group은 Gazebo·컨트롤러가 뜬 뒤에 시작하도록 moveit_delay초 뒤에 띄운다.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from see2pick_bringup import scene

PASS = ['seed', 'r_max', 'gui', 'rviz', 'detector', 'weights', 'physics_step', 'park_arm',
        'wrist_camera', 'localizer', 'camera_model', 'camera_info_yaml', 'rectify']


def generate_launch_description():
    bringup = get_package_share_directory('see2pick_bringup')
    pick_yaml = os.path.join(get_package_share_directory('see2pick_manipulation'), 'config',
                             'pick.yaml')
    args = [
        DeclareLaunchArgument('seed', default_value='0'),
        DeclareLaunchArgument('r_max', default_value=str(scene.R_MAX)),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('park_arm', default_value='true'),
        DeclareLaunchArgument('detector', default_value='yolo', description='yolo | color'),
        DeclareLaunchArgument('weights', default_value=os.path.expanduser(
            '~/see2pick_data/runs/yolo_cubes/weights/best.pt')),
        DeclareLaunchArgument('physics_step', default_value=str(scene.PHYSICS_STEP)),
        DeclareLaunchArgument('wrist_camera', default_value='false'),
        DeclareLaunchArgument('localizer', default_value='py',
                              description='py | cpp (see2pick_cpp C++ lifecycle 노드)'),
        DeclareLaunchArgument('camera_model', default_value='ideal',
                              description='ideal | realistic'),
        DeclareLaunchArgument('camera_info_yaml', default_value='',
                              description='realistic: 캘리브레이션 파일(lens_sim camera_info)'),
        DeclareLaunchArgument('rectify', default_value='false',
                              description='true: image_proc rectify 후 검출'),
        DeclareLaunchArgument('pick_params', default_value=pick_yaml,
                              description='pick_controller 파라미터 YAML'),
        DeclareLaunchArgument('evaluator', default_value='false',
                              description='pick_evaluator(실제 자세 판정, CSV) 실행'),
        DeclareLaunchArgument('eval_csv', default_value=os.path.expanduser(
            '~/see2pick_pick_eval.csv')),
        DeclareLaunchArgument('moveit_delay', default_value='12.0',
                              description='move_group 시작 지연 [s]'),
    ]
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'see2pick.launch.py')),
        launch_arguments=[(k, LaunchConfiguration(k)) for k in PASS])
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('open_manipulator_moveit_config'), 'launch',
            'open_manipulator_x_moveit.launch.py')),
        launch_arguments=[('start_rviz', 'false'), ('use_sim', 'true')])
    ctrl = Node(package='see2pick_manipulation', executable='pick_controller', output='screen',
                parameters=[LaunchConfiguration('pick_params'), {'use_sim_time': True}])
    ev = Node(package='see2pick_manipulation', executable='pick_evaluator', output='screen',
              parameters=[{'use_sim_time': True, 'csv_path': LaunchConfiguration('eval_csv')}],
              condition=IfCondition(LaunchConfiguration('evaluator')))
    return LaunchDescription(args + [
        sim, ev,
        TimerAction(period=LaunchConfiguration('moveit_delay'), actions=[moveit, ctrl]),
    ])
