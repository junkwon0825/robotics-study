"""
mock_hw 모드: Gazebo 없이 controller_manager + MockOmxSystem(가상 모터) + MoveIt.

  ros2 launch see2pick_hw mock_hw.launch.py delay_cycles:=2 time_constant:=0.05
  ros2 control list_hardware_interfaces / list_controllers

인자: time_constant [s], delay_cycles, encoder_resolution, update_rate [Hz],
      timing_csv(read/write 시각 기록), moveit(true), rviz(false).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def _setup(context):
    def arg(n):
        return LaunchConfiguration(n).perform(context)

    share = get_package_share_directory('see2pick_hw')
    desc = xacro.process_file(
        os.path.join(share, 'urdf', 'omx_mock_hw.urdf.xacro'),
        mappings={k: arg(k) for k in ('time_constant', 'delay_cycles', 'encoder_resolution',
                                      'timing_csv')}).toprettyxml(indent='  ')
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               output='screen', parameters=[{'robot_description': desc}])
    cm = Node(package='controller_manager', executable='ros2_control_node', output='screen',
              parameters=[os.path.join(share, 'config', 'mock_controllers.yaml'),
                          {'update_rate': int(arg('update_rate'))}])
    jsb = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['joint_state_broadcaster', 'arm_controller', 'gripper_controller'])
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('open_manipulator_moveit_config'), 'launch',
            'open_manipulator_x_moveit.launch.py')),
        launch_arguments=[('start_rviz', arg('rviz')), ('use_sim', 'false')],
        condition=IfCondition(arg('moveit')))
    return [rsp, cm, jsb,
            RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[moveit]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('time_constant', default_value='0.0'),
        DeclareLaunchArgument('delay_cycles', default_value='0'),
        DeclareLaunchArgument('encoder_resolution', default_value='0.0'),
        DeclareLaunchArgument('update_rate', default_value='100'),
        DeclareLaunchArgument('timing_csv', default_value=''),
        DeclareLaunchArgument('moveit', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=_setup),
    ])
