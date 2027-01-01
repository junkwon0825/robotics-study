"""
C++ localizer를 두 방식으로 띄운다(시뮬레이션·검출기는 따로 띄워 둔다).

  mode:=standalone  단독 프로세스(localizer_cpp 실행 파일)
  mode:=container   component_container에 see2pick_cpp::LocalizerNode를 올린다
                    (intra:=true면 use_intra_process_comms)
  autostart:=true   노드가 스스로 configure → activate. false면 unconfigured로 기다린다
                    (ros2 lifecycle set /localizer_cpp configure | activate | deactivate | cleanup)

예: ros2 launch see2pick_cpp localizer_cpp.launch.py mode:=container autostart:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def _setup(context):
    def arg(n):
        return LaunchConfiguration(n).perform(context)

    params = [{'use_sim_time': arg('use_sim_time').lower() == 'true',
               'autostart': arg('autostart').lower() == 'true',
               'timing_log': arg('timing_log').lower() == 'true'}]
    if arg('mode') == 'standalone':
        return [Node(package='see2pick_cpp', executable='localizer_cpp', name='localizer_cpp',
                     output='screen', parameters=params)]
    return [ComposableNodeContainer(
        name='see2pick_container', namespace='', package='rclcpp_components',
        executable='component_container', output='screen',
        composable_node_descriptions=[ComposableNode(
            package='see2pick_cpp', plugin='see2pick_cpp::LocalizerNode', name='localizer_cpp',
            parameters=params,
            extra_arguments=[{'use_intra_process_comms': arg('intra').lower() == 'true'}])])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='standalone',
                              description='standalone | container'),
        DeclareLaunchArgument('intra', default_value='true',
                              description='container에서 use_intra_process_comms'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('timing_log', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=_setup),
    ])
