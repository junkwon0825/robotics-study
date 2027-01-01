"""
localizer 처리 지연 측정(같은 입력, monotonic 왕복 시간). Gazebo 없이 돈다.

  impl:=py   Python localizer(단독 프로세스) + latency_driver(단독 프로세스)
  impl:=cpp mode:=standalone            C++ localizer(단독) + driver(단독)  — 프로세스 사이 DDS
  impl:=cpp mode:=container intra:=false  한 component_container에 둘 다, intra-process 끔
  impl:=cpp mode:=container intra:=true   한 component_container에 둘 다, intra-process 켬
driver가 n개를 모으면 결과를 로그(RESULT ...)·out_csv에 남기고 끝난다.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def _setup(context):
    def arg(n):
        return LaunchConfiguration(n).perform(context)

    impl, mode, intra = arg('impl'), arg('mode'), arg('intra').lower() == 'true'
    drv_params = [{'n': int(arg('n')), 'warmup': int(arg('warmup')),
                   'rate_hz': float(arg('rate_hz')), 'out_csv': arg('out_csv'),
                   'label': arg('label')}]
    loc_params = [{'autostart': True}]
    if impl == 'cpp' and mode == 'container':
        c = ComposableNodeContainer(
            name='latency_container', namespace='', package='rclcpp_components',
            executable='component_container', output='screen',
            composable_node_descriptions=[
                ComposableNode(package='see2pick_cpp', plugin='see2pick_cpp::LocalizerNode',
                               name='localizer_cpp', parameters=loc_params,
                               extra_arguments=[{'use_intra_process_comms': intra}]),
                ComposableNode(package='see2pick_cpp', plugin='see2pick_cpp::LatencyDriver',
                               name='latency_driver', parameters=drv_params,
                               extra_arguments=[{'use_intra_process_comms': intra}])])
        return [c, RegisterEventHandler(OnProcessExit(target_action=c,
                                                      on_exit=[EmitEvent(event=Shutdown())]))]
    if impl == 'py':
        loc = Node(package='see2pick_perception', executable='localizer', output='screen')
    else:
        loc = Node(package='see2pick_cpp', executable='localizer_cpp', output='screen',
                   parameters=loc_params)
    drv = Node(package='see2pick_cpp', executable='latency_driver', output='screen',
               parameters=drv_params)
    return [loc, drv, RegisterEventHandler(OnProcessExit(target_action=drv,
                                                         on_exit=[EmitEvent(event=Shutdown())]))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('impl', default_value='cpp', description='py | cpp'),
        DeclareLaunchArgument('mode', default_value='standalone',
                              description='standalone | container (cpp만)'),
        DeclareLaunchArgument('intra', default_value='true'),
        DeclareLaunchArgument('n', default_value='1000'),
        DeclareLaunchArgument('warmup', default_value='50'),
        DeclareLaunchArgument('rate_hz', default_value='50.0'),
        DeclareLaunchArgument('out_csv', default_value=''),
        DeclareLaunchArgument('label', default_value=''),
        OpaqueFunction(function=_setup),
    ])
