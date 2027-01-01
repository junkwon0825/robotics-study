"""
see2pick 한 번에 띄우기: OM-X(Gazebo) + 큐브 3개 + 고정 카메라 + 브리지 + TF + 검출기 + RViz.

OM-X를 띄우는 방식은 ROBOTIS open_manipulator_bringup/launch/open_manipulator_x_gazebo.launch.py와
같은 순서를 이 파일에서 그대로 따라 한다(include 하지 않음):
  xacro(use_sim=true) → robot_state_publisher → ros_gz_sim create → spawner(jsb → arm, gripper)
include 대신 복제한 이유: ROBOTIS launch는 gz_args가 '<world>.sdf -v 1 -r'로 고정돼 있어
GUI 없는 실행(-s --headless-rendering)과 seed마다 만드는 월드 파일 경로를 넘길 수 없다.

예:
  ros2 launch see2pick_bringup see2pick.launch.py                 # seed 0, GUI + RViz, color 검출
  ros2 launch see2pick_bringup see2pick.launch.py seed:=7 gui:=false rviz:=false
  ros2 launch see2pick_bringup see2pick.launch.py detector:=yolo
"""

import math
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from see2pick_bringup import scene
import xacro


def _launch_setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    seed = int(arg('seed'))
    gui = arg('gui').lower() == 'true'
    detector = arg('detector')
    cam = {k: float(arg(k)) for k in scene.CAMERA_DEFAULTS}

    # --- 월드 파일 생성 (seed 배치) ---
    r_max = float(arg('r_max'))
    size, mass, mu = float(arg('cube_size')), float(arg('cube_mass')), float(arg('cube_mu'))
    if arg('layout') == 'grasp_test':
        layout = scene.grasp_test_layout(size)
    else:
        layout = scene.sample_layout(seed, r_max=r_max, size=size)
    world_path = f'/tmp/see2pick_world_seed{seed}.sdf'
    # 위 카메라: ideal(기본, 노이즈·왜곡 없음) | realistic(넓은 화각 원본 → lens_sim이 왜곡·노이즈)
    realistic = arg('camera_model') == 'realistic'
    if arg('camera_model') not in ('ideal', 'realistic'):
        raise RuntimeError(f"camera_model:={arg('camera_model')} (ideal | realistic)")
    # use_rgbd:=true → 같은 위 카메라 링크에 rgbd_camera 센서 추가(/camera_rgbd/*). 기본 false.
    rgbd = arg('use_rgbd').lower() == 'true'
    cam_sdf = dict(cam)
    if realistic:
        cam_sdf.update(scene.REALISTIC_SOURCE)
    with open(world_path, 'w') as f:
        f.write(scene.make_world_sdf(layout, cam_sdf, size=size, mass=mass, mu=mu,
                                     step=float(arg('physics_step')),
                                     cam_topic=('camera_wide/image' if realistic
                                                else 'camera/image'),
                                     checkerboard=arg('checkerboard').lower() == 'true',
                                     rgbd=rgbd, depth_noise_std=float(arg('depth_noise_std')),
                                     pedestals=arg('pedestals').lower() == 'true',
                                     charuco=arg('charuco').lower() == 'true'))

    desc_path = get_package_share_directory('open_manipulator_description')
    gz_resource = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH', value=str(Path(desc_path).parent.resolve()))

    gz_args = f'{world_path} -r -v 1'
    if not gui:
        gz_args = f'-s --headless-rendering {gz_args}'
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments=[('gz_args', gz_args), ('on_exit_shutdown', 'true')],
    )

    # --- OM-X (ROBOTIS gazebo launch와 같은 절차) ---
    xacro_file = os.path.join(desc_path, 'urdf', 'open_manipulator_x',
                              'open_manipulator_x.urdf.xacro')
    wrist = arg('wrist_camera').lower() == 'true'
    if wrist:
        # 실험 E: ROBOTIS xacro를 include하고 link5에 손목 카메라를 더한 see2pick 래퍼
        xacro_file = os.path.join(get_package_share_directory('see2pick_bringup'), 'urdf',
                                  'omx_wrist_camera.urdf.xacro')
    robot_desc = xacro.process_file(
        xacro_file, mappings={'use_sim': 'true'}).toprettyxml(indent='  ')
    # E3: wrist_mount_error:="dx dy dz droll dpitch dyaw" (m, rad) → Gazebo에 스폰하는 로봇만 손목 카메라
    # 장착을 명목값에서 어긋나게 둔다. robot_state_publisher(tf, 인식 코드가 쓰는 값)는 명목값 그대로.
    spawn_desc = robot_desc
    mount_err = arg('wrist_mount_error').split()
    if wrist and mount_err:
        if len(mount_err) != 6:
            raise RuntimeError('wrist_mount_error는 6개 값: dx dy dz droll dpitch dyaw')
        e = [float(v) for v in mount_err]
        nominal = {'wrist_x': 0.07, 'wrist_y': 0.0, 'wrist_z': 0.05,
                   'wrist_roll': 0.0, 'wrist_pitch': 0.56, 'wrist_yaw': 0.0}
        mp = {'use_sim': 'true'}
        for (k, v), d in zip(nominal.items(), e):
            mp[k] = repr(v + d)
        spawn_desc = xacro.process_file(xacro_file, mappings=mp).toprettyxml(indent='  ')
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               output='screen',
               parameters=[{'robot_description': robot_desc, 'use_sim_time': True}])
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-string', spawn_desc, '-name', 'open_manipulator_x',
                            '-x', '0', '-y', '0', '-z', '0', '-allow_renaming', 'true'])
    jsb = Node(package='controller_manager', executable='spawner',
               arguments=['joint_state_broadcaster', '--controller-manager',
                          '/controller_manager'],
               output='screen')
    arm = Node(package='controller_manager', executable='spawner',
               arguments=['arm_controller'], output='screen')
    grip = Node(package='controller_manager', executable='spawner',
                arguments=['gripper_controller'], output='screen')
    park = Node(package='see2pick_control', executable='park_arm', output='screen',
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('park_arm')))

    # --- Gazebo ↔ ROS 브리지: 시계, 카메라 이미지, camera_info ---
    # image_bridge:=parameter → ros_gz_bridge 하나로 모두, image_bridge:=gz_image → 이미지는 ros_gz_image
    bridge_topics = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    use_gz_image = arg('image_bridge') == 'gz_image'
    if realistic:   # /camera/image·camera_info는 lens_sim이 낸다
        bridge_topics.append('/camera_wide/image@sensor_msgs/msg/Image[gz.msgs.Image')
        use_gz_image = False
    else:
        bridge_topics.append('/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo')
    if not use_gz_image and not realistic:
        bridge_topics.append('/camera/image@sensor_msgs/msg/Image[gz.msgs.Image')
    if rgbd:
        bridge_topics += [
            '/camera_rgbd/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera_rgbd/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera_rgbd/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/camera_rgbd/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked']
    if wrist:
        bridge_topics += [
            '/camera_wrist/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera_wrist/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo']
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  arguments=bridge_topics, parameters=[{'use_sim_time': True}])
    img_bridge = Node(package='ros_gz_image', executable='image_bridge', output='screen',
                      arguments=['/camera/image'], parameters=[{'use_sim_time': True}])

    # --- static TF: world → camera_link (SDF 카메라 자세와 같은 값) → camera_optical_frame ---
    # camera_link: Gazebo 카메라 규약(+x 시선, +z 위). optical: ROS 규약(+z 시선, +x 오른쪽, +y 아래).
    tf_cam = Node(
        package='tf2_ros', executable='static_transform_publisher', name='tf_world_camera',
        arguments=['--x', str(cam['cam_x']), '--y', str(cam['cam_y']), '--z', str(cam['cam_z']),
                   '--roll', str(cam['cam_roll']), '--pitch', str(cam['cam_pitch']),
                   '--yaw', str(cam['cam_yaw']),
                   '--frame-id', 'world', '--child-frame-id', 'camera_link'],
        parameters=[{'use_sim_time': True}])
    tf_opt = Node(
        package='tf2_ros', executable='static_transform_publisher', name='tf_camera_optical',
        arguments=['--roll', str(-math.pi / 2), '--pitch', '0', '--yaw', str(-math.pi / 2),
                   '--frame-id', 'camera_link', '--child-frame-id', 'camera_optical_frame'],
        parameters=[{'use_sim_time': True}])

    truth = Node(package='see2pick_bringup', executable='cube_truth', output='screen',
                 parameters=[{'use_sim_time': True, 'world': scene.WORLD_NAME}])

    lens = Node(package='see2pick_perception', executable='lens_sim', output='screen',
                parameters=[{'use_sim_time': True, 'camera_info_yaml': arg('camera_info_yaml'),
                             **{k: float(arg('lens_' + k)) for k in scene.CAMERA_REALISTIC}}])
    # rectify:=true → image_proc RectifyNode(camera_info의 K·D·P로 왜곡 보정) → /camera/image_rect.
    # 검출기는 image_rect를 받고, localizer는 P를 쓴다(use_projection_matrix).
    rectify = arg('rectify').lower() == 'true'
    rect = Node(package='image_proc', executable='rectify_node', name='rectify', output='screen',
                parameters=[{'use_sim_time': True}],
                remappings=[('image', '/camera/image'), ('camera_info', '/camera/camera_info'),
                            ('image_rect', '/camera/image_rect')])
    nodes = [gz_resource, gazebo, rsp, spawn, bridge, tf_cam, tf_opt, truth,
             *([lens] if realistic else []), *([rect] if rectify else []),
             *([img_bridge] if use_gz_image else []),
             RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
             RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm, grip])),
             RegisterEventHandler(OnProcessExit(target_action=arm, on_exit=[park]))]

    det_params = [{'use_sim_time': True,
                   'image_topic': '/camera/image_rect' if rectify else '/camera/image'}]
    loc_extra = {'use_projection_matrix': rectify}
    if detector == 'color':
        nodes.append(Node(package='see2pick_perception', executable='color_detector',
                          output='screen', parameters=det_params))
    elif detector == 'yolo':
        det_params.append({'weights': arg('weights')})
        nodes.append(Node(package='see2pick_perception', executable='yolo_detector',
                          output='screen', parameters=det_params))
    # localizer: py(Python, 기본) | cpp(see2pick_cpp lifecycle 노드, autostart) | none.
    # 예전 값 true/false는 py/none으로 읽는다.
    loc = {'true': 'py', 'false': 'none'}.get(arg('localizer').lower(), arg('localizer').lower())
    if loc not in ('py', 'cpp', 'none'):
        raise RuntimeError(f'localizer:={loc} (py | cpp | none)')
    if detector in ('color', 'yolo') and loc == 'py':
        nodes.append(Node(package='see2pick_perception', executable='localizer',
                          output='screen', parameters=[{'use_sim_time': True, **loc_extra}]))
    elif detector in ('color', 'yolo') and loc == 'cpp':
        nodes.append(Node(package='see2pick_cpp', executable='localizer_cpp',
                          name='localizer_cpp', output='screen',
                          parameters=[{'use_sim_time': True, 'autostart': True,
                                       **loc_extra}]))

    # pointcloud_localizer:=true (use_rgbd 필요) → 깊이 기반 위치 추정 → /cube_estimates_pc
    if rgbd and arg('pointcloud_localizer').lower() == 'true':
        nodes.append(Node(package='see2pick_perception', executable='pointcloud_localizer',
                          output='screen', parameters=[{'use_sim_time': True}]))

    rviz_cfg = os.path.join(get_package_share_directory('see2pick_bringup'), 'rviz',
                            'see2pick.rviz')
    nodes.append(Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_cfg],
                      output='log', parameters=[{'use_sim_time': True}],
                      condition=IfCondition(LaunchConfiguration('rviz'))))
    print(f'[see2pick] seed={seed} world={world_path} layout=' +
          ', '.join(f'{n}=({p[0]:.3f},{p[1]:.3f},yaw {p[3]:.2f})' for n, p in layout.items()))
    return nodes


def generate_launch_description():
    args = [
        DeclareLaunchArgument('seed', default_value='0', description='큐브 배치 seed'),
        DeclareLaunchArgument('r_max', default_value=str(scene.R_MAX),
                              description='배치 반경 상한 [m] (cubes_v1 재현: 0.24)'),
        DeclareLaunchArgument('layout', default_value='random',
                              description='random (seed 배치) | grasp_test (잡기 시험 고정 배치)'),
        DeclareLaunchArgument('cube_size', default_value=str(scene.CUBE_SIZE),
                              description='큐브 한 변 [m]'),
        DeclareLaunchArgument('cube_mass', default_value=str(scene.CUBE_MASS),
                              description='큐브 질량 [kg]'),
        DeclareLaunchArgument('cube_mu', default_value=str(scene.CUBE_MU),
                              description='큐브 마찰계수 mu=mu2'),
        DeclareLaunchArgument('physics_step', default_value=str(scene.PHYSICS_STEP),
                              description='물리 step [s]'),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo GUI'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('park_arm', default_value='true',
                              description='팔을 큐브 배치 영역 위에서 치운 자세로 이동(이미지에 팔 일부는 보임)'),
        DeclareLaunchArgument('detector', default_value='color',
                              description='color | yolo | none'),
        DeclareLaunchArgument('weights', default_value=os.path.expanduser(
            '~/see2pick_data/runs/yolo_cubes/weights/best.pt')),
        DeclareLaunchArgument('localizer', default_value='py',
                              description='py | cpp | none (예전 값 true = py, false = none)'),
        DeclareLaunchArgument('image_bridge', default_value='parameter',
                              description='parameter (ros_gz_bridge) | gz_image (ros_gz_image)'),
        DeclareLaunchArgument('wrist_camera', default_value='false',
                              description='true: link5에 손목 카메라(/camera_wrist/image, 실험 E)'),
    ]
    args += [DeclareLaunchArgument(k, default_value=str(v))
             for k, v in scene.CAMERA_DEFAULTS.items()]
    args += [
        DeclareLaunchArgument('camera_model', default_value='ideal',
                              description='ideal | realistic (위 카메라 노이즈 + 렌즈 왜곡)'),
        DeclareLaunchArgument('camera_info_yaml', default_value='',
                              description='realistic: lens_sim이 낼 캘리브레이션 파일(없으면 공칭값)'),
        DeclareLaunchArgument('rectify', default_value='false',
                              description='true: image_proc rectify → 검출은 /camera/image_rect'),
        DeclareLaunchArgument('wrist_mount_error', default_value='',
                              description='"dx dy dz droll dpitch dyaw": Gazebo 손목 카메라만 어긋나게(E3)'),
        DeclareLaunchArgument('charuco', default_value='false',
                              description='true: ChArUco 텍스처 보드를 시야 밖에 둔다(E2 hand-eye)'),
        DeclareLaunchArgument('checkerboard', default_value='false',
                              description='true: 캘리브레이션용 체커보드를 시야 밖에 둔다'),
        DeclareLaunchArgument('use_rgbd', default_value='false',
                              description='true: 위 카메라에 rgbd_camera 추가(/camera_rgbd/*)'),
        DeclareLaunchArgument('depth_noise_std', default_value='0.0',
                              description='use_rgbd: 깊이 가우시안 노이즈 σ [m]'),
        DeclareLaunchArgument('pedestals', default_value='false',
                              description='true: 받침 상자(2·4 cm)를 시야 밖에 둔다(3D 비전 실험)'),
        DeclareLaunchArgument('pointcloud_localizer', default_value='false',
                              description='true(use_rgbd 필요): 깊이 기반 위치 추정 노드'),
    ]
    args += [DeclareLaunchArgument('lens_' + k, default_value=str(v),
                                   description='camera_model:=realistic일 때 값')
             for k, v in scene.CAMERA_REALISTIC.items()]
    return LaunchDescription(args + [OpaqueFunction(function=_launch_setup)])
