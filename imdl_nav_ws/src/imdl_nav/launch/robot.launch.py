"""JETSON: everything the robot knows about its own body.

    ros2 launch imdl_nav robot.launch.py

Starts:
    sllidar_node       lidar driver            -> /scan_raw          (frame 'laser')
    scan_restamper     fix time stamps            /scan_raw -> /scan
    odom_to_tf         odometry as TF             <namespace>/odom -> TF odom -> base_link
    lidar_tf           where the lidar is mounted TF base_link -> laser (static)

    only if config/robot.yaml has a 'camera' section (and camera:=true):
    realsense2_camera  RealSense driver        -> /camera/camera/depth/color/points, colour,
                                                  aligned depth (+ its inner TF)
    camera_tf          where the camera is     TF base_link -> camera_link (static)
    cube_detector      perception-and-navigation/cube_vision/pc_cube_detector.py (if the
                       file from robot.yaml exists) -> /cube_positions/local_cloud
    camera_to_scan     pointcloud_to_laserscan full cloud -> /camera_scan
    cubes_to_scan      pointcloud_to_laserscan cube cloud -> /cube_scan
                       (per direction the closest point between min_height and max_height
                       above the floor, in base_link. Small enough for Wi-Fi, used by Nav2
                       and rl_controller.)

Started on its own for navigation, and included by mapping.launch.py for mapping.

The robot's namespace (e.g. /Team1) and the lidar / camera mounting positions (in cm
and degrees) are read from config/robot.yaml.

Camera software on the Jetson (once):
    sudo apt install ros-humble-realsense2-camera ros-humble-pointcloud-to-laserscan
"""

import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def read_namespace(context, robot_config):
    """Namespace from the launch argument, or else from robot.yaml; always with a leading '/'."""
    namespace = LaunchConfiguration('namespace').perform(context) or robot_config['namespace']
    return '/' + namespace.strip().strip('/')


def scan_from_cloud(name, cloud_topic, scan_topic, camera, half_fov, min_height=None):
    """pointcloud_to_laserscan: point cloud -> one LaserScan in base_link (~120 numbers).

    Per direction the closest point between min_height and max_height above the floor.
    Directions without any point get range_max + 1 m: Nav2 clears them, rl_controller
    ignores them (range > range_max).
    """
    return Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name=name,
        remappings=[('cloud_in', cloud_topic), ('scan', scan_topic)],
        parameters=[{
            'target_frame': 'base_link',
            'transform_tolerance': 0.1,
            'min_height': camera.get('min_height_cm', 2.0) / 100.0 if min_height is None else min_height,
            'max_height': camera.get('max_height_cm', 40.0) / 100.0,
            'angle_min': -half_fov - 0.05,
            'angle_max': half_fov + 0.05,
            'angle_increment': math.radians(0.5),     # a 3 cm cube at 1.5 m: 1.1 degrees
            'scan_time': 1.0 / 30.0,
            'range_min': 0.05,
            'range_max': 2.5,
            'use_inf': False,
            'inf_epsilon': 1.0,
        }],
        output='screen',
    )


def camera_nodes(context, robot_config):
    """RealSense driver, its mounting TF, cube detector and both clouds -> LaserScans."""
    camera = robot_config.get('camera')
    if not camera:
        return [LogInfo(msg='No camera section in robot.yaml: lidar only')]
    if LaunchConfiguration('camera').perform(context).lower() not in ('true', '1'):
        return [LogInfo(msg='camera:=false: lidar only')]
    x, y, z = camera['x_cm'] / 100.0, camera['y_cm'] / 100.0, camera['z_cm'] / 100.0
    yaw, pitch = math.radians(camera['yaw_deg']), math.radians(camera['pitch_deg'])
    roll = math.radians(camera.get('roll_deg', 0.0))
    frame = camera.get('frame', 'camera_link')
    half_fov = math.radians(camera.get('hfov_deg', 87.0)) / 2.0
    profile = LaunchConfiguration('camera_profile').perform(context)
    color_profile = LaunchConfiguration('color_profile').perform(context)
    rs_launch = os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')
    nodes = [
        LogInfo(msg=f'Camera ({frame}) mounted at x={x:.3f} m, y={y:.3f} m, z={z:.3f} m, '
                    f'yaw={camera["yaw_deg"]}, pitch={camera["pitch_deg"]}, '
                    f'roll={camera.get("roll_deg", 0.0)} deg (from robot.yaml)'),
        # Driver, set up like the cube detector expects it (perception-and-navigation README):
        # topics /camera/camera/..., colour + depth aligned to colour, depth 640x360 (smaller
        # minimum depth than 848x480), plus the full point cloud for obstacles. Colour 1280x720:
        # the detector needs MIN_AREA_PX = 150 pixels, a 3 cm cube has that up to ~1.5 m
        # (at 640x360 only up to ~0.8 m). No decimation filter
        # (it would change the depth image the detector uses). Older driver versions call the
        # profiles 'depth_module.profile' / 'rgb_camera.profile', newer '..._profile'.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(rs_launch),
            launch_arguments={
                'enable_color': 'true',
                'enable_depth': 'true',
                'align_depth.enable': 'true',
                'enable_sync': 'true',
                'pointcloud.enable': 'true',
                'depth_module.depth_profile': profile,
                'depth_module.profile': profile,
                'rgb_camera.color_profile': color_profile,
                'rgb_camera.profile': color_profile,
                'initial_reset': 'true',
            }.items(),
        ),
        # Fixed transform base_link -> camera_link. The driver itself publishes the frames
        # inside the camera (camera_link -> camera_depth_optical_frame, ...).
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='camera_tf',
            arguments=[
                '--x', str(x), '--y', str(y), '--z', str(z),
                '--yaw', str(yaw), '--pitch', str(pitch), '--roll', str(roll),  # pitch > 0: nose down
                '--frame-id', 'base_link', '--child-frame-id', frame,
            ],
        ),
        # Everything the camera sees (2-40 cm high) -> /camera_scan
        scan_from_cloud('camera_to_scan', camera.get('cloud_topic', '/camera/camera/depth/color/points'),
                        '/camera_scan', camera, half_fov),
    ]

    # Cube detector (perception-and-navigation) -> /cube_positions/local_cloud -> /cube_scan
    detector = os.path.expanduser(camera.get('cube_detector') or '')
    if LaunchConfiguration('cube_detector').perform(context).lower() not in ('true', '1'):
        nodes.append(LogInfo(msg='cube_detector:=false: cube detector not started'))
    elif detector and os.path.isfile(detector):
        nodes += [
            LogInfo(msg=f'Cube detector: {detector}'),
            ExecuteProcess(cmd=['python3', detector], name='cube_detector', output='screen'),
        ]
    elif detector:
        nodes.append(LogInfo(msg=f'Cube detector not found: {detector} (robot.yaml camera.cube_detector)'))
    # The detector's cloud holds only cube points, no floor: keep all heights (a 3 cm cube
    # would otherwise lose most of its points to min_height_cm).
    nodes.append(scan_from_cloud('cubes_to_scan', camera.get('cube_cloud_topic', '/cube_positions/local_cloud'),
                                 '/cube_scan', camera, half_fov, min_height=-0.05))
    return nodes


def robot_nodes(context):
    with open(LaunchConfiguration('robot_config').perform(context)) as f:
        robot_config = yaml.safe_load(f)
    namespace = read_namespace(context, robot_config)
    lidar = robot_config['lidar']
    x = lidar['x_cm'] / 100.0
    y = lidar['y_cm'] / 100.0
    z = lidar['z_cm'] / 100.0
    yaw = math.radians(lidar['yaw_deg'])

    return [
        LogInfo(msg=f'Robot namespace: {namespace} (odometry from {namespace}/odom)'),
        LogInfo(msg=f'Lidar mounted at x={x:.3f} m, y={y:.3f} m, z={z:.3f} m, '
                    f'yaw={lidar["yaw_deg"]} deg (from robot.yaml)'),
        Node(
            package='imdl_nav',
            executable='odom_to_tf',
            name='odom_to_tf',
            parameters=[{'odom_topic': namespace + '/odom'}],
            output='screen',
        ),
        # Fixed transform base_link -> laser
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='lidar_tf',
            arguments=[
                '--x', str(x), '--y', str(y), '--z', str(z),
                '--yaw', str(yaw), '--pitch', '0.0', '--roll', '0.0',
                '--frame-id', 'base_link', '--child-frame-id', 'laser',
            ],
        ),
        *camera_nodes(context, robot_config),
    ]


def generate_launch_description():
    share = get_package_share_directory('imdl_nav')

    return LaunchDescription([
        DeclareLaunchArgument(
            'namespace', default_value='',
            description='Namespace of the Create3 topics, e.g. /Team2. Empty: from robot.yaml.'),
        DeclareLaunchArgument(
            'serial_port', default_value='/dev/ttyUSB0',
            description='USB port of the lidar.'),
        DeclareLaunchArgument(
            'serial_baudrate', default_value='460800',
            description='Lidar baud rate (C1: 460800, A1/A2M8: 115200, A2M12/A3/S1: 256000).'),
        DeclareLaunchArgument(
            'camera', default_value='true',
            description='Start the RealSense (only if robot.yaml has a camera section).'),
        DeclareLaunchArgument(
            'camera_profile', default_value='640x360x30',
            description='RealSense depth resolution and frame rate (WIDTHxHEIGHTxFPS).'),
        DeclareLaunchArgument(
            'color_profile', default_value='1280x720x30',
            description='RealSense colour resolution (cube detector range: 1280x720 ~1.5 m for 3 cm cubes).'),
        DeclareLaunchArgument(
            'cube_detector', default_value='true',
            description='Start the cube detector (robot.yaml camera.cube_detector), if it exists.'),
        DeclareLaunchArgument(
            'robot_config', default_value=os.path.join(share, 'config', 'robot.yaml'),
            description='Robot geometry file (lidar position, robot size).'),

        # Lidar driver. It actually publishes on "scan"; the remapping
        # redirects that to /scan_raw.
        Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='sllidar_node',
            parameters=[{
                'channel_type': 'serial',
                'serial_port': LaunchConfiguration('serial_port'),
                'serial_baudrate': ParameterValue(
                    LaunchConfiguration('serial_baudrate'), value_type=int),
                'frame_id': 'laser',
                'angle_compensate': True,
            }],
            remappings=[('scan', '/scan_raw')],
            output='screen',
        ),

        Node(
            package='imdl_nav',
            executable='scan_restamper',
            name='scan_restamper',
            output='screen',
        ),

        OpaqueFunction(function=robot_nodes),
    ])
