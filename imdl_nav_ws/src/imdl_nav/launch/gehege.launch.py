"""PC: everything for driving in the enclosure with ONE command.

    ros2 launch imdl_nav gehege.launch.py start:=A                 # RL policy
    ros2 launch imdl_nav gehege.launch.py start:=A controller:=rpp # classic Nav2 controller

The robot stands on floor mark A, nose towards the center (config/marks.yaml).
Starts navigation.launch.py with that start pose, and RViz.
Requires robot.launch.py running on the Jetson.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from imdl_nav import marks


def actions(context):
    share = get_package_share_directory('imdl_nav')
    default_map = yaml.safe_load(open(os.path.join(share, 'config', 'marks.yaml')))['map_file']
    map_file = os.path.expanduser(LaunchConfiguration('map').perform(context) or default_map)
    if not os.path.isfile(map_file):
        raise RuntimeError(f'Map {map_file} not found. Build it first, see docs/BEDIENUNG.md.')
    config = marks.load(map_file=map_file)
    start = LaunchConfiguration('start').perform(context)
    x, y, yaw = marks.start_pose(start, config)

    result = [
        LogInfo(msg=f'Start on mark {start.upper()}: x={x:.2f} m, y={y:.2f} m, nose {yaw:.0f} deg '
                    f'(towards the center). Map: {map_file}'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'navigation.launch.py')),
            launch_arguments={
                'map': map_file,
                'controller': LaunchConfiguration('controller').perform(context),
                'initial_x': str(x),
                'initial_y': str(y),
                'initial_yaw': str(yaw),
            }.items(),
        ),
    ]
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        result.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'rviz.launch.py'))))
    return result


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('start', default_value='A', description='Floor mark the robot stands on.'),
        DeclareLaunchArgument('controller', default_value='rl', description="'rl' or 'rpp'."),
        DeclareLaunchArgument('map', default_value='', description='Empty: map_file from marks.yaml.'),
        DeclareLaunchArgument('rviz', default_value='true', description='Also start RViz.'),
        OpaqueFunction(function=actions),
    ])
