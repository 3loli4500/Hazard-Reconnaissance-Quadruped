"""Simulation of any robot: Gazebo, the robot itself, and its camera on ROS topics.

The robot profile (`robot_profile`) names the launch file that starts Gazebo with this robot
(`robot.sim_launch`). This file adds what every robot shares:
the bridge for HRQ's camera. The world and the spawn point come from launch arguments, which
hrq_bringup reads from the hrq_worlds catalogue.
"""

import os

from ament_index_python.packages import get_package_share_directory
from hrq_sim.robot_launch import ROBOT_LAUNCH_ARGS, robot_launch_path
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _camera_nodes(camera: dict, topics: dict) -> list:
    """Bridge the colour, depth and calibration topics, and add a compressed colour stream."""
    gz = '/' + camera['gz_topic'].strip('/')
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='hrq_camera_bridge',
        output='screen',
        arguments=[
            f'{gz}/image@sensor_msgs/msg/Image[gz.msgs.Image',
            f'{gz}/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
            f'{gz}/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
        ],
        remappings=[
            (f'{gz}/image', topics['image']),
            (f'{gz}/depth_image', topics['depth']),
            (f'{gz}/camera_info', topics['camera_info']),
        ],
    )
    compressed = Node(
        package='image_transport',
        executable='republish',
        name='hrq_camera_compressed',
        output='screen',
        parameters=[{'in_transport': 'raw', 'out_transport': 'compressed'}],
        remappings=[
            ('in', topics['image']),
            ('out/compressed', topics['image'] + '/compressed'),
        ],
    )
    return [bridge, compressed]


def _launch_setup(context):
    """Start the robot's own launch file and the camera bridge."""
    args = {name: LaunchConfiguration(name).perform(context) for name in ROBOT_LAUNCH_ARGS}
    with open(args['robot_profile'], encoding='utf-8') as handle:
        profile = yaml.safe_load(handle)
    if args['world_file'] and not os.path.isfile(args['world_file']):
        raise RuntimeError(f"world file not found: {args['world_file']}")
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(robot_launch_path(
            profile['robot'], os.path.join(get_package_share_directory('hrq_sim'), 'launch'))),
        launch_arguments=args.items())
    return [robot] + _camera_nodes(profile['camera'], profile['topics'])


def generate_launch_description() -> LaunchDescription:
    """Declare the arguments; _launch_setup starts the robot named in the profile."""
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_profile',
            description='Path to the robot profile YAML (hrq_bringup/config/robots/<robot>.yaml)'),
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='true: Gazebo server only, no window'),
        DeclareLaunchArgument(
            'world_file', default_value='',
            description='Path to the Gazebo world; empty = the upstream test world'),
        DeclareLaunchArgument('spawn_x', default_value='0.0', description='Spawn x, m'),
        DeclareLaunchArgument('spawn_y', default_value='0.0', description='Spawn y, m'),
        DeclareLaunchArgument(
            'spawn_z', default_value='0.375',
            description='Spawn height of the robot, m (world z, ground height included)'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0', description='Spawn heading, rad'),
        DeclareLaunchArgument('max_linear_x', default_value='0.3',
                              description='Fastest forward speed the robot must reach, m/s'),
        DeclareLaunchArgument('max_linear_y', default_value='0.25',
                              description='Fastest sideways speed the robot must reach, m/s'),
        DeclareLaunchArgument(
            'gz_ip', default_value='127.0.0.1',
            description='GZ_IP for Gazebo transport; loopback avoids lost topics on '
                        'machines with several network interfaces'),
        SetEnvironmentVariable('GZ_IP', LaunchConfiguration('gz_ip')),
        OpaqueFunction(function=_launch_setup),
    ])
