"""
HRQ simulation: the upstream robot simulation plus HRQ's camera overlay.

Wraps the upstream launch file without editing it (D-013): our overlay xacro and its arguments go
in through `unitree_go2_description_path`, and Gazebo flags through `world`. Every robot-specific
value comes from the robot profile given in `robot_profile`. The world and the spawn point come
from launch arguments (hrq_bringup reads them from the hrq_worlds catalogue); an empty
`world_file` keeps the upstream test world.
"""

import os

from ament_index_python.packages import get_package_share_directory
from hrq_sim.gait import gait_path
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

UPSTREAM_SIM_PKG = 'unitree_go2_sim'
UPSTREAM_LAUNCH = 'unitree_go2_launch.py'
UPSTREAM_DESCRIPTION_PKG = 'unitree_go2_description'
UPSTREAM_WORLD = 'worlds/default.sdf'


def _bool(value) -> str:
    return 'true' if value in (True, 'true', 'True', '1', 1) else 'false'


def _xacro_args(camera: dict) -> str:
    mount = camera['mount']
    args = {
        'camera_parent': camera['parent_link'],
        'camera_prefix': camera['frame_prefix'],
        'camera_x': mount['x'], 'camera_y': mount['y'], 'camera_z': mount['z'],
        'camera_roll': mount['roll'], 'camera_pitch': mount['pitch'], 'camera_yaw': mount['yaw'],
        'camera_width': camera['width'], 'camera_height': camera['height'],
        'camera_hfov': camera['horizontal_fov'], 'camera_rate': camera['update_rate'],
        'camera_near': camera['clip']['near'], 'camera_far': camera['clip']['far'],
        'camera_gz_topic': camera['gz_topic'],
    }
    return ' '.join(f'{key}:={value}' for key, value in args.items())


def _launch_setup(context):
    profile_path = LaunchConfiguration('robot_profile').perform(context)
    headless = LaunchConfiguration('headless').perform(context) == 'true'
    with open(profile_path, encoding='utf-8') as handle:
        profile = yaml.safe_load(handle)
    robot, camera, topics = profile['robot'], profile['camera'], profile['topics']

    overlay = os.path.join(get_package_share_directory('hrq_sim'), 'urdf', 'hrq_robot.urdf.xacro')
    world = LaunchConfiguration('world_file').perform(context) or os.path.join(
        get_package_share_directory(UPSTREAM_DESCRIPTION_PKG), UPSTREAM_WORLD)
    if not os.path.isfile(world):
        raise RuntimeError(f'world file not found: {world}')
    spawn = {key: float(LaunchConfiguration(f'spawn_{key}').perform(context))
             for key in ('x', 'y', 'z', 'yaw')}
    if headless:
        world += ' -s --headless-rendering'

    upstream_args = {
        'unitree_go2_description_path': f'{overlay} {_xacro_args(camera)}',
        'world': world,
        'rviz': 'false',
        'robot_name': robot['name'],
        'world_init_x': str(spawn['x']),
        'world_init_y': str(spawn['y']),
        'world_init_z': str(spawn['z']),
        'world_init_heading': str(spawn['yaw']),
    }
    gait = gait_path(robot, os.path.join(get_package_share_directory('hrq_sim'), 'config'))
    if gait:
        upstream_args['gait_file'] = gait
    upstream_args.update({k: _bool(v) for k, v in robot['upstream_sensors'].items()})
    upstream = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory(UPSTREAM_SIM_PKG), 'launch', UPSTREAM_LAUNCH)),
        launch_arguments=upstream_args.items(),
    )

    gz = '/' + camera['gz_topic'].strip('/')
    camera_bridge = Node(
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
    return [upstream, camera_bridge, compressed]


def generate_launch_description() -> LaunchDescription:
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
            description='Spawn height of the trunk, m (world z, ground height included)'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0', description='Spawn heading, rad'),
        DeclareLaunchArgument(
            'gz_ip', default_value='127.0.0.1',
            description='GZ_IP for Gazebo transport; loopback avoids lost topics on '
                        'machines with several network interfaces'),
        SetEnvironmentVariable('GZ_IP', LaunchConfiguration('gz_ip')),
        OpaqueFunction(function=_launch_setup),
    ])
