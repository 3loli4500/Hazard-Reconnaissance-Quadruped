"""
HRQ simulation: the upstream robot simulation plus HRQ's camera overlay.

Wraps the upstream launch file without editing it (D-013): our overlay xacro and its arguments go
in through `unitree_go2_description_path`, and Gazebo flags through `world`. Every robot-specific
value comes from the robot profile given in `robot_profile`.
"""

import os

from ament_index_python.packages import get_package_share_directory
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
    world = os.path.join(get_package_share_directory(UPSTREAM_DESCRIPTION_PKG), UPSTREAM_WORLD)
    if headless:
        world += ' -s --headless-rendering'

    upstream_args = {
        'unitree_go2_description_path': f'{overlay} {_xacro_args(camera)}',
        'world': world,
        'rviz': 'false',
        'robot_name': robot['name'],
        'world_init_x': str(robot['spawn']['x']),
        'world_init_y': str(robot['spawn']['y']),
        'world_init_z': str(robot['spawn']['z']),
        'world_init_heading': str(robot['spawn']['yaw']),
    }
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
    actions = [upstream, camera_bridge, compressed]
    if LaunchConfiguration('pointcloud').perform(context) == 'true':
        # Own process: about 10 MB per cloud at 640x480 must not slow the image bridge.
        actions.append(Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='hrq_camera_points_bridge',
            output='screen',
            arguments=[f'{gz}/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked'],
            remappings=[(f'{gz}/points', topics['points'])],
        ))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            'robot_profile',
            description='Path to the robot profile YAML (hrq_bringup/config/robots/<robot>.yaml)'),
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='true: Gazebo server only, no window'),
        DeclareLaunchArgument(
            'pointcloud', default_value='false',
            description='true: also bridge the camera point cloud (heavy, developer view)'),
        DeclareLaunchArgument(
            'gz_ip', default_value='127.0.0.1',
            description='GZ_IP for Gazebo transport; loopback avoids lost topics on '
                        'machines with several network interfaces'),
        SetEnvironmentVariable('GZ_IP', LaunchConfiguration('gz_ip')),
        OpaqueFunction(function=_launch_setup),
    ])
