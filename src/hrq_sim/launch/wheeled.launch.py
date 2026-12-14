"""Start Gazebo with a wheeled robot that is driven by Gazebo's own plugins.

The robot profile names the model (`robot.model`, a file in hrq_sim/urdf). The model must take the
xacro arguments below and publish its position, so a new wheeled robot needs a model and a
profile, but no launch file. Included by sim.launch.py, which passes every argument.
"""

import os

from ament_index_python.packages import get_package_share_directory
from hrq_sim.camera import camera_xacro_args
from hrq_sim.robot_launch import gz_world_args, ROBOT_LAUNCH_ARGS
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml

FLAT_WORLD = 'empty.sdf'   # comes with Gazebo; used when no world is given


def _robot_description(profile: dict, args: dict) -> str:
    """Return the robot's URDF, filled in from the profile."""
    topics = profile['topics']
    mappings = {
        **camera_xacro_args(profile['camera']),
        'cmd_vel_topic': topics['cmd_vel'],
        'odom_topic': topics['odom'],
        'pose_topic': topics['pose'],
        'max_linear_x': args['max_linear_x'],
        'max_angular_z': profile['teleop']['max_angular_z'],
    }
    model = os.path.join(get_package_share_directory('hrq_sim'), 'urdf', profile['robot']['model'])
    return xacro.process_file(model, mappings={k: str(v) for k, v in mappings.items()}).toxml()


def _launch_setup(context):
    """Start Gazebo, put the robot in and connect its topics."""
    args = {name: LaunchConfiguration(name).perform(context) for name in ROBOT_LAUNCH_ARGS}
    with open(args['robot_profile'], encoding='utf-8') as handle:
        profile = yaml.safe_load(handle)
    topics = profile['topics']
    world = gz_world_args(args['world_file'] or FLAT_WORLD, args['headless'] == 'true')

    return [
        SetParameter(name='use_sim_time', value=True),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': f'{world} -r'}.items()),
        # Publishes the fixed frames, such as body to camera, that the hazard list needs.
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': ParameterValue(
                 _robot_description(profile, args), value_type=str)}]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', profile['robot']['name'], '-topic', 'robot_description',
                        '-x', args['spawn_x'], '-y', args['spawn_y'], '-z', args['spawn_z'],
                        '-Y', args['spawn_yaw']]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='robot_bridge',
             output='screen',
             arguments=[
                 '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                 f"{topics['cmd_vel']}@geometry_msgs/msg/Twist]gz.msgs.Twist",
                 f"{topics['odom']}@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                 f"{topics['pose']}@nav_msgs/msg/Odometry[gz.msgs.Odometry"]),
    ]


def generate_launch_description() -> LaunchDescription:
    """Declare the arguments every robot launch file takes and start this robot."""
    return LaunchDescription([DeclareLaunchArgument(name) for name in ROBOT_LAUNCH_ARGS]
                             + [OpaqueFunction(function=_launch_setup)])
