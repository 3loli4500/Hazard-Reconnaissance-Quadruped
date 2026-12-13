"""HRQ teleoperation: joystick driver, joystick-to-velocity, and the latched e-stop.

Robot-agnostic. The controller mapping comes from `controller_config`; speed scales from launch
arguments (the robot profile passes them, SYS-MOD-03); topics from launch arguments.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def generate_launch_description() -> LaunchDescription:
    """Start the joystick driver, the velocity node and the e-stop node."""
    share = get_package_share_directory('hrq_teleop')
    with open(os.path.join(share, 'config', 'speed_limits.yaml'), encoding='utf-8') as handle:
        limits = yaml.safe_load(handle)

    controller_config = LaunchConfiguration('controller_config')
    joy_topic = LaunchConfiguration('joy_topic')
    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    estop_topic = LaunchConfiguration('estop_topic')

    def number(name: str) -> ParameterValue:
        return ParameterValue(LaunchConfiguration(name), value_type=float)

    return LaunchDescription([
        DeclareLaunchArgument(
            'controller_config', default_value=os.path.join(share, 'config', 'dualsense.yaml'),
            description='Controller mapping file (joy_node, teleop_twist_joy_node, estop_node)'),
        DeclareLaunchArgument('joy_topic', default_value='/joy'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/hrq/cmd_vel_teleop'),
        DeclareLaunchArgument('estop_topic', default_value='/hrq/estop'),
        DeclareLaunchArgument('max_linear_x', default_value=str(limits['max_linear_x']),
                              description='m/s at full stick, forward/back'),
        DeclareLaunchArgument('max_linear_y', default_value=str(limits['max_linear_y']),
                              description='m/s at full stick, sideways'),
        DeclareLaunchArgument('max_angular_z', default_value=str(limits['max_angular_z']),
                              description='rad/s at full stick, turning'),
        DeclareLaunchArgument('enable_joy', default_value='true',
                              description='false: no joystick driver (tests inject /joy)'),
        Node(
            package='joy', executable='joy_node', name='joy_node',
            parameters=[controller_config],
            remappings=[('/joy', joy_topic)],
            condition=IfCondition(LaunchConfiguration('enable_joy'))),
        Node(
            package='teleop_twist_joy', executable='teleop_node', name='teleop_twist_joy_node',
            parameters=[controller_config, {
                'scale_linear.x': number('max_linear_x'),
                'scale_linear.y': number('max_linear_y'),
                'scale_angular.yaw': number('max_angular_z'),
                'publish_stamped_twist': False,
            }],
            remappings=[('/joy', joy_topic), ('/cmd_vel', cmd_vel_topic)]),
        Node(
            package='hrq_teleop', executable='estop_node', name='estop_node',
            parameters=[controller_config, {'joy_topic': joy_topic, 'estop_topic': estop_topic}]),
    ])
