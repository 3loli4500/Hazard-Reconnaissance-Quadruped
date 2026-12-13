"""HRQ operator screen launch.

Robot-agnostic: values come from the config file; the robot profile passes the robot's position
and camera topics, and the main launch file whether hazard blocking is on (SYS-MOD-03).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

TEXT_ARGS = ('address', 'fallback_image_topic', 'pose_topic')


def generate_launch_description() -> LaunchDescription:
    """Start the operator screen with the given topics and address."""
    default_config = os.path.join(
        get_package_share_directory('hrq_operator'), 'config', 'operator.yaml')
    with open(default_config, encoding='utf-8') as handle:
        defaults = yaml.safe_load(handle)['/**']['ros__parameters']
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config,
                              description='Operator screen parameter file'),
        *[DeclareLaunchArgument(name, default_value=defaults[name],
                                description=f'Overrides {name} from the config file')
          for name in TEXT_ARGS],
        DeclareLaunchArgument('hazard_blocking', default_value=str(defaults['hazard_blocking']),
                              description='false: the page warns that hazard protection is off'),
        Node(
            package='hrq_operator', executable='operator_node', name='operator_screen',
            output='screen',
            parameters=[LaunchConfiguration('config'),
                        {name: LaunchConfiguration(name) for name in TEXT_ARGS},
                        {'hazard_blocking': ParameterValue(
                            LaunchConfiguration('hazard_blocking'), value_type=bool)}]),
    ])
