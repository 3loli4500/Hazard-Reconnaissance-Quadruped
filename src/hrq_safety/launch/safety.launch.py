"""HRQ safety filter launch.

Robot-agnostic: limits come from the config file; topics from the config file or from launch
arguments (the robot profile passes the robot's command topic, SYS-MOD-03).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml

TOPIC_ARGS = ('input_topic', 'output_topic', 'estop_topic', 'pose_topic')


def generate_launch_description() -> LaunchDescription:
    """Start the safety filter with the given topics."""
    default_config = os.path.join(
        get_package_share_directory('hrq_safety'), 'config', 'safety.yaml')
    with open(default_config, encoding='utf-8') as handle:
        defaults = yaml.safe_load(handle)['/**']['ros__parameters']
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config,
                              description='Safety filter parameter file'),
        *[DeclareLaunchArgument(name, default_value=defaults[name],
                                description=f'Overrides {name} from the config file')
          for name in TOPIC_ARGS],
        DeclareLaunchArgument('hazard_blocking', default_value=str(defaults['hazard_blocking']),
                              description='false: ignore hazards (no detector or hazard list)'),
        Node(
            package='hrq_safety', executable='safety_filter', name='safety_filter',
            output='screen',
            parameters=[LaunchConfiguration('config'),
                        {name: LaunchConfiguration(name) for name in TOPIC_ARGS},
                        {'hazard_blocking': ParameterValue(
                            LaunchConfiguration('hazard_blocking'), value_type=bool)}]),
    ])
