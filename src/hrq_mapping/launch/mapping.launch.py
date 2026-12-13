"""HRQ hazard list launch.

Robot-agnostic: values come from the config file; the robot profile passes the robot's camera
and position topics (SYS-MOD-03).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

TOPIC_ARGS = ('depth_topic', 'camera_info_topic', 'pose_topic')


def generate_launch_description() -> LaunchDescription:
    """Start the hazard list with the given topics."""
    default_config = os.path.join(
        get_package_share_directory('hrq_mapping'), 'config', 'hazard_list.yaml')
    with open(default_config, encoding='utf-8') as handle:
        defaults = yaml.safe_load(handle)['/**']['ros__parameters']
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config,
                              description='Hazard list parameter file'),
        *[DeclareLaunchArgument(name, default_value=defaults[name],
                                description=f'Overrides {name} from the config file')
          for name in TOPIC_ARGS],
        Node(
            package='hrq_mapping', executable='hazard_list_node', name='hazard_list',
            output='screen',
            parameters=[LaunchConfiguration('config'),
                        {name: LaunchConfiguration(name) for name in TOPIC_ARGS}]),
    ])
