"""
HRQ developer view: Foxglove bridge (SYS-OPV-06).

Replaceable on purpose (D-018): `hrq.launch.py` includes this file when `enable_devview:=true`.
A future HRQ visualisation tool gets its own launch file in place of this one; it reads the same
standard ROS topics.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    default_config = os.path.join(
        get_package_share_directory('hrq_bringup'), 'config', 'devview.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('devview_config', default_value=default_config,
                              description='foxglove_bridge parameter file'),
        Node(package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
             output='screen', parameters=[LaunchConfiguration('devview_config')]),
    ])
