"""HRQ developer view: Foxglove bridge (SYS-OPV-06).

Replaceable on purpose (D-018): `hrq.launch.py` includes this file when `enable_devview:=true`.
A future HRQ visualisation tool gets its own launch file in place of this one; it reads the same
standard ROS topics.
"""

import os

from ament_index_python.packages import get_package_share_directory
from hrq_bringup.ports import port_is_free
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _bridge(context):
    """Start the bridge, or explain why not when its port is taken."""
    config = LaunchConfiguration('devview_config').perform(context)
    with open(config, encoding='utf-8') as handle:
        params = yaml.safe_load(handle)['foxglove_bridge']['ros__parameters']
    url = f"ws://{params['address']}:{params['port']}"
    if not port_is_free(params['address'], params['port']):
        return [LogInfo(msg=f'ERROR: developer view NOT started, another program already uses '
                            f'{url}. Foxglove would connect to that program, not to HRQ. '
                            f'Change `port` in {config}')]
    return [LogInfo(msg=f'developer view: connect Foxglove to {url}'),
            Node(package='foxglove_bridge', executable='foxglove_bridge', name='foxglove_bridge',
                 output='screen', parameters=[config])]


def generate_launch_description() -> LaunchDescription:
    """Start the Foxglove bridge for the developer view."""
    default_config = os.path.join(
        get_package_share_directory('hrq_bringup'), 'config', 'devview.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('devview_config', default_value=default_config,
                              description='foxglove_bridge parameter file'),
        OpaqueFunction(function=_bridge),
    ])
