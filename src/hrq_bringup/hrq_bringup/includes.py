"""
Include a subsystem launch file without leaking its arguments into the next one.

Launch arguments are global: without a scope, a `config` argument declared by one subsystem is
already set when the next subsystem declares its own, which then silently gets the wrong file.
"""

import os
from typing import Dict

from ament_index_python.packages import get_package_share_directory
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def include_file(path: str, arguments: Dict[str, str]) -> IncludeLaunchDescription:
    """Include a launch file; what it sets stays visible to everything started after it."""
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=list(arguments.items()))


def include_file_scoped(path: str, arguments: Dict[str, str]) -> GroupAction:
    """Include a launch file that sees earlier settings but keeps its own to itself."""
    return GroupAction([include_file(path, arguments)], scoped=True, forwarding=True)


def package_launch(package: str, launch_file: str) -> str:
    """Return the path of an installed launch file."""
    return os.path.join(get_package_share_directory(package), 'launch', launch_file)
