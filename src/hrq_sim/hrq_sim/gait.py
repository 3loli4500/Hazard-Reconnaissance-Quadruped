"""Find the gait file a robot profile asks for. No ROS imports."""

import os
from typing import Any, Dict


def gait_path(robot: Dict[str, Any], config_dir: str) -> str:
    """
    Return the path of robot.gait_file in config_dir, or '' for the upstream gait.

    robot is the `robot` section of a robot profile.
    """
    name = robot.get('gait_file') or ''
    if not name:
        return ''
    path = os.path.join(config_dir, name)
    if not os.path.isfile(path):
        raise FileNotFoundError(f'robot.gait_file: {path} not found')
    return path
