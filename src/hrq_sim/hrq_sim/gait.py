"""Find the gait file a robot profile asks for, at the speed asked for. No ROS imports."""

import os
import tempfile
from typing import Any, Dict

import yaml


def gait_path(robot: Dict[str, Any], config_dir: str) -> str:
    """Return the path of robot.gait_file in config_dir, or '' for the upstream gait.

    robot is the `robot` section of a robot profile.
    """
    name = robot.get('gait_file') or ''
    if not name:
        return ''
    path = os.path.join(config_dir, name)
    if not os.path.isfile(path):
        raise FileNotFoundError(f'robot.gait_file: {path} not found')
    return path


def gait_for_speed(path: str, max_linear_x: float, max_linear_y: float) -> str:
    """Return a gait file that allows these speeds (m/s).

    The walking controller cuts every command to the speeds in its gait file. If the file at path
    is fast enough it is used as it is; otherwise a temporary copy gets the higher speeds.
    """
    with open(path, encoding='utf-8') as handle:
        content = yaml.safe_load(handle)
    gait = content['/**']['ros__parameters']['gait']
    wanted = {'max_linear_velocity_x': max_linear_x, 'max_linear_velocity_y': max_linear_y}
    if all(gait[key] >= value for key, value in wanted.items()):
        return path
    gait.update({key: max(gait[key], value) for key, value in wanted.items()})
    with tempfile.NamedTemporaryFile('w', prefix='hrq_gait_', suffix='.yaml', delete=False,
                                     encoding='utf-8') as handle:
        yaml.safe_dump(content, handle)
    return handle.name
