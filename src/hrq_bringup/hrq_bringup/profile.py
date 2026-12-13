"""
Robot profile loading and the mapping from a profile to subsystem launch arguments.

Pure logic, no ROS imports: the launch files call these functions and pytest tests them.
A robot profile (`config/robots/<robot>.yaml`) holds every robot-specific value (SYS-MOD-03).
"""

from typing import Any, Dict

import yaml

Profile = Dict[str, Any]

# Keys every robot profile must have: (section, key) -> "number" or "text".
REQUIRED = {
    ('robot', 'name'): 'text',
    ('robot', 'spawn_height'): 'number',
    ('camera', 'parent_link'): 'text',
    ('camera', 'frame_prefix'): 'text',
    ('camera', 'update_rate'): 'number',
    ('teleop', 'max_linear_x'): 'number',
    ('teleop', 'max_linear_y'): 'number',
    ('teleop', 'max_angular_z'): 'number',
    ('topics', 'cmd_vel'): 'text',
    ('topics', 'odom'): 'text',
    ('topics', 'pose'): 'text',
    ('topics', 'image'): 'text',
    ('topics', 'depth'): 'text',
    ('topics', 'camera_info'): 'text',
}


class ProfileError(ValueError):
    """A robot profile is missing a key or holds an invalid value."""


def validate(profile: Profile, source: str = 'profile') -> Profile:
    """Return the profile unchanged if it is valid, else raise ProfileError naming the problem."""
    if not isinstance(profile, dict):
        raise ProfileError(f'{source}: top level must be a mapping')
    for (section, key), kind in REQUIRED.items():
        block = profile.get(section)
        if not isinstance(block, dict) or key not in block:
            raise ProfileError(f'{source}: missing {section}.{key}')
        value = block[key]
        if kind == 'number':
            if isinstance(value, bool) or not isinstance(value, (int, float)) or value <= 0:
                raise ProfileError(
                    f'{source}: {section}.{key} must be a number > 0, got {value!r}')
        elif not isinstance(value, str) or not value:
            raise ProfileError(f'{source}: {section}.{key} must be a non-empty string')
    return profile


def load_profile(path: str) -> Profile:
    """Read and validate a robot profile YAML file."""
    with open(path, encoding='utf-8') as handle:
        return validate(yaml.safe_load(handle), source=path)


def teleop_args(profile: Profile) -> Dict[str, str]:
    """Launch arguments for hrq_teleop: speed at full stick from the profile."""
    teleop = profile['teleop']
    return {name: str(float(teleop[name]))
            for name in ('max_linear_x', 'max_linear_y', 'max_angular_z')}


def safety_args(profile: Profile, hazard_blocking: bool) -> Dict[str, str]:
    """Launch arguments for hrq_safety: the robot's command and position topics."""
    return {'output_topic': profile['topics']['cmd_vel'],
            'pose_topic': profile['topics']['pose'],
            'hazard_blocking': str(hazard_blocking).lower()}


def perception_args(profile: Profile) -> Dict[str, str]:
    """Launch arguments for hrq_perception: the detector reads the robot's camera topic."""
    return {'image_topic': profile['topics']['image']}


def mapping_args(profile: Profile) -> Dict[str, str]:
    """Launch arguments for hrq_mapping: the robot's depth camera and position topics."""
    topics = profile['topics']
    return {'depth_topic': topics['depth'],
            'camera_info_topic': topics['camera_info'],
            'pose_topic': topics['pose']}


def operator_args(profile: Profile, detector: bool, hazard_blocking: bool) -> Dict[str, str]:
    """Launch arguments for hrq_operator; without the detector the video is the plain camera."""
    args = {'pose_topic': profile['topics']['pose'],
            'hazard_blocking': str(hazard_blocking).lower()}
    if not detector:
        args['image_topic'] = profile['topics']['image']
    return args
