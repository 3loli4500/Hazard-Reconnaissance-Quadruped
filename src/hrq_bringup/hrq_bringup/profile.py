"""Robot profile loading and the mapping from a profile to subsystem launch arguments.

Pure logic, no ROS imports: the launch files call these functions and pytest tests them.
A robot profile (`config/robots/<robot>.yaml`) holds every robot-specific value (SYS-MOD-03).
"""

import copy
from typing import Any, Dict

import yaml

Profile = Dict[str, Any]

# Keys every robot profile must have: (section, key) -> "number" (> 0), "number or 0" or "text".
REQUIRED = {
    ('robot', 'name'): 'text',
    ('robot', 'sim_launch'): 'text',
    ('robot', 'spawn_height'): 'number',
    ('camera', 'parent_link'): 'text',
    ('camera', 'frame_prefix'): 'text',
    ('camera', 'update_rate'): 'number',
    ('teleop', 'max_linear_x'): 'number',
    ('teleop', 'max_linear_y'): 'number or 0',   # 0: the robot can't move sideways
    ('teleop', 'max_angular_z'): 'number',
    ('teleop', 'speed_limit'): 'number',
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
        if kind.startswith('number'):
            zero_ok = kind == 'number or 0'
            if isinstance(value, bool) or not isinstance(value, (int, float)) or value < 0 \
                    or (value == 0 and not zero_ok):
                bound = '>= 0' if zero_ok else '> 0'
                raise ProfileError(
                    f'{source}: {section}.{key} must be a number {bound}, got {value!r}')
        elif not isinstance(value, str) or not value:
            raise ProfileError(f'{source}: {section}.{key} must be a non-empty string')
    return profile


def load_profile(path: str) -> Profile:
    """Read and validate a robot profile YAML file."""
    with open(path, encoding='utf-8') as handle:
        return validate(yaml.safe_load(handle), source=path)


def with_top_speed(profile: Profile, max_speed: str) -> Profile:
    """Return the profile with the top speed the operator asked for (m/s, forward and back).

    Sideways speed scales with it; turning stays. '' keeps the profile's own speeds. More than
    `teleop.speed_limit`, the fastest speed tested for this robot, is refused.
    """
    if not max_speed:
        return profile
    limit = float(profile['teleop']['speed_limit'])
    try:
        speed = float(max_speed)
    except ValueError:
        speed = -1.0
    if not 0.0 < speed <= limit:
        raise ProfileError(f"max_speed:={max_speed} is not possible: {profile['robot']['name']} "
                           f'is tested up to {limit:g} m/s, so give a number above 0 and up to '
                           f'{limit:g}')
    changed = copy.deepcopy(profile)
    teleop = changed['teleop']
    teleop['max_linear_y'] = teleop['max_linear_y'] * speed / teleop['max_linear_x']
    teleop['max_linear_x'] = speed
    return changed


def teleop_args(profile: Profile) -> Dict[str, str]:
    """Launch arguments for hrq_teleop: speed at full stick from the profile."""
    teleop = profile['teleop']
    return {name: str(float(teleop[name]))
            for name in ('max_linear_x', 'max_linear_y', 'max_angular_z')}


def speed_args(profile: Profile) -> Dict[str, str]:
    """Launch arguments for hrq_sim: the speeds the robot's own controller must allow."""
    args = teleop_args(profile)
    return {name: args[name] for name in ('max_linear_x', 'max_linear_y')}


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


def operator_args(profile: Profile, hazard_blocking: bool) -> Dict[str, str]:
    """Launch arguments for hrq_operator: the robot's position and plain camera topics."""
    return {'pose_topic': profile['topics']['pose'],
            'fallback_image_topic': profile['topics']['image'],
            'hazard_blocking': str(hazard_blocking).lower()}
