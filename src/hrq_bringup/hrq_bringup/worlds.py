"""
World catalogue lookup and the spawn arguments for hrq_sim.

Pure logic, no ROS imports. Each world has a catalogue entry `<catalogue_dir>/<name>.yaml`
(written by hrq_tools import_terrain.py) with its world file and spawn point. Where the robot
spawns depends on the world; how high above the ground depends on the robot
(`robot.spawn_height` in the robot profile), so a new world or a new robot changes one file each
(D-022). The name `upstream` selects the robot simulation's own test world (M1 regression
checks), spawned at its origin on flat ground.
"""

import os
from typing import Any, Dict, List

import yaml

UPSTREAM = 'upstream'
# The upstream test world is a flat plane at z = 0 with the robot at the origin.
UPSTREAM_ENTRY = {'world': UPSTREAM, 'file': '',
                  'spawn': {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'ground_z': 0.0}}
SPAWN_KEYS = ('x', 'y', 'yaw', 'ground_z')


class WorldError(ValueError):
    """A world name is unknown or its catalogue entry is invalid."""


def available(catalogue_dir: str) -> List[str]:
    """Return the selectable world names, `upstream` included."""
    names = []
    if os.path.isdir(catalogue_dir):
        names = sorted(f[:-5] for f in os.listdir(catalogue_dir) if f.endswith('.yaml'))
    return names + [UPSTREAM]


def validate_entry(entry: Any, source: str) -> Dict[str, Any]:
    """Return the entry if it has a world file and a numeric spawn point, else raise."""
    if not isinstance(entry, dict) or not isinstance(entry.get('file'), str) \
            or not entry['file']:
        raise WorldError(f'{source}: needs a non-empty "file"')
    spawn = entry.get('spawn')
    if not isinstance(spawn, dict):
        raise WorldError(f'{source}: needs a "spawn" block')
    for key in SPAWN_KEYS:
        value = spawn.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise WorldError(f'{source}: spawn.{key} must be a number, got {value!r}')
    return entry


def load_world(catalogue_dir: str, package_share: str, name: str) -> Dict[str, Any]:
    """
    Return the catalogue entry for a world name with `file` made absolute.

    `package_share` is the share folder the entry's relative `file` is resolved against.
    """
    if name == UPSTREAM:
        return dict(UPSTREAM_ENTRY)
    path = os.path.join(catalogue_dir, f'{name}.yaml')
    if not os.path.isfile(path):
        raise WorldError(f'unknown world "{name}"; available: '
                         f'{", ".join(available(catalogue_dir))}')
    with open(path, encoding='utf-8') as handle:
        entry = validate_entry(yaml.safe_load(handle), path)
    entry = dict(entry)
    entry['file'] = os.path.join(package_share, entry['file'])
    return entry


def sim_args(entry: Dict[str, Any], spawn_height: float) -> Dict[str, str]:
    """Launch arguments for hrq_sim: world file and spawn pose (z = ground + robot height)."""
    spawn = entry['spawn']
    return {
        'world_file': entry['file'],
        'spawn_x': str(float(spawn['x'])),
        'spawn_y': str(float(spawn['y'])),
        'spawn_z': str(float(spawn['ground_z']) + float(spawn_height)),
        'spawn_yaw': str(float(spawn['yaw'])),
    }
