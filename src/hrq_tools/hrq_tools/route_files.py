"""
Read the scene a test route must respect, and read or write the route file (SYS-SIM-04).

File I/O only (no ROS); the route rules are in hrq_tools.route. Reads from the hrq_worlds folder:
hazards.yaml (hazards and distractors), the terrain model (map bounds), the world catalogue
(spawn point), the rocks model and zones.yaml (zone areas and the embankment).
"""

import os
from typing import Any, Dict, List, Tuple

from hrq_tools.object_layout import check_classes, read_yaml
from hrq_tools.objects import validate_objects
from hrq_tools.route import Clearance, PassShape, Point, Scene, View
from hrq_tools.terrain import load_terrain, parse_offset, read_files, terrain_bounds
from hrq_tools.zones import embankment_polygon, rock_poses, validate_zones
import yaml


def load_scene(worlds_dir: str, build_cfg: Dict[str, Any]) -> Scene:
    """
    Read every object, rock, zone and the spawn point of the world build_cfg names.

    build_cfg is the build_objects configuration (file names and class table). Raises
    ObjectError, ZoneError, TerrainError, OSError or yaml.YAMLError on unreadable input.
    """
    classes = build_cfg['classes']
    check_classes(classes)
    objects = validate_objects(read_yaml(os.path.join(worlds_dir, build_cfg['hazards_file'])),
                               {name: spec['hazard'] for name, spec in classes.items()})
    terrain_dir = os.path.join(worlds_dir, 'models', build_cfg['terrain_model'])
    terrain = load_terrain(terrain_dir)
    offset = parse_offset(read_files(terrain_dir)[terrain.world_file].decode('utf-8'))
    catalogue = read_yaml(os.path.join(worlds_dir, 'config', 'worlds',
                                       f'{build_cfg["world"]}.yaml'))
    with open(os.path.join(worlds_dir, 'models', build_cfg['rocks_model'], 'model.sdf'),
              encoding='utf-8') as handle:
        rocks = [(x, y) for x, y, _ in rock_poses(handle.read())]
    zones = validate_zones(read_yaml(os.path.join(worlds_dir, build_cfg['zones_file'])))
    return Scene(
        bounds=terrain_bounds(terrain, offset),
        hazards={o['id']: (float(o['x']), float(o['y'])) for o in objects if o['is_hazard']},
        distractors={o['id']: (float(o['x']), float(o['y']))
                     for o in objects if not o['is_hazard']},
        rocks=rocks,
        keep_out=[embankment_polygon(z['embankment']) for z in zones if 'embankment' in z],
        zones={z['name']: [tuple(map(float, p)) for p in z['polygon']] for z in zones},
        spawn=(float(catalogue['spawn']['x']), float(catalogue['spawn']['y'])))


def rules(cfg: Dict[str, Any]) -> Tuple[Clearance, View, PassShape]:
    """Return the route rules of a route.yaml configuration."""
    return Clearance(**cfg['clearance']), View(**cfg['view']), PassShape(**cfg['pass'])


def route_text(header: str, waypoints: List[Point], passes: Dict[int, str]) -> str:
    """Return the test_route.yaml text: the header, then one flow-style line per waypoint."""
    lines = [header, 'waypoints:\n']
    for i, (x, y) in enumerate(waypoints):
        name = 'start' if i == 0 else 'finish' if i == len(waypoints) - 1 else f'wp_{i:03d}'
        extra = f', passes: {passes[i]}' if i in passes else ''
        lines.append(f'  - {{name: {name}, x: {x:.2f}, y: {y:.2f}{extra}}}\n')
    return ''.join(lines)


def read_route(path: str) -> Any:
    """Load a route file (parse it with hrq_tools.route.parse_route)."""
    with open(path, encoding='utf-8') as handle:
        return yaml.safe_load(handle)
