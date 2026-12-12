"""
Hazard and distractor objects: load `hazards.yaml`, check the layout, place objects on the ground.

Pure logic, no ROS imports; unit tested with pytest. Coordinates are world metres (the frame of
the terrain model in hrq_worlds). A hazards file looks like:

    objects:
      - {id: hz_01, class: at_mine, x: 20.0, y: 30.0, yaw: 0.4, is_hazard: true,
         variant: olive, buried: 0.3}
      - {id: dx_01, class: can, x: 22.0, y: 33.0, yaw: 1.2, is_hazard: false}

`variant` (a colour, or a rock mesh number), `buried` (share of the height below ground,
0 to 0.6) and `scale` (size factor, 0.25 to 4; default 1) are optional. Which classes exist and
whether each is a hazard comes from the caller's class table (build_objects.yaml), so the file
cannot call a can a hazard.
"""

from dataclasses import dataclass
import math
from typing import Any, Dict, List, Mapping, Optional, Sequence, Tuple

from hrq_tools.terrain import height_at, Terrain, TerrainError
import numpy as np

Offset = Tuple[float, float, float]
MAX_BURIED = 0.6
SCALE_RANGE = (0.25, 4.0)
REQUIRED = ('id', 'class', 'x', 'y', 'yaw', 'is_hazard')


class ObjectError(ValueError):
    """The hazards file is malformed or breaks a placement rule."""


@dataclass
class Rules:
    """Placement rules every layout must meet (m)."""

    min_spacing_m: float        # between any two objects
    min_spawn_m: float          # from the robot spawn point
    min_rock_m: float           # from every rock of the rocky zone (centre to centre)
    edge_margin_m: float        # inside the terrain edge
    min_hazards: int
    min_distractors: int


@dataclass
class Placed:
    """World pose of one object, as written into the world file (name = its id)."""

    name: str
    cls: str
    is_hazard: bool
    variant: Optional[str]
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float


def validate_objects(data: Any, classes: Mapping[str, bool]) -> List[Dict[str, Any]]:
    """
    Check a loaded hazards file and return its objects.

    classes maps each known class name to whether it is a hazard. Raises ObjectError naming the
    first problem.
    """
    if not isinstance(data, dict) or not isinstance(data.get('objects'), list):
        raise ObjectError('the file needs a top-level "objects" list')
    seen = set()
    result = []
    for i, obj in enumerate(data['objects']):
        where = f'object {i + 1}'
        if not isinstance(obj, dict):
            raise ObjectError(f'{where}: must be a mapping')
        missing = [k for k in REQUIRED if k not in obj]
        if missing:
            raise ObjectError(f'{where}: missing {", ".join(missing)}')
        oid = str(obj['id'])
        where = f'object {oid}'
        if oid in seen:
            raise ObjectError(f'{where}: duplicate id')
        seen.add(oid)
        if obj['class'] not in classes:
            raise ObjectError(f'{where}: unknown class {obj["class"]!r} '
                              f'(known: {", ".join(sorted(classes))})')
        if not isinstance(obj['is_hazard'], bool) or obj['is_hazard'] != classes[obj['class']]:
            raise ObjectError(f'{where}: is_hazard must be {classes[obj["class"]]} for class '
                              f'{obj["class"]}')
        for key in ('x', 'y', 'yaw'):
            if not isinstance(obj[key], (int, float)) or isinstance(obj[key], bool):
                raise ObjectError(f'{where}: {key} must be a number')
        buried = obj.get('buried', 0.0)
        if not isinstance(buried, (int, float)) or not 0.0 <= buried <= MAX_BURIED:
            raise ObjectError(f'{where}: buried must be between 0 and {MAX_BURIED}')
        scale = obj.get('scale', 1.0)
        if not isinstance(scale, (int, float)) or not SCALE_RANGE[0] <= scale <= SCALE_RANGE[1]:
            raise ObjectError(f'{where}: scale must be between {SCALE_RANGE[0]:g} and '
                              f'{SCALE_RANGE[1]:g}')
        result.append(dict(obj, id=oid, buried=float(buried), scale=float(scale)))
    return result


def terrain_bounds(terrain: Terrain, offset: Offset) -> Tuple[float, float, float, float]:
    """Return the terrain's (min x, max x, min y, max y) in world metres."""
    return (offset[0] - terrain.size_x / 2.0, offset[0] + terrain.size_x / 2.0,
            offset[1] - terrain.size_y / 2.0, offset[1] + terrain.size_y / 2.0)


def placement_errors(objects: Sequence[Dict[str, Any]], terrain: Terrain, offset: Offset,
                     spawn: Tuple[float, float], rocks: Sequence[Tuple[float, float]],
                     rules: Rules) -> List[str]:
    """Return every rule the layout breaks (empty = the layout is fine)."""
    errors = []
    hazards = sum(1 for o in objects if o['is_hazard'])
    distractors = len(objects) - hazards
    if hazards < rules.min_hazards:
        errors.append(f'{hazards} hazards, needs >= {rules.min_hazards}')
    if distractors < rules.min_distractors:
        errors.append(f'{distractors} distractors, needs >= {rules.min_distractors}')
    x0, x1, y0, y1 = terrain_bounds(terrain, offset)
    m = rules.edge_margin_m
    rock_xy = np.array(rocks, dtype=float).reshape(-1, 2)
    for i, o in enumerate(objects):
        x, y = o['x'], o['y']
        if not (x0 + m <= x <= x1 - m and y0 + m <= y <= y1 - m):
            errors.append(f'{o["id"]}: ({x:g}, {y:g}) is not {m:g} m inside the terrain edge')
        d_spawn = math.hypot(x - spawn[0], y - spawn[1])
        if d_spawn < rules.min_spawn_m:
            errors.append(f'{o["id"]}: {d_spawn:.1f} m from the spawn point, '
                          f'needs >= {rules.min_spawn_m:g}')
        if len(rock_xy):
            d_rock = float(np.min(np.hypot(rock_xy[:, 0] - x, rock_xy[:, 1] - y)))
            if d_rock < rules.min_rock_m:
                errors.append(f'{o["id"]}: {d_rock:.2f} m from a rock, '
                              f'needs >= {rules.min_rock_m:g}')
        for other in objects[i + 1:]:
            d = math.hypot(x - other['x'], y - other['y'])
            if d < rules.min_spacing_m:
                errors.append(f'{o["id"]} and {other["id"]}: {d:.1f} m apart, '
                              f'needs >= {rules.min_spacing_m:g}')
    return errors


def _rotation_to_rpy(r: np.ndarray) -> Tuple[float, float, float]:
    """Return (roll, pitch, yaw) of a rotation (SDF order: R = Rz(yaw) Ry(pitch) Rx(roll))."""
    pitch = math.asin(max(-1.0, min(1.0, -r[2, 0])))
    return math.atan2(r[2, 1], r[2, 2]), pitch, math.atan2(r[1, 0], r[0, 0])


def surface_rotation(normal: Sequence[float], yaw: float) -> np.ndarray:
    """Rotation that turns an object by yaw, then tilts its z axis onto the ground normal."""
    n = np.asarray(normal, dtype=float)
    n = n / np.linalg.norm(n)
    c, s = math.cos(yaw), math.sin(yaw)
    rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    axis = np.cross([0.0, 0.0, 1.0], n)
    sin_a, cos_a = np.linalg.norm(axis), float(n[2])
    if sin_a < 1e-12:
        return rz
    k = axis / sin_a
    kx = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    tilt = np.eye(3) + sin_a * kx + (1.0 - cos_a) * kx @ kx            # Rodrigues
    return tilt @ rz


def ground_normal(terrain: Terrain, offset: Offset, x: float, y: float,
                  step_m: float) -> Tuple[float, float, float]:
    """Return the terrain's unit normal at (x, y), from heights step_m either side."""
    dzdx = (height_at(terrain, offset, x + step_m, y)
            - height_at(terrain, offset, x - step_m, y)) / (2.0 * step_m)
    dzdy = (height_at(terrain, offset, x, y + step_m)
            - height_at(terrain, offset, x, y - step_m)) / (2.0 * step_m)
    n = np.array([-dzdx, -dzdy, 1.0])
    return tuple(n / np.linalg.norm(n))


def place(obj: Dict[str, Any], terrain: Terrain, offset: Offset, height_m: float,
          normal_step_m: float) -> Placed:
    """
    Put one object on the ground at its (x, y): flush with the slope, sunk by its buried share.

    height_m is the object's height as it lies (its mesh's z extent). The model origin is the
    bottom centre of the object.
    """
    try:
        z = height_at(terrain, offset, obj['x'], obj['y'])
        normal = ground_normal(terrain, offset, obj['x'], obj['y'], normal_step_m)
    except TerrainError as error:
        raise ObjectError(f'object {obj["id"]}: {error}') from error
    rotation = surface_rotation(normal, float(obj['yaw']))
    roll, pitch, yaw = _rotation_to_rpy(rotation)
    sink = obj.get('buried', 0.0) * height_m
    variant = obj.get('variant')
    return Placed(obj['id'], obj['class'], obj['is_hazard'],
                  None if variant is None else str(variant), float(obj['x']), float(obj['y']),
                  z - sink, roll, pitch, yaw)


def angle_diff(a: float, b: float) -> float:
    """Smallest absolute difference between two angles, rad."""
    return abs((a - b + math.pi) % (2.0 * math.pi) - math.pi)


def pose_errors(expected: Placed, actual: Sequence[float], max_xy_m: float, max_z_m: float,
                max_angle_rad: float) -> List[str]:
    """Compare a world pose (x, y, z, roll, pitch, yaw) with where the object should be."""
    x, y, z, roll, pitch, yaw = actual
    errors = []
    d_xy = math.hypot(x - expected.x, y - expected.y)
    if d_xy > max_xy_m:
        errors.append(f'position off by {d_xy:.3f} m')
    if abs(z - expected.z) > max_z_m:
        errors.append(f'height off by {z - expected.z:+.3f} m')
    got = _rotation_to_rpy(_rpy_to_rotation(roll, pitch, yaw))
    want = (expected.roll, expected.pitch, expected.yaw)
    worst = max(angle_diff(g, w) for g, w in zip(got, want))
    if worst > max_angle_rad:
        errors.append(f'orientation off by {worst:.3f} rad')
    return errors


def _rpy_to_rotation(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])
