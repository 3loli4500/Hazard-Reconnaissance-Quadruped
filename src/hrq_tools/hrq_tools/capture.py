"""
Choose camera poses and lighting for the dataset capture (BR-12). No ROS, no Gazebo.

Poses imitate the robot's camera: at its height above the ground, tilted with the slope and by
the mount pitch, with small random changes for the walking motion.
"""

from dataclasses import dataclass
import math
import re
from typing import Any, Dict, List, Optional, Sequence, Tuple

from hrq_tools.objects import ground_normal, surface_rotation
from hrq_tools.terrain import height_at, Terrain, terrain_bounds
from hrq_tools.zones import inside
import numpy as np

Point = Tuple[float, float]


class CaptureError(ValueError):
    """The configuration or the world doesn't allow a capture."""


@dataclass
class Ground:
    """Where the camera may stand."""

    terrain: Terrain
    offset: Tuple[float, float, float]
    obstacles: Sequence[Tuple[float, float, float]]   # x, y, distance to keep (m)
    keep_out: Sequence[Sequence[Point]]
    edge_margin_m: float


@dataclass
class Mount:
    """The robot camera: height above the ground while standing, and pitch (down is positive)."""

    height_m: float
    pitch: float


@dataclass
class View:
    """One camera pose and what it was aimed at."""

    position: np.ndarray
    rotation: np.ndarray                    # camera axes (x forward, y left, z up) in the world
    target: Optional[str]                   # object id, or None for open ground


def mount_from_profile(profile: Dict[str, Any]) -> Mount:
    """Return the camera mount of a robot profile YAML from hrq_bringup."""
    try:
        mount = profile['camera']['mount']
        return Mount(float(profile['robot']['stand_height']) + float(mount['z']),
                     float(mount['pitch']))
    except (KeyError, TypeError) as error:
        raise CaptureError(f'robot profile: missing {error}; needs robot.stand_height and '
                           'camera.mount') from error


def _rotation(roll: float, pitch: float) -> np.ndarray:
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    return (np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
            @ np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]]))


def quaternion(r: np.ndarray) -> Tuple[float, float, float, float]:
    """Return a rotation matrix as a unit quaternion, ordered w, x, y, z."""
    k = np.array([
        [r[0, 0] + r[1, 1] + r[2, 2], 0.0, 0.0, 0.0],
        [r[2, 1] - r[1, 2], r[0, 0] - r[1, 1] - r[2, 2], 0.0, 0.0],
        [r[0, 2] - r[2, 0], r[1, 0] + r[0, 1], r[1, 1] - r[0, 0] - r[2, 2], 0.0],
        [r[1, 0] - r[0, 1], r[2, 0] + r[0, 2], r[2, 1] + r[1, 2], r[2, 2] - r[0, 0] - r[1, 1]]])
    _, vectors = np.linalg.eigh(k)                    # uses the lower triangle
    q = vectors[:, -1]
    return tuple(float(c) for c in (q if q[0] >= 0 else -q))


def allowed(ground: Ground, x: float, y: float) -> bool:
    """Return whether the camera may stand at (x, y): on the map and clear of obstacles."""
    x0, x1, y0, y1 = terrain_bounds(ground.terrain, ground.offset)
    m = ground.edge_margin_m
    if not (x0 + m <= x <= x1 - m and y0 + m <= y <= y1 - m):
        return False
    if any(math.hypot(x - ox, y - oy) < keep for ox, oy, keep in ground.obstacles):
        return False
    return not any(bool(inside(polygon, x, y)) for polygon in ground.keep_out)


def camera_view(ground: Ground, mount: Mount, x: float, y: float, yaw: float,
                jitter: Dict[str, Any], rng: np.random.Generator,
                target: Optional[str] = None) -> View:
    """Return the robot camera's pose at (x, y), heading yaw, with a little walking motion."""
    step = float(jitter['slope_step_m'])
    normal = ground_normal(ground.terrain, ground.offset, x, y, step)
    tilt = float(jitter['tilt_rad'])
    body = surface_rotation(normal, yaw)
    rotation = body @ _rotation(rng.uniform(-tilt, tilt), mount.pitch + rng.uniform(-tilt, tilt))
    height = mount.height_m + rng.uniform(-1.0, 1.0) * float(jitter['height_m'])
    z = height_at(ground.terrain, ground.offset, x, y) + height
    return View(np.array([x, y, z]), rotation, target)


def sample_view(ground: Ground, mount: Mount, objects: Sequence[Dict[str, Any]],
                cfg: Dict[str, Any], rng: np.random.Generator,
                rocks: Sequence[Point] = ()) -> View:
    """
    Return one random view: at a hazard, a distractor, a scattered rock, or over open ground.

    objects are hazards.yaml entries. cfg is the `views` block of capture_dataset.yaml; only with a
    `rock` share is the camera aimed at rocks.
    """
    shares = cfg['shares']
    kinds = list(shares)
    weights = np.array([float(shares[k]) for k in kinds])
    for _ in range(int(cfg['max_tries'])):
        kind = kinds[rng.choice(len(kinds), p=weights / weights.sum())]
        yaw = rng.uniform(-math.pi, math.pi)
        if kind == 'open_ground':
            x0, x1, y0, y1 = terrain_bounds(ground.terrain, ground.offset)
            x, y, target = rng.uniform(x0, x1), rng.uniform(y0, y1), None
        else:
            choices = [o for o in objects if o['is_hazard'] == (kind == 'hazard')]
            if kind == 'rock':
                choices = [{'id': 'rock', 'class': 'rock', 'x': x, 'y': y} for x, y in rocks]
            obj = choices[rng.integers(len(choices))]
            far = float(cfg['max_distance_m'].get(obj['class'], cfg['max_distance_m']['default']))
            distance = rng.uniform(float(cfg['min_distance_m']), far)
            x, y = obj['x'] - distance * math.cos(yaw), obj['y'] - distance * math.sin(yaw)
            yaw += rng.uniform(-1.0, 1.0) * float(cfg['max_bearing_rad'])
            target = obj['id']
        if allowed(ground, x, y):
            return camera_view(ground, mount, x, y, yaw, cfg['jitter'], rng, target)
    raise CaptureError(f'no allowed camera pose found in {cfg["max_tries"]} tries')


def sample_light(cfg: Dict[str, Any], rng: np.random.Generator) -> Dict[str, List[float]]:
    """
    Return a random sun and ambient light (cfg: the `light` block of capture_dataset.yaml).

    The sun shines along the x or the y axis only: one horizontal component must stay zero, or
    the renderer draws false shadows on the terrain.
    """
    elevation = math.radians(rng.uniform(*cfg['sun_elevation_deg']))
    axis, sign = int(rng.integers(2)), float(rng.choice([-1.0, 1.0]))
    direction = [0.0, 0.0, -math.sin(elevation)]
    direction[axis] = sign * math.cos(elevation)
    sun, warmth = rng.uniform(*cfg['sun_brightness']), rng.uniform(*cfg['sun_warmth'])
    ambient = rng.uniform(*cfg['ambient_brightness'])
    return {'direction': [round(v, 4) for v in direction],
            'diffuse': [round(sun, 3), round(sun * (1 - warmth / 2), 3),
                        round(sun * (1 - warmth), 3)],
            'ambient': [round(ambient * k, 3) for k in (0.9, 0.95, 1.0)]}


def apply_light(world_xml: str, light: Dict[str, Sequence[float]]) -> str:
    """Return the world text with the sun and the scene's ambient light replaced."""
    def values(key: str, alpha: str = ' 1') -> str:
        return ' '.join(f'{v:g}' for v in light[key]) + alpha

    sun = re.search(r'<light type="directional" name="sun">.*?</light>', world_xml, re.S)
    scene = re.search(r'<scene>.*?</scene>', world_xml, re.S)
    if not sun or not scene:
        raise CaptureError('the world has no directional light "sun" or no <scene>')
    new_sun = re.sub(r'<diffuse>.*?</diffuse>', f'<diffuse>{values("diffuse")}</diffuse>',
                     sun.group())
    new_sun = re.sub(r'<direction>.*?</direction>',
                     f'<direction>{values("direction", "")}</direction>', new_sun)
    new_scene = re.sub(r'<ambient>.*?</ambient>', f'<ambient>{values("ambient")}</ambient>',
                       scene.group())
    return world_xml.replace(sun.group(), new_sun).replace(scene.group(), new_scene)
