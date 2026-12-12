"""
Terrain zones: load `zones.yaml`, measure zones on the heightmap, place rocks and embankment.

Pure logic, no ROS imports; unit tested with pytest. Coordinates are world metres (the frame of
the terrain model in hrq_worlds). A zone file looks like:

    zones:
      - name: flat
        kind: flat                      # flat | rolling | rocky | steep
        polygon: [[-10, 45], [40, 45], [40, 95], [-10, 95]]
        mean_slope_deg: [0, 5]          # pass range of the natural ground (flat, rolling)
      - name: rocky
        kind: rocky
        polygon: [...]
        rocks: {count: 80, size_min_m: 0.08, size_max_m: 0.45, buried: 0.3, variants: 8,
                seed: 7, min_spacing_m: 0.3}
      - name: steep
        kind: steep
        polygon: [...]
        embankment: {x: -20, y: -68, yaw: 0, height_m: 3, ramp_deg: 22, back_deg: 22,
                     top_m: 3, width_m: 6, depth_m: 0.5, artificial: true}
        min_slope_deg: 20
"""

from dataclasses import dataclass
import math
from typing import Any, Dict, List, Tuple
import xml.etree.ElementTree as ET

from hrq_tools.terrain import height_at, slope_deg, Terrain
import numpy as np

KINDS = ('flat', 'rolling', 'rocky', 'steep')
Polygon = List[Tuple[float, float]]
Offset = Tuple[float, float, float]


class ZoneError(ValueError):
    """The zone file is missing a key or holds an invalid value."""


def _number(block: Dict[str, Any], key: str, where: str, positive: bool = True) -> float:
    value = block.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ZoneError(f'{where}: {key} must be a number, got {value!r}')
    if positive and value <= 0:
        raise ZoneError(f'{where}: {key} must be > 0, got {value!r}')
    return float(value)


def validate_zones(data: Any) -> List[Dict[str, Any]]:
    """Return the list of zones if the file content is valid, else raise ZoneError."""
    if not isinstance(data, dict) or not isinstance(data.get('zones'), list) \
            or not data['zones']:
        raise ZoneError('zone file needs a non-empty "zones" list')
    names = set()
    for zone in data['zones']:
        name = zone.get('name') if isinstance(zone, dict) else None
        if not isinstance(name, str) or not name or name in names:
            raise ZoneError(f'every zone needs a unique name, got {name!r}')
        names.add(name)
        if zone.get('kind') not in KINDS:
            raise ZoneError(f'{name}: kind must be one of {", ".join(KINDS)}')
        poly = zone.get('polygon')
        if not isinstance(poly, list) or len(poly) < 3 or any(
                not isinstance(p, list) or len(p) != 2 for p in poly):
            raise ZoneError(f'{name}: polygon needs at least 3 [x, y] points')
        if zone['kind'] in ('flat', 'rolling'):
            rng = zone.get('mean_slope_deg')
            if not isinstance(rng, list) or len(rng) != 2 or rng[0] >= rng[1]:
                raise ZoneError(f'{name}: mean_slope_deg must be [min, max]')
        if zone['kind'] == 'rocky':
            rocks = zone.get('rocks')
            if not isinstance(rocks, dict):
                raise ZoneError(f'{name}: rocky zone needs a "rocks" block')
            for key in ('count', 'size_min_m', 'size_max_m', 'variants', 'min_spacing_m'):
                _number(rocks, key, name)
            _number(rocks, 'buried', name, positive=False)
            _number(rocks, 'seed', name, positive=False)
            if rocks['size_min_m'] > rocks['size_max_m']:
                raise ZoneError(f'{name}: size_min_m is larger than size_max_m')
        if zone['kind'] == 'steep':
            bank = zone.get('embankment')
            if not isinstance(bank, dict):
                raise ZoneError(f'{name}: steep zone needs an "embankment" block')
            for key in ('height_m', 'ramp_deg', 'back_deg', 'top_m', 'width_m', 'depth_m'):
                _number(bank, key, name)
            for key in ('x', 'y', 'yaw'):
                _number(bank, key, name, positive=False)
            _number(zone, 'min_slope_deg', name)
    return data['zones']


def inside(polygon: Polygon, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """Return a boolean array: which points (x, y) lie inside the polygon (ray casting)."""
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    result = np.zeros(np.broadcast(x, y).shape, dtype=bool)
    pts = [tuple(map(float, p)) for p in polygon]
    for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]):
        crosses = (y1 > y) != (y2 > y)
        with np.errstate(divide='ignore', invalid='ignore'):
            x_cross = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
        result ^= crosses & (x < x_cross)
    return result


def grid_xy(terrain: Terrain, offset: Offset) -> Tuple[np.ndarray, np.ndarray]:
    """World x and y of every heightmap pixel (row 0 is the +y edge)."""
    rows, cols = terrain.elevation.shape
    xs = offset[0] + np.linspace(-terrain.size_x / 2, terrain.size_x / 2, cols)
    ys = offset[1] + np.linspace(terrain.size_y / 2, -terrain.size_y / 2, rows)
    return np.meshgrid(xs, ys)


def slope_stats(terrain: Terrain, offset: Offset, polygon: Polygon) -> Dict[str, float]:
    """Mean, 90th percentile and max slope (deg) and area (m^2) of the ground in a polygon."""
    xx, yy = grid_xy(terrain, offset)
    mask = inside(polygon, xx, yy)
    if not mask.any():
        raise ZoneError('polygon covers no heightmap pixel')
    slopes = slope_deg(terrain.elevation, terrain.spacing_x, terrain.spacing_y)[mask]
    return {'mean_deg': float(slopes.mean()), 'p90_deg': float(np.percentile(slopes, 90)),
            'max_deg': float(slopes.max()),
            'area_m2': float(mask.sum() * terrain.spacing_x * terrain.spacing_y)}


@dataclass
class RockInstance:
    """One placed rock: mesh variant, position (m) and orientation (rad), size (m)."""

    variant: int
    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float
    size: float


def place_rocks(spec: Dict[str, Any], polygon: Polygon, terrain: Terrain, offset: Offset,
                heights: List[float]) -> List[RockInstance]:
    """
    Scatter rocks inside the polygon, seeded; each rests on the ground, partly buried.

    heights[k] is the height of mesh variant k at size 1 (its bottom is at z = 0). Rocks keep
    min_spacing_m between centres; a rock is buried by `buried` times its height.
    """
    rng = np.random.default_rng(int(spec['seed']))
    pts = np.array(polygon, dtype=float)
    (x_lo, y_lo), (x_hi, y_hi) = pts.min(axis=0), pts.max(axis=0)
    placed: List[RockInstance] = []
    attempts = 0
    while len(placed) < int(spec['count']):
        attempts += 1
        if attempts > 200 * int(spec['count']):
            raise ZoneError('could not fit the rocks; lower count or min_spacing_m')
        x, y = rng.uniform(x_lo, x_hi), rng.uniform(y_lo, y_hi)
        if not inside(polygon, x, y) or any(
                math.hypot(x - r.x, y - r.y) < spec['min_spacing_m'] for r in placed):
            continue
        variant = int(rng.integers(int(spec['variants'])))
        size = float(rng.uniform(spec['size_min_m'], spec['size_max_m']))
        ground = height_at(terrain, offset, x, y)
        z = ground - spec['buried'] * heights[variant] * size
        placed.append(RockInstance(variant, x, y, z, float(rng.uniform(-0.2, 0.2)),
                                   float(rng.uniform(-0.2, 0.2)),
                                   float(rng.uniform(-math.pi, math.pi)), size))
    return placed


def embankment_footprint(bank: Dict[str, Any]) -> Tuple[float, float]:
    """Length along the ramp direction and width (m) of the embankment at ground level."""
    length = (bank['height_m'] / math.tan(math.radians(bank['ramp_deg'])) + bank['top_m']
              + bank['height_m'] / math.tan(math.radians(bank['back_deg'])))
    return length, bank['width_m']


def embankment_placement(bank: Dict[str, Any], terrain: Terrain,
                         offset: Offset) -> Tuple[float, float]:
    """
    Return (z of the model origin, depth below it the faces must reach).

    The origin sits on the ground at the embankment centre; depth covers the lowest ground under
    the footprint plus depth_m, so no gap shows on sloping ground.
    """
    length, width = embankment_footprint(bank)
    c, s = math.cos(bank['yaw']), math.sin(bank['yaw'])
    ground = []
    for u in np.linspace(-length / 2, length / 2, 9):
        for w in np.linspace(-width / 2, width / 2, 5):
            ground.append(height_at(terrain, offset, bank['x'] + c * u - s * w,
                                    bank['y'] + s * u + c * w))
    z = height_at(terrain, offset, bank['x'], bank['y'])
    return z, (z - min(ground)) + bank['depth_m']


def zone_verdict(zone: Dict[str, Any], measured: Dict[str, float]) -> Tuple[bool, str]:
    """Check one zone's measurements against its criteria; return (passed, explanation)."""
    kind = zone['kind']
    if kind in ('flat', 'rolling'):
        lo, hi = zone['mean_slope_deg']
        ok = lo <= measured['mean_deg'] <= hi
        return ok, f"mean slope {measured['mean_deg']:.1f} deg (needs {lo:g} to {hi:g})"
    if kind == 'rocky':
        need = int(zone['rocks']['count'])
        ok = measured.get('rocks', 0) >= need
        return ok, f"{measured.get('rocks', 0):.0f} rocks inside (needs {need})"
    need = zone['min_slope_deg']
    ok = measured.get('feature_slope_deg', 0.0) >= need
    return ok, (f"embankment slope {measured.get('feature_slope_deg', 0.0):.1f} deg "
                f'(needs >= {need:g})')


def rock_poses(model_sdf: str) -> List[Tuple[float, float, float]]:
    """Return (x, y, size) of every rock visual in a generated rocks model.sdf."""
    root = ET.fromstring(model_sdf)
    result = []
    for visual in root.iter('visual'):
        pose, scale = visual.find('pose'), visual.find('geometry/mesh/scale')
        if pose is None or scale is None:
            continue
        x, y = (float(v) for v in pose.text.split()[:2])
        result.append((x, y, float(scale.text.split()[0])))
    return result
