"""
Read a generated terrain (gazebo_terrain_generator output) and summarise its slopes.

Pure logic, no ROS imports. Input is the generator's `.zip` or an unpacked folder: a `.world`
file with an inline `<heightmap>` (`<uri>` and `<size>x y z</size>`) and the 16-bit PNG it
points to. Pixel value v maps to elevation v / (2^bits - 1) * size_z metres.
"""

from dataclasses import dataclass
import io
import os
import posixpath
from typing import Dict, List, Tuple
import xml.etree.ElementTree as ET
import zipfile

import numpy as np
from PIL import Image

PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'


class TerrainError(ValueError):
    """The terrain files are missing or not in the expected format."""


@dataclass
class Terrain:
    """Elevation grid in metres. Row 0 is the image top; columns run along x."""

    elevation: np.ndarray
    size_x: float
    size_y: float
    size_z: float
    bit_depth: int
    world_file: str

    @property
    def spacing_x(self) -> float:
        """Distance between neighbouring columns, m."""
        return self.size_x / (self.elevation.shape[1] - 1)

    @property
    def spacing_y(self) -> float:
        """Distance between neighbouring rows, m."""
        return self.size_y / (self.elevation.shape[0] - 1)


@dataclass
class SlopeClasses:
    """Slope class limits in degrees: flat < flat_max, rolling in [flat_max, rolling_max]."""

    flat_max_deg: float
    rolling_max_deg: float
    steep_min_deg: float


def png_bit_depth(data: bytes) -> int:
    """Return the bit depth from a PNG header (IHDR)."""
    if data[:8] != PNG_SIGNATURE or data[12:16] != b'IHDR':
        raise TerrainError('heightmap is not a PNG file')
    return data[24]


def parse_heightmap(world_xml: str) -> Tuple[str, Tuple[float, float, float]]:
    """Return (uri, (size_x, size_y, size_z)) of the first heightmap in a world file."""
    try:
        root = ET.fromstring(world_xml)
    except ET.ParseError as error:
        raise TerrainError(f'world file is not valid XML: {error}') from error
    for heightmap in root.iter('heightmap'):
        uri, size = heightmap.find('uri'), heightmap.find('size')
        if uri is None or size is None:
            continue
        values = [float(v) for v in size.text.split()]
        if len(values) != 3 or min(values) <= 0:
            raise TerrainError(f'heightmap size must be three positive numbers: {size.text}')
        return uri.text.strip(), (values[0], values[1], values[2])
    raise TerrainError('no <heightmap> with <uri> and <size> in the world file')


def read_files(path: str) -> Dict[str, bytes]:
    """Return {relative posix path: bytes} for a zip or a folder."""
    if zipfile.is_zipfile(path):
        with zipfile.ZipFile(path) as archive:
            return {name: archive.read(name) for name in archive.namelist()
                    if not name.endswith('/')}
    if os.path.isdir(path):
        files = {}
        for folder, _, names in os.walk(path):
            for name in names:
                full = os.path.join(folder, name)
                rel = os.path.relpath(full, path).replace(os.sep, '/')
                with open(full, 'rb') as handle:
                    files[rel] = handle.read()
        return files
    raise TerrainError(f'not a zip file or folder: {path}')


def load_terrain(path: str) -> Terrain:
    """Load the elevation grid of a generated terrain from a zip or folder."""
    files = read_files(path)
    worlds = sorted(name for name in files if name.endswith(('.world', '.sdf'))
                    and b'<heightmap>' in files[name])
    if not worlds:
        raise TerrainError(f'no world file with a heightmap in {path}')
    world = worlds[0]
    uri, (size_x, size_y, size_z) = parse_heightmap(files[world].decode('utf-8'))
    image_path = posixpath.normpath(posixpath.join(posixpath.dirname(world), uri))
    if image_path not in files:
        raise TerrainError(f'heightmap {uri} (from {world}) not found')
    data = files[image_path]
    bits = png_bit_depth(data)
    pixels = np.asarray(Image.open(io.BytesIO(data)), dtype=np.float64)
    if pixels.ndim != 2:
        raise TerrainError('heightmap must be a single-channel (greyscale) image')
    if min(pixels.shape) < 2:
        raise TerrainError('heightmap must be at least 2 x 2 pixels')
    elevation = pixels / float(2 ** bits - 1) * size_z
    return Terrain(elevation, size_x, size_y, size_z, bits, world)


def slope_deg(elevation: np.ndarray, spacing_x: float, spacing_y: float) -> np.ndarray:
    """Return the slope of each cell in degrees (central differences)."""
    grad_y, grad_x = np.gradient(elevation, spacing_y, spacing_x)
    return np.degrees(np.arctan(np.hypot(grad_x, grad_y)))


def summarize(terrain: Terrain, classes: SlopeClasses) -> Dict[str, float]:
    """Return extent, resolution, elevation range, slope percentiles and class shares."""
    slopes = slope_deg(terrain.elevation, terrain.spacing_x, terrain.spacing_y)
    return {
        'size_x_m': terrain.size_x,
        'size_y_m': terrain.size_y,
        'pixels_x': terrain.elevation.shape[1],
        'pixels_y': terrain.elevation.shape[0],
        'spacing_m': max(terrain.spacing_x, terrain.spacing_y),
        'bit_depth': terrain.bit_depth,
        'elevation_min_m': float(terrain.elevation.min()),
        'elevation_max_m': float(terrain.elevation.max()),
        'slope_p50_deg': float(np.percentile(slopes, 50)),
        'slope_p90_deg': float(np.percentile(slopes, 90)),
        'slope_max_deg': float(slopes.max()),
        'flat_share': float(np.mean(slopes < classes.flat_max_deg)),
        'rolling_share': float(np.mean((slopes >= classes.flat_max_deg)
                                       & (slopes <= classes.rolling_max_deg))),
        'steep_share': float(np.mean(slopes > classes.steep_min_deg)),
    }


def _xyz(text: str, what: str) -> Tuple[float, float, float]:
    values = [float(v) for v in text.split()]
    if len(values) not in (3, 6):
        raise TerrainError(f'{what} must have 3 or 6 numbers: {text}')
    return values[0], values[1], values[2]


def parse_offset(world_xml: str) -> Tuple[float, float, float]:
    """
    Return the world position (x, y, z) of the heightmap centre's lowest point.

    Gazebo places the two heightmap copies differently: the renderer uses the visual
    `<heightmap><pos>` and ignores poses, DART uses the collision `<pose>` and ignores `<pos>`.
    The generator writes the same offset into both; anything else would make the robot walk on
    ground it cannot see, so a mismatch raises TerrainError.
    """
    try:
        root = ET.fromstring(world_xml)
    except ET.ParseError as error:
        raise TerrainError(f'world file is not valid XML: {error}') from error
    visual = collision = None
    for element in root.iter():
        heightmap = element.find('geometry/heightmap')
        if heightmap is None:
            continue
        if element.tag == 'visual' and visual is None:
            pos = heightmap.find('pos')
            visual = _xyz(pos.text, 'visual <pos>') if pos is not None else (0.0, 0.0, 0.0)
        elif element.tag == 'collision' and collision is None:
            pose = element.find('pose')
            collision = (_xyz(pose.text, 'collision <pose>') if pose is not None
                         else (0.0, 0.0, 0.0))
    if visual is None or collision is None:
        raise TerrainError('world file needs a heightmap visual and a heightmap collision')
    if any(abs(a - b) > 1e-6 for a, b in zip(visual, collision)):
        raise TerrainError(f'visual heightmap at {visual} but collision at {collision}')
    return visual


def parse_spherical(world_xml: str) -> Dict[str, float]:
    """Return latitude_deg, longitude_deg and elevation of the world origin."""
    root = ET.fromstring(world_xml)
    block = root.find('.//spherical_coordinates')
    if block is None:
        raise TerrainError('world file has no <spherical_coordinates>')
    result = {}
    for key in ('latitude_deg', 'longitude_deg', 'elevation'):
        value = block.find(key)
        if value is None:
            raise TerrainError(f'<spherical_coordinates> has no <{key}>')
        result[key] = float(value.text)
    return result


def _grid_index(terrain: Terrain, offset: Tuple[float, float, float],
                x: float, y: float) -> Tuple[float, float]:
    """Fractional (row, column) of world point (x, y); row 0 is the +y edge."""
    rows, cols = terrain.elevation.shape
    col = ((x - offset[0]) / terrain.size_x + 0.5) * (cols - 1)
    row = (0.5 - (y - offset[1]) / terrain.size_y) * (rows - 1)
    return row, col


def terrain_bounds(terrain: Terrain,
                   offset: Tuple[float, float, float]) -> Tuple[float, float, float, float]:
    """Return the terrain's (min x, max x, min y, max y) in world metres."""
    return (offset[0] - terrain.size_x / 2.0, offset[0] + terrain.size_x / 2.0,
            offset[1] - terrain.size_y / 2.0, offset[1] + terrain.size_y / 2.0)


def height_at(terrain: Terrain, offset: Tuple[float, float, float], x: float, y: float) -> float:
    """Ground height in world coordinates at (x, y), bilinear between pixels."""
    rows, cols = terrain.elevation.shape
    row, col = _grid_index(terrain, offset, x, y)
    if not (0.0 <= row <= rows - 1 and 0.0 <= col <= cols - 1):
        raise TerrainError(f'point ({x:.1f}, {y:.1f}) is outside the terrain')
    r0, c0 = min(int(row), rows - 2), min(int(col), cols - 2)
    fr, fc = row - r0, col - c0
    e = terrain.elevation
    top = e[r0, c0] * (1 - fc) + e[r0, c0 + 1] * fc
    bottom = e[r0 + 1, c0] * (1 - fc) + e[r0 + 1, c0 + 1] * fc
    return float(offset[2] + top * (1 - fr) + bottom * fr)


def flattest_spot(terrain: Terrain, offset: Tuple[float, float, float], radius_m: float,
                  search_m: float, step_m: float, center_x: float = 0.0,
                  center_y: float = 0.0) -> Tuple[float, float, float, float]:
    """
    Find the square patch (half side radius_m) with the lowest maximum slope.

    Candidates lie within search_m of (center_x, center_y) on a step_m grid; ties go to the one
    nearest that centre. Returns (x, y, max slope in the patch in deg, ground z).
    """
    rows, cols = terrain.elevation.shape
    slopes = slope_deg(terrain.elevation, terrain.spacing_x, terrain.spacing_y)
    half_r = max(1, int(round(radius_m / terrain.spacing_y)))
    half_c = max(1, int(round(radius_m / terrain.spacing_x)))
    best = None
    steps = int(search_m // step_m)
    for i in range(-steps, steps + 1):
        for j in range(-steps, steps + 1):
            x, y = center_x + i * step_m, center_y + j * step_m
            row, col = (int(round(v)) for v in _grid_index(terrain, offset, x, y))
            if not (half_r <= row < rows - half_r and half_c <= col < cols - half_c):
                continue
            patch = slopes[row - half_r:row + half_r + 1, col - half_c:col + half_c + 1]
            key = (round(float(patch.max()), 6), i * i + j * j)
            if best is None or key < best[0]:
                best = (key, x, y, float(patch.max()))
    if best is None:
        raise TerrainError('no patch of that size fits inside the search area')
    _, x, y, max_slope = best
    return x, y, max_slope, height_at(terrain, offset, x, y)


EARTH_RADIUS_M = 6371000.0


@dataclass
class Crop:
    """A square part of a terrain, resampled and moved so its centre is the world origin."""

    terrain: Terrain                        # elevation in m above the crop's lowest point
    offset: Tuple[float, float, float]      # heightmap placement in the new world frame
    shift: Tuple[float, float, float]       # old-frame position of the new origin (x, y, ground z)


def crop(terrain: Terrain, offset: Tuple[float, float, float], center_x: float,
         center_y: float, size_m: float, pixels: int) -> Crop:
    """
    Cut a size_m square centred on (center_x, center_y) and resample it to pixels x pixels.

    Gazebo needs square heightmaps of 2^n + 1 pixels. The new world frame puts the crop centre at
    x = y = 0 with the ground there at z = 0, as the generator does for its spawn point.
    """
    if pixels < 3 or (pixels - 1) & (pixels - 2):
        raise TerrainError(f'heightmap side must be 2^n + 1 pixels, got {pixels}')
    if size_m <= 0:
        raise TerrainError('crop size must be positive')
    half = size_m / 2.0
    for x, y in ((center_x - half, center_y - half), (center_x + half, center_y + half)):
        height_at(terrain, offset, x, y)            # raises if the square leaves the terrain
    rows, cols = terrain.elevation.shape
    axis = np.linspace(-half, half, pixels)
    xs, ys = np.meshgrid(center_x + axis, center_y - axis)     # row 0 is the +y edge
    row = (0.5 - (ys - offset[1]) / terrain.size_y) * (rows - 1)
    col = ((xs - offset[0]) / terrain.size_x + 0.5) * (cols - 1)
    r0 = np.clip(np.floor(row).astype(int), 0, rows - 2)
    c0 = np.clip(np.floor(col).astype(int), 0, cols - 2)
    fr, fc = row - r0, col - c0
    e = terrain.elevation
    heights = offset[2] + ((e[r0, c0] * (1 - fc) + e[r0, c0 + 1] * fc) * (1 - fr)
                           + (e[r0 + 1, c0] * (1 - fc) + e[r0 + 1, c0 + 1] * fc) * fr)
    ground = height_at(terrain, offset, center_x, center_y)
    low, high = float(heights.min()), float(heights.max())
    if high - low <= 0.0:
        raise TerrainError('the cropped area is perfectly flat; a heightmap needs some relief')
    cropped = Terrain(heights - low, size_m, size_m, high - low, terrain.bit_depth,
                      terrain.world_file)
    return Crop(cropped, (0.0, 0.0, low - ground), (center_x, center_y, ground))


def heightmap_png(terrain: Terrain) -> bytes:
    """Encode a terrain's elevation as a 16-bit greyscale PNG (0 = lowest, 65535 = size_z)."""
    scaled = np.round(terrain.elevation / terrain.size_z * 65535.0)
    buffer = io.BytesIO()
    Image.fromarray(np.clip(scaled, 0, 65535).astype(np.uint16)).save(buffer, format='PNG')
    return buffer.getvalue()


def shift_spherical(spherical: Dict[str, float], dx: float, dy: float,
                    dz: float) -> Dict[str, float]:
    """Move the geographic origin by dx east, dy north and dz up (metres; spherical Earth)."""
    lat = spherical['latitude_deg']
    return {
        'latitude_deg': lat + np.degrees(dy / EARTH_RADIUS_M),
        'longitude_deg': spherical['longitude_deg']
        + np.degrees(dx / (EARTH_RADIUS_M * np.cos(np.radians(lat)))),
        'elevation': spherical['elevation'] + dz,
    }


def evaluate(summary: Dict[str, float], required_bit_depth: int, min_extent_m: float,
             max_extent_m: float, min_shares: Dict[str, float]) -> Tuple[bool, List[str]]:
    """Check a summary against the criteria; return (passed, list of problems)."""
    problems = []
    if summary['bit_depth'] != required_bit_depth:
        problems.append(f"heightmap is {summary['bit_depth']}-bit, needs {required_bit_depth}")
    for axis in ('size_x_m', 'size_y_m'):
        if not min_extent_m <= summary[axis] <= max_extent_m:
            problems.append(f'{axis} {summary[axis]:.0f} m outside '
                            f'{min_extent_m:.0f} to {max_extent_m:.0f} m')
    for name, minimum in min_shares.items():
        if summary[f'{name}_share'] < minimum:
            problems.append(f"{name} ground {summary[f'{name}_share']:.1%} "
                            f'below {minimum:.0%}')
    return not problems, problems
