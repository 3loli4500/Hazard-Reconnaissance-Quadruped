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


def _read_files(path: str) -> Dict[str, bytes]:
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
    files = _read_files(path)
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
