"""Tests for hrq_tools.terrain with small synthetic terrains."""

import io
import math
import zipfile

from hrq_tools.terrain import (evaluate, load_terrain, parse_heightmap, png_bit_depth,
                               slope_deg, SlopeClasses, summarize, TerrainError)
import numpy as np
from PIL import Image
import pytest

WORLD = """<?xml version="1.0" ?>
<sdf version="1.9"><world name="t"><model name="t"><link name="ground">
<collision name="c"><geometry><heightmap>
<uri>mesh/height_map.png</uri><size>{x} {y} {z}</size><pos>0 0 0</pos>
</heightmap></geometry></collision></link></model></world></sdf>"""

CLASSES = SlopeClasses(flat_max_deg=5.0, rolling_max_deg=15.0, steep_min_deg=20.0)


def _png(pixels: np.ndarray) -> bytes:
    buffer = io.BytesIO()
    Image.fromarray(pixels).save(buffer, format='PNG')
    return buffer.getvalue()


def _write_zip(path, pixels, size=(200.0, 200.0, 50.0), folder='area/'):
    with zipfile.ZipFile(path, 'w') as archive:
        archive.writestr(folder + 'area.world', WORLD.format(x=size[0], y=size[1], z=size[2]))
        archive.writestr(folder + 'mesh/height_map.png', _png(pixels))
    return str(path)


def _tilted(n: int, size: float, angle_deg: float, size_z: float) -> np.ndarray:
    """16-bit pixels for a plane rising along x at angle_deg over a square of side size."""
    x = np.linspace(0.0, size, n)
    height = x * math.tan(math.radians(angle_deg))
    row = np.round(height / size_z * 65535).astype(np.uint16)
    return np.tile(row, (n, 1))


def test_png_bit_depth():
    assert png_bit_depth(_png(np.zeros((4, 4), dtype=np.uint16))) == 16
    assert png_bit_depth(_png(np.zeros((4, 4), dtype=np.uint8))) == 8
    with pytest.raises(TerrainError):
        png_bit_depth(b'not a png at all, just text')


def test_parse_heightmap():
    uri, size = parse_heightmap(WORLD.format(x=210.5, y=190, z=42))
    assert uri == 'mesh/height_map.png'
    assert size == (210.5, 190.0, 42.0)
    with pytest.raises(TerrainError):
        parse_heightmap('<sdf><world/></sdf>')
    with pytest.raises(TerrainError):
        parse_heightmap(WORLD.format(x=0, y=1, z=1))


def test_flat_plane_is_all_flat(tmp_path):
    terrain = load_terrain(_write_zip(tmp_path / 'flat.zip', np.full((65, 65), 1000, np.uint16)))
    s = summarize(terrain, CLASSES)
    assert s['bit_depth'] == 16
    assert s['slope_max_deg'] == pytest.approx(0.0)
    assert s['flat_share'] == 1.0 and s['steep_share'] == 0.0


def test_tilted_plane_has_known_slope(tmp_path):
    pixels = _tilted(129, 200.0, 10.0, size_z=50.0)
    terrain = load_terrain(_write_zip(tmp_path / 'tilt.zip', pixels))
    assert terrain.spacing_x == pytest.approx(200.0 / 128)
    assert terrain.elevation.max() == pytest.approx(200.0 * math.tan(math.radians(10.0)),
                                                    abs=0.01)
    s = summarize(terrain, CLASSES)
    assert s['slope_p50_deg'] == pytest.approx(10.0, abs=0.05)
    assert s['rolling_share'] == 1.0


def test_slope_deg_of_45_degree_ramp():
    elevation = np.tile(np.arange(5, dtype=float), (5, 1))
    assert slope_deg(elevation, 1.0, 1.0) == pytest.approx(np.full((5, 5), 45.0))


def test_folder_input(tmp_path):
    (tmp_path / 'mesh').mkdir()
    (tmp_path / 'w.world').write_text(WORLD.format(x=200, y=200, z=10))
    (tmp_path / 'mesh' / 'height_map.png').write_bytes(_png(np.zeros((9, 9), np.uint16)))
    assert load_terrain(str(tmp_path)).elevation.shape == (9, 9)


def test_missing_heightmap_image(tmp_path):
    path = tmp_path / 'broken.zip'
    with zipfile.ZipFile(path, 'w') as archive:
        archive.writestr('a/a.world', WORLD.format(x=200, y=200, z=10))
    with pytest.raises(TerrainError, match='not found'):
        load_terrain(str(path))


def test_evaluate_passes_and_names_problems(tmp_path):
    left = _tilted(129, 200.0, 0.0, 60.0)[:, :43]
    middle = _tilted(129, 200.0, 10.0, 60.0)[:, 43:86]
    right = _tilted(129, 200.0, 25.0, 60.0)[:, 86:]
    mixed = np.hstack([left, middle - middle[:, :1] + left[:, -1:],
                       right - right[:, :1] + middle[:, -1:] - middle[:, :1] + left[:, -1:]])
    s = summarize(load_terrain(_write_zip(tmp_path / 'mix.zip', mixed.astype(np.uint16))),
                  CLASSES)
    shares = {'flat': 0.10, 'rolling': 0.10, 'steep': 0.03}
    passed, problems = evaluate(s, 16, 150.0, 300.0, shares)
    assert passed, problems
    eight_bit = load_terrain(_write_zip(tmp_path / 'e.zip', np.zeros((9, 9), np.uint8),
                                        size=(500.0, 200.0, 5.0)))
    passed, problems = evaluate(summarize(eight_bit, CLASSES), 16, 150.0, 300.0, shares)
    assert not passed
    text = ' '.join(problems)
    assert '8-bit' in text and 'size_x_m' in text and 'rolling' in text
