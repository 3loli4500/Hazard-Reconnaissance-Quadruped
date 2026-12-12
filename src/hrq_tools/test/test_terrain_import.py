"""Tests for heightmap placement, spawn search and generated model/world files."""

import xml.etree.ElementTree as ET

from hrq_tools.terrain import (flattest_spot, height_at, parse_offset, parse_spherical,
                               Terrain, TerrainError)
from hrq_tools.terrain_model import (catalogue_entry, model_config, model_sdf, TerrainModel,
                                     world_sdf)
import numpy as np
import pytest
import yaml

GENERATED = """<sdf version="1.9"><world name="w">
<spherical_coordinates><latitude_deg>49.5</latitude_deg><longitude_deg>31.25</longitude_deg>
<elevation>135.2</elevation></spherical_coordinates>
<model name="m"><link name="ground">
<collision name="c"><pose>{c} 0 0 0</pose><geometry><heightmap>
<uri>mesh/height_map.png</uri><size>100 100 10</size><pos>0 0 0</pos></heightmap></geometry>
</collision>
<visual name="v"><geometry><heightmap><uri>mesh/height_map.png</uri><size>100 100 10</size>
<pos>{v}</pos></heightmap></geometry></visual></link></model></world></sdf>"""


def _terrain(elevation: np.ndarray, size: float = 100.0) -> Terrain:
    return Terrain(elevation, size, size, float(elevation.max() or 1.0), 16, 'w.world')


def test_parse_offset_matching_and_mismatched():
    offset = parse_offset(GENERATED.format(c='3.3 0 -13.04', v='3.3 0 -13.04'))
    assert offset == (3.3, 0.0, -13.04)
    with pytest.raises(TerrainError):
        parse_offset(GENERATED.format(c='3.3 0 -13.04', v='0 0 0'))
    with pytest.raises(TerrainError):
        parse_offset('<sdf><world/></sdf>')


def test_parse_spherical():
    s = parse_spherical(GENERATED.format(c='0 0 0', v='0 0 0'))
    assert s == {'latitude_deg': 49.5, 'longitude_deg': 31.25, 'elevation': 135.2}
    with pytest.raises(TerrainError):
        parse_spherical('<sdf><world/></sdf>')


def test_height_at_follows_gazebo_layout():
    # 3 x 3 grid over 100 m: column index grows with x, row 0 is the +y edge.
    e = np.array([[0.0, 1.0, 2.0],
                  [3.0, 4.0, 5.0],
                  [6.0, 7.0, 8.0]])
    t, offset = _terrain(e), (10.0, 20.0, -5.0)
    assert height_at(t, offset, 10.0, 20.0) == pytest.approx(4.0 - 5.0)       # centre
    assert height_at(t, offset, 60.0, 70.0) == pytest.approx(2.0 - 5.0)       # +x, +y corner
    assert height_at(t, offset, -40.0, -30.0) == pytest.approx(6.0 - 5.0)     # -x, -y corner
    assert height_at(t, offset, 35.0, 20.0) == pytest.approx(4.5 - 5.0)       # halfway in x
    with pytest.raises(TerrainError):
        height_at(t, offset, 61.0, 20.0)


def test_flattest_spot_finds_the_flat_corner():
    # A 101 x 101 grid over 100 m: slope everywhere except a flat square around (-30, -30).
    n = 101
    x = np.linspace(-50.0, 50.0, n)
    xx, yy = np.meshgrid(x, x[::-1])
    e = 0.2 * (xx + 50.0) + 0.1 * (yy + 50.0)
    flat = (np.abs(xx + 30.0) <= 12) & (np.abs(yy + 30.0) <= 12)
    e[flat] = e[flat].mean()
    t = _terrain(e)
    x0, y0, slope, ground = flattest_spot(t, (0.0, 0.0, 0.0), radius_m=5.0, search_m=40.0,
                                          step_m=5.0)
    assert (abs(x0 + 30.0) <= 5.0) and (abs(y0 + 30.0) <= 5.0)
    assert slope < 0.5
    assert ground == pytest.approx(height_at(t, (0.0, 0.0, 0.0), x0, y0))
    with pytest.raises(TerrainError):
        flattest_spot(t, (0.0, 0.0, 0.0), radius_m=60.0, search_m=10.0, step_m=5.0)


def _model() -> TerrainModel:
    return TerrainModel('hrq_terrain', 'materials/textures/height_map.png', (481.67, 527.97, 37.4),
                        (3.3, 0.0, -13.04), 'materials/textures/ground_diffuse.jpg',
                        'materials/textures/ground_normal.jpg', 4.0, 'Source: test.')


def test_model_sdf_places_collision_and_visual_together():
    text = model_sdf(_model())
    ET.fromstring(text)
    assert parse_offset(text) == (3.3, 0.0, -13.04)
    assert text.count('<size>481.67 527.97 37.4</size>') == 2
    assert 'aerial' not in text
    assert ET.fromstring(model_config(_model())).find('name').text == 'hrq_terrain'


def test_world_and_catalogue():
    root = ET.fromstring(world_sdf(_model(), {'latitude_deg': 49.27, 'longitude_deg': 31.43,
                                              'elevation': 135.2}, 0.001))
    world = root.find('world')
    assert world.get('name') == 'hrq_terrain'
    assert world.find('include/uri').text == 'model://hrq_terrain'
    assert world.find('physics/max_step_size').text == '0.001'
    plugins = {p.get('name') for p in world.findall('plugin')}
    assert 'gz::sim::systems::Physics' in plugins and 'gz::sim::systems::Sensors' in plugins
    entry = yaml.safe_load(catalogue_entry(_model(), (-160.0, -105.0, 1.9, -4.08), 0.0))
    assert entry == {'world': 'hrq_terrain', 'file': 'worlds/hrq_terrain.sdf',
                     'spawn': {'x': -160, 'y': -105, 'yaw': 0, 'ground_z': -4.08}}
