"""Tests for hrq_tools.zones: zone file validation, polygons, slope stats, rocks, embankment."""

import copy
import math

from hrq_tools.terrain import height_at, Terrain
from hrq_tools.terrain_model import rocks_sdf
from hrq_tools.zones import (embankment_footprint, embankment_placement, embankment_polygon,
                             inside, place_rocks, rock_coverage, rock_poses, RockInstance,
                             slope_stats, validate_zones, zone_verdict, ZoneError)
import numpy as np
import pytest

SQUARE = [[-10, -10], [10, -10], [10, 10], [-10, 10]]
ROCKS = {'count': 40, 'size_min_m': 0.1, 'size_max_m': 0.4, 'buried': 0.3, 'variants': 3,
         'min_spacing_m': 3.0, 'seed': 7, 'edge_margin_m': 1.0, 'spawn_clear_m': 3.0,
         'embankment_clear_m': 1.0, 'coverage_cell_m': 10.0, 'min_per_cell': 1}
BANK = {'x': 0.0, 'y': 0.0, 'yaw': 0.0, 'height_m': 3.0, 'ramp_deg': 22.0, 'back_deg': 22.0,
        'top_m': 3.0, 'width_m': 6.0, 'depth_m': 0.5, 'artificial': True}
VALID = {'zones': [
    {'name': 'flat', 'kind': 'flat', 'polygon': SQUARE, 'mean_slope_deg': [0, 5]},
    {'name': 'steep', 'kind': 'steep', 'polygon': SQUARE, 'embankment': BANK,
     'min_slope_deg': 20},
    {'name': 'rolling', 'kind': 'rolling', 'polygon': SQUARE, 'mean_slope_deg': [5, 15]},
], 'rocks': ROCKS}


def _plane(angle_deg: float, n: int = 101, size: float = 100.0) -> Terrain:
    """Ground rising along +x at angle_deg; with offset 0 the world spans -size/2..size/2."""
    x = np.linspace(0.0, size, n)
    row = x * math.tan(math.radians(angle_deg))
    return Terrain(np.tile(row, (n, 1)), size, size, float(row.max() or 1.0), 16, 't.sdf')


def test_shipped_style_file_is_valid():
    assert [z['name'] for z in validate_zones(copy.deepcopy(VALID))] == [
        'flat', 'steep', 'rolling']


@pytest.mark.parametrize('change', [
    lambda d: d.update(zones=[]),
    lambda d: d['zones'][1].update(name='flat'),                     # duplicate name
    lambda d: d['zones'][0].update(kind='swamp'),
    lambda d: d['zones'][0].update(kind='rocky'),                    # no rocky zone (D-032)
    lambda d: d['zones'][0].update(polygon=[[0, 0], [1, 1]]),
    lambda d: d['zones'][0].update(mean_slope_deg=[5, 2]),
    lambda d: d.pop('rocks'),
    lambda d: d['rocks'].update(size_min_m=1.0),
    lambda d: d['rocks'].pop('coverage_cell_m'),
    lambda d: d['zones'][1]['embankment'].update(ramp_deg='steep'),
    lambda d: d['zones'][1].pop('min_slope_deg'),
])
def test_invalid_files_rejected(change):
    data = copy.deepcopy(VALID)
    change(data)
    with pytest.raises(ZoneError):
        validate_zones(data)


def test_inside_polygon():
    tri = [[0, 0], [10, 0], [0, 10]]
    assert list(inside(tri, np.array([1, 6, -1, 4]), np.array([1, 6, 1, 4]))) == [
        True, False, False, True]


def test_slope_stats_of_tilted_plane():
    s = slope_stats(_plane(10.0), (0.0, 0.0, 0.0), SQUARE)
    assert s['mean_deg'] == pytest.approx(10.0, abs=0.01)
    assert s['max_deg'] == pytest.approx(10.0, abs=0.01)
    assert s['area_m2'] == pytest.approx(400.0, rel=0.1)
    with pytest.raises(ZoneError):
        slope_stats(_plane(10.0), (0.0, 0.0, 0.0), [[200, 200], [201, 200], [200, 201]])


def test_rocks_cover_the_map_spaced_buried_seeded_and_keep_out():
    t, offset = _plane(5.0, size=50.0), (0.0, 0.0, 0.0)
    heights = [0.6, 0.5, 0.7]
    bank = dict(BANK, x=10.0, y=-10.0, height_m=2.0, top_m=2.0, width_m=5.0)
    keep_out = [embankment_polygon(bank, 1.0)]
    rocks = place_rocks(ROCKS, t, offset, heights, (-10.0, 10.0), keep_out)
    again = place_rocks(ROCKS, t, offset, heights, (-10.0, 10.0), keep_out)
    assert len(rocks) == 40 and rocks == again
    for r in rocks:
        assert -24 <= r.x <= 24 and -24 <= r.y <= 24                 # edge margin 1 m
        assert 0.1 <= r.size <= 0.4
        assert math.hypot(r.x + 10.0, r.y - 10.0) >= 3.0             # spawn clear
        assert not inside(keep_out[0], r.x, r.y)
        ground = height_at(t, offset, r.x, r.y)
        assert r.z == pytest.approx(ground - 0.3 * heights[r.variant] * r.size)
    gaps = [math.hypot(a.x - b.x, a.y - b.y) for i, a in enumerate(rocks) for b in rocks[i + 1:]]
    assert min(gaps) >= 3.0
    counts = rock_coverage([(r.x, r.y) for r in rocks], (-25, 25, -25, 25), 10.0)
    assert counts.shape == (5, 5) and counts.sum() == 40
    assert (counts >= 1).sum() >= 23                     # even spread: (almost) every cell
    with pytest.raises(ZoneError):
        place_rocks(dict(ROCKS, count=500), t, offset, heights, (0.0, 0.0))


def test_rock_coverage_counts_cells():
    counts = rock_coverage([(1, 1), (9, 9), (11, 1), (19.9, 19.9)], (0, 20, 0, 20), 10.0)
    assert counts.tolist() == [[2, 1], [0, 1]]


def test_embankment_polygon_is_the_grown_footprint():
    length, width = embankment_footprint(BANK)
    poly = embankment_polygon(dict(BANK, x=5.0, y=1.0, yaw=math.pi / 2), 1.0)
    xs, ys = [p[0] for p in poly], [p[1] for p in poly]
    assert max(xs) - min(xs) == pytest.approx(width + 2.0)
    assert max(ys) - min(ys) == pytest.approx(length + 2.0)
    assert sum(xs) / 4 == pytest.approx(5.0) and sum(ys) / 4 == pytest.approx(1.0)


def test_embankment_placement_reaches_lowest_ground():
    t, offset = _plane(6.0), (0.0, 0.0, 0.0)
    length, width = embankment_footprint(BANK)
    assert length == pytest.approx(2 * 3 / math.tan(math.radians(22)) + 3)
    z, depth = embankment_placement(BANK, t, offset)
    assert z == pytest.approx(height_at(t, offset, 0.0, 0.0))
    lowest = height_at(t, offset, -length / 2, 0.0)
    assert depth == pytest.approx(z - lowest + 0.5, abs=1e-6)


def test_zone_verdicts():
    flat, steep, rolling = VALID['zones']
    assert zone_verdict(flat, {'mean_deg': 3.7})[0]
    assert not zone_verdict(flat, {'mean_deg': 6.0})[0]
    assert zone_verdict(rolling, {'mean_deg': 7.0})[0]
    assert zone_verdict(steep, {'feature_slope_deg': 22.0})[0]
    assert not zone_verdict(steep, {'feature_slope_deg': 9.1})[0]


def test_rock_poses_from_generated_sdf():
    rocks = [RockInstance(0, 1.0, 2.0, 0.1, 0, 0, 0, 0.3),
             RockInstance(1, -4.0, 5.5, 0.2, 0, 0, 1.0, 0.12)]
    text = rocks_sdf('r', rocks, 'model://r/meshes/rock_{variant}.obj', 'a.jpg', 'n.jpg')
    assert rock_poses(text) == [(1.0, 2.0, 0.3), (-4.0, 5.5, 0.12)]
