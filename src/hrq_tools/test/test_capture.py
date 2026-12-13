"""Tests for hrq_tools.capture: camera poses, lighting, and the dataset configuration."""

import math
import os

from hrq_tools.capture import (allowed, apply_light, camera_view, CaptureError, Ground, Mount,
                               mount_from_profile, quaternion, sample_light, sample_view)
from hrq_tools.terrain import Terrain
import numpy as np
import pytest
import yaml

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')
MOUNT = Mount(height_m=0.3, pitch=0.25)
STILL = {'height_m': 0.0, 'tilt_rad': 0.0, 'slope_step_m': 0.25}
OBJECTS = [{'id': 'hz_01', 'class': 'at_mine', 'x': 5.0, 'y': 5.0, 'is_hazard': True},
           {'id': 'hz_02', 'class': 'ap_mine', 'x': -8.0, 'y': 2.0, 'is_hazard': True},
           {'id': 'dx_01', 'class': 'can', 'x': 0.0, 'y': -9.0, 'is_hazard': False}]


def _config(name):
    with open(os.path.join(CONFIG, name), encoding='utf-8') as handle:
        return yaml.safe_load(handle)


def _ground(slope=0.0, **extra):
    row = np.linspace(0.0, 40.0, 81) * slope
    terrain = Terrain(np.tile(row, (81, 1)), 40.0, 40.0, float(row.max() or 1.0), 16, 't.sdf')
    values = {'obstacles': [], 'keep_out': [], 'edge_margin_m': 1.0, **extra}
    return Ground(terrain, (0.0, 0.0, 0.0), **values)


def test_camera_stands_at_mount_height_and_looks_down():
    view = camera_view(_ground(), MOUNT, 3.0, -2.0, math.pi / 2, STILL, np.random.default_rng(0))
    assert view.position == pytest.approx([3.0, -2.0, 0.3])
    forward = view.rotation @ [1.0, 0.0, 0.0]
    assert forward == pytest.approx([0.0, math.cos(0.25), -math.sin(0.25)], abs=1e-9)


def test_camera_tilts_with_the_slope():
    view = camera_view(_ground(slope=0.2), MOUNT, 0.0, 0.0, 0.0, STILL, np.random.default_rng(0))
    forward = view.rotation @ [1.0, 0.0, 0.0]
    assert math.asin(forward[2]) == pytest.approx(math.atan(0.2) - 0.25, abs=1e-6)


def test_views_keep_their_distance_and_bearing():
    cfg, rng = _config('capture_dataset.yaml')['views'], np.random.default_rng(3)
    targets = set()
    for _ in range(300):
        view = sample_view(_ground(), MOUNT, OBJECTS, cfg, rng)
        targets.add(view.target)
        if view.target is None:
            continue
        obj = next(o for o in OBJECTS if o['id'] == view.target)
        dx, dy = obj['x'] - view.position[0], obj['y'] - view.position[1]
        far = cfg['max_distance_m'].get(obj['class'], cfg['max_distance_m']['default'])
        assert cfg['min_distance_m'] <= math.hypot(dx, dy) <= far
        forward = view.rotation @ [1.0, 0.0, 0.0]
        bearing = math.atan2(dy, dx) - math.atan2(forward[1], forward[0])
        assert abs(math.remainder(bearing, 2 * math.pi)) <= cfg['max_bearing_rad'] + 0.05
    assert targets == {'hz_01', 'hz_02', 'dx_01', None}


def test_rock_views_are_aimed_at_the_scattered_rocks():
    cfg, rng = _config('capture_rocks.yaml')['views'], np.random.default_rng(3)
    rock = (9.0, -3.0)
    views = [sample_view(_ground(), MOUNT, OBJECTS, cfg, rng, [rock]) for _ in range(200)]
    at_rock = [v for v in views if v.target == 'rock']
    assert len(at_rock) > 80
    for view in at_rock:
        distance = math.dist(rock, view.position[:2])
        assert cfg['min_distance_m'] <= distance <= cfg['max_distance_m']['rock']


def test_camera_avoids_obstacles_embankment_and_edge():
    square = [(10.0, 10.0), (14.0, 10.0), (14.0, 14.0), (10.0, 14.0)]
    ground = _ground(obstacles=[(0.0, 0.0, 0.5)], keep_out=[square])
    assert allowed(ground, 1.0, 0.0)
    assert not allowed(ground, 0.3, 0.0)
    assert not allowed(ground, 12.0, 12.0)
    assert not allowed(ground, 19.5, 0.0)


def test_same_seed_gives_the_same_views():
    cfg = _config('capture_dataset.yaml')['views']
    a, b = (sample_view(_ground(), MOUNT, OBJECTS, cfg, np.random.default_rng(5))
            for _ in range(2))
    assert np.array_equal(a.position, b.position)
    assert np.array_equal(a.rotation, b.rotation)


def test_quaternion_matches_the_rotation():
    rng = np.random.default_rng(2)
    for _ in range(20):
        view = camera_view(_ground(), MOUNT, 0.0, 0.0, rng.uniform(-3.1, 3.1),
                           {**STILL, 'tilt_rad': 0.5}, rng)
        w, x, y, z = quaternion(view.rotation)
        rebuilt = [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                   [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                   [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]
        assert np.array(rebuilt) == pytest.approx(view.rotation, abs=1e-9)


def test_light_shines_down_along_one_axis_and_is_written():
    cfg, rng = _config('capture_dataset.yaml')['light'], np.random.default_rng(1)
    world = ('<scene>\n<ambient>1 1 1 1</ambient></scene><light type="directional" name="sun">\n'
             '<diffuse>1 1 1 1</diffuse><direction>0 0.6 -0.6</direction></light>')
    for _ in range(20):
        light = sample_light(cfg, rng)
        x, y, z = light['direction']
        assert (x == 0.0) != (y == 0.0)
        assert z < 0.0
        text = apply_light(world, light)
        assert f'<direction>{x:g} {y:g} {z:g}</direction>' in text
        assert '1 1 1 1' not in text
    with pytest.raises(CaptureError):
        apply_light('<world/>', light)


def test_mount_comes_from_the_robot_profile():
    profile = {'robot': {'stand_height': 0.5}, 'camera': {'mount': {'z': 0.1, 'pitch': 0.2}}}
    assert mount_from_profile(profile) == Mount(0.6, 0.2)
    with pytest.raises(CaptureError, match='stand_height'):
        mount_from_profile({'robot': {}, 'camera': profile['camera']})


def test_demo_layout_is_only_in_the_test_split():
    splits = _config('capture_dataset.yaml')['splits']
    demo_seed = _config('layout_objects.yaml')['seed']
    assert splits['test']['layouts'] == ['demo']
    used = [s for name in ('train', 'val') for s in splits[name]['layouts']]
    assert 'demo' not in used and demo_seed not in used
    assert len(set(used)) == len(used)
