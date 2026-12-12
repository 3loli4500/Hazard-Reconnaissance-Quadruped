"""Tests for hazard objects: meshes, file validation, placement, rules and the world block."""

from collections import Counter
import math

from hrq_tools import meshes
from hrq_tools.object_layout import build_meshes, check_classes, world_objects
from hrq_tools.objects import (angle_diff, ObjectError, place, placement_errors, pose_errors,
                               Rules, surface_rotation, validate_objects)
from hrq_tools.terrain import Terrain
from hrq_tools.terrain_model import (object_sdf, OBJECTS_BEGIN, OBJECTS_END, plain_material,
                                     replace_objects_block)
import numpy as np
import pytest

CLASSES = {'at_mine': True, 'ap_mine': True, 'can': False}
RULES = Rules(min_spacing_m=3.0, min_spawn_m=5.0, min_rock_m=1.0, edge_margin_m=2.0,
              min_hazards=2, min_distractors=1)
SHAPES = {
    'at_mine': (meshes.at_mine, {'diameter_m': 0.32, 'height_m': 0.11, 'fuze_diameter_m': 0.1,
                                 'fuze_height_m': 0.02}, (0.32, 0.32, 0.11)),
    'ap_mine': (meshes.ap_mine, {'diameter_m': 0.09, 'height_m': 0.05, 'plate_diameter_m': 0.05,
                                 'plate_height_m': 0.01}, (0.09, 0.09, 0.05)),
    'uxo_shell': (meshes.uxo_shell, {'diameter_m': 0.12, 'length_m': 0.45, 'nose_m': 0.17},
                  (0.45, 0.125, 0.125)),
    'can': (meshes.can, {'diameter_m': 0.066, 'height_m': 0.12}, (0.12, 0.066, 0.066)),
    'bottle': (meshes.bottle, {'diameter_m': 0.07, 'height_m': 0.24, 'neck_diameter_m': 0.025},
               (0.24, 0.07, 0.07)),
    'tyre': (meshes.tyre, {'diameter_m': 0.6, 'width_m': 0.2, 'rim_diameter_m': 0.38},
             (0.6, 0.6, 0.2)),
}


def _obj(oid, cls, x, y, yaw=0.0, **extra):
    return dict({'id': oid, 'class': cls, 'x': x, 'y': y, 'yaw': yaw,
                 'is_hazard': CLASSES[cls]}, **extra)


def _plane(angle_deg: float, n: int = 101, size: float = 100.0) -> Terrain:
    """Ground rising along +x at angle_deg; the world spans -50..50 m."""
    x = np.linspace(0.0, size, n)
    row = x * math.tan(math.radians(angle_deg))
    return Terrain(np.tile(row, (n, 1)), size, size, float(row.max() or 1.0), 16, 't.sdf')


def _volume(mesh):
    v, f = mesh.vertices, mesh.faces
    return np.einsum('ij,ij->i', v[f[:, 0]], np.cross(v[f[:, 1]], v[f[:, 2]])).sum() / 6.0


def _closed(mesh):
    edges = Counter()
    for a, b, c in mesh.faces:
        for e in ((a, b), (b, c), (c, a)):
            edges[e] += 1
    return all(n == 1 and edges.get((b, a)) == 1 for (a, b), n in edges.items())


@pytest.mark.parametrize('name', sorted(SHAPES))
def test_object_meshes_are_closed_real_sized_and_on_the_ground(name):
    make, size, extent = SHAPES[name]
    mesh = make(**size)
    assert _closed(mesh)
    assert _volume(mesh) > 0.0                                  # outward winding
    assert np.allclose(np.ptp(mesh.vertices, axis=0), extent, atol=0.004)
    assert abs(mesh.vertices[:, 2].min()) < 1e-9
    centre = (mesh.vertices.min(axis=0) + mesh.vertices.max(axis=0)) / 2.0
    assert np.allclose(centre[:2], 0.0, atol=1e-6)


def test_lathe_rejects_open_profiles():
    with pytest.raises(ValueError):
        meshes.lathe([(0.1, 0.0), (0.1, 1.0), (0.0, 1.0)])


def test_validate_accepts_a_good_file_and_fills_defaults():
    objs = validate_objects({'objects': [_obj('a', 'at_mine', 0, 0), _obj('b', 'can', 5, 5)]},
                            CLASSES)
    assert [o['id'] for o in objs] == ['a', 'b']
    assert objs[0]['buried'] == 0.0 and objs[0]['scale'] == 1.0


@pytest.mark.parametrize('bad, message', [
    ({'objects': [_obj('a', 'at_mine', 0, 0), _obj('a', 'can', 5, 5)]}, 'duplicate'),
    ({'objects': [dict(_obj('a', 'can', 0, 0), **{'class': 'bomb'})]}, 'unknown class'),
    ({'objects': [dict(_obj('a', 'can', 0, 0), is_hazard=True)]}, 'is_hazard'),
    ({'objects': [_obj('a', 'at_mine', 0, 0, buried=0.9)]}, 'buried'),
    ({'objects': [_obj('a', 'at_mine', 0, 0, scale=9)]}, 'scale'),
    ({'objects': [{'id': 'a', 'class': 'can'}]}, 'missing'),
    ({'objects': [dict(_obj('a', 'can', 0, 0), x='left')]}, 'number'),
    ({'things': []}, 'objects'),
])
def test_validate_rejects(bad, message):
    with pytest.raises(ObjectError, match=message):
        validate_objects(bad, CLASSES)


def test_placement_rules():
    terrain = _plane(0.0)
    good = validate_objects({'objects': [_obj('a', 'at_mine', 10, 10), _obj(
        'b', 'ap_mine', 20, 10), _obj('c', 'can', 30, 10)]}, CLASSES)
    assert placement_errors(good, terrain, (0, 0, 0), (0, 0), [(10, 15)], RULES) == []
    bad = validate_objects({'objects': [_obj('a', 'at_mine', 1, 1), _obj(
        'b', 'ap_mine', 2, 1), _obj('c', 'can', 49, 10), _obj('d', 'can', 30, 30.5)]}, CLASSES)
    errors = '\n'.join(placement_errors(bad, terrain, (0, 0, 0), (0, 0), [(30, 30)], RULES))
    assert 'a: 1.4 m from the spawn' in errors
    assert 'a and b: 1.0 m apart' in errors
    assert 'c: (49, 10) is not 2 m inside' in errors
    assert 'd: 0.50 m from a rock' in errors
    few = validate_objects({'objects': [_obj('a', 'at_mine', 10, 10)]}, CLASSES)
    errors = placement_errors(few, terrain, (0, 0, 0), (0, 0), [], RULES)
    assert '1 hazards, needs >= 2' in errors and '0 distractors, needs >= 1' in errors


def test_place_sits_flush_on_a_slope_and_sinks_by_buried_share():
    angle = 10.0
    terrain = _plane(angle)
    obj = validate_objects({'objects': [_obj('a', 'at_mine', 0, 0, yaw=0.0, buried=0.5)]},
                           CLASSES)[0]
    p = place(obj, terrain, (0, 0, 0), height_m=0.1, normal_step_m=0.5)
    ground = 50.0 * math.tan(math.radians(angle))                # world x = 0 is grid x = 50
    assert p.z == pytest.approx(ground - 0.05, abs=1e-6)
    assert (p.x, p.y) == (0.0, 0.0)
    # Ground rises along +x: the object pitches nose-up by -angle about y (right-handed).
    assert p.pitch == pytest.approx(-math.radians(angle), abs=1e-6)
    assert p.roll == pytest.approx(0.0, abs=1e-6) and p.yaw == pytest.approx(0.0, abs=1e-6)


def test_surface_rotation_keeps_the_yaw_on_flat_ground_and_tilts_z_onto_the_normal():
    r = surface_rotation((0, 0, 1), 1.0)
    assert r[0, 0] == pytest.approx(math.cos(1.0)) and r[1, 0] == pytest.approx(math.sin(1.0))
    n = np.array([0.1, -0.2, 1.0])
    r = surface_rotation(n, 2.5)
    assert np.allclose(r[:, 2], n / np.linalg.norm(n))
    assert np.allclose(r @ r.T, np.eye(3))


def test_pose_errors_and_angle_wrap():
    terrain = _plane(0.0)
    obj = validate_objects({'objects': [_obj('a', 'at_mine', 5, 5, yaw=3.1)]}, CLASSES)[0]
    p = place(obj, terrain, (0, 0, 0), 0.1, 0.5)
    assert pose_errors(p, (5, 5, 0, 0, 0, 3.1 - 2 * math.pi), 0.05, 0.05, 0.05) == []
    errors = pose_errors(p, (5.2, 5, 0.3, 0, 0, 2.0), 0.05, 0.05, 0.05)
    assert len(errors) == 3
    assert angle_diff(math.pi - 0.01, -math.pi + 0.01) == pytest.approx(0.02)


def test_world_block_round_trip():
    terrain = _plane(5.0)
    objs = validate_objects({'objects': [_obj('hz_1', 'at_mine', 3, 4, 0.7),
                                         _obj('dx_1', 'can', -6, 2, -1.0)]}, CLASSES)
    placed = [place(o, terrain, (0, 0, 0), 0.1, 0.5) for o in objs]
    block = ''.join(object_sdf(p, 'model://m/meshes/x.obj', 1.0,
                               plain_material([0.1, 0.2, 0.3], 0.8), 0.5) for p in placed)
    world = f'<sdf><world name="w">\n{OBJECTS_BEGIN}\n{OBJECTS_END}\n</world></sdf>'
    world = replace_objects_block(world, block)
    assert '<transparency>0.50</transparency>' in world
    poses = world_objects(world)
    assert set(poses) == {'hz_1', 'dx_1'}
    for p in placed:
        assert pose_errors(p, poses[p.name], 0.001, 0.001, 0.001) == []
    assert replace_objects_block(world, '').count('<model') == 0     # block is replaced
    with pytest.raises(ValueError):
        replace_objects_block('<sdf/>', block)


def test_class_table():
    table = {'at_mine': {'hazard': True, 'shape': 'at_mine', 'colours': {'olive': [0, 0, 0]},
                         'size': SHAPES['at_mine'][1]},
             'rock': {'hazard': False, 'shape': 'rock', 'size': {'size_m': 0.3}}}
    check_classes(table)
    assert set(build_meshes(table)) == {'at_mine'}
    with pytest.raises(ObjectError, match='shape'):
        check_classes({'x': {'hazard': True, 'shape': 'cube', 'colours': {'a': [0, 0, 0]}}})
    with pytest.raises(ObjectError, match='colour'):
        check_classes({'x': {'hazard': True, 'shape': 'can'}})
