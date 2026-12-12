"""Tests for hrq_tools.meshes: rocks, embankment and OBJ output."""

import math

from hrq_tools.meshes import embankment, obj_text, parse_obj, rock
import numpy as np
import pytest


def _closed(mesh) -> bool:
    """Every edge is shared by exactly two faces (watertight)."""
    edges = {}
    for face in mesh.faces:
        for a, b in zip(face, np.roll(face, -1)):
            key = (min(a, b), max(a, b))
            edges[key] = edges.get(key, 0) + 1
    return all(count == 2 for count in edges.values())


def test_rock_is_unit_sized_seeded_and_rests_on_z0():
    a = rock(np.random.default_rng(3))
    b = rock(np.random.default_rng(3))
    c = rock(np.random.default_rng(4))
    assert np.allclose(a.vertices, b.vertices)
    assert not np.allclose(a.vertices, c.vertices)
    assert np.ptp(a.vertices, axis=0).max() == pytest.approx(1.0)
    assert a.vertices[:, 2].min() == pytest.approx(0.0)
    assert _closed(a)
    assert a.uvs.shape == (len(a.vertices), 2)
    assert np.all(np.isfinite(a.normals()))


def test_embankment_angles_and_footprint():
    m = embankment(height_m=3.0, ramp_deg=22.0, back_deg=30.0, top_m=3.0, width_m=6.0,
                   depth_m=1.0, texture_m=4.0)
    slopes = sorted(set(np.round(m.face_slopes_deg(), 3)))
    assert 0.0 in slopes and 90.0 in slopes                      # top / bottom, side walls
    assert 22.0 in slopes and 30.0 in slopes
    assert m.vertices[:, 2].max() == pytest.approx(3.0)
    assert m.vertices[:, 2].min() == pytest.approx(-1.0)
    # Where the ramp and the back slope cross z = 0, the footprint is centred on x = 0 and
    # as long as ramp run + top + back run.
    toe = m.vertices[:, 0].min() + 1.0 / math.tan(math.radians(22))
    heel = m.vertices[:, 0].max() - 1.0 / math.tan(math.radians(30))
    assert (toe + heel) / 2 == pytest.approx(0.0, abs=1e-9)
    assert heel - toe == pytest.approx(3 / math.tan(math.radians(22)) + 3
                                       + 3 / math.tan(math.radians(30)))
    assert np.ptp(m.vertices[:, 1]) == pytest.approx(6.0)
    centre = m.vertices.mean(axis=0)
    n = np.cross(m.vertices[m.faces[:, 1]] - m.vertices[m.faces[:, 0]],
                 m.vertices[m.faces[:, 2]] - m.vertices[m.faces[:, 0]])
    mids = m.vertices[m.faces].mean(axis=1)
    assert np.all(np.einsum('ij,ij->i', n, mids - centre) > 0)  # all faces point outward
    with pytest.raises(ValueError):
        embankment(3.0, 95.0, 22.0, 3.0, 6.0, 1.0, 4.0)


def test_obj_text_counts():
    m = rock(np.random.default_rng(1), subdivisions=1)
    text = obj_text(m, 'r')
    lines = text.splitlines()
    assert sum(line.startswith('v ') for line in lines) == len(m.vertices)
    assert sum(line.startswith('vt ') for line in lines) == len(m.vertices)
    assert sum(line.startswith('vn ') for line in lines) == len(m.vertices)
    assert sum(line.startswith('f ') for line in lines) == len(m.faces)
    first_face = next(line for line in lines if line.startswith('f '))
    assert first_face.count('/') == 6


def test_parse_obj_round_trip():
    m = embankment(3.0, 22.0, 22.0, 3.0, 6.0, 0.5, 4.0)
    back = parse_obj(obj_text(m, 'e'))
    assert np.allclose(back.vertices, m.vertices, atol=1e-5)
    assert np.array_equal(back.faces, m.faces)
    assert np.allclose(back.face_slopes_deg(), m.face_slopes_deg(), atol=1e-3)
    with pytest.raises(ValueError):
        parse_obj('# empty')
