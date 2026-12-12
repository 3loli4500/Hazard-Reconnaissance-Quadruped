"""Tests for hrq_tools.labelling: projection, visibility, boxes and label rules."""

import math

from hrq_tools import meshes
from hrq_tools.labelling import (box_iou, Camera, difference_box, label_object, LabelRules,
                                 parse_yolo_line, surface_points, Verdict, yolo_line)
import numpy as np
import pytest

CAMERA = Camera(640, 480, math.pi / 2)              # focal length 320 px
RULES = LabelRules(min_size_px=10, ignore_below_px=5, matters_within_m=10.0,
                   min_visible_share=0.3, depth_tolerance_m=0.005, depth_tolerance_share=0.004)
HERE, LEVEL = np.zeros(3), np.eye(3)


def _plate(distance, width=0.4, height=0.2, y=0.0, z=0.0):
    """Points of an upright plate facing the camera."""
    ys, zs = np.meshgrid(np.linspace(-width / 2, width / 2, 201) + y,
                         np.linspace(-height / 2, height / 2, 101) + z)
    return np.stack([np.full(ys.size, float(distance)), ys.ravel(), zs.ravel()], axis=1)


def _depth(value=np.inf):
    return np.full((480, 640), value, dtype=np.float32)


def _label(points, depth):
    return label_object(points, HERE, LEVEL, CAMERA, depth, RULES)


def test_projection_of_known_points():
    assert CAMERA.focal_px == pytest.approx(320.0)
    uvd = CAMERA.project(np.array([[2.0, 0.0, 0.0], [2.0, 1.0, 0.5]]))
    assert uvd[0] == pytest.approx([320, 240, 2])
    assert uvd[1] == pytest.approx([160, 160, 2])    # left and up in the image


def test_rotated_camera_sees_what_it_turns_to():
    left = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])    # looks along +y
    points = _plate(2.0)[:, [1, 0, 2]]
    assert label_object(points, HERE, left, CAMERA, _depth(2.0), RULES).verdict is Verdict.LABEL
    assert _label(points - [0.0, 4.0, 0.0], _depth(2.0)).verdict is Verdict.ABSENT


def test_visible_object_gets_its_exact_box():
    label = _label(_plate(2.0), _depth(2.0))
    assert label.verdict is Verdict.LABEL
    assert label.box == (288, 224, 352, 256)         # 0.4 m x 0.2 m at 2 m, 320 px focal length
    assert label.visible_share == pytest.approx(1.0)
    assert label.distance_m == pytest.approx(2.0)


def test_buried_part_is_not_in_the_box():
    depth = _depth(2.0)
    depth[240:] = 1.5                                # ground in front of the lower half
    label = _label(_plate(2.0), depth)
    assert label.verdict is Verdict.LABEL
    assert label.box == (288, 224, 352, 240)
    assert label.visible_share == pytest.approx(0.5, abs=0.05)


def test_hidden_object_gets_no_label():
    assert _label(_plate(2.0), _depth(1.0)).verdict is Verdict.ABSENT


def test_object_behind_the_camera_gets_no_label():
    assert _label(_plate(-2.0), _depth()).verdict is Verdict.ABSENT


def test_mostly_hidden_object_drops_the_image():
    depth = _depth(1.0)
    depth[:, 288:300] = 2.0                          # under a fifth of it shows
    assert _label(_plate(2.0), depth).verdict is Verdict.AMBIGUOUS


@pytest.mark.parametrize('width, distance, verdict', [
    (0.10, 2.0, Verdict.LABEL),                      # 16 px
    (0.05, 2.0, Verdict.AMBIGUOUS),                  # 8 px, near: neither box nor no box is fair
    (0.02, 2.0, Verdict.ABSENT),                     # 3 px
    (0.35, 14.0, Verdict.ABSENT),                    # 8 px, but too far away to matter
    (0.60, 14.0, Verdict.LABEL),                     # 14 px: labelled at any distance
])
def test_size_rules(width, distance, verdict):
    assert _label(_plate(distance, width, width / 2), _depth(distance)).verdict is verdict


def test_surface_points_lie_on_the_mesh():
    mesh = meshes.can(0.066, 0.12)
    points = surface_points(mesh.vertices, mesh.faces, 2000, np.random.default_rng(1))
    assert len(points) == len(mesh.vertices) + 2000
    assert points.min(0) == pytest.approx(mesh.vertices.min(0))
    assert points.max(0) == pytest.approx(mesh.vertices.max(0))


def test_yolo_line_round_trip():
    line = yolo_line(1, (288, 224, 352, 256), CAMERA)
    assert line == '1 0.500000 0.500000 0.100000 0.066667'
    cls, box = parse_yolo_line(line, CAMERA)
    assert cls == 1
    assert box == pytest.approx((288, 224, 352, 256), abs=1e-3)


def test_box_iou():
    assert box_iou((0, 0, 10, 10), (0, 0, 10, 10)) == 1.0
    assert box_iou((0, 0, 10, 10), (5, 0, 15, 10)) == pytest.approx(1 / 3)
    assert box_iou((0, 0, 10, 10), (10, 0, 20, 10)) == 0.0


def test_difference_box_finds_the_object_and_ignores_the_rest():
    without = _depth(5.0)
    with_objects = without.copy()
    with_objects[100:110, 200:230] = 4.0             # the object
    with_objects[92:95, 200:230] = 4.5               # another one behind it, not touching
    with_objects[110:112, 200:230] = 5.0 - 0.01      # flicker below the threshold
    box = difference_box(with_objects, without, (201, 101, 229, 109), 10, 0.005, 0.004)
    assert box == (200, 100, 230, 110)
    assert difference_box(without, without, (201, 101, 229, 109), 10, 0.005, 0.004) is None
