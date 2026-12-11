import math

from hrq_tools.motion_check import evaluate, planar_distance
import pytest


@pytest.mark.parametrize('start, end, expected', [
    ((0.0, 0.0), (0.0, 0.0), 0.0),
    ((0.0, 0.0), (3.0, 4.0), 5.0),
    ((1.0, 1.0), (1.0, -1.0), 2.0),
    ((-2.0, 0.5), (-2.6, 0.5), 0.6),
])
def test_planar_distance(start, end, expected):
    assert math.isclose(planar_distance(start, end), expected, abs_tol=1e-9)


def test_moved_far_enough_passes():
    passed, distance = evaluate((0.0, 0.0), (0.8, 0.1), 0.5)
    assert passed
    assert math.isclose(distance, math.hypot(0.8, 0.1))


def test_not_moving_fails():
    assert evaluate((1.0, 2.0), (1.0, 2.0), 0.5) == (False, 0.0)


def test_exactly_at_threshold_fails():
    passed, _ = evaluate((0.0, 0.0), (0.5, 0.0), 0.5)
    assert not passed


def test_backward_motion_counts_as_distance():
    passed, distance = evaluate((0.0, 0.0), (-0.7, 0.0), 0.5)
    assert passed
    assert math.isclose(distance, 0.7)
