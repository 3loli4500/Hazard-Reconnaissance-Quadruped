"""Tests for hrq_tools.spread: even, seeded point layouts."""

import math

from hrq_tools.spread import spread_points, SpreadError
import numpy as np
import pytest


def _min_gap(points):
    return min(math.hypot(a[0] - b[0], a[1] - b[1])
               for i, a in enumerate(points) for b in points[i + 1:])


def test_points_are_seeded_inside_and_well_spread():
    a = spread_points(np.random.default_rng(1), 30, (0, 50, 0, 50), 5.0)
    b = spread_points(np.random.default_rng(1), 30, (0, 50, 0, 50), 5.0)
    assert a == b and len(a) == 30
    assert all(0 <= x <= 50 and 0 <= y <= 50 for x, y in a)
    # Best-candidate keeps points far apart: much more than plain random would.
    assert _min_gap(a) >= 5.0


def test_accept_and_others_are_respected():
    others = [(25.0, 25.0)]
    pts = spread_points(np.random.default_rng(2), 20, (0, 50, 0, 50), 3.0,
                        accept=lambda x, y: x < 40.0, others=others, others_gap_m=8.0)
    assert all(x < 40.0 for x, _ in pts)
    assert all(math.hypot(x - 25.0, y - 25.0) >= 8.0 for x, y in pts)


def test_too_many_points_fail():
    with pytest.raises(SpreadError):
        spread_points(np.random.default_rng(3), 100, (0, 10, 0, 10), 3.0)
    with pytest.raises(SpreadError):
        spread_points(np.random.default_rng(3), 3, (5, 5, 0, 10), 1.0)
