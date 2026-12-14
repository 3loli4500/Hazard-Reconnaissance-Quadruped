"""Tests for the steering and pass/fail logic of system_check.py."""

import math

from hrq_tools.driving import Approach, Pose, pose_from_quaternion, steer
import pytest

ORIGIN = Pose(0.0, 0.0, 0.3, 0.0, 0.0)


@pytest.mark.parametrize('target,forward,turn', [
    ((5.0, 0.0), 0.3, 0.0),            # straight ahead: walk
    ((0.0, 5.0), 0.0, 0.5),            # to the left: turn left on the spot
    ((0.0, -5.0), 0.0, -0.5),
    ((-5.0, 0.001), 0.0, 0.5),         # behind: turn around
])
def test_steer(target, forward, turn):
    assert steer(ORIGIN, target, 0.3, 0.5, 1.5, 0.5) == pytest.approx((forward, turn), abs=1e-3)


def test_the_shortest_turn_is_taken_across_half_a_turn():
    pose = Pose(0.0, 0.0, 0.0, math.radians(170), 0.0)
    assert math.degrees(pose.turn_to((-5.0, -1.0))) == pytest.approx(21.3, abs=0.1)


def test_pose_from_quaternion():
    half = math.radians(30) / 2
    turned = pose_from_quaternion(1, 2, 3, 0, 0, math.sin(half), math.cos(half))
    assert math.degrees(turned.yaw) == pytest.approx(30)
    assert turned.tilt == pytest.approx(0)
    leaning = pose_from_quaternion(0, 0, 0, math.sin(half), 0, 0, math.cos(half))
    assert math.degrees(leaning.tilt) == pytest.approx(30)


def test_a_good_approach_has_no_problems():
    assert Approach(True, True, 1.45, 0.9).problems(1.2, 0.3) == []


def test_every_problem_is_named():
    text = '; '.join(Approach(False, False, 0.8, 0.0).problems(1.2, 0.3))
    for word in ('hazard list', 'did not block', '0.80 m', 'could not leave'):
        assert word in text
