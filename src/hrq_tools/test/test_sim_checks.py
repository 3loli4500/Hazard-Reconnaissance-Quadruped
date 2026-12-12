"""Tests for hrq_tools.sim_checks: real-time factor, gz pose parsing and ground verdict."""

from hrq_tools.sim_checks import ground_verdict, parse_gz_pose, real_time_factor
import pytest

GZ_OUTPUT = """
Requesting state for world [hrq_terrain]...

Model: [10]
  - Name: robot
  - Pose [ XYZ (m) ] [ RPY (rad) ]:
    [-174.798000 -95.070500 -3.461780]
    [0.034043 -0.005096 -0.018815]
"""

LIMITS = {'min_clearance_m': 0.1, 'max_clearance_m': 0.6, 'max_tilt_rad': 0.35,
          'max_z_change_m': 0.02}


def test_real_time_factor():
    assert real_time_factor([(0.0, 0.0), (10.0, 6.0)]) == pytest.approx(0.6)
    assert real_time_factor([(5.0, 1.0), (7.0, 2.0), (15.0, 11.0)]) == pytest.approx(1.0)
    assert real_time_factor([(0.0, 0.0)]) == 0.0
    assert real_time_factor([(1.0, 0.0), (1.0, 5.0)]) == 0.0


def test_parse_gz_pose():
    assert parse_gz_pose(GZ_OUTPUT) == pytest.approx(
        (-174.798, -95.0705, -3.46178, 0.034043, -0.005096, -0.018815))
    with pytest.raises(ValueError):
        parse_gz_pose('Requesting state for world [w]...\nModel not found')


def _pose(z, roll=0.0, pitch=0.0):
    return (0.0, 0.0, z, roll, pitch, 0.0)


def test_standing_robot_passes():
    ok, problems = ground_verdict([_pose(-3.46), _pose(-3.465)], [-3.69, -3.69], **LIMITS)
    assert ok and not problems


@pytest.mark.parametrize('z,roll,word', [
    (-3.65, 0.0, 'sunk'),          # 0.04 m above the ground
    (-2.80, 0.0, 'floating'),      # 0.89 m above the ground
    (-3.46, 0.6, 'upright'),       # rolled over
])
def test_bad_poses_fail(z, roll, word):
    ok, problems = ground_verdict([_pose(z, roll)], [-3.69], **LIMITS)
    assert not ok and word in ' '.join(problems)


def test_sinking_robot_fails():
    ok, problems = ground_verdict([_pose(-3.40), _pose(-3.46)], [-3.69, -3.69], **LIMITS)
    assert not ok and 'changed' in problems[0]


def test_no_samples_fail():
    assert ground_verdict([], [], **LIMITS) == (False, ['no pose samples'])
