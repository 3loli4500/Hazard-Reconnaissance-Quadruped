"""The gait file must be complete, found through the robot profile, and keep the body height."""

import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from hrq_sim.gait import gait_for_speed, gait_path
import pytest
import yaml

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')


def _gait(path):
    with open(path, encoding='utf-8') as handle:
        return yaml.safe_load(handle)['/**']['ros__parameters']['gait']


def _upstream():
    try:
        share = get_package_share_directory('unitree_go2_sim')
    except PackageNotFoundError:
        pytest.skip('upstream simulation package not available')
    return _gait(os.path.join(share, 'config', 'gait', 'gait.yaml'))


def test_has_exactly_the_upstream_keys():
    # The controller ignores a misspelt key silently and uses 0 for a missing one.
    ours, upstream = _gait(os.path.join(CONFIG, 'go2_gait.yaml')), _upstream()
    assert set(ours) == set(upstream)
    assert {k: type(v) for k, v in ours.items()} == {k: type(v) for k, v in upstream.items()}


def test_keeps_the_body_height_of_the_training_images():
    ours = _gait(os.path.join(CONFIG, 'go2_gait.yaml'))
    assert ours['nominal_height'] == pytest.approx(_upstream()['nominal_height'])


def test_profile_names_the_file():
    path = gait_path({'gait_file': 'go2_gait.yaml'}, CONFIG)
    assert os.path.samefile(path, os.path.join(CONFIG, 'go2_gait.yaml'))


@pytest.mark.parametrize('robot', [{}, {'gait_file': ''}, {'gait_file': None}])
def test_no_file_means_upstream_gait(robot):
    assert gait_path(robot, CONFIG) == ''


def test_missing_file_is_named():
    with pytest.raises(FileNotFoundError, match='nope.yaml'):
        gait_path({'gait_file': 'nope.yaml'}, CONFIG)


def test_slower_or_equal_speed_uses_the_file_itself():
    path = os.path.join(CONFIG, 'go2_gait.yaml')
    assert gait_for_speed(path, 0.3, 0.25) == path
    assert gait_for_speed(path, 0.1, 0.0) == path


def test_higher_speed_changes_only_the_speeds():
    path = os.path.join(CONFIG, 'go2_gait.yaml')
    faster = gait_for_speed(path, 0.6, 0.5)
    try:
        assert _gait(faster) == {**_gait(path), 'max_linear_velocity_x': 0.6,
                                 'max_linear_velocity_y': 0.5}
    finally:
        os.remove(faster)
