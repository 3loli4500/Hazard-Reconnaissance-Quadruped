"""Tests for hrq_bringup.includes: one subsystem's arguments don't reach the next."""

import os

from hrq_bringup.includes import include_file, include_file_scoped
from launch import LaunchDescription, LaunchService
import pytest
import yaml

SRC = os.path.join(os.path.dirname(__file__), '..', '..')
OVERRIDDEN_CONFIGS = ('hrq_safety/config/safety.yaml', 'hrq_perception/config/detector.yaml')

SUBSYSTEM = """
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def record(context):
    with open({out!r}, 'a') as handle:
        handle.write(LaunchConfiguration('config').perform(context) + '\\n')


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('config', default_value={default!r}),
                              OpaqueFunction(function=record)])
"""


def _run(tmp_path, include, arguments=None):
    out = tmp_path / 'seen.txt'
    actions = []
    for name in ('first', 'second'):
        path = tmp_path / f'{name}.launch.py'
        path.write_text(SUBSYSTEM.format(out=str(out), default=f'{name}.yaml'))
        actions.append(include(str(path), (arguments or {}).get(name, {})))
    service = LaunchService(noninteractive=True)
    service.include_launch_description(LaunchDescription(actions))
    assert service.run() == 0
    return out.read_text().split()


def test_scoped_includes_keep_their_own_config(tmp_path):
    assert _run(tmp_path, include_file_scoped) == ['first.yaml', 'second.yaml']


def test_scoped_include_still_takes_arguments(tmp_path):
    seen = _run(tmp_path, include_file_scoped, {'first': {'config': 'mine.yaml'}})
    assert seen == ['mine.yaml', 'second.yaml']


def test_plain_include_shares_its_settings(tmp_path):
    # Documents the launch behavior the scope protects from.
    assert _run(tmp_path, include_file) == ['first.yaml', 'first.yaml']


@pytest.mark.parametrize('config', OVERRIDDEN_CONFIGS)
def test_profile_values_can_override_config(config):
    # With use_sim_time set (always, in simulation), values under a node name beat the launch
    # overrides, so a robot profile's topics would be ignored without any error.
    with open(os.path.join(SRC, config), encoding='utf-8') as handle:
        assert list(yaml.safe_load(handle)) == ['/**']
