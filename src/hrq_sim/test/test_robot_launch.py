"""A robot profile's launch file must be found, and a wrong name must say what is available."""

import os

from hrq_sim.robot_launch import gz_world_args, robot_launch_path
import pytest

LAUNCH = os.path.join(os.path.dirname(__file__), '..', 'launch')


@pytest.mark.parametrize('name', ['go2.launch.py', 'wheeled.launch.py'])
def test_shipped_launch_files_are_found(name):
    assert robot_launch_path({'sim_launch': name}, LAUNCH) == os.path.join(LAUNCH, name)


def test_unknown_launch_file_lists_the_known_ones():
    with pytest.raises(FileNotFoundError, match='available: go2.launch.py, wheeled.launch.py'):
        robot_launch_path({'sim_launch': 'boat.launch.py'}, LAUNCH)


def test_headless_adds_the_server_flags():
    assert gz_world_args('w.sdf', False) == 'w.sdf'
    assert gz_world_args('w.sdf', True) == 'w.sdf -s --headless-rendering'
