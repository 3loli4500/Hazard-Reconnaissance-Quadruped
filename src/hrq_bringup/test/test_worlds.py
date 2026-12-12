"""Tests for hrq_bringup.worlds: catalogue lookup, validation and spawn arguments."""

import os

from hrq_bringup.worlds import (available, load_world, sim_args, UPSTREAM, validate_entry,
                                WorldError)
import pytest

ENTRY = """world: hill
file: worlds/hill.sdf
spawn: {x: -175, y: -95, yaw: 0.5, ground_z: -3.693}
"""


@pytest.fixture
def catalogue(tmp_path):
    (tmp_path / 'hill.yaml').write_text(ENTRY)
    return str(tmp_path)


def test_available_lists_entries_and_upstream(catalogue):
    assert available(catalogue) == ['hill', UPSTREAM]
    assert available('/nonexistent') == [UPSTREAM]


def test_load_world_resolves_file(catalogue):
    entry = load_world(catalogue, '/share/w', 'hill')
    assert entry['file'] == os.path.join('/share/w', 'worlds/hill.sdf')
    assert entry['spawn']['ground_z'] == -3.693


def test_unknown_world_names_the_choices(catalogue):
    with pytest.raises(WorldError, match='hill, upstream'):
        load_world(catalogue, '/share/w', 'moon')


def test_upstream_is_flat_origin():
    entry = load_world('/nonexistent', '/share/w', UPSTREAM)
    assert entry['file'] == ''
    assert sim_args(entry, 0.375) == {'world_file': '', 'spawn_x': '0.0', 'spawn_y': '0.0',
                                      'spawn_z': '0.375', 'spawn_yaw': '0.0'}


def test_spawn_height_adds_to_ground(catalogue):
    args = sim_args(load_world(catalogue, '/s', 'hill'), 0.375)
    assert float(args['spawn_z']) == pytest.approx(-3.318)
    assert (args['spawn_x'], args['spawn_y'], args['spawn_yaw']) == ('-175.0', '-95.0', '0.5')


@pytest.mark.parametrize('entry', [
    None,
    {'spawn': {'x': 0, 'y': 0, 'yaw': 0, 'ground_z': 0}},
    {'file': 'w.sdf'},
    {'file': 'w.sdf', 'spawn': {'x': 0, 'y': 0, 'yaw': 0}},
    {'file': 'w.sdf', 'spawn': {'x': 'a', 'y': 0, 'yaw': 0, 'ground_z': 0}},
    {'file': 'w.sdf', 'spawn': {'x': True, 'y': 0, 'yaw': 0, 'ground_z': 0}},
])
def test_invalid_entries_rejected(entry):
    with pytest.raises(WorldError):
        validate_entry(entry, 'test')


def test_shipped_catalogue_is_valid():
    """Every entry hrq_worlds ships loads (skipped when hrq_worlds is not in the workspace)."""
    here = os.path.dirname(os.path.abspath(__file__))
    catalogue = os.path.join(here, '..', '..', 'hrq_worlds', 'config', 'worlds')
    if not os.path.isdir(catalogue):
        pytest.skip('hrq_worlds source not found next to hrq_bringup')
    names = [n for n in available(catalogue) if n != UPSTREAM]
    assert names
    for name in names:
        load_world(catalogue, '/share', name)
