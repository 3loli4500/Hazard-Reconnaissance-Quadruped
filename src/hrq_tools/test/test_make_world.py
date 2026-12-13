"""A new world must come out of one command, complete, next to the existing ones (SYS-MOD-12)."""

import importlib.util
import io
import os
import zipfile

from hrq_tools.world_files import WorldFiles
import numpy as np
from PIL import Image
import pytest
import yaml

PACKAGE = os.path.join(os.path.dirname(__file__), '..')
WORLDS = os.path.join(PACKAGE, '..', 'hrq_worlds')

TERRAIN_WORLD = """<sdf version="1.9"><world name="made_up">
<spherical_coordinates><latitude_deg>10</latitude_deg><longitude_deg>20</longitude_deg>
<elevation>30</elevation></spherical_coordinates>
<model name="m"><link name="ground">
<collision name="c"><pose>0 0 -1 0 0 0</pose><geometry><heightmap>
<uri>mesh/height_map.png</uri><size>100 100 4</size></heightmap></geometry></collision>
<visual name="v"><geometry><heightmap><uri>mesh/height_map.png</uri><size>100 100 4</size>
<pos>0 0 -1</pos></heightmap></geometry></visual></link></model></world></sdf>"""


def _script(name: str):
    """Load a script of this package as a module."""
    spec = importlib.util.spec_from_file_location(
        name, os.path.join(PACKAGE, 'scripts', f'{name}.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _tree(root: str) -> dict:
    """Return the content of every file below a folder."""
    found = {}
    for folder, _, files in os.walk(root):
        for name in files:
            path = os.path.join(folder, name)
            with open(path, 'rb') as handle:
                found[os.path.relpath(path, root)] = handle.read()
    return found


@pytest.fixture
def worlds(tmp_path):
    """Return a hrq_worlds folder that holds only what a template world must offer."""
    if not os.path.isdir(WORLDS):
        pytest.skip('hrq_worlds is not next to this package')
    source = WorldFiles(WORLDS, 'hrq_terrain')
    copy = WorldFiles(str(tmp_path / 'w'), 'hrq_terrain')
    os.makedirs(copy.layout_dir)
    os.makedirs(os.path.dirname(copy.sdf))
    for model, names in ((source.terrain_model, ['ground_diffuse.jpg', 'ground_normal.jpg']),
                         (source.rocks_model, ['rock_diffuse.jpg', 'rock_normal.jpg'])):
        folder = os.path.join(copy.model_dir(model), 'materials', 'textures')
        os.makedirs(folder)
        for name in names:
            with open(os.path.join(folder, name), 'w', encoding='utf-8') as handle:
                handle.write('picture')
    with open(source.zones, encoding='utf-8') as src, open(copy.zones, 'w') as dst:
        dst.write(src.read())
    return copy.root


@pytest.fixture
def terrain(tmp_path):
    """Return a made-up 100 m x 100 m elevation file: gentle waves."""
    x, y = np.meshgrid(np.linspace(0, 2 * np.pi, 129), np.linspace(0, 2 * np.pi, 129))
    heights = ((np.sin(x) + np.cos(y) + 2) / 4 * 65535).astype(np.uint16)
    picture = io.BytesIO()
    Image.fromarray(heights).save(picture, format='PNG')
    path = tmp_path / 'made_up.zip'
    with zipfile.ZipFile(path, 'w') as archive:
        archive.writestr('made_up.world', TERRAIN_WORLD)
        archive.writestr('mesh/height_map.png', picture.getvalue())
    return str(path)


def test_one_command_makes_a_complete_world(worlds, terrain):
    make_world = _script('make_world')
    before = _tree(worlds)
    args = ['--terrain', terrain, '--name', 'waves', '--worlds-dir', worlds]
    assert make_world.main(args) == 0

    files, after = WorldFiles(worlds, 'waves'), _tree(worlds)
    assert {k: after[k] for k in before} == before                 # nothing else was touched
    assert all('waves' in name for name in set(after) - set(before))
    for path in (files.sdf, files.catalogue, files.hazards, files.zones):
        assert os.path.isfile(path), path
    with open(files.catalogue, encoding='utf-8') as handle:
        assert yaml.safe_load(handle)['file'] == 'worlds/waves.sdf'
    with open(files.sdf, encoding='utf-8') as handle:
        world = handle.read()
    for model in (files.terrain_model, files.rocks_model, files.embankment_model):
        assert f'model://{model}<' in world
    assert 'hrq_terrain' not in world

    assert make_world.main(args) == 1                              # needs --replace
    assert make_world.main([*args, '--replace', '--seed', '3']) == 0


def test_a_failure_writes_nothing(worlds, terrain):
    before = _tree(worlds)
    assert _script('make_world').main(['--terrain', terrain, '--name', 'far', '--worlds-dir',
                                       worlds, '--center', '500', '0']) == 1
    assert _tree(worlds) == before


@pytest.mark.parametrize('name', ['Big', 'a b', '1st', '../x', 'upstream', 'hrq_objects'])
def test_bad_names_are_refused(name):
    with pytest.raises(SystemExit):
        _script('make_world').parse_args(['--terrain', 't', '--name', name, '--worlds-dir', 'w'])


def _shipped_worlds():
    """Return the names of the worlds in this repository."""
    folder = os.path.join(WORLDS, 'config', 'worlds')
    return sorted(f[:-5] for f in os.listdir(folder) if f.endswith('.yaml')) \
        if os.path.isdir(folder) else []


@pytest.mark.parametrize('world', _shipped_worlds())
def test_shipped_world_passes_the_mine_and_route_checks(world):
    make_world = _script('make_world')
    for check in ('hazard_check.py', 'route_check.py'):
        make_world.run_tool(check, '--worlds-dir', WORLDS, '--world', world)
