"""Tests for hrq_bringup.profile: every shipped robot profile is valid; argument mapping."""

import copy
import glob
import os

from hrq_bringup.profile import (load_profile, mapping_args, operator_args, perception_args,
                                 ProfileError, safety_args, teleop_args, validate)
import pytest

ROBOTS_DIR = os.path.join(os.path.dirname(__file__), '..', 'config', 'robots')
PROFILES = sorted(glob.glob(os.path.join(ROBOTS_DIR, '*.yaml')))

MINIMAL = {
    'robot': {'name': 'r', 'spawn_height': 0.4},
    'camera': {'parent_link': 'base', 'frame_prefix': 'cam', 'update_rate': 20.0},
    'teleop': {'max_linear_x': 0.3, 'max_linear_y': 0.25, 'max_angular_z': 0.5},
    'topics': {'cmd_vel': '/robot/cmd_vel', 'odom': '/odom', 'pose': '/gnss',
               'image': '/i', 'depth': '/d', 'camera_info': '/ci'},
}


def test_profiles_exist():
    assert PROFILES, f'no robot profiles in {ROBOTS_DIR}'


@pytest.mark.parametrize('path', PROFILES, ids=os.path.basename)
def test_shipped_profile_is_valid(path):
    load_profile(path)


def test_minimal_profile_is_valid():
    assert validate(copy.deepcopy(MINIMAL)) == MINIMAL


@pytest.mark.parametrize('section,key', [('topics', 'cmd_vel'), ('teleop', 'max_linear_x'),
                                         ('robot', 'name')])
def test_missing_key_is_named(section, key):
    profile = copy.deepcopy(MINIMAL)
    del profile[section][key]
    with pytest.raises(ProfileError, match=f'{section}.{key}'):
        validate(profile)


@pytest.mark.parametrize('value', [0, -0.1, 'fast', True])
def test_bad_number_rejected(value):
    profile = copy.deepcopy(MINIMAL)
    profile['teleop']['max_angular_z'] = value
    with pytest.raises(ProfileError, match='max_angular_z'):
        validate(profile)


def test_empty_topic_rejected():
    profile = copy.deepcopy(MINIMAL)
    profile['topics']['cmd_vel'] = ''
    with pytest.raises(ProfileError, match='topics.cmd_vel'):
        validate(profile)


def test_not_a_mapping_rejected():
    with pytest.raises(ProfileError):
        validate(['not', 'a', 'mapping'])


def test_teleop_args_are_float_strings():
    assert teleop_args(MINIMAL) == {'max_linear_x': '0.3', 'max_linear_y': '0.25',
                                    'max_angular_z': '0.5'}


@pytest.mark.parametrize('blocking,text', [(True, 'true'), (False, 'false')])
def test_safety_gets_command_and_position_topics(blocking, text):
    assert safety_args(MINIMAL, blocking) == {
        'output_topic': '/robot/cmd_vel', 'pose_topic': '/gnss', 'hazard_blocking': text}


def test_hazard_list_gets_depth_camera_and_position_topics():
    assert mapping_args(MINIMAL) == {
        'depth_topic': '/d', 'camera_info_topic': '/ci', 'pose_topic': '/gnss'}


def test_detector_reads_robot_camera_topic():
    assert perception_args(MINIMAL) == {'image_topic': MINIMAL['topics']['image']}


def test_operator_screen_gets_position_and_protection_state():
    assert operator_args(MINIMAL, True, True) == {'pose_topic': '/gnss', 'hazard_blocking': 'true'}


def test_operator_screen_shows_the_plain_camera_without_the_detector():
    assert operator_args(MINIMAL, False, False) == {
        'pose_topic': '/gnss', 'hazard_blocking': 'false', 'image_topic': '/i'}
