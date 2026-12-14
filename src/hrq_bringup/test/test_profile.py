"""Tests for hrq_bringup.profile: every shipped robot profile is valid; argument mapping."""

import copy
import glob
import os

from hrq_bringup.profile import (load_profile, mapping_args, operator_args, perception_args,
                                 ProfileError, safety_args, speed_args, teleop_args, validate,
                                 with_top_speed)
import pytest

ROBOTS_DIR = os.path.join(os.path.dirname(__file__), '..', 'config', 'robots')
PROFILES = sorted(glob.glob(os.path.join(ROBOTS_DIR, '*.yaml')))

MINIMAL = {
    'robot': {'name': 'r', 'sim_launch': 'r.launch.py', 'spawn_height': 0.4},
    'camera': {'parent_link': 'base', 'frame_prefix': 'cam', 'update_rate': 20.0},
    'teleop': {'max_linear_x': 0.3, 'max_linear_y': 0.25, 'max_angular_z': 0.5,
               'speed_limit': 0.6},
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


def test_a_robot_may_have_no_sideways_speed():
    profile = copy.deepcopy(MINIMAL)
    profile['teleop']['max_linear_y'] = 0
    assert with_top_speed(validate(profile), '0.6')['teleop']['max_linear_y'] == 0
    profile['teleop']['max_linear_y'] = -0.1
    with pytest.raises(ProfileError, match='max_linear_y'):
        validate(profile)


def test_top_speed_scales_sideways_and_keeps_turning():
    faster = with_top_speed(MINIMAL, '0.6')
    assert teleop_args(faster) == {'max_linear_x': '0.6', 'max_linear_y': '0.5',
                                   'max_angular_z': '0.5'}
    assert speed_args(faster) == {'max_linear_x': '0.6', 'max_linear_y': '0.5'}
    assert MINIMAL['teleop']['max_linear_x'] == 0.3


def test_no_top_speed_keeps_the_profile():
    assert with_top_speed(MINIMAL, '') == MINIMAL


@pytest.mark.parametrize('speed', ['0.61', '0', '-0.2', 'fast', 'nan', 'inf'])
def test_impossible_top_speed_is_refused(speed):
    with pytest.raises(ProfileError, match='tested up to 0.6 m/s'):
        with_top_speed(MINIMAL, speed)


@pytest.mark.parametrize('path', PROFILES, ids=os.path.basename)
def test_shipped_speed_is_within_the_tested_limit(path):
    teleop = load_profile(path)['teleop']
    assert teleop['max_linear_x'] <= teleop['speed_limit']


@pytest.mark.parametrize('blocking,text', [(True, 'true'), (False, 'false')])
def test_safety_gets_command_and_position_topics(blocking, text):
    assert safety_args(MINIMAL, blocking) == {
        'output_topic': '/robot/cmd_vel', 'pose_topic': '/gnss', 'hazard_blocking': text}


def test_hazard_list_gets_depth_camera_and_position_topics():
    assert mapping_args(MINIMAL) == {
        'depth_topic': '/d', 'camera_info_topic': '/ci', 'pose_topic': '/gnss'}


def test_detector_reads_robot_camera_topic():
    assert perception_args(MINIMAL) == {'image_topic': MINIMAL['topics']['image']}


@pytest.mark.parametrize('blocking,text', [(True, 'true'), (False, 'false')])
def test_operator_screen_gets_position_camera_and_protection_state(blocking, text):
    assert operator_args(MINIMAL, blocking) == {
        'pose_topic': '/gnss', 'fallback_image_topic': '/i', 'hazard_blocking': text}
