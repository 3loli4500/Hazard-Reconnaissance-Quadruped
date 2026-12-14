"""Every robot model must expand and carry the camera; the Go2's must survive a YAML parser."""

import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from hrq_sim.camera import camera_xacro_args, xacro_text
import pytest
import xacro
import yaml

URDF = os.path.join(os.path.dirname(__file__), '..', 'urdf')
UPSTREAM_OFF = {'disable_camera': 'true', 'disable_d455': 'true',
                'disable_lidar_l1': 'true', 'disable_velodyne_lidar': 'true'}
CAMERA = {'parent_link': 'base_link', 'frame_prefix': 'cam_x',
          'mount': {'x': 0.1, 'y': 0.0, 'z': 0.2, 'roll': 0.0, 'pitch': 0.3, 'yaw': 0.0},
          'width': 800, 'height': 600, 'horizontal_fov': 1.2, 'update_rate': 10.0,
          'clip': {'near': 0.1, 'far': 9.0}, 'gz_topic': 'eye'}


def _expand(model: str, **more) -> str:
    """Return the URDF of a model with the test camera."""
    args = {**camera_xacro_args(CAMERA), **more}
    return xacro.process_file(os.path.join(URDF, model),
                              mappings={k: str(v) for k, v in args.items()}).toxml()


def _go2() -> str:
    try:
        get_package_share_directory('unitree_go2_description')
    except PackageNotFoundError:
        pytest.skip('upstream robot description not available')
    return _expand('go2.urdf.xacro', **UPSTREAM_OFF)


@pytest.mark.parametrize('urdf', [_go2, lambda: _expand('rover.urdf.xacro')],
                         ids=['go2', 'rover'])
def test_robot_has_the_camera(urdf):
    text = urdf()
    robot = ET.fromstring(text)
    links = {link.get('name') for link in robot.iter('link')}
    assert {'base_link', 'cam_x_link', 'cam_x_optical_frame'} <= links
    sensor = next(s for s in robot.iter('sensor') if s.get('type') == 'rgbd_camera')
    assert sensor.find('gz_frame_id').text == 'cam_x_optical_frame'
    assert sensor.find('camera/image/width').text == '800'


def test_go2_parses_as_yaml_string():
    # The upstream launch passes the URDF as a parameter without forcing a string type, so
    # launch_ros parses it as YAML. A colon followed by a space in a comment breaks that.
    assert isinstance(yaml.safe_load(_go2()), str)


def test_rover_listens_and_reports_on_the_given_topics():
    robot = ET.fromstring(_expand('rover.urdf.xacro', cmd_vel_topic='/a', odom_topic='/b',
                                  pose_topic='/c', max_linear_x=0.6))
    drive, position = robot.iter('plugin')
    assert (drive.find('topic').text, drive.find('odom_topic').text) == ('/a', '/b')
    assert float(drive.find('max_linear_velocity').text) == 0.6
    assert len(drive.findall('left_joint')) == len(drive.findall('right_joint')) == 2
    assert position.find('odom_topic').text == '/c'


def test_xacro_text():
    assert xacro_text({'a': 1, 'b': 'x'}) == 'a:=1 b:=x'
