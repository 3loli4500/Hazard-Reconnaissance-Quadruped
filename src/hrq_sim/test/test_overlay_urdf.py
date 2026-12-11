"""The overlay must expand, contain the camera, and survive the upstream launch's YAML parsing."""

import os

from ament_index_python.packages import get_package_share_directory
import pytest
import xacro
import yaml

OVERLAY = os.path.join(os.path.dirname(__file__), '..', 'urdf', 'hrq_robot.urdf.xacro')
UPSTREAM_OFF = {'disable_camera': 'true', 'disable_d455': 'true',
                'disable_lidar_l1': 'true', 'disable_velodyne_lidar': 'true'}


def _expand(**mappings) -> str:
    try:
        get_package_share_directory('unitree_go2_description')
    except Exception:  # noqa: B902  (package not built in this environment)
        pytest.skip('upstream robot description not available')
    return xacro.process_file(OVERLAY, mappings={**UPSTREAM_OFF, **mappings}).toxml()


def test_overlay_has_camera_frames_and_sensor():
    urdf = _expand(camera_prefix='cam_x')
    assert '<link name="cam_x_link"' in urdf
    assert '<link name="cam_x_optical_frame"' in urdf
    assert 'type="rgbd_camera"' in urdf
    assert '<gz_frame_id>cam_x_optical_frame</gz_frame_id>' in urdf


def test_overlay_parses_as_yaml_string():
    # The upstream launch passes the URDF as a parameter without forcing a string type, so
    # launch_ros parses it as YAML. A colon followed by a space in a comment breaks that.
    urdf = _expand()
    assert isinstance(yaml.safe_load(urdf), str)
