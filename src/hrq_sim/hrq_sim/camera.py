"""Turn the camera section of a robot profile into xacro arguments. No ROS imports."""

from typing import Any, Dict


def camera_xacro_args(camera: Dict[str, Any]) -> Dict[str, Any]:
    """Return the arguments of urdf/camera.urdf.xacro.

    Args:
        camera: the `camera` section of a robot profile.
    """
    mount, clip = camera['mount'], camera['clip']
    return {
        'camera_parent': camera['parent_link'],
        'camera_prefix': camera['frame_prefix'],
        'camera_x': mount['x'], 'camera_y': mount['y'], 'camera_z': mount['z'],
        'camera_roll': mount['roll'], 'camera_pitch': mount['pitch'], 'camera_yaw': mount['yaw'],
        'camera_width': camera['width'], 'camera_height': camera['height'],
        'camera_hfov': camera['horizontal_fov'], 'camera_rate': camera['update_rate'],
        'camera_near': clip['near'], 'camera_far': clip['far'],
        'camera_gz_topic': camera['gz_topic'],
    }


def xacro_text(args: Dict[str, Any]) -> str:
    """Return xacro arguments as they are written on a command line."""
    return ' '.join(f'{key}:={value}' for key, value in args.items())
