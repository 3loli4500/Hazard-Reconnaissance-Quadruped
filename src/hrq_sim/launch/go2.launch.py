"""Start Gazebo with the Unitree Go2, which walks under the CHAMP controller.

Wraps the upstream launch file without editing it (D-013): the robot model with HRQ's camera goes
in through `unitree_go2_description_path`, Gazebo flags through `world`, and the walk through
`gait_file`. Included by sim.launch.py, which passes every argument.
"""

import os

from ament_index_python.packages import get_package_share_directory
from hrq_sim.camera import camera_xacro_args, xacro_text
from hrq_sim.gait import gait_for_speed, gait_path
from hrq_sim.robot_launch import gz_world_args, ROBOT_LAUNCH_ARGS
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml

UPSTREAM_SIM_PKG = 'unitree_go2_sim'
UPSTREAM_LAUNCH = 'unitree_go2_launch.py'
UPSTREAM_GAIT = 'config/gait/gait.yaml'
UPSTREAM_DESCRIPTION_PKG = 'unitree_go2_description'
UPSTREAM_WORLD = 'worlds/default.sdf'


def _launch_setup(context):
    """Start Gazebo and the robot with its walking controller."""
    args = {name: LaunchConfiguration(name).perform(context) for name in ROBOT_LAUNCH_ARGS}
    with open(args['robot_profile'], encoding='utf-8') as handle:
        profile = yaml.safe_load(handle)
    robot = profile['robot']
    share = get_package_share_directory('hrq_sim')
    upstream = get_package_share_directory(UPSTREAM_SIM_PKG)

    model = os.path.join(share, 'urdf', 'go2.urdf.xacro')
    world = args['world_file'] or os.path.join(
        get_package_share_directory(UPSTREAM_DESCRIPTION_PKG), UPSTREAM_WORLD)
    gait = gait_path(robot, os.path.join(share, 'config')) or os.path.join(upstream, UPSTREAM_GAIT)
    upstream_args = {
        'unitree_go2_description_path':
            f"{model} {xacro_text(camera_xacro_args(profile['camera']))}",
        'world': gz_world_args(world, args['headless'] == 'true'),
        'rviz': 'false',
        'robot_name': robot['name'],
        'world_init_x': args['spawn_x'],
        'world_init_y': args['spawn_y'],
        'world_init_z': args['spawn_z'],
        'world_init_heading': args['spawn_yaw'],
        'gait_file': gait_for_speed(gait, float(args['max_linear_x']),
                                    float(args['max_linear_y'])),
    }
    upstream_args.update({name: str(bool(off)).lower()
                          for name, off in robot['upstream_sensors'].items()})
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(upstream, 'launch', UPSTREAM_LAUNCH)),
        launch_arguments=upstream_args.items())]


def generate_launch_description() -> LaunchDescription:
    """Declare the arguments every robot launch file takes and start this robot."""
    return LaunchDescription([DeclareLaunchArgument(name) for name in ROBOT_LAUNCH_ARGS]
                             + [OpaqueFunction(function=_launch_setup)])
