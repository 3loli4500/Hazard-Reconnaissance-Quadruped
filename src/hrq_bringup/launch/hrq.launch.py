"""
HRQ full system: one command for simulation, camera, safety filter, teleop and dev view.

`robot:=<name>` selects `config/robots/<name>.yaml`, which holds every robot-specific value
(SYS-MOD-03). `world:=<name>` selects a world from the hrq_worlds catalogue
(`config/worlds/<name>.yaml`: world file and spawn point), or `upstream` for the robot
simulation's own test world (D-022). Each subsystem except the safety filter has an
`enable_<subsystem>` argument (SYS-MOD-07); the safety filter always runs so every motion
command passes the e-stop (D-017).
"""

import os

from ament_index_python.packages import get_package_share_directory
from hrq_bringup.profile import load_profile, perception_args, safety_args, teleop_args
from hrq_bringup.worlds import load_world, sim_args
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

# Subsystems that arrive in later milestones: the argument exists now, the launch is a no-op.
NOT_YET = {
    'mapping': 'M4',
    'operator': 'M4',
}


def _enabled(context, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1')


def _include(package: str, launch_file: str, arguments: dict) -> IncludeLaunchDescription:
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=list(arguments.items()))


def _launch_setup(context):
    robot = LaunchConfiguration('robot').perform(context)
    profile_path = os.path.join(get_package_share_directory('hrq_bringup'),
                                'config', 'robots', f'{robot}.yaml')
    if not os.path.isfile(profile_path):
        raise RuntimeError(f'robot profile not found: {profile_path}')
    profile = load_profile(profile_path)
    worlds_share = get_package_share_directory('hrq_worlds')
    world = load_world(os.path.join(worlds_share, 'config', 'worlds'), worlds_share,
                       LaunchConfiguration('world').perform(context))

    actions = [
        # The hrq_worlds environment hook sets this when the workspace is sourced; setting it
        # here too keeps model:// URIs working in terminals sourced before hrq_worlds was built.
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(worlds_share, 'models'),
                                  prepend=True),
        LogInfo(msg=f'HRQ robot profile: {profile_path}'),
        LogInfo(msg=f"HRQ world: {world['world']} ({world['file'] or 'upstream test world'}), "
                    f"spawn {world['spawn']}"),
        _include('hrq_sim', 'sim.launch.py', {
            'robot_profile': profile_path,
            'headless': LaunchConfiguration('headless').perform(context),
            **sim_args(world, profile['robot']['spawn_height']),
        }),
        _include('hrq_safety', 'safety.launch.py', safety_args(profile)),
    ]
    if _enabled(context, 'enable_teleop'):
        actions.append(_include('hrq_teleop', 'teleop.launch.py', {
            **teleop_args(profile),
            'enable_joy': LaunchConfiguration('enable_joy').perform(context),
        }))
    else:
        actions.append(LogInfo(msg='teleop disabled: the robot only moves on commands sent to '
                                   'the safety filter input'))
    if _enabled(context, 'enable_devview'):
        actions.append(_include('hrq_bringup', 'devview.launch.py', {}))
    if _enabled(context, 'enable_perception'):
        actions.append(_include('hrq_perception', 'perception.launch.py', {
            **perception_args(profile),
            'device': LaunchConfiguration('detector_device').perform(context),
        }))
    for name, milestone in NOT_YET.items():
        if _enabled(context, f'enable_{name}'):
            actions.append(LogInfo(msg=f'{name}: not available until {milestone}'))
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='go2_sim',
                              description='Robot profile name: config/robots/<robot>.yaml'),
        DeclareLaunchArgument('world', default_value='hrq_terrain',
                              description='World: a name from hrq_worlds config/worlds/ '
                                          '(hrq_terrain) or upstream (M1 test world)'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true: Gazebo server only, no window'),
        DeclareLaunchArgument(
            'discovery_range', default_value='LOCALHOST',
            description='ROS_AUTOMATIC_DISCOVERY_RANGE for every node started here '
                        '(LOCALHOST, SUBNET, OFF, SYSTEM_DEFAULT); D-016'),
        DeclareLaunchArgument('enable_teleop', default_value='true',
                              description='Joystick teleoperation and e-stop'),
        DeclareLaunchArgument('enable_joy', default_value='true',
                              description='false: no joystick driver (tests inject /joy)'),
        DeclareLaunchArgument('enable_devview', default_value='false',
                              description='Developer view: Foxglove bridge on '
                                          'ws://localhost:8765 (D-018)'),
        # Off until a trained model is in the repository (M3 T3), so a fresh clone still starts.
        DeclareLaunchArgument('enable_perception', default_value='false',
                              description='Hazard detector (needs a model file, see '
                                          'hrq_perception README)'),
        DeclareLaunchArgument('detector_device', default_value='auto',
                              description='Detector device: auto (GPU if it works), cuda, cpu'),
        *[DeclareLaunchArgument(f'enable_{name}', default_value='true',
                                description=f'{name} (not available until {milestone})')
          for name, milestone in NOT_YET.items()],
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE',
                               LaunchConfiguration('discovery_range')),
        OpaqueFunction(function=_launch_setup),
    ])
