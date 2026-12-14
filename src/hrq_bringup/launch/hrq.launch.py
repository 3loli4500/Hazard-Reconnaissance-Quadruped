"""HRQ full system: one command for the simulation and every HRQ subsystem.

`robot:=<name>` selects `config/robots/<name>.yaml`, which holds every robot-specific value
(SYS-MOD-03). `world:=<name>` selects a world from the hrq_worlds catalogue
(`config/worlds/<name>.yaml`: world file and spawn point), or `upstream` for the robot
simulation's own test world (D-022). Each subsystem except the safety filter has an
`enable_<subsystem>` argument (SYS-MOD-07); the safety filter always runs so every motion
command passes the e-stop (D-017).
"""

import os

from ament_index_python.packages import get_package_share_directory
from hrq_bringup.includes import include_file, include_file_scoped, package_launch
from hrq_bringup.profile import (load_profile, mapping_args, operator_args, perception_args,
                                 safety_args, speed_args, teleop_args, with_top_speed)
from hrq_bringup.worlds import load_world, sim_args
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, GroupAction,
                            LogInfo, OpaqueFunction, SetEnvironmentVariable)
from launch.substitutions import LaunchConfiguration


def _enabled(context, name: str) -> bool:
    return LaunchConfiguration(name).perform(context).lower() in ('true', '1')


def _include(package: str, launch_file: str, arguments: dict) -> GroupAction:
    return include_file_scoped(package_launch(package, launch_file), arguments)


def _launch_setup(context):
    """Read the robot profile and the world, then start every enabled part."""
    robot = LaunchConfiguration('robot').perform(context)
    profile_path = os.path.join(get_package_share_directory('hrq_bringup'),
                                'config', 'robots', f'{robot}.yaml')
    if not os.path.isfile(profile_path):
        raise RuntimeError(f'robot profile not found: {profile_path}')
    profile = with_top_speed(load_profile(profile_path),
                             LaunchConfiguration('max_speed').perform(context))
    worlds_share = get_package_share_directory('hrq_worlds')
    world = load_world(os.path.join(worlds_share, 'config', 'worlds'), worlds_share,
                       LaunchConfiguration('world').perform(context))

    # Without the detector or the hazard list there is nothing to block on (D-044).
    detector = _enabled(context, 'enable_perception')
    hazard_list = detector and _enabled(context, 'enable_mapping')

    actions = [
        # The hrq_worlds environment hook sets this when the workspace is sourced; setting it
        # here too keeps model:// URIs working in terminals sourced before hrq_worlds was built.
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(worlds_share, 'models'),
                                  prepend=True),
        LogInfo(msg=f'HRQ robot profile: {profile_path}'),
        LogInfo(msg=f"HRQ world: {world['world']} ({world['file'] or 'upstream test world'}), "
                    f"spawn {world['spawn']}"),
        # Not scoped: the simulation sets use_sim_time for every node started after it.
        include_file(package_launch('hrq_sim', 'sim.launch.py'), {
            'robot_profile': profile_path,
            'headless': LaunchConfiguration('headless').perform(context),
            **sim_args(world, profile['robot']['spawn_height']),
            **speed_args(profile),
        }),
        _include('hrq_safety', 'safety.launch.py', safety_args(profile, hazard_list)),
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
    if detector:
        actions.append(_include('hrq_perception', 'perception.launch.py', {
            **perception_args(profile),
            'device': LaunchConfiguration('detector_device').perform(context),
        }))
    if hazard_list:
        actions.append(_include('hrq_mapping', 'mapping.launch.py', mapping_args(profile)))
    else:
        actions.append(LogInfo(msg='WARNING: hazard blocking is OFF (it needs enable_perception '
                                   'and enable_mapping): the robot can walk onto hazards'))
    if _enabled(context, 'enable_operator'):
        actions.append(_include('hrq_operator', 'operator.launch.py', {
            **operator_args(profile, hazard_list),
            'address': LaunchConfiguration('operator_address').perform(context),
        }))
    return actions


def generate_launch_description() -> LaunchDescription:
    """Declare the arguments; _launch_setup starts the system once they are known."""
    return LaunchDescription([
        DeclareLaunchArgument('robot', default_value='go2_sim',
                              description='Robot profile name: config/robots/<robot>.yaml'),
        DeclareLaunchArgument('world', default_value='hrq_terrain',
                              description='World: a name from hrq_worlds config/worlds/ '
                                          '(hrq_terrain) or upstream (M1 test world)'),
        DeclareLaunchArgument('max_speed', default_value='',
                              description='Top speed at full stick, m/s; sideways speed scales '
                                          "with it. Empty = the robot profile's speed; more than "
                                          'its teleop.speed_limit is refused (SYS-TEL-04)'),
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
                                          'ws://localhost:8766 (D-018, D-038)'),
        DeclareLaunchArgument('enable_perception', default_value='true',
                              description='Hazard detector'),
        DeclareLaunchArgument('enable_mapping', default_value='true',
                              description='Hazard list, used to block walking towards hazards'),
        DeclareLaunchArgument('detector_device', default_value='auto',
                              description='Detector device: auto (GPU if it works), cuda, cpu'),
        DeclareLaunchArgument('enable_operator', default_value='true',
                              description='Operator screen: http://localhost:8090'),
        DeclareLaunchArgument('operator_address', default_value='127.0.0.1',
                              description='Where the operator screen opens: 127.0.0.1 this '
                                          'computer only, 0.0.0.0 every device on the network '
                                          '(read-only, no password; D-045)'),
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE',
                               LaunchConfiguration('discovery_range')),
        OpaqueFunction(function=_launch_setup),
    ])
