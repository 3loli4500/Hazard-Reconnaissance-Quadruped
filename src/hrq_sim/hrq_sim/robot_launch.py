"""Pick the launch file that starts a robot, and read the arguments every one of them gets.

Each robot type has its own launch file in hrq_sim/launch. The robot profile names it in
`robot.sim_launch`, so a new robot type adds a file and changes none (SYS-MOD-04).
"""

import os
from typing import Any, Dict

# Arguments that sim.launch.py passes to the robot's launch file, always as text.
ROBOT_LAUNCH_ARGS = ('robot_profile', 'headless', 'world_file', 'spawn_x', 'spawn_y', 'spawn_z',
                     'spawn_yaw', 'max_linear_x', 'max_linear_y')


def robot_launch_path(robot: Dict[str, Any], launch_dir: str) -> str:
    """Return the path of the launch file named by `robot.sim_launch`.

    Args:
        robot: the `robot` section of a robot profile.
        launch_dir: the folder with the launch files of hrq_sim.

    Raises:
        FileNotFoundError: the file does not exist; the message lists the ones that do.
    """
    path = os.path.join(launch_dir, robot['sim_launch'])
    if not os.path.isfile(path):
        known = sorted(f for f in os.listdir(launch_dir)
                       if f.endswith('.launch.py') and f != 'sim.launch.py')
        raise FileNotFoundError(f"robot.sim_launch: {robot['sim_launch']} is not in {launch_dir}; "
                                f"available: {', '.join(known)}")
    return path


def gz_world_args(world_file: str, headless: bool) -> str:
    """Return the world part of the Gazebo command line; headless runs without a window."""
    return world_file + (' -s --headless-rendering' if headless else '')
