"""
Pure logic for simulation checks: real-time factor and robot-on-ground. No ROS imports.

Used by scripts/sim_rate.py and scripts/ground_check.py; unit tested with pytest.
"""

import math
import re
from typing import List, Sequence, Tuple

Pose = Tuple[float, float, float, float, float, float]   # x, y, z, roll, pitch, yaw

_NUMBER_ROW = re.compile(r'\[\s*(-?[\d.eE+-]+)\s+(-?[\d.eE+-]+)\s+(-?[\d.eE+-]+)\s*\]')


def real_time_factor(samples: Sequence[Tuple[float, float]]) -> float:
    """
    Return simulated seconds per wall-clock second from (wall_s, sim_s) samples.

    Uses the first and last sample. Returns 0.0 with fewer than two samples or no wall time.
    """
    if len(samples) < 2:
        return 0.0
    wall = samples[-1][0] - samples[0][0]
    if wall <= 0.0:
        return 0.0
    return (samples[-1][1] - samples[0][1]) / wall


def parse_gz_pose(text: str) -> Pose:
    """
    Parse the output of `gz model -m <name> -p` into (x, y, z, roll, pitch, yaw).

    The pose is printed as two bracketed rows of three numbers: XYZ in m, then RPY in rad.
    """
    rows = _NUMBER_ROW.findall(text)
    if len(rows) < 2:
        raise ValueError('no pose found in gz model output')
    (x, y, z), (roll, pitch, yaw) = ([float(v) for v in row] for row in rows[:2])
    return x, y, z, roll, pitch, yaw


def ground_verdict(poses: Sequence[Pose], ground_z: Sequence[float], min_clearance_m: float,
                   max_clearance_m: float, max_tilt_rad: float,
                   max_z_change_m: float) -> Tuple[bool, List[str]]:
    """
    Check that a robot stands on the ground: not sunk, not floating, upright and settled.

    `poses` are samples of the robot's base pose, `ground_z` the terrain height under each.
    Clearance is base z minus ground z. Returns (passed, problems).
    """
    if not poses or len(poses) != len(ground_z):
        return False, ['no pose samples']
    problems = []
    clearances = [pose[2] - ground for pose, ground in zip(poses, ground_z)]
    low, high = min(clearances), max(clearances)
    if low < min_clearance_m:
        problems.append(f'clearance {low:.3f} m below {min_clearance_m} m (sunk or fallen)')
    if high > max_clearance_m:
        problems.append(f'clearance {high:.3f} m above {max_clearance_m} m (floating)')
    tilt = max(math.hypot(pose[3], pose[4]) for pose in poses)
    if tilt > max_tilt_rad:
        problems.append(f'tilt {tilt:.2f} rad above {max_tilt_rad} rad (not upright)')
    change = high - low
    if change > max_z_change_m:
        problems.append(f'clearance changed {change:.3f} m while standing still '
                        f'(limit {max_z_change_m} m)')
    return not problems, problems
