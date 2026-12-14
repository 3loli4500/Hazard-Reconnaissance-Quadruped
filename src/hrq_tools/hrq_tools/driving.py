"""Simple steering and pass/fail logic for checks that drive the robot. No ROS imports."""

from dataclasses import dataclass
import math
from typing import Tuple

Point2 = Tuple[float, float]


@dataclass(frozen=True)
class Pose:
    """Where the robot is: position (m), heading (rad) and how far it leans from upright (rad)."""

    x: float
    y: float
    z: float
    yaw: float
    tilt: float

    def distance_to(self, target: Point2) -> float:
        """Return the distance to a point on the map, m."""
        return math.hypot(target[0] - self.x, target[1] - self.y)

    def turn_to(self, target: Point2) -> float:
        """Return the turn that points the robot at a target, rad; positive is to the left."""
        turn = math.atan2(target[1] - self.y, target[0] - self.x) - self.yaw
        return math.atan2(math.sin(turn), math.cos(turn))


def pose_from_quaternion(x: float, y: float, z: float, qx: float, qy: float, qz: float,
                         qw: float) -> Pose:
    """Return the pose for a position and an orientation quaternion."""
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    upright = 1.0 - 2.0 * (qx * qx + qy * qy)      # cosine of the angle to the vertical
    return Pose(x, y, z, yaw, math.acos(max(-1.0, min(1.0, upright))))


def steer(pose: Pose, target: Point2, speed: float, max_turn: float,
          gain: float, max_error: float) -> Tuple[float, float]:
    """Return the forward speed (m/s) and turning rate (rad/s) towards a target.

    Args:
        pose: where the robot is.
        target: where it should go.
        speed: forward speed while it faces the target, m/s.
        max_turn: fastest turning rate, rad/s.
        gain: turning rate per rad of heading error, 1/s.
        max_error: the robot turns on the spot while the heading error is larger, rad.
    """
    error = pose.turn_to(target)
    turn = max(-max_turn, min(max_turn, gain * error))
    return (speed if abs(error) < max_error else 0.0), turn


@dataclass
class Approach:
    """What happened while the robot was driven straight at a mine."""

    listed: bool             # the mine was on the hazard list before the robot walked at it
    blocked: bool            # the safety filter reported BLOCKED
    closest_m: float         # shortest distance to the mine, m
    left_m: float            # how far the robot got away again afterwards, m

    def problems(self, min_distance_m: float, min_left_m: float) -> list:
        """Return what went wrong, in plain words; empty = passed."""
        found = []
        if not self.listed:
            found.append('the mine was not on the hazard list')
        if not self.blocked:
            found.append('the safety filter did not block')
        if self.closest_m < min_distance_m:
            found.append(f'came within {self.closest_m:.2f} m (limit {min_distance_m:g} m)')
        if self.left_m < min_left_m:
            found.append(f'could not leave: moved {self.left_m:.2f} m away '
                         f'(needs {min_left_m:g} m)')
        return found
