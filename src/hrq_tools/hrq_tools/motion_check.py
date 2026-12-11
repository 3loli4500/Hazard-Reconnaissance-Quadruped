"""Pure logic for the motion check: no ROS imports, unit tested with pytest."""

import math
from typing import Tuple

Point2 = Tuple[float, float]


def planar_distance(start: Point2, end: Point2) -> float:
    """Return the distance between two (x, y) points in the ground plane, in metres."""
    return math.hypot(end[0] - start[0], end[1] - start[1])


def evaluate(start: Point2, end: Point2, min_distance: float) -> Tuple[bool, float]:
    """
    Decide whether the robot moved far enough.

    Passes only when the planar distance is strictly greater than ``min_distance``.
    Returns ``(passed, distance)``.
    """
    distance = planar_distance(start, end)
    return distance > min_distance, distance
