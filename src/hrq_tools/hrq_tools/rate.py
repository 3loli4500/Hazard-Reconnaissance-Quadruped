"""Pure logic for message-rate checks: no ROS imports, unit tested with pytest."""

from typing import Sequence


def average_rate(stamps: Sequence[float]) -> float:
    """
    Return the average message rate in Hz from arrival times in seconds.

    Uses (number of intervals) / (time between first and last message). Returns 0.0 when there
    are fewer than two messages or no time has passed.
    """
    if len(stamps) < 2:
        return 0.0
    span = stamps[-1] - stamps[0]
    if span <= 0.0:
        return 0.0
    return (len(stamps) - 1) / span


def rate_ok(rate_hz: float, min_rate_hz: float) -> bool:
    """Return True when the measured rate meets the minimum (inclusive)."""
    return rate_hz >= min_rate_hz
