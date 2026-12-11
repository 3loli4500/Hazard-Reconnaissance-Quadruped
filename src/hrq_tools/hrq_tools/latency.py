"""Pure logic for latency checks: no ROS imports, unit tested with pytest."""

from statistics import median
from typing import Dict, Sequence


def summarize(latencies_ms: Sequence[float]) -> Dict[str, float]:
    """Return count, min, median and max of the latencies (ms). Empty input gives count 0."""
    if not latencies_ms:
        return {'count': 0, 'min': 0.0, 'median': 0.0, 'max': 0.0}
    return {
        'count': len(latencies_ms),
        'min': min(latencies_ms),
        'median': median(latencies_ms),
        'max': max(latencies_ms),
    }


def passes(latencies_ms: Sequence[float], expected_count: int, max_ms: float) -> bool:
    """Pass only if every trial produced a latency and the worst one is within max_ms."""
    return len(latencies_ms) == expected_count and expected_count > 0 and \
        max(latencies_ms) <= max_ms
