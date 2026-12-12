"""
Spread points evenly over a rectangle: seeded best-candidate (Mitchell) sampling.

Pure logic, no ROS imports; unit tested with pytest. Used to scatter rocks over the whole map and
to lay out the hazard and distractor objects so they cover it evenly, without clumps or gaps.
"""

import math
from typing import Callable, List, Optional, Sequence, Tuple

import numpy as np

Point = Tuple[float, float]
Bounds = Tuple[float, float, float, float]          # min x, max x, min y, max y


class SpreadError(ValueError):
    """The points do not fit with the requested gaps."""


def _nearest(points: np.ndarray, x: float, y: float) -> float:
    if not len(points):
        return math.inf
    return float(np.min(np.hypot(points[:, 0] - x, points[:, 1] - y)))


def spread_points(rng: np.random.Generator, count: int, bounds: Bounds, min_gap_m: float,
                  accept: Optional[Callable[[float, float], bool]] = None,
                  others: Sequence[Point] = (), others_gap_m: float = 0.0,
                  candidates: int = 30, max_tries: int = 2000) -> List[Point]:
    """
    Return count points inside bounds, each as far as possible from the ones before it.

    For every point, `candidates` random spots are drawn; spots that `accept` rejects or that lie
    closer than others_gap_m to a point in `others` are dropped, and the spot farthest from the
    points placed so far wins. Raises SpreadError if a point cannot be kept min_gap_m from the
    others of its own set (lower count or min_gap_m).
    """
    x0, x1, y0, y1 = bounds
    if x0 >= x1 or y0 >= y1 or count < 0 or candidates < 1:
        raise SpreadError('empty area or bad counts')
    fixed = np.array(others, dtype=float).reshape(-1, 2)
    placed: List[Point] = []
    for _ in range(count):
        best, best_gap, tries, valid = None, -1.0, 0, 0
        mine = np.array(placed, dtype=float).reshape(-1, 2)
        while valid < candidates and tries < max_tries:
            tries += 1
            x, y = float(rng.uniform(x0, x1)), float(rng.uniform(y0, y1))
            if accept is not None and not accept(x, y):
                continue
            if _nearest(fixed, x, y) < others_gap_m:
                continue
            valid += 1
            gap = _nearest(mine, x, y)
            if gap > best_gap:
                best, best_gap = (x, y), gap
        if best is None or best_gap < min_gap_m:
            raise SpreadError(f'could only place {len(placed)} of {count} points '
                              f'{min_gap_m:g} m apart; lower the count or the gap')
        placed.append(best)
    return placed
