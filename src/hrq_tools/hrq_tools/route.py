"""Test route: plan an ordered walk past every hazard and check a route against its rules.

Pure logic, no ROS imports; unit tested with pytest. World metres. A route is a list of (x, y)
waypoints walked in straight legs, starting and ending at the spawn point. Each hazard is passed
on a straight leg aimed past it at a side offset, so it is ahead of the robot (in camera view)
while the robot approaches, and never stepped on. Between hazard legs the route follows the
shortest free path on a grid, keeping clear of hazards, distractors, rocks, the embankment and
the map edge.
"""

from dataclasses import dataclass
import heapq
import math
from typing import Callable, Dict, List, Sequence, Tuple

from hrq_tools.zones import inside
import numpy as np

Point = Tuple[float, float]
Polygon = Sequence[Point]


class RouteError(ValueError):
    """No route fits the rules, or a route file is malformed."""


@dataclass
class Clearance:
    """Smallest allowed distance from the route (m)."""

    hazard_m: float
    distractor_m: float
    rock_m: float
    embankment_m: float
    edge_m: float


@dataclass
class View:
    """When a hazard counts as seen: distance range (m) and angle off the walking direction."""

    min_range_m: float
    max_range_m: float
    half_angle_deg: float


@dataclass
class Scene:
    """Everything the route must respect."""

    bounds: Tuple[float, float, float, float]        # min x, max x, min y, max y
    hazards: Dict[str, Point]
    distractors: Dict[str, Point]
    rocks: List[Point]
    keep_out: List[Polygon]                           # embankment footprints (not grown)
    zones: Dict[str, Polygon]
    spawn: Point


@dataclass
class Leg:
    """Hazard pass: entry -> pass point (beside the hazard) -> out (walked past it)."""

    hazard: str
    entry: Point
    passing: Point
    out: Point


@dataclass
class Report:
    """Result of checking a route."""

    errors: List[str]
    length_m: float
    zones_visited: Dict[str, bool]
    closest_m: Dict[str, float]                       # per hazard
    seen_m: Dict[str, float]                          # per hazard: route length with it in view


# ---------------------------------------------------------------- free space
class Grid:
    """Occupancy grid of the map: True where the route may not go.

    Every clearance is widened by one cell, so straight lines between free cells still keep the
    exact clearances.
    """

    def __init__(self, scene: Scene, clearance: Clearance, cell_m: float) -> None:
        x0, x1, y0, y1 = scene.bounds
        self.cell, self.x0, self.y0 = cell_m, x0, y0
        self.cols = int(round((x1 - x0) / cell_m)) + 1
        self.rows = int(round((y1 - y0) / cell_m)) + 1
        xs = x0 + np.arange(self.cols) * cell_m
        ys = y0 + np.arange(self.rows) * cell_m
        self.xx, self.yy = np.meshgrid(xs, ys)
        e = clearance.edge_m + cell_m
        blocked = ((self.xx < x0 + e) | (self.xx > x1 - e) | (self.yy < y0 + e)
                   | (self.yy > y1 - e))
        for points, radius in ((scene.hazards.values(), clearance.hazard_m),
                               (scene.distractors.values(), clearance.distractor_m),
                               (scene.rocks, clearance.rock_m)):
            for px, py in points:
                blocked |= np.hypot(self.xx - px, self.yy - py) < radius + cell_m
        for polygon in scene.keep_out:
            blocked |= inside(_grow(polygon, clearance.embankment_m + cell_m), self.xx, self.yy)
        self.blocked = blocked

    def cell_of(self, p: Point) -> Tuple[int, int]:
        """Return the (row, col) of the cell nearest to p."""
        return (int(round((p[1] - self.y0) / self.cell)),
                int(round((p[0] - self.x0) / self.cell)))

    def point_of(self, cell: Tuple[int, int]) -> Point:
        """Return the world point at the centre of a cell."""
        return (self.x0 + cell[1] * self.cell, self.y0 + cell[0] * self.cell)

    def free(self, p: Point) -> bool:
        """Whether the cell under p lies inside the map and is not blocked."""
        r, c = self.cell_of(p)
        return 0 <= r < self.rows and 0 <= c < self.cols and not self.blocked[r, c]

    def segment_free(self, a: Point, b: Point, step_m: float) -> bool:
        """Whether every sample along the straight segment a-b is free."""
        n = max(1, int(math.ceil(math.dist(a, b) / step_m)))
        return all(self.free((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n))
                   for k in range(n + 1))

    def path(self, a: Point, b: Point) -> List[Point]:
        """Shortest 8-connected free path from a to b (A*), as cell-centre points."""
        start, goal = self.cell_of(a), self.cell_of(b)
        for name, cell in (('start', start), ('goal', goal)):
            if not self.free(self.point_of(cell)):
                raise RouteError(f'path {name} {self.point_of(cell)} is not free')
        moves = [(dr, dc, math.hypot(dr, dc)) for dr in (-1, 0, 1) for dc in (-1, 0, 1)
                 if dr or dc]
        best = {start: 0.0}
        came: Dict[Tuple[int, int], Tuple[int, int]] = {}
        heap = [(0.0, start)]
        while heap:
            _, cell = heapq.heappop(heap)
            if cell == goal:
                cells = [cell]
                while cells[-1] in came:
                    cells.append(came[cells[-1]])
                return [self.point_of(c) for c in reversed(cells)]
            for dr, dc, cost in moves:
                nxt = (cell[0] + dr, cell[1] + dc)
                if not (0 <= nxt[0] < self.rows and 0 <= nxt[1] < self.cols) \
                        or self.blocked[nxt]:
                    continue
                g = best[cell] + cost
                if g < best.get(nxt, math.inf):
                    best[nxt], came[nxt] = g, cell
                    heapq.heappush(heap, (g + math.hypot(goal[0] - nxt[0],
                                                         goal[1] - nxt[1]), nxt))
        raise RouteError(f'no free path from {a} to {b}')

    def distance_field(self, p: Point, radius_m: float) -> np.ndarray:
        """Return the walking distance (m) to every cell from the free cells near p (Dijkstra).

        "Near p" is within radius_m of it, so p itself may be an obstacle. Unreachable and blocked
        cells are inf.
        """
        dist = np.full(self.blocked.shape, np.inf)
        near = (np.hypot(self.xx - p[0], self.yy - p[1]) <= radius_m) & ~self.blocked
        heap = []
        for r, c in zip(*np.nonzero(near)):
            dist[r, c] = 0.0
            heap.append((0.0, int(r), int(c)))
        heapq.heapify(heap)
        moves = [(dr, dc, self.cell * math.hypot(dr, dc)) for dr in (-1, 0, 1)
                 for dc in (-1, 0, 1) if dr or dc]
        while heap:
            d, r, c = heapq.heappop(heap)
            if d > dist[r, c]:
                continue
            for dr, dc, cost in moves:
                nr, nc = r + dr, c + dc
                if 0 <= nr < self.rows and 0 <= nc < self.cols and not self.blocked[nr, nc] \
                        and d + cost < dist[nr, nc]:
                    dist[nr, nc] = d + cost
                    heapq.heappush(heap, (d + cost, nr, nc))
        return dist

    def simplify(self, points: List[Point], step_m: float) -> List[Point]:
        """Drop points while the straight line between the kept ones stays free."""
        if len(points) <= 2:
            return list(points)
        kept, i = [points[0]], 0
        while i < len(points) - 1:
            j = len(points) - 1
            while j > i + 1 and not self.segment_free(points[i], points[j], step_m):
                j -= 1
            kept.append(points[j])
            i = j
        return kept


def _grow(polygon: Polygon, margin_m: float) -> List[Point]:
    """Grow a convex polygon outward by margin_m: every edge moves out, corners stay sharp."""
    pts = [(float(x), float(y)) for x, y in polygon]
    area = sum(x1 * y2 - x2 * y1 for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]))
    turn = 1.0 if area > 0 else -1.0                  # counter-clockwise: outward is right
    lines = []
    for (x1, y1), (x2, y2) in zip(pts, pts[1:] + pts[:1]):
        length = math.hypot(x2 - x1, y2 - y1)
        nx, ny = turn * (y2 - y1) / length, -turn * (x2 - x1) / length
        lines.append(((x1 + nx * margin_m, y1 + ny * margin_m), (x2 - x1, y2 - y1)))
    grown = []
    for (p, d), (q, e) in zip(lines[-1:] + lines[:-1], lines):
        cross = d[0] * e[1] - d[1] * e[0]
        k = ((q[0] - p[0]) * e[1] - (q[1] - p[1]) * e[0]) / cross
        grown.append((p[0] + d[0] * k, p[1] + d[1] * k))
    return grown


# ---------------------------------------------------------------- planning
def order_visits(names: Sequence[str], start: str, cost: Callable[[str, str], float]
                 ) -> List[str]:
    """Visit order of names on a closed tour from start: nearest neighbour, then 2-opt.

    cost(a, b) is the walking cost between two names (start included); it should be symmetric.
    """
    left = list(names)
    order, here = [], start
    while left:
        nxt = min(left, key=lambda n: cost(here, n))
        order.append(nxt)
        left.remove(nxt)
        here = nxt
    tour = [start] + order + [start]
    improved = True
    while improved:
        improved = False
        for i in range(1, len(tour) - 2):
            for j in range(i + 1, len(tour) - 1):
                before = cost(tour[i - 1], tour[i]) + cost(tour[j], tour[j + 1])
                after = cost(tour[i - 1], tour[j]) + cost(tour[i], tour[j + 1])
                if after < before - 1e-9:
                    tour[i:j + 1] = tour[i:j + 1][::-1]
                    improved = True
    return tour[1:-1]


@dataclass
class PassShape:
    """How a hazard is passed (see candidate_legs)."""

    offsets_m: List[float]          # pass point distances beside the hazard, tried in order
    approach_m: float               # length of the walk to the pass point
    approach_deg: List[float]       # its headings, turned towards the hazard
    exit_m: float                   # length of the walk past the hazard
    directions: int                 # walking directions tried
    min_seen_m: float               # the leg alone keeps the hazard in view this long
    turn_cost_m: float              # leg choice: a heading change of 1 rad costs this many metres


def candidate_legs(name: str, hazard: Point, shape: PassShape, offset_m: float) -> List[Leg]:
    """Every hazard pass: walking direction x side (left or right).

    The robot walks towards the pass point (offset_m beside the hazard) on a heading turned
    towards the hazard (each of approach_deg), so the hazard is ahead of it, then turns and walks
    past it. The pass point is the closest the leg comes to the hazard.
    """
    legs = []
    for k, turn in ((k, math.radians(d)) for d in shape.approach_deg
                    for k in range(shape.directions)):
        a = 2.0 * math.pi * k / shape.directions
        t = (math.cos(a), math.sin(a))                    # walking direction past the hazard
        for side in (1.0, -1.0):
            n = (-t[1] * side, t[0] * side)               # from the hazard to the pass point
            p = (hazard[0] + n[0] * offset_m, hazard[1] + n[1] * offset_m)
            u = (math.cos(turn) * t[0] - math.sin(turn) * n[0],
                 math.cos(turn) * t[1] - math.sin(turn) * n[1])   # approach heading
            legs.append(Leg(name, (p[0] - u[0] * shape.approach_m, p[1] - u[1] * shape.approach_m),
                            p, (p[0] + t[0] * shape.exit_m, p[1] + t[1] * shape.exit_m)))
    return legs


def _heading(a: Point, b: Point) -> float:
    return math.atan2(b[1] - a[1], b[0] - a[0])


def _turn(a: float, b: float) -> float:
    """Absolute heading change (rad) from a to b."""
    return abs((b - a + math.pi) % (2.0 * math.pi) - math.pi)


def _turns(headings: Sequence[float]) -> float:
    """Total heading change (rad) along a sequence of headings."""
    return sum(_turn(a, b) for a, b in zip(headings, headings[1:]))


def plan_route(scene: Scene, clearance: Clearance, view: View, shape: PassShape, cell_m: float,
               step_m: float) -> Tuple[List[Point], Dict[int, str]]:
    """Plan the test route; return (waypoints, {waypoint index: hazard passed there}).

    Hazards are visited in a short tour from the spawn and back (ordered by walking distance on
    the grid). Each is passed on a free leg that keeps it in view, using the first offset that has
    one; of those, the leg with the lowest cost: the walk from where the robot is, the line on to
    the next hazard and the heading changes on the way (turn_cost_m per rad). Grid paths join
    the legs.
    """
    grid = Grid(scene, clearance, cell_m)
    if not grid.free(scene.spawn):
        raise RouteError('the spawn point is not free')
    waypoints: List[Point] = [scene.spawn]
    passes: Dict[int, str] = {}
    here, arrival = scene.spawn, None                 # arrival: heading when reaching here
    start = ''                                        # the spawn, in the visit order
    nodes = dict(scene.hazards, **{start: scene.spawn})
    reach = max(shape.offsets_m) + cell_m             # around each hazard: where its legs start
    fields = {n: grid.distance_field(p, reach) for n, p in nodes.items()}
    areas = {n: np.hypot(grid.xx - p[0], grid.yy - p[1]) <= reach for n, p in nodes.items()}

    def walk(a: str, b: str) -> float:
        return float(np.min(fields[a][areas[b]], initial=math.inf))

    order = order_visits(list(scene.hazards), start, walk)
    for i, name in enumerate(order):
        after = scene.hazards[order[i + 1]] if i + 1 < len(order) else scene.spawn
        legs: List[Leg] = []
        for offset in shape.offsets_m:
            legs = legs or [leg for leg in candidate_legs(name, scene.hazards[name], shape, offset)
                            if grid.free(leg.entry)
                            and grid.segment_free(leg.entry, leg.passing, step_m)
                            and grid.segment_free(leg.passing, leg.out, step_m)
                            and seen_length([leg.entry, leg.passing, leg.out],
                                            scene.hazards[name], view, step_m)
                            >= shape.min_seen_m]
        from_here = grid.distance_field(here, cell_m)
        legs = [g for g in legs if math.isfinite(from_here[grid.cell_of(g.entry)])]
        if not legs:
            raise RouteError(f'{name}: no free pass reachable from {here}')

        def cost(g: Leg) -> float:
            """Return the walk through this leg to the next stop (m), plus a price per turn."""
            path = [g.entry, g.passing, g.out]
            if math.dist(here, g.entry) > cell_m:
                path.insert(0, here)
            heads = [_heading(a, b) for a, b in zip(path, path[1:])]
            if math.dist(g.out, after) > cell_m:
                heads.append(_heading(g.out, after))
            if arrival is not None:
                heads.insert(0, arrival)
            return (from_here[grid.cell_of(g.entry)] + math.dist(g.out, after)
                    + shape.turn_cost_m * _turns(heads))

        leg = min(legs, key=cost)
        joint = grid.simplify([here] + grid.path(here, leg.entry)[1:-1] + [leg.entry], step_m)
        waypoints += joint[1:]
        waypoints.append(leg.passing)
        passes[len(waypoints) - 1] = name
        waypoints.append(leg.out)
        here, arrival = leg.out, _heading(leg.passing, leg.out)
    back = grid.simplify([here] + grid.path(here, scene.spawn)[1:-1] + [scene.spawn], step_m)
    waypoints += back[1:]
    return waypoints, passes


# ---------------------------------------------------------------- checking
def samples(route: Sequence[Point], step_m: float) -> List[Tuple[float, float, float]]:
    """Points every step_m along the route, with the walking direction (x, y, heading rad)."""
    out = []
    for a, b in zip(route, route[1:]):
        length = math.dist(a, b)
        if length == 0.0:
            continue
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        n = max(1, int(math.ceil(length / step_m)))
        out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n, heading)
                for k in range(n + 1)]
    return out


def seen_length(route: Sequence[Point], hazard: Point, view: View, step_m: float) -> float:
    """Length (m) of the route on which the hazard is in view (range and angle of view)."""
    pts = samples(route, step_m)
    if not pts:
        return 0.0
    xyh = np.array(pts)
    dist = np.hypot(hazard[0] - xyh[:, 0], hazard[1] - xyh[:, 1])
    bearing = np.degrees(np.abs((np.arctan2(hazard[1] - xyh[:, 1], hazard[0] - xyh[:, 0])
                                 - xyh[:, 2] + np.pi) % (2 * np.pi) - np.pi))
    ok = (dist >= view.min_range_m) & (dist <= view.max_range_m) & (bearing <= view.half_angle_deg)
    return float(np.count_nonzero(ok)) * step_m


def check_route(route: Sequence[Point], passes: Dict[int, str], scene: Scene,
                clearance: Clearance, view: View, embankment_visit_m: float, step_m: float,
                start_tolerance_m: float) -> Report:
    """Check a route against the rules; return every problem plus the per-hazard results.

    passes names the hazard passed at a waypoint index: every hazard must be named exactly once.
    """
    errors: List[str] = []
    if len(route) < 2:
        return Report(['the route needs at least 2 waypoints'], 0.0, {}, {}, {})
    for end, p in (('start', route[0]), ('end', route[-1])):
        if math.dist(p, scene.spawn) > start_tolerance_m:
            errors.append(f'the route does not {end} at the spawn point {scene.spawn}')
    named = list(passes.values())
    errors += [f'passes names {n}, which is not a hazard' for n in sorted(set(named))
               if n not in scene.hazards]
    errors += [f'hazard {n} is named in passes {named.count(n)} times, needs 1'
               for n in scene.hazards if named.count(n) != 1]
    xy = np.array(samples(route, step_m))[:, :2]
    x0, x1, y0, y1 = scene.bounds
    e = clearance.edge_m
    outside = ((xy[:, 0] < x0 + e) | (xy[:, 0] > x1 - e) | (xy[:, 1] < y0 + e)
               | (xy[:, 1] > y1 - e))
    if outside.any():
        i = int(np.argmax(outside))
        errors.append(f'within {e:g} m of the map edge at ({xy[i, 0]:.1f}, {xy[i, 1]:.1f})')
    for polygon in scene.keep_out:
        on = inside(_grow(polygon, clearance.embankment_m), xy[:, 0], xy[:, 1])
        if np.any(on):
            i = int(np.argmax(on))
            errors.append(f'on or within {clearance.embankment_m:g} m of the embankment at '
                          f'({xy[i, 0]:.1f}, {xy[i, 1]:.1f})')
        if not np.any(inside(_grow(polygon, embankment_visit_m), xy[:, 0], xy[:, 1])):
            errors.append(f'never within {embankment_visit_m:g} m of the embankment')
    for label, points, radius in (('distractor', scene.distractors, clearance.distractor_m),
                                  ('rock', dict(enumerate(scene.rocks)), clearance.rock_m)):
        for key, (px, py) in points.items():
            d = float(np.min(np.hypot(xy[:, 0] - px, xy[:, 1] - py)))
            if d < radius - 1e-6:
                errors.append(f'{label} {key}: route passes {d:.2f} m away, needs >= {radius:g}')
    closest, seen = {}, {}
    for name, (hx, hy) in scene.hazards.items():
        closest[name] = float(np.min(np.hypot(xy[:, 0] - hx, xy[:, 1] - hy)))
        seen[name] = seen_length(route, (hx, hy), view, step_m)
        if closest[name] < clearance.hazard_m - 1e-6:
            errors.append(f'hazard {name}: route passes {closest[name]:.2f} m away, needs >= '
                          f'{clearance.hazard_m:g}')
        if seen[name] <= 0.0:
            errors.append(f'hazard {name}: never {view.min_range_m:g}-{view.max_range_m:g} m '
                          f'away within {view.half_angle_deg:g} deg of the walking direction')
    zones_visited = {name: bool(np.any(inside(list(poly), xy[:, 0], xy[:, 1])))
                     for name, poly in scene.zones.items()}
    errors += [f'zone {name} is not visited' for name, ok in zones_visited.items() if not ok]
    length = float(sum(math.dist(a, b) for a, b in zip(route, route[1:])))
    return Report(errors, length, zones_visited, closest, seen)


def parse_route(data: object) -> Tuple[List[Point], Dict[int, str]]:
    """Read a test_route.yaml structure: (waypoints, {index: hazard passed})."""
    if not isinstance(data, dict) or not isinstance(data.get('waypoints'), list) \
            or len(data['waypoints']) < 2:
        raise RouteError('the route file needs a "waypoints" list of 2 or more')
    route, passes = [], {}
    for i, wp in enumerate(data['waypoints']):
        try:
            route.append((float(wp['x']), float(wp['y'])))
        except (TypeError, KeyError, ValueError) as error:
            raise RouteError(f'waypoint {i + 1}: needs numeric x and y') from error
        if wp.get('passes') is not None:
            passes[i] = str(wp['passes'])
    return route, passes
