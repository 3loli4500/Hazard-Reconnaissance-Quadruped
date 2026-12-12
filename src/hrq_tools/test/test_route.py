"""Tests of the test-route planner and checker (SYS-SIM-04)."""

import math

from hrq_tools.route import (_grow, candidate_legs, check_route, Clearance, Grid,
                             order_visits, parse_route, PassShape, plan_route, RouteError,
                             samples, Scene, seen_length, View)
import pytest

CLEAR = Clearance(hazard_m=2.0, distractor_m=1.0, rock_m=0.6, embankment_m=1.0, edge_m=1.0)
VIEW = View(min_range_m=1.0, max_range_m=4.0, half_angle_deg=30.0)
SHAPE = PassShape(offsets_m=[2.5, 3.0], approach_m=3.0, approach_deg=[60.0, 50.0], exit_m=2.0,
                  directions=24, min_seen_m=0.5, turn_cost_m=1.0)
BANK = [(-13.0, -13.0), (-9.0, -13.0), (-9.0, -10.0), (-13.0, -10.0)]


def scene(**changes) -> Scene:
    """Return a small 30 m world: 3 hazards, a distractor, a rock and an embankment."""
    base = {'bounds': (-15.0, 15.0, -15.0, 15.0),
            'hazards': {'hz_a': (-6.0, 2.0), 'hz_b': (6.0, 0.0), 'hz_c': (0.0, -8.0)},
            'distractors': {'dx_a': (0.0, 4.0)}, 'rocks': [(3.0, -5.0)], 'keep_out': [BANK],
            'zones': {'north': [(-15, 0), (15, 0), (15, 15), (-15, 15)],
                      'south': [(-15, -15), (15, -15), (15, 0), (-15, 0)]},
            'spawn': (0.0, 10.0)}
    base.update(changes)
    return Scene(**base)


def check(route, passes, world=None, visit_m=20.0):
    """Check a route with the test rules."""
    return check_route(route, passes, world or scene(), CLEAR, VIEW, visit_m, 0.1, 0.3)


def test_grow_moves_every_edge_out_whatever_the_winding():
    """A rectangle grows by the margin on all sides, in both corner orders."""
    rect = [(0.0, 0.0), (4.0, 0.0), (4.0, 2.0), (0.0, 2.0)]
    expected = {(-1.0, -1.0), (5.0, -1.0), (5.0, 3.0), (-1.0, 3.0)}
    for poly in (rect, rect[::-1]):
        assert {tuple(round(v, 9) for v in p) for p in _grow(poly, 1.0)} == expected


def test_order_visits_all_in_a_short_tour():
    """Points on a square are visited around it, not criss-crossed."""
    points = {'s': (0.0, 0.0), 'a': (10.0, 0.0), 'b': (0.0, 10.0), 'c': (10.0, 10.0),
              'd': (5.0, 0.0)}
    order = order_visits(['a', 'b', 'c', 'd'], 's', lambda m, n: math.dist(points[m], points[n]))
    assert sorted(order) == ['a', 'b', 'c', 'd']
    tour = [points[n] for n in ['s'] + order + ['s']]
    assert sum(math.dist(a, b) for a, b in zip(tour, tour[1:])) == pytest.approx(40.0)


def test_distance_field_walks_around_the_embankment():
    """Walking distance across the embankment is the way round it, not the straight line."""
    world = scene(hazards={}, distractors={}, rocks=[],
                  keep_out=[[(-1.0, -10.0), (1.0, -10.0), (1.0, 10.0), (-1.0, 10.0)]])
    grid = Grid(world, CLEAR, 0.25)
    field = grid.distance_field((-5.0, 0.0), 0.25)
    walked = field[grid.cell_of((5.0, 0.0))]
    assert walked > 2 * math.hypot(5.0, 11.0) - 1.0      # round the end of the 20 m wall
    assert field[grid.cell_of((-5.0, 5.0))] == pytest.approx(5.0, abs=0.3)


def test_candidate_legs_pass_beside_the_hazard_and_see_it():
    """Each leg's closest point to the hazard is the pass point; the leg keeps it in view."""
    hazard = (1.0, 2.0)
    legs = candidate_legs('hz', hazard, SHAPE, 2.5)
    assert len(legs) == 2 * SHAPE.directions * len(SHAPE.approach_deg)
    for leg in legs:
        assert math.dist(leg.passing, hazard) == pytest.approx(2.5)
        near = min(math.dist((x, y), hazard)
                   for x, y, _ in samples([leg.entry, leg.passing, leg.out], 0.05))
        assert near == pytest.approx(2.5, abs=1e-6)
        assert seen_length([leg.entry, leg.passing, leg.out], hazard, VIEW, 0.1) >= 0.5


def test_a_parallel_pass_at_2_5_m_never_sees_the_hazard():
    """Why the approach turns: walking straight past at 2.5 m keeps it beyond 30 deg within 4 m."""
    assert seen_length([(-10.0, 2.5), (10.0, 2.5)], (0.0, 0.0), VIEW, 0.1) == 0.0


def test_grid_path_goes_around_a_hazard():
    """The shortest free path between two points never comes within the hazard clearance."""
    world = scene(hazards={'hz': (0.0, 0.0)}, distractors={}, rocks=[], keep_out=[])
    grid = Grid(world, CLEAR, 0.25)
    path = grid.simplify(grid.path((-6.0, 0.0), (6.0, 0.0)), 0.1)
    assert all(math.dist((x, y), (0.0, 0.0)) >= 2.0 for x, y, _ in samples(path, 0.05))
    with pytest.raises(RouteError):
        grid.path((0.0, 0.5), (6.0, 0.0))                 # starts inside the clearance


def test_planned_route_keeps_every_rule():
    """The planner's route passes the checker: every hazard passed once and seen."""
    world = scene()
    route, passes = plan_route(world, CLEAR, VIEW, SHAPE, 0.25, 0.1)
    report = check(route, passes, world)
    assert report.errors == []
    assert sorted(passes.values()) == sorted(world.hazards)
    assert all(v >= 0.5 for v in report.seen_m.values())
    assert all(v >= 2.5 - 1e-6 for v in report.closest_m.values())
    assert report.zones_visited == {'north': True, 'south': True}
    assert route[0] == route[-1] == world.spawn


def test_planner_reports_a_hazard_it_cannot_pass():
    """A hazard hemmed in by rocks has no free pass."""
    ring = [(5.0 + 2.5 * math.cos(a / 4.0), 5.0 + 2.5 * math.sin(a / 4.0)) for a in range(26)]
    world = scene(hazards={'hz': (5.0, 5.0)}, rocks=ring)
    with pytest.raises(RouteError, match='hz'):
        plan_route(world, CLEAR, VIEW, SHAPE, 0.25, 0.1)


@pytest.mark.parametrize('route,passes,message', [
    ([(0.0, 10.0), (0.0, 0.0), (0.0, 10.0)], {}, 'hz_a is named in passes 0 times'),
    ([(0.0, 10.0), (0.0, -14.5), (0.0, 10.0)], {}, 'map edge'),
    ([(0.0, 10.0), (0.0, -8.0), (0.0, 10.0)], {}, 'hazard hz_c: route passes 0.00 m'),
    ([(0.0, 10.0), (0.0, 4.5), (0.0, 10.0)], {}, 'distractor dx_a: route passes 0.50 m'),
    ([(0.0, 10.0), (3.0, -5.3), (0.0, 10.0)], {}, 'rock 0: route passes 0.'),
    ([(0.0, 10.0), (-11.0, -9.5), (0.0, 10.0)], {}, 'within 1 m of the embankment'),
    ([(0.0, 10.0), (5.0, 10.0)], {}, 'does not end at the spawn'),
    ([(0.0, 10.0), (5.0, 10.0), (0.0, 10.0)], {}, 'zone south is not visited'),
    ([(0.0, 10.0), (5.0, 10.0), (0.0, 10.0)], {}, 'hazard hz_b: never 1-4 m away'),
    ([(0.0, 10.0), (5.0, 10.0), (0.0, 10.0)], {1: 'hz_x'}, 'hz_x, which is not a hazard'),
])
def test_check_route_finds_each_broken_rule(route, passes, message):
    """Every rule break is reported."""
    assert any(message in e for e in check(route, passes).errors), check(route, passes).errors


def test_check_route_needs_a_visit_beside_the_embankment():
    """A route that never comes near the embankment fails the visit rule."""
    route = [(0.0, 10.0), (5.0, 10.0), (0.0, 10.0)]
    assert any('never within 3 m of the embankment' in e
               for e in check(route, {}, visit_m=3.0).errors)


def test_parse_route_reads_waypoints_and_passes():
    """Waypoints come back in order with the hazards they pass."""
    route, passes = parse_route({'waypoints': [{'name': 'start', 'x': 1, 'y': 2},
                                               {'name': 'wp', 'x': 3.5, 'y': -1,
                                                'passes': 'hz_01'}]})
    assert route == [(1.0, 2.0), (3.5, -1.0)]
    assert passes == {1: 'hz_01'}


@pytest.mark.parametrize('data', [None, {}, {'waypoints': [{'x': 1, 'y': 2}]},
                                  {'waypoints': [{'x': 1, 'y': 2}, {'x': 'a', 'y': 2}]},
                                  {'waypoints': [{'x': 1, 'y': 2}, {'y': 2}]}])
def test_parse_route_rejects_bad_files(data):
    """A malformed route file raises RouteError."""
    with pytest.raises(RouteError):
        parse_route(data)
