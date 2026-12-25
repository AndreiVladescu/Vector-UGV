import math

import numpy as np
from vector_nav.planner import CostMap, plan

RES = 0.05


def room(w=6.0, h=4.0):
    """A walled room, its corner at (0, 0), with a wall at x = 3 that has a door at y 2.6-3.6."""
    g = np.zeros((int(h / RES), int(w / RES)), np.int8)
    g[[0, -1], :] = 100
    g[:, [0, -1]] = 100
    g[:int(2.6 / RES), int(3 / RES)] = 100
    g[int(3.6 / RES):, int(3 / RES)] = 100
    return g


def walk(points, start, step=0.02):
    at = start
    for p in points:
        n = max(1, int(math.dist(at, p) / step))
        for i in range(n + 1):
            yield at[0] + (p[0] - at[0]) * i / n, at[1] + (p[1] - at[1]) * i / n
        at = p


def nearest(g, p):
    ys, xs = np.nonzero(g == 100)
    return np.hypot((xs + 0.5) * RES - p[0], (ys + 0.5) * RES - p[1]).min()


def test_straight_when_nothing_is_in_the_way():
    path = plan(CostMap(np.zeros((80, 80), np.int8), RES, (0, 0)), (1, 1), (3, 2))
    assert path == [(3, 2)]


def test_goes_through_the_door_and_keeps_its_distance():
    g = room()
    start, goal = (1.0, 1.0), (5.0, 1.0)
    path = plan(CostMap(g, RES, (0, 0)), start, goal)
    assert path[-1] == goal
    pts = list(walk(path, start))
    assert min(nearest(g, p) for p in pts) > 0.25
    door = [y for x, y in pts if abs(x - 3.0) < 0.05]
    assert door and all(2.85 < y < 3.35 for y in door)


def test_no_way_through_a_shut_door():
    g = room()
    g[:, int(3 / RES)] = 100
    assert plan(CostMap(g, RES, (0, 0), margin=0.0), (1, 1), (5, 1)) is None


def test_too_narrow_a_door_counts_as_shut():
    g = room()
    g[int(3.0 / RES):, int(3 / RES)] = 100  # 0.4 m left
    assert plan(CostMap(g, RES, (0, 0), margin=0.0), (1, 1), (5, 1)) is None


def test_goes_around_points_from_the_other_sensors():
    box = np.array([[2.0 + dx, 2.0 + dy] for dx in (-.1, 0, .1) for dy in (-.1, 0, .1)])
    start, goal = (0.8, 2.0), (3.4, 2.0)
    path = plan(CostMap(np.zeros((80, 80), np.int8), RES, (0, 0), points=box), start, goal)
    assert len(path) > 1
    assert min(np.hypot(*(box - p).T).min() for p in walk(path, start)) > 0.25


def test_prefers_what_it_has_seen_but_may_cross_the_unknown():
    g = np.full((80, 80), -1, np.int8)
    g[:, :30] = 0
    assert plan(CostMap(g, RES, (0, 0)), (0.5, 2), (3.5, 2))[-1] == (3.5, 2)


def test_goal_against_a_wall_moves_off_it():
    g = room()
    path = plan(CostMap(g, RES, (0, 0)), (1, 1), (1.0, 0.1))
    assert path and nearest(g, path[-1]) > 0.25


def test_walks_out_when_it_starts_too_close():
    g = room()
    assert plan(CostMap(g, RES, (0, 0)), (0.2, 1.0), (2, 1))[-1] == (2, 1)


def test_big_map_is_quick():
    import time
    g = np.zeros((800, 800), np.int8)  # 40 x 40 m
    g[100:, 400] = 100
    t = time.monotonic()
    assert plan(CostMap(g, RES, (0, 0)), (2, 38), (38, 38))
    assert time.monotonic() - t < 5.0
