"""Way-finding on an occupancy grid, without ROS: A* over the map, kept away from walls.

The map (and whatever the other sensors see, as extra points) is thinned to coarse cells,
obstacles are grown by the robot's radius, and cells near them cost more, so the path keeps
to the middle of a doorway. Cells the lidar hasn't seen yet can be crossed at a higher cost:
the robot may be sent somewhere it hasn't been, and plans again as the map fills in.
"""
import heapq
import math

import numpy as np

FREE, UNKNOWN = 1.0, 3.0  # cost per cell crossed
NEAR = 4.0                # added right next to the forbidden zone, fading out over `soft`


def disc(r):
    """Cell offsets within r cells, as (di, dj, distance)."""
    n = int(math.ceil(r))
    return [(i, j, math.hypot(i, j)) for i in range(-n, n + 1) for j in range(-n, n + 1) if math.hypot(i, j) <= r]


def shifted_max(out, src, di, dj, value):
    """out = max(out, value where src moved by (di, dj) is set)"""
    h, w = src.shape
    a = out[max(di, 0):h + min(di, 0), max(dj, 0):w + min(dj, 0)]
    b = src[max(-di, 0):h + min(-di, 0), max(-dj, 0):w + min(-dj, 0)]
    a[b] = np.maximum(a[b], value)


class CostMap:
    def __init__(self, data, res, origin, points=None, radius=0.30, soft=0.25, cell=0.10, margin=1.0):
        """data (rows = y): -1 unknown, 0..100 occupied; res in metres; origin (x, y) of its
        corner; points (n, 2) more obstacles in the same frame. margin metres of unknown are
        added on every side, so a goal just off the map can be reached."""
        k = max(1, int(round(cell / res)))
        self.cell = res * k
        pad = int(math.ceil(margin / self.cell))
        h, w = -(-data.shape[0] // k), -(-data.shape[1] // k)
        full = np.full((h * k, w * k), -1, np.int8)
        full[:data.shape[0], :data.shape[1]] = data
        blocks = full.reshape(h, k, w, k).swapaxes(1, 2).reshape(h, w, k * k)
        self.origin = (origin[0] - pad * self.cell, origin[1] - pad * self.cell)
        occ = np.pad((blocks >= 60).any(axis=2), pad)
        seen = np.pad((blocks >= 0).any(axis=2), pad)
        if points is not None and len(points):
            ij = np.floor((np.asarray(points) - self.origin) / self.cell).astype(int)
            ok = (ij >= 0).all(axis=1) & (ij[:, 0] < occ.shape[1]) & (ij[:, 1] < occ.shape[0])
            occ[ij[ok, 1], ij[ok, 0]] = True
        self.occupied = occ
        near = np.zeros(occ.shape)  # 1 = forbidden, fading to 0 at radius + soft
        for di, dj, d in disc((radius + soft) / self.cell):
            d *= self.cell
            shifted_max(near, occ, di, dj, 1.0 if d < radius else 0.99 * (1 - (d - radius) / (soft + 1e-9)))
        self.blocked = near >= 1.0
        self.cost = np.where(seen, FREE, UNKNOWN) + NEAR * near
        self.radius = radius

    def index(self, p):
        return int((p[1] - self.origin[1]) // self.cell), int((p[0] - self.origin[0]) // self.cell)

    def centre(self, c):
        return self.origin[0] + (c[1] + 0.5) * self.cell, self.origin[1] + (c[0] + 0.5) * self.cell

    def inside(self, c):
        return 0 <= c[0] < self.blocked.shape[0] and 0 <= c[1] < self.blocked.shape[1]

    def free_near(self, c, reach):
        """The free cell nearest to c within reach metres, or None."""
        for di, dj, _ in sorted(disc(reach / self.cell), key=lambda o: o[2]):
            n = (c[0] + di, c[1] + dj)
            if self.inside(n) and not self.blocked[n]:
                return n
        return None

    def clear(self, a, b):
        """Is the straight line between two points free, and no dearer than its two ends?"""
        n = max(2, int(math.dist(a, b) / (self.cell / 2)) + 1)
        limit = max(self.cost[self.index(a)], self.cost[self.index(b)]) + 0.5
        for i in range(n + 1):
            c = self.index((a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n))
            if self.blocked[c] or self.cost[c] > limit:
                return False
        return True


def plan(m, start, goal, goal_slack=0.4):
    """Points from start to goal (start left out), or None if there's no way. A goal too close
    to something moves up to goal_slack metres to the nearest free place."""
    s, g = m.index(start), m.index(goal)
    if not m.inside(s) or not m.inside(g):
        return None
    moved = bool(m.blocked[g])
    if moved:
        g = m.free_near(g, goal_slack)
        if g is None:
            return None
    # standing too close to something already: it may walk out of the grown zone, not through things
    escape = (m.radius + m.cell) / m.cell

    def step_cost(c):
        if not m.inside(c) or m.occupied[c]:
            return None
        if m.blocked[c]:
            return 5 * NEAR if math.dist(c, s) <= escape else None
        return m.cost[c]

    best, came, heap = {s: 0.0}, {}, [(math.dist(s, g), s)]
    done = set()
    while heap:
        _, c = heapq.heappop(heap)
        if c in done:
            continue
        if c == g:
            break
        done.add(c)
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                n = (c[0] + di, c[1] + dj)
                if n == c or n in done:
                    continue
                w = step_cost(n)
                if w is None:
                    continue
                new = best[c] + w * math.hypot(di, dj)
                if new < best.get(n, math.inf):
                    best[n], came[n] = new, c
                    heapq.heappush(heap, (new + math.dist(n, g), n))
    else:
        return None
    cells = [g]
    while cells[-1] != s:
        cells.append(came[cells[-1]])
    pts = [m.centre(c) for c in reversed(cells)]
    pts[0] = tuple(start)
    if not moved:
        pts[-1] = tuple(goal)
    # keep only the corners
    out, i = [], 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not m.clear(pts[i], pts[j]):
            j -= 1
        out.append(pts[j])
        i = j
    return out or [pts[-1]]
