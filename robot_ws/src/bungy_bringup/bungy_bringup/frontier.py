"""Frontier search on an occupancy grid (no ROS imports, so it can be unit tested).

A frontier cell is a known-free cell next to an unknown one. Frontier cells are grouped into
clusters (8-connected); for each cluster big enough the goal is the cluster's reachable cell closest
to the robot, where reachable means connected to the robot through free cells that keep `clearance`
from every obstacle. The goals are ranked by path length minus a bonus for big clusters.
"""
import math
from collections import deque
from dataclasses import dataclass

import numpy as np

FREE_MAX = 25   # occupancy <= FREE_MAX is free (slam_toolbox publishes 0 / 100 / -1)
OCC_MIN = 65    # occupancy >= OCC_MIN is an obstacle

N8 = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]


@dataclass
class Grid:
    data: np.ndarray        # int8 (rows = y, cols = x), -1 unknown
    resolution: float
    origin_x: float
    origin_y: float

    def cell(self, x, y):
        return (int(math.floor((y - self.origin_y) / self.resolution)),
                int(math.floor((x - self.origin_x) / self.resolution)))

    def point(self, row, col):
        return (self.origin_x + (col + 0.5) * self.resolution,
                self.origin_y + (row + 0.5) * self.resolution)


@dataclass
class Goal:
    x: float
    y: float
    size: float      # frontier length in m
    distance: float  # path length from the robot in m
    score: float


def disk(r):
    return [(dy, dx) for dy in range(-r, r + 1) for dx in range(-r, r + 1) if dx * dx + dy * dy <= r * r]


def dilate(mask, r):
    """Every cell within r cells (Euclidean) of a True cell."""
    if r <= 0:
        return mask.copy()
    h, w = mask.shape
    out = np.zeros_like(mask)
    for dy, dx in disk(r):
        out[max(dy, 0):h + min(dy, 0), max(dx, 0):w + min(dx, 0)] |= \
            mask[max(-dy, 0):h + min(-dy, 0), max(-dx, 0):w + min(-dx, 0)]
    return out


def frontier_mask(grid):
    free = (grid.data >= 0) & (grid.data <= FREE_MAX)
    unknown = grid.data < 0
    return free & dilate(unknown, 1)


def distances(traversable, seeds):
    """Path length in cells (8-connected, diagonal = 1.5) from the seeds; inf where unreachable.

    A queue that re-visits a cell when a shorter path turns up (instead of a heap): exact, and
    cheaper in Python on these grids."""
    h, w = traversable.shape
    dist = np.full((h, w), np.inf)
    q = deque()
    for r, c in seeds:
        dist[r, c] = 0.0
        q.append((r, c))
    while q:
        r, c = q.popleft()
        d = dist[r, c]
        for dr, dc in N8:
            nr, nc = r + dr, c + dc
            if 0 <= nr < h and 0 <= nc < w and traversable[nr, nc]:
                nd = d + (1.5 if dr and dc else 1.0)
                if nd < dist[nr, nc]:
                    dist[nr, nc] = nd
                    q.append((nr, nc))
    return dist


def clusters(mask):
    """Lists of (row, col) of the 8-connected True regions."""
    seen = np.zeros_like(mask)
    h, w = mask.shape
    out = []
    for r, c in zip(*np.nonzero(mask)):
        if seen[r, c]:
            continue
        seen[r, c] = True
        cells, q = [], deque([(r, c)])
        while q:
            cr, cc = q.popleft()
            cells.append((cr, cc))
            for dr, dc in N8:
                nr, nc = cr + dr, cc + dc
                if 0 <= nr < h and 0 <= nc < w and mask[nr, nc] and not seen[nr, nc]:
                    seen[nr, nc] = True
                    q.append((nr, nc))
        out.append(cells)
    return out


def find_goals(grid, robot_xy, clearance=0.20, min_size=0.25, size_weight=0.5,
               min_distance=0.25, blocked=(), blocked_radius=0.4):
    """Ranked frontier goals (best first) and the frontier mask.

    blocked: (x, y) points (failed goals, hazards); goals within blocked_radius of one are dropped."""
    res = grid.resolution
    free = (grid.data >= 0) & (grid.data <= FREE_MAX)
    occupied = grid.data >= OCC_MIN
    frontier = frontier_mask(grid)
    # Far from the robot the lidar rays fan out and leave unknown speckle between them: free cells
    # that are not connected. Bridge gaps of up to 2 cells, so the open area beyond is reachable
    # (otherwise its frontier counts as unreachable and exploring "finishes" early). Nav2 plans
    # through unknown space too (allow_unknown).
    gaps = (grid.data < 0) & dilate(free, 1)
    traversable = (free | gaps) & ~dilate(occupied, int(math.ceil(clearance / res)))

    # Seeds: traversable cells near the robot. After manual driving the robot may sit closer to a
    # wall than `clearance`; then start from the free cells around it instead.
    rr, rc = grid.cell(*robot_xy)
    h, w = grid.data.shape
    seeds = []
    reach = int(math.ceil(0.3 / res))
    for allowed in (traversable, free):
        seeds = [(rr + dy, rc + dx) for dy, dx in disk(reach)
                 if 0 <= rr + dy < h and 0 <= rc + dx < w and allowed[rr + dy, rc + dx]]
        if seeds:
            traversable = traversable.copy()
            for r, c in seeds:
                traversable[r, c] = True
            break
    if not seeds:
        return [], frontier
    dist = distances(traversable, seeds)

    # frontier cells next to a wall are not traversable themselves: also accept goals up to
    # `clearance` away from the frontier
    near = int(math.ceil(clearance / res)) + 1
    goals = []
    for cells in clusters(frontier):
        size = len(cells) * res
        if size < min_size:
            continue
        # reachable cells next to this frontier, nearest first; take the first one that is not
        # blocked (a long frontier must not vanish because its nearest end was already visited)
        candidates = {}
        for r, c in cells:
            for dy, dx in ((0, 0),) + tuple(disk(near)):
                nr, nc = r + dy, c + dx
                if 0 <= nr < h and 0 <= nc < w and dist[nr, nc] < np.inf:
                    candidates[(nr, nc)] = dist[nr, nc]
        for cell in sorted(candidates, key=candidates.get):
            x, y = grid.point(*cell)
            if math.hypot(x - robot_xy[0], y - robot_xy[1]) < min_distance:
                continue
            if any(math.hypot(x - bx, y - by) < blocked_radius for bx, by in blocked):
                continue
            d = candidates[cell] * res
            goals.append(Goal(x, y, size, d, d - size_weight * size))
            break
    goals.sort(key=lambda g: g.score)
    return goals, frontier


def near_frontier(grid, frontier, x, y, radius):
    """True if a frontier cell lies within radius of (x, y)."""
    r0, c0 = grid.cell(x, y)
    k = int(math.ceil(radius / grid.resolution))
    h, w = frontier.shape
    window = frontier[max(r0 - k, 0):min(r0 + k + 1, h), max(c0 - k, 0):min(c0 + k + 1, w)]
    return bool(window.any())
