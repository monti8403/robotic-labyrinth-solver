"""Path planning on the inflated grid: goal-rooted direction field and center-corridor A*.

DirectionField drives Relative mode. plan_centerline_astar serves the carrot and waypoint trackers:
    g(n) = g(parent) + d(parent, n) + w_dist * (1 / (1 + D(n)))
    f(n) = g(n) + h(n),   with h(n) = ||n - n_goal||_2

Because the wall-proximity penalty is strictly non-negative and accumulated inside g(n),
the Euclidean heuristic h(n) remains strictly admissible (h(n) <= h*(n)), preserving
A* optimality guarantees (Hart, Nilsson & Raphael, 1968).
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

from .control import CarrotTracker


@dataclass
class PlanResult:
    success: bool
    path_cells: List[Tuple[int, int]]
    waypoints_mm: List[Tuple[float, float]]
    expanded_nodes: int
    path_mm: List[Tuple[float, float]] = field(default_factory=list)


def point_to_segment_dist_mm(
    px: float,
    py: float,
    ax: float,
    ay: float,
    bx: float,
    by: float,
) -> float:
    """Euclidean distance from point (px, py) to line segment [(ax, ay), (bx, by)] in mm."""
    abx = bx - ax
    aby = by - ay
    denom = abx * abx + aby * aby
    if denom <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * abx + (py - ay) * aby) / denom))
    proj_x = ax + t * abx
    proj_y = ay + t * aby
    return math.hypot(px - proj_x, py - proj_y)


def _nearest_free_cell(grid: np.ndarray, r: int, c: int, max_radius: int = 15) -> Optional[Tuple[int, int]]:
    h, w = grid.shape
    r = max(0, min(h - 1, r))
    c = max(0, min(w - 1, c))
    if grid[r, c] == 0:
        return (r, c)
    for rad in range(1, max_radius + 1):
        best = None
        best_d2 = 1e9
        for dr in range(-rad, rad + 1):
            for dc in range(-rad, rad + 1):
                nr, nc = r + dr, c + dc
                if 0 <= nr < h and 0 <= nc < w and grid[nr, nc] == 0:
                    d2 = dr * dr + dc * dc
                    if d2 < best_d2:
                        best_d2 = d2
                        best = (nr, nc)
        if best is not None:
            return best
    return None


def _has_line_of_sight(
    p1: Tuple[int, int],
    p2: Tuple[int, int],
    grid: np.ndarray,
    edt_mm: np.ndarray,
    min_clearance_mm: float,
) -> bool:
    steps = int(max(abs(p1[0] - p2[0]), abs(p1[1] - p2[1])) * 2)
    if steps <= 1:
        return True
    rr = np.linspace(p1[0], p2[0], steps)
    cc = np.linspace(p1[1], p2[1], steps)
    h, w = grid.shape
    for r_f, c_f in zip(rr, cc):
        ir = max(0, min(h - 1, int(round(r_f))))
        ic = max(0, min(w - 1, int(round(c_f))))
        if grid[ir, ic] != 0 or edt_mm[ir, ic] < min_clearance_mm:
            return False
    return True


def plan_centerline_astar(
    occupancy_grid: np.ndarray,
    edt_mm_grid: np.ndarray,
    start_mm: Tuple[float, float],
    goal_mm: Tuple[float, float],
    board_mm: float,
    edt_weight: float = 3.0,
    los_min_clearance_mm: float = 2.0,
) -> PlanResult:
    """Compute optimal centerline A* path and extract pruned inflection waypoints in mm."""
    g_h, g_w = occupancy_grid.shape
    mm_per_cell = board_mm / float(g_w)

    sr = int(round(start_mm[1] / mm_per_cell))
    sc = int(round(start_mm[0] / mm_per_cell))
    gr = int(round(goal_mm[1] / mm_per_cell))
    gc = int(round(goal_mm[0] / mm_per_cell))

    start = _nearest_free_cell(occupancy_grid, sr, sc)
    goal = _nearest_free_cell(occupancy_grid, gr, gc)
    if start is None or goal is None:
        return PlanResult(success=False, path_cells=[], waypoints_mm=[], expanded_nodes=0)

    neighbors = (
        (-1, 0, 1.0),
        (1, 0, 1.0),
        (0, -1, 1.0),
        (0, 1, 1.0),
        (-1, -1, math.sqrt(2.0)),
        (-1, 1, math.sqrt(2.0)),
        (1, -1, math.sqrt(2.0)),
        (1, 1, math.sqrt(2.0)),
    )

    open_heap: List[Tuple[float, Tuple[int, int]]] = []
    heapq.heappush(open_heap, (math.hypot(start[0] - goal[0], start[1] - goal[1]), start))
    came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
    g_score: Dict[Tuple[int, int], float] = {start: 0.0}
    closed = set()
    expanded = 0

    while open_heap:
        _, curr = heapq.heappop(open_heap)
        if curr in closed:
            continue
        closed.add(curr)
        expanded += 1
        if curr == goal:
            break

        r, c = curr
        curr_g = g_score[curr]
        for dr, dc, step_len in neighbors:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < g_h and 0 <= nc < g_w):
                continue
            if occupancy_grid[nr, nc] != 0:
                continue
            # Prevent diagonal corner-cutting across wall corners
            if dr != 0 and dc != 0 and (occupancy_grid[r, nc] != 0 or occupancy_grid[nr, c] != 0):
                continue

            clearance_mm = float(edt_mm_grid[nr, nc])
            wall_penalty = edt_weight * (1.0 / (1.0 + max(0.0, clearance_mm)))
            tentative_g = curr_g + step_len + wall_penalty
            nxt = (nr, nc)
            if nxt not in g_score or tentative_g < g_score[nxt]:
                g_score[nxt] = tentative_g
                came_from[nxt] = curr
                h_val = math.hypot(nr - goal[0], nc - goal[1])
                heapq.heappush(open_heap, (tentative_g + h_val, nxt))

    if goal not in came_from and goal != start:
        return PlanResult(success=False, path_cells=[], waypoints_mm=[], expanded_nodes=expanded)

    path: List[Tuple[int, int]] = [goal]
    cur = goal
    while cur in came_from:
        cur = came_from[cur]
        path.append(cur)
    path.reverse()

    # Line-of-sight pruning to extract sparse inflection waypoints
    pruned: List[Tuple[int, int]] = [path[0]]
    idx = 0
    while idx < len(path) - 1:
        best_next = idx + 1
        for candidate in range(len(path) - 1, idx, -1):
            if _has_line_of_sight(path[idx], path[candidate], occupancy_grid, edt_mm_grid, los_min_clearance_mm):
                best_next = candidate
                break
        pruned.append(path[best_next])
        idx = best_next

    path_mm = [((c + 0.5) * mm_per_cell, (r + 0.5) * mm_per_cell) for (r, c) in path]
    waypoints_mm = [((c + 0.5) * mm_per_cell, (r + 0.5) * mm_per_cell) for (r, c) in pruned]
    return PlanResult(success=True, path_cells=path, waypoints_mm=waypoints_mm, expanded_nodes=expanded, path_mm=path_mm)


class DirectionField:
    """Goal-rooted shortest paths with a soft cost over the first 4 mm of clearance."""

    # Camera height draws the walls up to some mm off. Beyond one ball radius the nearest
    # free cell could be on the other side of the wall.
    SNAP_MM = 10.0

    def __init__(self, grid: np.ndarray, clearance: np.ndarray, goal: tuple, board_mm: float) -> None:
        self.grid = grid
        self.board_mm = board_mm
        self.cell_mm = board_mm / grid.shape[1]
        self.goal = goal
        h, w = grid.shape
        root = _nearest_free_cell(grid, *self.cell(goal))
        self.distance = np.full(grid.shape, np.inf)
        self._next = {}
        self._length = {}
        self._path_cell = None
        if root is None:
            return
        if not self.free(goal):
            centre = self._centre(root)
            if math.dist(goal, centre) > self.SNAP_MM:
                return
            self.goal = centre
        self.distance[root] = 0.0
        self._length[root] = 0.0
        queue = [(0.0, root)]
        penalty = 1 + np.maximum(0, 4 - clearance) / 4
        neighbors = [(dr, dc, math.hypot(dr, dc) * self.cell_mm)
                     for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
        while queue:
            cost, current = heapq.heappop(queue)
            if cost > self.distance[current]:
                continue
            r, c = current
            for dr, dc, length in neighbors:
                nr, nc = r + dr, c + dc
                if not (0 <= nr < h and 0 <= nc < w) or grid[nr, nc] or grid[nr, c] or grid[r, nc]:
                    continue
                candidate = cost + length * (penalty[nr, nc] + penalty[r, c]) / 2
                if candidate < self.distance[nr, nc]:
                    nxt = nr, nc
                    self.distance[nxt] = candidate
                    self._next[nxt] = current
                    self._length[nxt] = self._length[current] + length
                    heapq.heappush(queue, (candidate, nxt))

    def cell(self, pos: tuple) -> tuple[int, int]:
        return math.floor(pos[1] / self.cell_mm), math.floor(pos[0] / self.cell_mm)

    def _centre(self, cell: tuple) -> tuple[float, float]:
        return (cell[1] + 0.5) * self.cell_mm, (cell[0] + 0.5) * self.cell_mm

    def free(self, pos: tuple) -> bool:
        r, c = self.cell(pos)
        return 0 <= r < self.grid.shape[0] and 0 <= c < self.grid.shape[1] and not self.grid[r, c]

    def visible(self, start: tuple, end: tuple) -> bool:
        if not self.free(end):
            return False
        dist = math.dist(start, end)
        if self.free(start):
            # The shared LOS skips its first 4 mm to allow escape from inflated cells.
            for length in (self.cell_mm / 2, self.cell_mm, 1.5 * self.cell_mm, 4.0):
                fraction = min(1.0, length / max(1e-9, dist))
                if not self.free(tuple(a + fraction * (b - a) for a, b in zip(start, end))):
                    return False
        else:
            cell = _nearest_free_cell(self.grid, *self.cell(start), max_radius=3)
            if cell is None:
                return False
            r, c = cell
            edge = (c + 0.5) * self.cell_mm, (r + 0.5) * self.cell_mm
            if not self.visible(edge, end):
                return False
        return CarrotTracker._has_free_los_mm(*start, *end, self.grid, self.board_mm)

    def aim(self, x: float, y: float):
        """Return (visible point, remaining distance in mm, outgoing unit vector or None)."""
        pos = x, y
        cell = self.cell(pos)
        if cell not in self._length:
            if not self._length:
                return None
            # The ball is pressed on a wall drawn too thick: steer from the nearest cell with a route.
            cell = min(self._length, key=lambda c: (c[0] - cell[0]) ** 2 + (c[1] - cell[1]) ** 2)
            centre = self._centre(cell)
            if math.dist(pos, centre) > self.SNAP_MM:
                return None
            x, y = pos = centre
        if self.visible(pos, self.goal):
            return self.goal, math.dist(pos, self.goal), None
        if cell != self._path_cell:
            path = [cell]
            while path[-1] in self._next:
                path.append(self._next[path[-1]])
            self._path_cell = cell
            self._path = path
            self._points = [((c + 0.5) * self.cell_mm, (r + 0.5) * self.cell_mm) for r, c in path]
            self._rays = np.asarray(self._points)
        path, points = self._path, self._points
        # Reject obvious occlusions using a subset of the shared LOS samples in bulk.
        delta = self._rays - pos
        length = np.hypot(delta[:, 0], delta[:, 1])
        steps = np.maximum(4, np.ceil(length / (self.cell_mm * 0.5)))
        first = np.minimum(steps, np.maximum(1, np.ceil(4 * steps / np.maximum(length, 1e-9))))
        indices = np.floor(first[:, None] + (steps - first)[:, None] * np.arange(6) / 5)
        fractions = indices / steps[:, None]
        cols = np.rint((x + delta[:, 0, None] * fractions) / self.cell_mm - 0.5).astype(int)
        rows = np.rint((y + delta[:, 1, None] * fractions) / self.cell_mm - 0.5).astype(int)
        np.clip(cols, 0, self.grid.shape[1] - 1, out=cols)
        np.clip(rows, 0, self.grid.shape[0] - 1, out=rows)
        candidates = np.flatnonzero(~np.any(self.grid[rows, cols], axis=1))
        for i in candidates[::-1]:
            if not self.visible(pos, points[i]):
                continue
            target = points[i]
            turn = None
            if i + 1 < len(points):
                j = min(i + max(1, round(10 / self.cell_mm)), len(points) - 1)
                dx, dy = points[j][0] - target[0], points[j][1] - target[1]
                norm = math.hypot(dx, dy)
                if norm:
                    turn = dx / norm, dy / norm
            return target, math.dist(pos, target) + self._length[path[i]], turn
        return None
