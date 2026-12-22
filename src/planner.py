"""Goal-rooted direction fields on the inflated grid."""

from __future__ import annotations

import heapq
import math
from typing import Optional, Tuple

import numpy as np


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


class DirectionField:
    """Goal-rooted shortest paths with a soft cost over the first 4 mm of clearance."""

    # Camera height draws the walls up to some mm off. Beyond one ball radius the nearest
    # free cell could be on the other side of the wall, so the ball looks up to twice as far
    # only for a cell it can reach without crossing a wall.
    SNAP_MM = 10.0

    def __init__(self, grid: np.ndarray, clearance: np.ndarray, goal: tuple, board_mm: float,
                 walls: Optional[np.ndarray] = None) -> None:
        self.grid = grid
        self._walls = walls  # top-view wall mask, before the inflation by the ball radius
        self._board_mm = board_mm
        self.cell_mm = board_mm / grid.shape[1]
        self.goal = goal
        h, w = grid.shape
        root = _nearest_free_cell(grid, *self.cell(goal))
        self.distance = np.full(grid.shape, np.inf)
        self._next = {}
        self._length = {}
        self._path_cell = None
        self._route_cells = None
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
            # Check the near part of the ray for a ball in free space.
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
        # Sample the rest of the ray past the ball's contact area.
        ax, ay = start
        bx, by = end
        dist = math.hypot(bx - ax, by - ay)
        if dist <= 1e-6:
            return True
        h, w = self.grid.shape
        steps = max(4, int(math.ceil(dist / (0.5 * self.cell_mm))))
        first = min(steps, max(1, int(math.ceil(4.0 / (dist / steps)))))
        for i in range(first, steps + 1):
            t = i / float(steps)
            px = ax + t * (bx - ax)
            py = ay + t * (by - ay)
            col = max(0, min(w - 1, int(round(px / self.cell_mm - 0.5))))
            row = max(0, min(h - 1, int(round(py / self.cell_mm - 0.5))))
            if self.grid[row, col] != 0:
                return False
        return True

    def _nearest_route_cell(self, pos: tuple) -> Optional[tuple[int, int]]:
        if self._route_cells is None:
            self._route_cells = np.array(list(self._length))
        cells = self._route_cells
        centres = (cells[:, ::-1] + 0.5) * self.cell_mm
        dist = np.hypot(*(centres - pos).T)
        order = np.argsort(dist, kind="stable")
        if dist[order[0]] <= self.SNAP_MM:
            return tuple(int(v) for v in cells[order[0]])
        if self._walls is None:
            return None
        order = order[dist[order] <= 2 * self.SNAP_MM]
        h, w = self._walls.shape
        steps = np.linspace(0, 1, 60)[None, :, None]  # one sample every 0.33 mm at most
        points = (np.asarray(pos) + (centres[order] - pos)[:, None] * steps) * w / self._board_mm
        cols, rows = np.clip(points[..., 0].astype(int), 0, w - 1), np.clip(points[..., 1].astype(int), 0, h - 1)
        reachable = order[~self._walls[rows, cols].any(axis=1)]
        return tuple(int(v) for v in cells[reachable[0]]) if len(reachable) else None

    def aim(self, x: float, y: float):
        """Return (visible point, remaining distance in mm, outgoing unit vector or None)."""
        pos = x, y
        cell = self.cell(pos)
        if cell not in self._length:
            if not self._length:
                return None
            # The ball is pressed on a wall drawn too thick: steer from the nearest cell with a route.
            cell = self._nearest_route_cell(pos)
            if cell is None:
                return None
            x, y = pos = self._centre(cell)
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
        # Reject obvious occlusions using a subset of the ray samples in bulk.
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
