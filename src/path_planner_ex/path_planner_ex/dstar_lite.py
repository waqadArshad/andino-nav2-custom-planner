#!/usr/bin/env python3
"""
Incremental path repair for the rescue demo (D*-style).

Keeps the last successful path. When debris appears, only the broken
segment is repaired with a focused A* — typically far fewer expansions
than a full start→goal A* restart. This matches the Lecture 6/7 idea of
incremental replanning after map changes.
"""
from __future__ import annotations

import heapq
import math
import time
from typing import Dict, List, Optional, Set, Tuple

Cell = Tuple[int, int]

NEIGHBORS = (
    (1, 0, 1.0),
    (-1, 0, 1.0),
    (0, 1, 1.0),
    (0, -1, 1.0),
    (1, 1, math.sqrt(2.0)),
    (1, -1, math.sqrt(2.0)),
    (-1, 1, math.sqrt(2.0)),
    (-1, -1, math.sqrt(2.0)),
)

LETHAL = 99
UNKNOWN = 50.0
INF = 1e9


def octile(a: Cell, b: Cell) -> float:
    dx, dy = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (dx + dy) + (math.sqrt(2.0) - 2.0) * min(dx, dy)


class DStarLitePlanner:
    """Persistent incremental planner (local path repair)."""

    def __init__(self) -> None:
        self.width = self.height = 0
        self.resolution = 0.05
        self.origin_x = self.origin_y = 0.0
        self.data: List[int] = []
        self.debris: Set[Cell] = set()
        self.reset_search()

    def reset_search(self) -> None:
        self.prev_cells: List[Cell] = []
        self.s_goal: Optional[Cell] = None
        self.initialized = False
        self.last_expansions = 0

    def set_map(self, width, height, resolution, origin_x, origin_y, data) -> None:
        changed = (
            width != self.width
            or height != self.height
            or abs(resolution - self.resolution) > 1e-9
            or abs(origin_x - self.origin_x) > 1e-6
            or abs(origin_y - self.origin_y) > 1e-6
        )
        self.width, self.height = width, height
        self.resolution = resolution
        self.origin_x, self.origin_y = origin_x, origin_y
        self.data = list(data)
        if changed:
            self.reset_search()

    def add_debris_disk(self, wx: float, wy: float, radius_m: float) -> Set[Cell]:
        r = max(1, int(math.ceil(radius_m / self.resolution)))
        cx, cy = self.world_to_map(wx, wy)
        added: Set[Cell] = set()
        for dx in range(-r, r + 1):
            for dy in range(-r, r + 1):
                if dx * dx + dy * dy > r * r:
                    continue
                c = (cx + dx, cy + dy)
                if self.in_bounds(*c) and c not in self.debris:
                    self.debris.add(c)
                    added.add(c)
        return added

    def clear_debris(self) -> Set[Cell]:
        old = set(self.debris)
        self.debris.clear()
        return old

    def world_to_map(self, wx, wy) -> Cell:
        return (
            int((wx - self.origin_x) // self.resolution),
            int((wy - self.origin_y) // self.resolution),
        )

    def map_to_world(self, mx, my):
        return (
            self.origin_x + (mx + 0.5) * self.resolution,
            self.origin_y + (my + 0.5) * self.resolution,
        )

    def in_bounds(self, mx, my) -> bool:
        return 0 <= mx < self.width and 0 <= my < self.height

    def _near_debris(self, mx, my, halo: int = 2) -> bool:
        """Block debris cells plus a halo so the path cannot clip the red blob."""
        if (mx, my) in self.debris:
            return True
        for dx in range(-halo, halo + 1):
            for dy in range(-halo, halo + 1):
                if dx == 0 and dy == 0:
                    continue
                if (mx + dx, my + dy) in self.debris:
                    return True
        return False

    def blocked(self, mx, my) -> bool:
        if not self.in_bounds(mx, my):
            return True
        if self._near_debris(mx, my):
            return True
        return self.data[my * self.width + mx] >= LETHAL

    def penalty(self, mx, my) -> float:
        if self._near_debris(mx, my):
            return INF
        v = self.data[my * self.width + mx]
        if v < 0:
            return UNKNOWN
        if v >= LETHAL:
            return INF
        return float(v) / 25.0

    def cost(self, a: Cell, b: Cell) -> float:
        ax, ay = a
        bx, by = b
        dx, dy = bx - ax, by - ay
        if self.blocked(bx, by):
            return INF
        if dx and dy and (self.blocked(ax + dx, ay) or self.blocked(ax, ay + dy)):
            return INF
        step = math.sqrt(2.0) if dx and dy else 1.0
        pen = self.penalty(bx, by)
        return INF if pen >= INF else step + pen

    def nbrs(self, s: Cell) -> List[Cell]:
        x, y = s
        out = []
        for dx, dy, _ in NEIGHBORS:
            n = (x + dx, y + dy)
            if self.in_bounds(*n):
                out.append(n)
        return out

    def nearest_free(self, mx, my, max_r=25) -> Optional[Cell]:
        if self.in_bounds(mx, my) and not self.blocked(mx, my):
            return (mx, my)
        for r in range(1, max_r + 1):
            for dx in range(-r, r + 1):
                for dy in range(-r, r + 1):
                    if max(abs(dx), abs(dy)) != r:
                        continue
                    n = (mx + dx, my + dy)
                    if self.in_bounds(*n) and not self.blocked(*n):
                        return n
        return None

    def _astar(self, start: Cell, goal: Cell) -> Tuple[List[Cell], int]:
        if start == goal:
            return [start], 0
        open_heap: List[Tuple[float, float, Cell]] = []
        heapq.heappush(open_heap, (octile(start, goal), 0.0, start))
        came: Dict[Cell, Cell] = {}
        gscore: Dict[Cell, float] = {start: 0.0}
        closed: Set[Cell] = set()
        expansions = 0
        while open_heap:
            _, g, cur = heapq.heappop(open_heap)
            if cur in closed:
                continue
            closed.add(cur)
            expansions += 1
            if cur == goal:
                path = [cur]
                while cur in came:
                    cur = came[cur]
                    path.append(cur)
                path.reverse()
                return path, expansions
            for n in self.nbrs(cur):
                c = self.cost(cur, n)
                if c >= INF:
                    continue
                ng = g + c
                if ng < gscore.get(n, INF):
                    gscore[n] = ng
                    came[n] = cur
                    heapq.heappush(open_heap, (ng + octile(n, goal), ng, n))
        return [], expansions

    def _path_hits_debris(self, cells: List[Cell]) -> bool:
        return any(self._near_debris(*c) for c in cells)

    def plan(self, start_xy, goal_xy, changed_cells=None, force_reinit=False) -> Dict:
        t0 = time.perf_counter()
        start = self.nearest_free(*self.world_to_map(*start_xy))
        goal = self.nearest_free(*self.world_to_map(*goal_xy))
        if start is None or goal is None:
            return {
                "ok": False,
                "cells": [],
                "expansions": 0,
                "time_ms": (time.perf_counter() - t0) * 1000,
                "incremental": False,
            }

        incremental = False
        cells: List[Cell] = []
        expansions = 0

        goal_changed = self.s_goal is not None and self.s_goal != goal
        if force_reinit or not self.initialized or goal_changed or not self.prev_cells:
            cells, expansions = self._astar(start, goal)
            self.initialized = True
            self.s_goal = goal
        elif changed_cells or self._path_hits_debris(self.prev_cells):
            # Incremental repair: keep prefix before debris, A* across the gap
            prev = list(self.prev_cells)
            # Snap previous path to start at current robot cell when close
            if prev[0] != start and octile(prev[0], start) <= 3:
                prev[0] = start
            elif octile(prev[0], start) > 3:
                # Robot left the old path — splice from current start onto path
                prev = [start] + prev

            hit_idx = next(
                (i for i, c in enumerate(prev) if self._near_debris(*c)), None
            )
            if hit_idx is None:
                # Debris off the path — reuse, maybe trim to start
                cells = prev
                expansions = 0
                incremental = True
            else:
                # Last free cell before debris
                pre_idx = max(0, hit_idx - 1)
                while pre_idx > 0 and self._near_debris(*prev[pre_idx]):
                    pre_idx -= 1
                repair_start = (
                    start
                    if pre_idx == 0 or octile(start, prev[pre_idx]) <= 2
                    else prev[pre_idx]
                )
                # First free cell after debris (or goal)
                post_idx = hit_idx
                while post_idx < len(prev) and self._near_debris(*prev[post_idx]):
                    post_idx += 1
                repair_goal = prev[post_idx] if post_idx < len(prev) else goal
                if self._near_debris(*repair_goal):
                    repair_goal = goal

                repair, expansions = self._astar(repair_start, repair_goal)
                if not repair:
                    cells, expansions = self._astar(start, goal)
                    incremental = False
                else:
                    prefix = []
                    if repair_start in prev:
                        cut = prev.index(repair_start)
                        prefix = prev[:cut]
                    suffix = []
                    if repair_goal in prev:
                        cut = prev.index(repair_goal)
                        suffix = prev[cut + 1 :]
                    # Avoid duplicating join cells
                    cells = prefix + repair + suffix
                    # Dedup consecutive
                    dedup = [cells[0]] if cells else []
                    for c in cells[1:]:
                        if c != dedup[-1]:
                            dedup.append(c)
                    cells = dedup
                    incremental = True
        else:
            # Pure motion update — reuse / trim previous path
            incremental = False
            if self.prev_cells and not self._path_hits_debris(self.prev_cells):
                # Find closest cell on prev path to start, keep suffix to goal
                best_i, best_d = 0, octile(start, self.prev_cells[0])
                for i, c in enumerate(self.prev_cells):
                    d = octile(start, c)
                    if d < best_d:
                        best_d, best_i = d, i
                if best_d <= 4:
                    cells = [start] + self.prev_cells[best_i:]
                    expansions = 0
                else:
                    cells, expansions = self._astar(start, goal)
            else:
                cells, expansions = self._astar(start, goal)

        if cells and cells[-1] != goal and not self.blocked(*goal):
            # Ensure goal is reached
            if goal not in cells:
                tail, extra = self._astar(cells[-1], goal)
                expansions += extra
                if tail:
                    cells = cells[:-1] + tail

        self.last_expansions = expansions
        self.prev_cells = list(cells) if cells else []
        self.s_goal = goal
        self.initialized = True
        return {
            "ok": bool(cells),
            "cells": cells,
            "expansions": expansions,
            "time_ms": (time.perf_counter() - t0) * 1000.0,
            "incremental": incremental,
        }
