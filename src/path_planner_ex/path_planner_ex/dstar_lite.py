#!/usr/bin/env python3
"""
Incremental path repair for the rescue demo (D*-style).

Keeps the last successful path. When debris or a new costmap obstacle blocks
it, only the broken segment is repaired with a focused A* — typically far
fewer expansions than a full start→goal A* restart. This is the Lecture 6/7
idea of incremental replanning after map changes, but it is not textbook
D* Lite, and a repaired path can be longer than a fresh A* path.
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

# Match path_planner_ex_node: block high inflation / sealed gaps
BLOCKED = 80
LETHAL = 99
UNKNOWN = 50.0
# Start detour this far before a blocked stretch; rejoin this far after (metres)
REPAIR_LEAVE_M = 1.5
REPAIR_REJOIN_M = 1.5
INF = 1e9
DEBRIS_HALO = 2  # extra cells kept free around virtual debris


def inflate_debris(debris: Set[Cell], halo: int = DEBRIS_HALO) -> Set[Cell]:
    """Debris cells plus a halo so the path cannot clip the red blob."""
    return {
        (x + dx, y + dy)
        for x, y in debris
        for dx in range(-halo, halo + 1)
        for dy in range(-halo, halo + 1)
    }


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
        self._debris_zone: Set[Cell] = set()  # debris + halo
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
        self._debris_zone = inflate_debris(self.debris)
        return added

    def clear_debris(self) -> Set[Cell]:
        old = set(self.debris)
        self.debris.clear()
        self._debris_zone = set()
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

    def _near_debris(self, mx, my) -> bool:
        return (mx, my) in self._debris_zone

    def blocked(self, mx, my) -> bool:
        if not self.in_bounds(mx, my):
            return True
        if self._near_debris(mx, my):
            return True
        return self.data[my * self.width + mx] >= BLOCKED

    def penalty(self, mx, my) -> float:
        if self._near_debris(mx, my):
            return INF
        v = self.data[my * self.width + mx]
        if v < 0:
            return UNKNOWN
        if v >= BLOCKED:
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

    def _repair(self, start: Cell, goal: Cell) -> Optional[Tuple[List[Cell], int, bool]]:
        """
        Reuse the previous path from the robot's current cell onwards.

        Only the part from the first to the last blocked cell is searched again.
        Returns cells, expansions and whether the path ahead was blocked, or None
        if the old path cannot be reused.
        """
        # Drop the part that has already been driven, so the robot is never
        # sent back to the old start.
        near = min(octile(start, c) for c in self.prev_cells)
        if near > 4:
            return None
        join = max(
            i for i, c in enumerate(self.prev_cells) if octile(start, c) == near
        )
        prev = self.prev_cells[join:]

        # Debris and live costmap obstacles both count as blocked.
        hits = [i for i, c in enumerate(prev) if self.blocked(*c)]
        if hits and hits[-1] == len(prev) - 1:
            return None
        if hits and hits[0] == 0:
            head, n_head = [start], 0
        else:
            head, n_head = self._astar(start, prev[0])
            if not head:
                return None
        if not hits:
            return head + prev[1:], n_head, False

        # Leave the old path early and rejoin after the obstacle (smoother turn).
        leave_cells = REPAIR_LEAVE_M / max(self.resolution, 1e-6)
        rejoin_cells = REPAIR_REJOIN_M / max(self.resolution, 1e-6)
        leave_i = hits[0]
        acc = 0.0
        while leave_i > 0 and acc < leave_cells:
            acc += octile(prev[leave_i], prev[leave_i - 1])
            leave_i -= 1
        rejoin_i = hits[-1]
        acc = 0.0
        while rejoin_i + 1 < len(prev) and acc < rejoin_cells:
            acc += octile(prev[rejoin_i], prev[rejoin_i + 1])
            rejoin_i += 1
        if rejoin_i >= len(prev) - 1:
            return None

        head = head + prev[1:leave_i]
        if not head:
            head = [start]
        gap, n_gap = self._astar(head[-1], prev[rejoin_i])
        if not gap:
            return None
        return head + gap[1:] + prev[rejoin_i + 1 :], n_head + n_gap, True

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
        repaired = None
        if not (force_reinit or goal_changed or not self.prev_cells):
            repaired = self._repair(start, goal)
        if repaired is None:
            cells, expansions = self._astar(start, goal)
        else:
            cells, expansions, was_blocked = repaired
            incremental = was_blocked or bool(changed_cells)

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
