#!/usr/bin/env python3
"""
Close the gaps under crates.

The lidar is so low that it looks through the space under a crate. The map then
shows only the thin legs, and the planner would drive between them although the
robot cannot fit under the crate. Gaps between obstacles narrower than `gap_m`
are therefore treated as solid. Wider gaps, such as real aisles, stay open.

The rule only looks at the width, so a real passage narrower than `gap_m` is
closed too.
"""
from __future__ import annotations

import math

import numpy as np

OCCUPIED = 65  # nav_msgs/OccupancyGrid: 0-100, -1 unknown
EPS = 1e-3  # ROS stores the cell size as a 32-bit float (0.0500000007)


def _grow(grid: np.ndarray, radius: float) -> np.ndarray:
    """Cells within `radius` (in cells) of a True cell."""
    k = int(radius + EPS)
    h, w = grid.shape
    padded = np.pad(grid, k)
    out = np.zeros_like(grid)
    for dy in range(-k, k + 1):
        for dx in range(-k, k + 1):
            if math.hypot(dx, dy) <= radius + EPS:
                out |= padded[k + dy:k + dy + h, k + dx:k + dx + w]
    return out


def closed_cells(data, width: int, height: int, resolution: float,
                 gap_m: float, margin_m: float, near_m: float):
    """
    Cells to change in the costmap, as two lists of indices.

    The first are blocked: the filled gaps plus a safety margin. The second lie
    just outside them, where the planner should drive only if it has to.
    """
    occupied = np.asarray(data, dtype=np.int16).reshape(height, width) >= OCCUPIED
    radius = gap_m / 2.0 / resolution
    pad = int(radius) + 2  # so that gaps at the map edge are handled the same way
    grown = _grow(np.pad(occupied, pad), radius)
    solid = ~_grow(~grown, radius)
    filled = solid[pad:-pad, pad:-pad] & ~occupied
    closed = _grow(filled, margin_m / resolution)
    near = _grow(filled, near_m / resolution) & ~closed
    return np.flatnonzero(closed).tolist(), np.flatnonzero(near).tolist()
