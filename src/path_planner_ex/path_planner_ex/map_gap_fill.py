"""
Fill narrow free gaps between map obstacles (e.g. under-crate lidar gaps).

2D lidar sees only the legs of a crate (~0.5 m apart). We fill free *runs*
that sit between two occupied cells and are shorter than fill_gap_m. Real
aisles (~0.8 m+) stay open. Optional safety dilate thickens only those fills.
"""
from __future__ import annotations

from typing import List, Sequence, Set, Tuple

Cell = Tuple[int, int]


def _is_occ(v: int, occ_thresh: int = 50) -> bool:
    return v >= occ_thresh


def _is_free(v: int, occ_thresh: int = 50) -> bool:
    return 0 <= v < occ_thresh


def _dilate(cells: Set[Cell], width: int, height: int, radius: int) -> Set[Cell]:
    if radius <= 0:
        return set(cells)
    out: Set[Cell] = set()
    for x, y in cells:
        for dy in range(-radius, radius + 1):
            for dx in range(-radius, radius + 1):
                if max(abs(dx), abs(dy)) > radius:
                    continue
                nx, ny = x + dx, y + dy
                if 0 <= nx < width and 0 <= ny < height:
                    out.add((nx, ny))
    return out


def _fill_runs_1d(
    data: Sequence[int],
    width: int,
    height: int,
    max_gap_cells: int,
    horizontal: bool,
    occ_thresh: int,
) -> Set[Cell]:
    filled: Set[Cell] = set()
    outer = height if horizontal else width
    inner = width if horizontal else height

    for a in range(outer):
        b = 0
        while b < inner:
            def cell(b_):
                return (b_, a) if horizontal else (a, b_)

            x, y = cell(b)
            if not _is_free(int(data[y * width + x]), occ_thresh):
                b += 1
                continue
            b0 = b
            while b < inner:
                x, y = cell(b)
                if not _is_free(int(data[y * width + x]), occ_thresh):
                    break
                b += 1
            b1 = b  # exclusive
            # Must be bounded by occupied on both sides
            if b0 == 0 or b1 >= inner:
                continue
            lx, ly = cell(b0 - 1)
            rx, ry = cell(b1)
            if not _is_occ(int(data[ly * width + lx]), occ_thresh):
                continue
            if not _is_occ(int(data[ry * width + rx]), occ_thresh):
                continue
            if (b1 - b0) <= max_gap_cells:
                for bb in range(b0, b1):
                    filled.add(cell(bb))
    return filled


def fill_narrow_gaps(
    data: Sequence[int],
    width: int,
    height: int,
    resolution: float,
    fill_gap_m: float = 0.7,
    safety_m: float = 0.2,
    occ_thresh: int = 50,
) -> Set[Cell]:
    """
    Return cells that should become blocked (were free, now filled).

    fill_gap_m: free runs shorter than this between obstacles are closed (0 = off).
    safety_m: extra dilate applied only to those filled cells.
    """
    if fill_gap_m <= 0.0 or resolution <= 0.0 or width <= 0 or height <= 0:
        return set()

    max_gap_cells = max(1, int(round(fill_gap_m / resolution)))
    safety_r = max(0, int(round(safety_m / resolution)))

    filled = _fill_runs_1d(data, width, height, max_gap_cells, True, occ_thresh)
    filled |= _fill_runs_1d(data, width, height, max_gap_cells, False, occ_thresh)

    if safety_r > 0 and filled:
        occupied = {
            (x, y)
            for y in range(height)
            for x in range(width)
            if _is_occ(int(data[y * width + x]), occ_thresh)
        }
        grown = _dilate(filled, width, height, safety_r) - occupied
        # keep only known-free cells
        filled = {
            (x, y)
            for x, y in grown
            if _is_free(int(data[y * width + x]), occ_thresh)
        }

    return filled


def overlay_filled(
    data: List[int],
    width: int,
    height: int,
    filled: Set[Cell],
    lethal: int = 100,
) -> List[int]:
    """Copy costmap/map data and paint filled cells as lethal."""
    out = list(data)
    for x, y in filled:
        if 0 <= x < width and 0 <= y < height:
            out[y * width + x] = lethal
    return out
