"""stroke_optimizer.py — Stroke ordering + continuous-merge (Plan C + Plan D).

Plan C (ordering): Nearest-neighbor greedy reordering to minimize pen-up travel.
  - Each stroke can be traversed in either direction.
  - O(n²) but fast enough for typical SVG (< 10k strokes).

Plan D (merge): After ordering, connect consecutive strokes where the gap
  between them is below `merge_threshold_mm`. Instead of lifting the pen,
  we draw straight between the end of one stroke and the start of the next.
  This eliminates the ~448ms overhead (pen-up delay + travel + pen-down delay)
  at each such junction.

Usage:
    from stroke_optimizer import optimize_strokes
    optimized = optimize_strokes(strokes, merge_threshold_mm=1.5)

    # strokes: list of lists of {'x': float, 'y': float} dicts
    # Returns same format.
"""

import math
from typing import Optional


def _dist(a, b):
    return math.hypot(a['x'] - b['x'], a['y'] - b['y'])


def nearest_neighbor_order(strokes: list, start_x=0.0, start_y=0.0) -> list:
    """
    Reorder strokes using nearest-neighbor heuristic.
    Each stroke may be reversed if that gives a closer start point.
    Returns a new list of strokes in optimized order.
    """
    if not strokes:
        return []

    remaining = list(range(len(strokes)))
    result = []
    cur = {'x': start_x, 'y': start_y}

    while remaining:
        best_idx = None
        best_dist = float('inf')
        best_reversed = False

        for i in remaining:
            s = strokes[i]
            d_start = _dist(cur, s[0])
            d_end   = _dist(cur, s[-1])
            if d_start <= d_end:
                d, rev = d_start, False
            else:
                d, rev = d_end, True

            if d < best_dist:
                best_dist = d
                best_idx = i
                best_reversed = rev

        remaining.remove(best_idx)
        s = strokes[best_idx]
        if best_reversed:
            s = list(reversed(s))
        result.append(s)
        cur = s[-1]

    return result


def merge_strokes(strokes: list, merge_threshold_mm: float = 1.5) -> list:
    """
    Plan D: merge consecutive strokes that are within merge_threshold_mm apart.
    When the gap is small enough, extend the previous stroke with a bridging
    segment rather than lifting the pen.

    Each stroke in the output is tagged with a 'merged' flag on intermediate
    points if needed, but the format remains identical (list of {'x','y'} dicts).
    Gap-bridging points are marked with {'x':..., 'y':..., 'bridge': True}
    so draw_engine can skip pen-up/down at those junctions.

    Returns a new list of strokes.
    """
    if not strokes or merge_threshold_mm <= 0:
        return strokes

    result = []
    current = list(strokes[0])  # copy

    for i in range(1, len(strokes)):
        gap = _dist(current[-1], strokes[i][0])
        if gap <= merge_threshold_mm:
            # Bridge: add a connecting point tagged as bridge, then append
            if gap > 1e-6:
                bridge_pt = {**strokes[i][0], 'bridge': True}
                current.append(bridge_pt)
            current.extend(strokes[i][1:])
        else:
            result.append(current)
            current = list(strokes[i])

    result.append(current)
    return result


def optimize_strokes(
    strokes: list,
    merge_threshold_mm: float = 1.5,
    start_x: float = 0.0,
    start_y: float = 0.0,
    do_order: bool = True,
    do_merge: bool = True,
) -> list:
    """
    Full optimization pipeline: nearest-neighbor ordering + gap merge.

    Args:
        strokes:             List of strokes (list of {'x','y'} dicts)
        merge_threshold_mm:  Max gap (mm) to bridge without pen lift (Plan D)
        start_x, start_y:    Starting pen position for ordering heuristic
        do_order:            Whether to apply nearest-neighbor ordering
        do_merge:            Whether to apply gap merging (Plan D)

    Returns:
        Optimized list of strokes.
    """
    if not strokes:
        return []

    if do_order:
        strokes = nearest_neighbor_order(strokes, start_x, start_y)

    if do_merge:
        strokes = merge_strokes(strokes, merge_threshold_mm)

    return strokes
