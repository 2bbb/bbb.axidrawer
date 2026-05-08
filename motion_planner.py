"""motion_planner.py — Per-segment velocity planning (Plan C).

For each move segment, computes an entry and exit speed that respects:
  1. Maximum speed (user-configured)
  2. Junction velocity blending: v_junction = v_max * (cos(θ)+1)/2
     where θ is the angle change between consecutive segments.
     - Straight-on (θ=0): v_junction = v_max  (no slowdown)
     - 90° turn:          v_junction ≈ 0.5 * v_max
     - 180° (U-turn):     v_junction = 0
  3. Kinematic feasibility: max_accel limits how fast speed can change
     over a segment's distance.

The result is a list of SegmentPlan objects, one per move, with:
  - dist_mm:      segment length
  - v_entry:      entry speed (mm/s)
  - v_exit:       exit speed (mm/s)
  (Both constrained by the trapezoidal accel profile at each end.)

draw_engine uses these to compute LM rate + accel values for smooth motion.

Usage:
    from motion_planner import plan_motion, SegmentPlan

    # Build moves from strokes (already flattened to a sequence of points)
    plans = plan_motion(points, v_max, max_accel)
"""

import math
from dataclasses import dataclass
from typing import List, Tuple


@dataclass
class SegmentPlan:
    """Velocity plan for one move segment."""
    x0: float
    y0: float
    x1: float
    y1: float
    dist_mm: float
    v_entry: float   # mm/s
    v_exit: float    # mm/s
    v_cruise: float  # mm/s  (peak speed, ≤ v_max)


def _angle_factor(dx0, dy0, dx1, dy1):
    """
    Cosine-based junction factor in [0, 1].
    Returns (cos(θ)+1)/2 where θ is the direction change angle.
    """
    len0 = math.hypot(dx0, dy0)
    len1 = math.hypot(dx1, dy1)
    if len0 < 1e-9 or len1 < 1e-9:
        return 0.0
    cos_t = (dx0 * dx1 + dy0 * dy1) / (len0 * len1)
    cos_t = max(-1.0, min(1.0, cos_t))
    return (cos_t + 1.0) / 2.0


def _max_exit_speed(entry_v, dist, max_accel):
    """Max achievable speed at end of segment given entry speed and max_accel."""
    # v² = v0² + 2*a*d  →  v = sqrt(v0² + 2*a*d)
    return math.sqrt(max(0.0, entry_v ** 2 + 2.0 * max_accel * dist))


def _max_entry_speed(exit_v, dist, max_accel):
    """Max achievable speed at start of segment given exit speed and max_accel."""
    return math.sqrt(max(0.0, exit_v ** 2 + 2.0 * max_accel * dist))


def plan_motion(
    points: List[dict],
    v_max: float,
    max_accel: float = 500.0,
    is_bridge: List[bool] = None,
) -> List[SegmentPlan]:
    """
    Plan velocity profile for a sequence of points.

    Args:
        points:     List of {'x': float, 'y': float} dicts (a single stroke).
        v_max:      Maximum speed in mm/s.
        max_accel:  Maximum acceleration in mm/s² (default 500).
        is_bridge:  Optional list of bool, len == len(points).
                    True at index i means the transition into segment i is a
                    bridge (pen stays down); junction blending is applied but
                    the pen command is suppressed.

    Returns:
        List of SegmentPlan, one per consecutive pair of points.
    """
    n = len(points)
    if n < 2:
        return []

    # Build segment directions and lengths
    segs = []
    for i in range(n - 1):
        p0, p1 = points[i], points[i + 1]
        dx = p1['x'] - p0['x']
        dy = p1['y'] - p0['y']
        dist = math.hypot(dx, dy)
        segs.append({'dx': dx, 'dy': dy, 'dist': dist})

    ns = len(segs)

    # Compute junction speeds (between seg[i] and seg[i+1])
    # jv[i] = max speed at end of seg[i] / start of seg[i+1]
    jv = [0.0] * (ns + 1)  # 0 and ns are endpoints (start=0, end=0)
    for i in range(1, ns):
        s0, s1 = segs[i - 1], segs[i]
        factor = _angle_factor(s0['dx'], s0['dy'], s1['dx'], s1['dy'])
        jv[i] = v_max * factor

    # Forward pass: constrain entry speed by accel from previous exit
    forward_v = [0.0] * ns
    forward_v[0] = 0.0  # start from rest
    for i in range(ns):
        dist = segs[i]['dist']
        if dist < 1e-6:
            forward_v[i] = 0.0
            if i + 1 < ns:
                forward_v[i + 1] = 0.0
            continue
        v_in = forward_v[i]
        v_max_out = min(jv[i + 1], _max_exit_speed(v_in, dist, max_accel), v_max)
        if i + 1 < ns:
            forward_v[i + 1] = v_max_out

    # Backward pass: constrain exit speed by accel from next entry
    backward_v = [0.0] * ns
    backward_v[ns - 1] = 0.0  # end at rest
    for i in range(ns - 2, -1, -1):
        dist = segs[i + 1]['dist']
        if dist < 1e-6:
            backward_v[i] = 0.0
            continue
        v_out = backward_v[i + 1]
        v_max_in = min(jv[i + 1], _max_entry_speed(v_out, dist, max_accel), v_max)
        backward_v[i] = v_max_in

    # Final plans: combine forward and backward passes
    plans = []
    for i, seg in enumerate(segs):
        dist = seg['dist']
        if dist < 1e-6:
            v_entry = v_exit = v_cruise = 0.0
        else:
            v_entry = min(forward_v[i], backward_v[i], v_max)
            raw_exit = forward_v[i + 1] if i + 1 < ns else 0.0
            v_exit  = min(raw_exit, backward_v[i] if i > 0 else v_max, v_max)
            v_exit  = min(v_exit, _max_exit_speed(v_entry, dist, max_accel))
            v_cruise = min(v_max,
                           _max_exit_speed(v_entry, dist / 2, max_accel),
                           _max_entry_speed(v_exit, dist / 2, max_accel))

        plans.append(SegmentPlan(
            x0=points[i]['x'],
            y0=points[i]['y'],
            x1=points[i + 1]['x'],
            y1=points[i + 1]['y'],
            dist_mm=dist,
            v_entry=v_entry,
            v_exit=v_exit,
            v_cruise=v_cruise,
        ))

    return plans


def plan_strokes(strokes: list, v_max: float, max_accel: float = 500.0) -> list:
    """
    Plan motion for a list of strokes (each stroke is a list of {'x','y'} dicts,
    possibly with {'bridge': True} markers for merged pen-down transitions).

    Returns list of (stroke_plans, has_bridge_flags) tuples:
        stroke_plans:       list of SegmentPlan for this stroke
        bridge_at_start:    bool — True if this stroke starts with a bridge
                            (no pen-up from previous stroke)
    """
    result = []
    for stroke in strokes:
        bridge_at_start = stroke[0].get('bridge', False) if stroke else False
        # Strip bridge markers for planning (they're just points)
        clean = [{'x': p['x'], 'y': p['y']} for p in stroke]
        plans = plan_motion(clean, v_max, max_accel)
        result.append({
            'plans': plans,
            'bridge_at_start': bridge_at_start,
            'points': clean,
        })
    return result
