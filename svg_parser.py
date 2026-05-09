"""svg_parser.py — Parse SVG into flat list of strokes (lists of {x,y} dicts).

Supports:
  - All SVG path commands (M/L/H/V/C/S/Q/T/A/Z) via svg.path library
  - <rect> including rounded corners (rx/ry)
  - <line>, <polyline>, <polygon>, <circle>, <ellipse>
  - <g> and nested elements
  - transform attributes (translate/scale/rotate/matrix/skewX/skewY)
  - <use> with href / xlink:href (including nested, circular-ref guarded)
  - display:none / visibility:hidden filtering
  - Namespaced SVG (xmlns)

Coordinate output is in mm, after applying paper/margin scaling.

Usage:
    from svg_parser import parse_svg
    strokes, warnings = parse_svg(svg_string, opts)

opts keys (all optional):
    target_w, target_h  – output canvas size in mm
    ml, mr, mt, mb      – margins in mm (default 0)
    min_dist            – minimum segment length in mm (default 0.5)
"""

import math
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from typing import Optional

from svg.path import parse_path

# ─── Constants ───────────────────────────────────────────────────────────────

KAPPA = 0.5522847498  # cubic bezier approximation for quarter circle

PAPER_SIZES = {
    "a4":  {"w": 297.0, "h": 210.0},
    "a3":  {"w": 420.0, "h": 297.0},
    "a2":  {"w": 594.0, "h": 420.0},
    "letter": {"w": 279.4, "h": 215.9},
}

DEFAULT_MIN_DIST_MM = 0.5


# ─── Transform (6-tuple affine matrix) ───────────────────────────────────────

IDENTITY = (1.0, 0.0, 0.0, 1.0, 0.0, 0.0)  # (a, b, c, d, e, f)


def _mul_mat(m1, m2):
    """Multiply two 2D affine matrices (a,b,c,d,e,f) × (a,b,c,d,e,f)."""
    a1, b1, c1, d1, e1, f1 = m1
    a2, b2, c2, d2, e2, f2 = m2
    return (
        a1 * a2 + c1 * b2,
        b1 * a2 + d1 * b2,
        a1 * c2 + c1 * d2,
        b1 * c2 + d1 * d2,
        a1 * e2 + c1 * f2 + e1,
        b1 * e2 + d1 * f2 + f1,
    )


def _apply_mat(m, x, y):
    a, b, c, d, e, f = m
    return a * x + c * y + e, b * x + d * y + f


def _parse_transform(attr):
    """Parse SVG transform string → affine matrix 6-tuple."""
    mat = IDENTITY
    for fn, args_str in re.findall(r'(\w+)\s*\(([^)]*)\)', attr):
        vals = [float(v) for v in re.split(r'[\s,]+', args_str.strip()) if v]
        if fn == 'translate':
            tx, ty = vals[0], (vals[1] if len(vals) > 1 else 0.0)
            mat = _mul_mat(mat, (1, 0, 0, 1, tx, ty))
        elif fn == 'scale':
            sx = vals[0]
            sy = vals[1] if len(vals) > 1 else sx
            mat = _mul_mat(mat, (sx, 0, 0, sy, 0, 0))
        elif fn == 'rotate':
            deg = vals[0]
            rad = math.radians(deg)
            cos_r, sin_r = math.cos(rad), math.sin(rad)
            if len(vals) >= 3:
                cx, cy = vals[1], vals[2]
                m = _mul_mat((1, 0, 0, 1, cx, cy),
                             _mul_mat((cos_r, sin_r, -sin_r, cos_r, 0, 0),
                                      (1, 0, 0, 1, -cx, -cy)))
            else:
                m = (cos_r, sin_r, -sin_r, cos_r, 0, 0)
            mat = _mul_mat(mat, m)
        elif fn == 'matrix':
            if len(vals) == 6:
                mat = _mul_mat(mat, tuple(vals))
        elif fn == 'skewX':
            t = math.tan(math.radians(vals[0]))
            mat = _mul_mat(mat, (1, 0, t, 1, 0, 0))
        elif fn == 'skewY':
            t = math.tan(math.radians(vals[0]))
            mat = _mul_mat(mat, (1, t, 0, 1, 0, 0))
    return mat


# ─── Visibility helpers ──────────────────────────────────────────────────────

def _is_hidden(el):
    """Return True if element is explicitly hidden (display:none / visibility:hidden)."""
    if el.get('display') == 'none':
        return True
    if el.get('visibility') == 'hidden':
        return True
    style = el.get('style', '')
    for decl in style.split(';'):
        if ':' not in decl:
            continue
        prop, _, val = decl.partition(':')
        prop = prop.strip().lower()
        val  = val.strip().lower()
        if prop == 'display'    and val == 'none':    return True
        if prop == 'visibility' and val == 'hidden':  return True
    return False


def _build_id_map(root):
    """Return {id: element} for every element in the tree that has an id."""
    return {el.get('id'): el for el in root.iter() if el.get('id')}


# ─── Path sampling ───────────────────────────────────────────────────────────

def _sample_path(d_attr, min_dist):
    """
    Sample an SVG path string into a list of strokes (each stroke is a list of
    (x, y) tuples in SVG user units).
    Uses svg.path library for parsing; arcs are supported via .point(t).
    """
    try:
        path = parse_path(d_attr)
    except Exception:
        return []

    strokes = []
    current_stroke = []

    for seg in path:
        seg_type = type(seg).__name__

        if seg_type == 'Move':
            if current_stroke:
                strokes.append(current_stroke)
            pt = seg.end
            current_stroke = [(pt.real, pt.imag)]
            continue

        if seg_type == 'Close':
            if current_stroke:
                pt = seg.end
                current_stroke.append((pt.real, pt.imag))
                strokes.append(current_stroke)
                current_stroke = []
            continue

        # Sample the segment by adaptive subdivision based on min_dist
        # Estimate number of samples from rough length
        try:
            # svg.path segments support .length() and .point(t)
            seg_len = seg.length(error=1e-2)
        except Exception:
            seg_len = 1.0

        n = max(2, int(seg_len / min_dist) + 1) if min_dist > 0 else 50

        for i in range(1, n + 1):
            t = i / n
            try:
                pt = seg.point(t)
                current_stroke.append((pt.real, pt.imag))
            except Exception:
                pass

    if current_stroke and len(current_stroke) > 1:
        strokes.append(current_stroke)

    return strokes


# ─── Rect → path strokes ──────────────────────────────────────────────────────

def _rect_strokes(x, y, w, h, rx, ry, min_dist):
    """Convert <rect> to strokes. rx/ry==0 means sharp corners."""
    if rx == 0 and ry == 0:
        pts = [(x, y), (x + w, y), (x + w, y + h), (x, y + h), (x, y)]
        return [pts]
    # Build path string for rounded rect, then sample via svg.path
    rx = min(rx, w / 2)
    ry = min(ry, h / 2)
    kx = KAPPA * rx
    ky = KAPPA * ry
    d = (
        f"M {x+rx},{y} "
        f"L {x+w-rx},{y} "
        f"C {x+w-rx+kx},{y} {x+w},{y+ry-ky} {x+w},{y+ry} "
        f"L {x+w},{y+h-ry} "
        f"C {x+w},{y+h-ry+ky} {x+w-rx+kx},{y+h} {x+w-rx},{y+h} "
        f"L {x+rx},{y+h} "
        f"C {x+rx-kx},{y+h} {x},{y+h-ry+ky} {x},{y+h-ry} "
        f"L {x},{y+ry} "
        f"C {x},{y+ry-ky} {x+rx-kx},{y} {x+rx},{y} Z"
    )
    return _sample_path(d, min_dist)


# ─── SVG namespace stripping ──────────────────────────────────────────────────

def _tag(el):
    return el.tag.rpartition('}')[-1]


def _float_attr(el, name, default=0.0):
    v = el.get(name)
    return float(v) if v is not None else default


# ─── Main collector ───────────────────────────────────────────────────────────

def _collect(el, parent_mat, min_dist, warnings, warn_seen, id_map, visiting=None):
    """Recursively collect strokes from element tree."""
    if visiting is None:
        visiting = frozenset()

    if _is_hidden(el):
        return []

    strokes = []

    tf_attr = el.get('transform', '')
    own_mat = _parse_transform(tf_attr) if tf_attr else IDENTITY

    mat = _mul_mat(parent_mat, own_mat)

    tag = _tag(el)

    if tag == 'path':
        d = el.get('d', '')
        if d:
            for s in _sample_path(d, min_dist):
                strokes.append((s, mat))

    elif tag == 'rect':
        x = _float_attr(el, 'x')
        y = _float_attr(el, 'y')
        w = _float_attr(el, 'width')
        h = _float_attr(el, 'height')
        rx = _float_attr(el, 'rx', -1)
        ry = _float_attr(el, 'ry', -1)
        if rx < 0 and ry < 0:
            rx = ry = 0.0
        elif rx < 0:
            rx = ry
        elif ry < 0:
            ry = rx
        if w > 0 and h > 0:
            for s in _rect_strokes(x, y, w, h, rx, ry, min_dist):
                strokes.append((s, mat))

    elif tag == 'line':
        x1 = _float_attr(el, 'x1')
        y1 = _float_attr(el, 'y1')
        x2 = _float_attr(el, 'x2')
        y2 = _float_attr(el, 'y2')
        strokes.append(([(x1, y1), (x2, y2)], mat))

    elif tag in ('polyline', 'polygon'):
        pts_str = el.get('points', '')
        vals = [float(v) for v in re.split(r'[\s,]+', pts_str.strip()) if v]
        pts = [(vals[i], vals[i + 1]) for i in range(0, len(vals) - 1, 2)]
        if tag == 'polygon' and pts:
            pts.append(pts[0])
        if len(pts) >= 2:
            strokes.append((pts, mat))

    elif tag == 'circle':
        cx = _float_attr(el, 'cx')
        cy = _float_attr(el, 'cy')
        r = _float_attr(el, 'r')
        if r > 0:
            d = (f"M {cx-r},{cy} "
                 f"C {cx-r},{cy-KAPPA*r} {cx-KAPPA*r},{cy-r} {cx},{cy-r} "
                 f"C {cx+KAPPA*r},{cy-r} {cx+r},{cy-KAPPA*r} {cx+r},{cy} "
                 f"C {cx+r},{cy+KAPPA*r} {cx+KAPPA*r},{cy+r} {cx},{cy+r} "
                 f"C {cx-KAPPA*r},{cy+r} {cx-r},{cy+KAPPA*r} {cx-r},{cy} Z")
            for s in _sample_path(d, min_dist):
                strokes.append((s, mat))

    elif tag == 'ellipse':
        cx = _float_attr(el, 'cx')
        cy = _float_attr(el, 'cy')
        rx = _float_attr(el, 'rx')
        ry = _float_attr(el, 'ry')
        if rx > 0 and ry > 0:
            d = (f"M {cx-rx},{cy} "
                 f"C {cx-rx},{cy-KAPPA*ry} {cx-KAPPA*rx},{cy-ry} {cx},{cy-ry} "
                 f"C {cx+KAPPA*rx},{cy-ry} {cx+rx},{cy-KAPPA*ry} {cx+rx},{cy} "
                 f"C {cx+rx},{cy+KAPPA*ry} {cx+KAPPA*rx},{cy+ry} {cx},{cy+ry} "
                 f"C {cx-KAPPA*rx},{cy+ry} {cx-rx},{cy+KAPPA*ry} {cx-rx},{cy} Z")
            for s in _sample_path(d, min_dist):
                strokes.append((s, mat))

    elif tag == 'use':
        # Resolve href / xlink:href reference
        href = (el.get('href') or
                el.get('{http://www.w3.org/1999/xlink}href', ''))
        if href.startswith('#'):
            ref_id = href[1:]
            ref_el = id_map.get(ref_id)
            if ref_el is not None and ref_id not in visiting:
                ux = _float_attr(el, 'x')
                uy = _float_attr(el, 'y')
                use_mat = _mul_mat(mat, (1, 0, 0, 1, ux, uy)) if (ux or uy) else mat
                strokes.extend(_collect(
                    ref_el, use_mat, min_dist, warnings, warn_seen,
                    id_map, visiting | {ref_id},
                ))
        return strokes  # <use> has no drawable children of its own

    elif tag in ('g', 'svg', 'symbol', 'defs'):
        if tag == 'defs':
            return []  # skip definitions (referenced via <use>)
        for child in el:
            strokes.extend(_collect(child, mat, min_dist, warnings, warn_seen, id_map, visiting))
        return strokes

    # Recurse for group-like containers that also have their own shape
    for child in el:
        strokes.extend(_collect(child, mat, min_dist, warnings, warn_seen, id_map, visiting))

    return strokes


# ─── Public API ───────────────────────────────────────────────────────────────

def parse_svg(svg_string: str, opts: dict = None):
    """
    Parse SVG string and return (strokes, warnings).

    strokes: list of lists of {'x': float, 'y': float} dicts (in mm)
    warnings: list of {'kind': 'transform'|'path', 'value': str} dicts

    opts:
        target_w, target_h  – output bounds in mm
        ml, mr, mt, mb      – margin in mm
        min_dist            – min segment length in mm (default 0.5)
    """
    if opts is None:
        opts = {}

    min_dist_svg = 1.0  # sample at 1 SVG-unit during collection; scale later

    warnings = []
    warn_seen = set()

    try:
        root = ET.fromstring(svg_string)
    except ET.ParseError as e:
        raise ValueError(f"SVG parse error: {e}") from e

    # Parse viewBox / width / height to get SVG coordinate system
    vb = root.get('viewBox') or root.get('viewbox')
    if vb:
        parts = [float(v) for v in re.split(r'[\s,]+', vb.strip()) if v]
        if len(parts) == 4:
            vb_x, vb_y, vb_w, vb_h = parts
        else:
            vb_x, vb_y, vb_w, vb_h = 0, 0, 0, 0
    else:
        vb_x, vb_y, vb_w, vb_h = 0, 0, 0, 0

    def _parse_dim(val):
        if val is None:
            return None
        val = str(val).strip()
        if val.endswith('mm'):
            return float(val[:-2])
        if val.endswith('cm'):
            return float(val[:-2]) * 10
        if val.endswith('in'):
            return float(val[:-2]) * 25.4
        if val.endswith('px'):
            return float(val[:-2]) * 25.4 / 96
        if val.endswith('pt'):
            return float(val[:-2]) * 25.4 / 72
        if val.endswith('%'):
            return None  # can't resolve without parent
        try:
            return float(val) * 25.4 / 96  # bare number = px
        except ValueError:
            return None

    svg_w_mm = _parse_dim(root.get('width'))
    svg_h_mm = _parse_dim(root.get('height'))

    # Build id map for <use> resolution
    id_map = _build_id_map(root)

    # Collect raw strokes in SVG user units
    raw = _collect(root, IDENTITY, min_dist_svg, warnings, warn_seen, id_map)

    if not raw:
        return [], warnings

    # Compute bounding box of all points (SVG user units, after transform)
    all_xs = []
    all_ys = []
    for pts, mat in raw:
        for px, py in pts:
            tx, ty = _apply_mat(mat, px, py)
            all_xs.append(tx)
            all_ys.append(ty)

    min_x = min(all_xs)
    max_x = max(all_xs)
    min_y = min(all_ys)
    max_y = max(all_ys)
    content_w = max_x - min_x or 1.0
    content_h = max_y - min_y or 1.0

    # Determine SVG unit scale (SVG units → mm)
    if vb_w and vb_h:
        if svg_w_mm and svg_h_mm:
            unit_scale_x = svg_w_mm / vb_w
            unit_scale_y = svg_h_mm / vb_h
        else:
            unit_scale_x = unit_scale_y = 25.4 / 96
    elif svg_w_mm and svg_h_mm:
        unit_scale_x = svg_w_mm / content_w
        unit_scale_y = svg_h_mm / content_h
    else:
        unit_scale_x = unit_scale_y = 25.4 / 96  # default px

    # Determine target canvas in mm
    ml = float(opts.get('ml', 0))
    mr = float(opts.get('mr', 0))
    mt = float(opts.get('mt', 0))
    mb = float(opts.get('mb', 0))

    target_w = opts.get('target_w')
    target_h = opts.get('target_h')

    content_w_mm = content_w * unit_scale_x
    content_h_mm = content_h * unit_scale_y

    if target_w and target_h:
        available_w = target_w - ml - mr
        available_h = target_h - mt - mb
        if available_w > 0 and available_h > 0:
            scale = min(available_w / content_w_mm, available_h / content_h_mm)
        else:
            scale = 1.0
        scale_x = scale_y = scale
        offset_x = ml + (available_w - content_w_mm * scale) / 2
        offset_y = mt + (available_h - content_h_mm * scale) / 2
    elif target_w:
        available_w = target_w - ml - mr
        scale_x = scale_y = available_w / content_w_mm if content_w_mm else 1.0
        offset_x = ml
        offset_y = mt
    elif target_h:
        available_h = target_h - mt - mb
        scale_x = scale_y = available_h / content_h_mm if content_h_mm else 1.0
        offset_x = ml
        offset_y = mt
    else:
        scale_x = unit_scale_x
        scale_y = unit_scale_y
        offset_x = ml
        offset_y = mt

    # min_dist in mm → svg units (pre-scale)
    min_dist_mm = float(opts.get('min_dist', DEFAULT_MIN_DIST_MM))

    # Re-collect with proper min_dist in SVG units
    unit_scale_avg = (scale_x * unit_scale_x + scale_y * unit_scale_y) / 2
    min_dist_svg_units = min_dist_mm / (unit_scale_avg if unit_scale_avg > 0 else 1.0)
    min_dist_svg_units = max(0.1, min_dist_svg_units)

    raw = _collect(root, IDENTITY, min_dist_svg_units, warnings, warn_seen, id_map)

    # Convert to mm
    strokes_mm = []
    for pts, mat in raw:
        stroke = []
        prev_x = prev_y = None
        for px, py in pts:
            tx, ty = _apply_mat(mat, px, py)
            # Shift origin to content bbox, apply scale, add margin offset
            mx = (tx - min_x) * unit_scale_x * scale_x + offset_x
            my = (ty - min_y) * unit_scale_y * scale_y + offset_y
            # Filter min_dist
            if prev_x is not None:
                d = math.hypot(mx - prev_x, my - prev_y)
                if d < min_dist_mm and (px, py) != pts[-1]:
                    continue
            stroke.append({'x': mx, 'y': my})
            prev_x, prev_y = mx, my
        if len(stroke) >= 2:
            strokes_mm.append(stroke)

    return strokes_mm, warnings


def compute_bbox(strokes):
    """Return bounding box of strokes as dict."""
    xs = [p['x'] for s in strokes for p in s]
    ys = [p['y'] for s in strokes for p in s]
    if not xs:
        return None
    return {
        'min_x': min(xs), 'min_y': min(ys),
        'max_x': max(xs), 'max_y': max(ys),
        'width': max(xs) - min(xs),
        'height': max(ys) - min(ys),
    }
