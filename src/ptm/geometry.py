"""2D geometry used by the simulator, the envelope and the proof.

Headings are degrees, 0 along +x, counter-clockwise positive. Coordinates are metres.
"""

from __future__ import annotations

import math

Point = tuple[float, float]


def wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def heading_rad(heading_deg: float) -> float:
    return math.radians(heading_deg)


def hypot(dx: float, dy: float) -> float:
    return math.hypot(dx, dy)


def relative_bearing_deg(x: float, y: float, heading_deg: float, px: float, py: float) -> float:
    world = math.degrees(math.atan2(py - y, px - x))
    return wrap_deg(world - heading_deg)


def in_sector(bearing_deg: float, sector: tuple[float, float]) -> bool:
    lo, hi = sector
    bearing = wrap_deg(bearing_deg)
    return lo - 1e-9 <= bearing <= hi + 1e-9


def point_in_polygon(x: float, y: float, polygon: list[Point]) -> bool:
    """Ray cast. Points on an edge count as inside."""
    inside = False
    count = len(polygon)
    for index in range(count):
        x0, y0 = polygon[index]
        x1, y1 = polygon[(index + 1) % count]
        # Edge hit: close enough to the segment and within its bbox.
        if _point_on_segment(x, y, x0, y0, x1, y1):
            return True
        crosses = (y0 > y) != (y1 > y)
        if crosses:
            x_at = x0 + (y - y0) / (y1 - y0) * (x1 - x0)
            if x_at >= x:
                inside = not inside
    return inside


def _point_on_segment(px: float, py: float, x0: float, y0: float, x1: float, y1: float) -> bool:
    dist, _t = point_segment_distance(px, py, x0, y0, x1, y1)
    return dist <= 1e-8


def point_segment_distance(
    px: float, py: float, x0: float, y0: float, x1: float, y1: float
) -> tuple[float, float]:
    dx = x1 - x0
    dy = y1 - y0
    length_sq = dx * dx + dy * dy
    if length_sq <= 1e-18:
        return hypot(px - x0, py - y0), 0.0
    t = ((px - x0) * dx + (py - y0) * dy) / length_sq
    t = max(0.0, min(1.0, t))
    qx = x0 + t * dx
    qy = y0 + t * dy
    return hypot(px - qx, py - qy), t


def rect_corners(x: float, y: float, heading_deg: float, length: float, width: float) -> list[Point]:
    """Corners of a rectangle centred on (x, y). Index 0 and 1 are the front edge."""
    half_l = length / 2.0
    half_w = width / 2.0
    body = (
        (half_l, half_w),
        (half_l, -half_w),
        (-half_l, -half_w),
        (-half_l, half_w),
    )
    rad = heading_rad(heading_deg)
    cos_h = math.cos(rad)
    sin_h = math.sin(rad)
    corners: list[Point] = []
    for bx, by in body:
        corners.append((x + cos_h * bx - sin_h * by, y + sin_h * bx + cos_h * by))
    return corners


def polygon_hits_circle(polygon: list[Point], cx: float, cy: float, radius: float) -> bool:
    if point_in_polygon(cx, cy, polygon):
        return True
    count = len(polygon)
    for index in range(count):
        x0, y0 = polygon[index]
        x1, y1 = polygon[(index + 1) % count]
        dist, _t = point_segment_distance(cx, cy, x0, y0, x1, y1)
        if dist <= radius:
            return True
    return False


def segment_hits_circle(
    x0: float, y0: float, x1: float, y1: float, cx: float, cy: float, radius: float
) -> bool:
    dist, _t = point_segment_distance(cx, cy, x0, y0, x1, y1)
    return dist <= radius


def segments_intersect(
    ax: float, ay: float, bx: float, by: float, cx: float, cy: float, dx: float, dy: float
) -> tuple[bool, float]:
    """Return whether AB crosses CD and the fraction along AB."""
    rx, ry = bx - ax, by - ay
    sx, sy = dx - cx, dy - cy
    denom = rx * sy - ry * sx
    if abs(denom) <= 1e-12:
        return False, 0.0
    qpx, qpy = cx - ax, cy - ay
    t = (qpx * sy - qpy * sx) / denom
    u = (qpx * ry - qpy * rx) / denom
    if -1e-9 <= t <= 1.0 + 1e-9 and -1e-9 <= u <= 1.0 + 1e-9:
        return True, max(0.0, min(1.0, t))
    return False, 0.0


def boundary_distance(x: float, y: float, polygon: list[Point]) -> float:
    """Distance to the polygon boundary. Zero when the point is outside."""
    if not point_in_polygon(x, y, polygon):
        return 0.0
    best = math.inf
    count = len(polygon)
    for index in range(count):
        x0, y0 = polygon[index]
        x1, y1 = polygon[(index + 1) % count]
        dist, _t = point_segment_distance(x, y, x0, y0, x1, y1)
        if dist < best:
            best = dist
    return best


def distance_to_polygon(x: float, y: float, polygon: list[Point]) -> float:
    if point_in_polygon(x, y, polygon):
        return 0.0
    best = math.inf
    count = len(polygon)
    for index in range(count):
        x0, y0 = polygon[index]
        x1, y1 = polygon[(index + 1) % count]
        dist, _t = point_segment_distance(x, y, x0, y0, x1, y1)
        if dist < best:
            best = dist
    return best


def ray_height(z0: float, z1: float, fraction: float) -> float:
    return z0 + (z1 - z0) * fraction
