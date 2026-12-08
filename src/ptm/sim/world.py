"""Lawn, obstacles, no-go zones, slope zones and height-aware line of sight."""

from __future__ import annotations

from dataclasses import dataclass

from ptm.config import Obstacle, WorldSpec
from ptm.geometry import (
    Point,
    distance_to_polygon,
    hypot,
    point_in_polygon,
    ray_height,
    rect_corners,
    segments_intersect,
)


def obstacle_polygon(obstacle: Obstacle) -> list[Point] | None:
    if obstacle.shape == "circle":
        return None
    if obstacle.polygon:
        return list(obstacle.polygon)
    if obstacle.center is None or obstacle.length_m is None or obstacle.width_m is None:
        return None
    return rect_corners(
        obstacle.center[0],
        obstacle.center[1],
        obstacle.heading_deg,
        obstacle.length_m,
        obstacle.width_m,
    )


def distance_to_obstacle(x: float, y: float, obstacle: Obstacle) -> float:
    if obstacle.shape == "circle" and obstacle.center is not None and obstacle.radius_m is not None:
        return hypot(x - obstacle.center[0], y - obstacle.center[1]) - obstacle.radius_m
    polygon = obstacle_polygon(obstacle)
    if polygon is None:
        return float("inf")
    return distance_to_polygon(x, y, polygon)


@dataclass
class World:
    spec: WorldSpec

    @property
    def lawn(self) -> list[Point]:
        return self.spec.lawn

    @property
    def obstacles(self) -> list[Obstacle]:
        return self.spec.obstacles

    def brake_factor(self, x: float, y: float) -> float:
        factor = 1.0
        for zone in self.spec.slope_zones:
            if point_in_polygon(x, y, zone.polygon):
                factor = min(factor, zone.brake_factor)
        return factor

    def in_no_go(self, x: float, y: float) -> bool:
        return any(point_in_polygon(x, y, zone) for zone in self.spec.no_go_zones)

    def line_of_sight(
        self,
        x0: float,
        y0: float,
        z0: float,
        x1: float,
        y1: float,
        z1: float,
        *,
        ignore: Obstacle | None = None,
    ) -> bool:
        """True when no obstacle is tall enough to block the ray."""
        for obstacle in self.obstacles:
            if obstacle is ignore:
                continue
            hit = _ray_fraction(x0, y0, x1, y1, obstacle)
            if hit is None:
                continue
            if obstacle.height_m + 1e-9 >= ray_height(z0, z1, hit):
                return False
        return True


def _ray_fraction(x0: float, y0: float, x1: float, y1: float, obstacle: Obstacle) -> float | None:
    """Fraction along the segment where it first meets the obstacle, if it does."""
    if obstacle.shape == "circle" and obstacle.center is not None and obstacle.radius_m is not None:
        return _segment_circle_fraction(
            x0,
            y0,
            x1,
            y1,
            obstacle.center[0],
            obstacle.center[1],
            obstacle.radius_m,
        )
    polygon = obstacle_polygon(obstacle)
    if polygon is None:
        return None
    best: float | None = None
    count = len(polygon)
    for index in range(count):
        cx, cy = polygon[index]
        dx, dy = polygon[(index + 1) % count]
        hits, fraction = segments_intersect(x0, y0, x1, y1, cx, cy, dx, dy)
        if hits and (best is None or fraction < best):
            best = fraction
    if point_in_polygon(x0, y0, polygon):
        return 0.0
    return best


def _segment_circle_fraction(
    x0: float, y0: float, x1: float, y1: float, cx: float, cy: float, radius: float
) -> float | None:
    dx = x1 - x0
    dy = y1 - y0
    fx = x0 - cx
    fy = y0 - cy
    a = dx * dx + dy * dy
    if a <= 1e-18:
        if hypot(fx, fy) <= radius:
            return 0.0
        return None
    b = 2.0 * (fx * dx + fy * dy)
    c = fx * fx + fy * fy - radius * radius
    disc = b * b - 4.0 * a * c
    if disc < 0.0:
        return None
    root = disc**0.5
    hits = []
    for sign in (-1.0, 1.0):
        t = (-b + sign * root) / (2.0 * a)
        if -1e-9 <= t <= 1.0 + 1e-9:
            hits.append(max(0.0, min(1.0, t)))
    if not hits:
        return None
    return min(hits)
