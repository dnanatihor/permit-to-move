"""Stopping distance and the blade coast-down zone.

d_stop(v) = v (t_r + t_c) + v² / (2a) + m
r_blade = r_h + v_person t_blade
"""

from __future__ import annotations

import math

from ptm.geometry import rect_corners

# Catalogue child speed. The blade zone is sized for that approach.
FASTEST_PERSON_MPS = 2.0


def stopping_distance(
    speed_mps: float,
    reaction_s: float,
    control_latency_s: float,
    brake_decel_mps2: float,
    margin_m: float,
    brake_factor: float = 1.0,
) -> float:
    speed = max(0.0, speed_mps)
    decel = brake_decel_mps2 * brake_factor
    if decel <= 1e-9:
        return math.inf
    return speed * (reaction_s + control_latency_s) + (speed * speed) / (2.0 * decel) + margin_m


def blade_radius(
    hazard_radius_m: float,
    stop_time_s: float,
    person_speed_mps: float = FASTEST_PERSON_MPS,
) -> float:
    return hazard_radius_m + person_speed_mps * stop_time_s


def envelope_points(
    x: float,
    y: float,
    heading_deg: float,
    speed_mps: float,
    turn_rate_dps: float,
    distance_m: float,
    length_m: float,
    width_m: float,
    grid_m: float = 0.1,
) -> dict[tuple[int, int], tuple[float, float, float]]:
    """Grid cells of the footprint swept forward of the front bumper.

    Each cell keeps a sample point that lies inside the swept body, so a later
    sector test is not thrown off by a cell centre that fell outside the shape.
    Below 0.05 m/s the margin is applied straight ahead.
    """
    points: dict[tuple[int, int], tuple[float, float, float]] = {}
    samples = max(2, int(math.ceil(max(distance_m, grid_m) / (grid_m * 0.5))) + 1)
    use_turn = abs(turn_rate_dps) >= 1.0 and speed_mps > 0.05
    bumper = length_m / 2.0 - 0.02
    for index in range(samples):
        dist = distance_m * index / (samples - 1)
        pose_x, pose_y, pose_h = _pose_along(x, y, heading_deg, speed_mps, turn_rate_dps, dist, use_turn)
        for wx, wy in _body_samples(pose_x, pose_y, pose_h, length_m, width_m, grid_m):
            if _body_x(wx, wy, x, y, heading_deg) < bumper:
                continue
            cell = cell_index(wx, wy, grid_m)
            previous = points.get(cell)
            if previous is None or dist < previous[2]:
                points[cell] = (wx, wy, dist)
    return points


def envelope_cells(
    x: float,
    y: float,
    heading_deg: float,
    speed_mps: float,
    turn_rate_dps: float,
    distance_m: float,
    length_m: float,
    width_m: float,
    grid_m: float = 0.1,
) -> set[tuple[int, int]]:
    """Footprint swept along heading and turn rate, ahead of the front bumper."""
    return set(
        envelope_points(
            x, y, heading_deg, speed_mps, turn_rate_dps, distance_m, length_m, width_m, grid_m
        )
    )


def cell_centre(ix: int, iy: int, grid_m: float = 0.1) -> tuple[float, float]:
    return (ix + 0.5) * grid_m, (iy + 0.5) * grid_m


def cell_index(x: float, y: float, grid_m: float = 0.1) -> tuple[int, int]:
    return math.floor(x / grid_m), math.floor(y / grid_m)


def _pose_along(
    x: float,
    y: float,
    heading_deg: float,
    speed_mps: float,
    turn_rate_dps: float,
    dist: float,
    use_turn: bool,
) -> tuple[float, float, float]:
    if not use_turn or speed_mps <= 1e-6:
        rad = math.radians(heading_deg)
        return x + dist * math.cos(rad), y + dist * math.sin(rad), heading_deg
    omega = math.radians(turn_rate_dps)
    elapsed = dist / speed_mps
    h0 = math.radians(heading_deg)
    if abs(omega) < 1e-8:
        return x + dist * math.cos(h0), y + dist * math.sin(h0), heading_deg
    pose_x = x + (speed_mps / omega) * (math.sin(h0 + omega * elapsed) - math.sin(h0))
    pose_y = y - (speed_mps / omega) * (math.cos(h0 + omega * elapsed) - math.cos(h0))
    return pose_x, pose_y, math.degrees(h0 + omega * elapsed)


def _body_x(wx: float, wy: float, x: float, y: float, heading_deg: float) -> float:
    rad = math.radians(heading_deg)
    dx = wx - x
    dy = wy - y
    return dx * math.cos(rad) + dy * math.sin(rad)


def _body_samples(
    x: float,
    y: float,
    heading_deg: float,
    length_m: float,
    width_m: float,
    grid_m: float,
) -> list[tuple[float, float]]:
    cos_h = math.cos(math.radians(heading_deg))
    sin_h = math.sin(math.radians(heading_deg))
    nx = max(2, int(length_m / grid_m) + 2)
    ny = max(2, int(width_m / grid_m) + 2)
    samples = []
    for ix in range(nx):
        for iy in range(ny):
            bx = -length_m / 2.0 + length_m * ix / (nx - 1)
            by = -width_m / 2.0 + width_m * iy / (ny - 1)
            samples.append((x + cos_h * bx - sin_h * by, y + sin_h * bx + cos_h * by))
    samples.extend(rect_corners(x, y, heading_deg, length_m, width_m))
    return samples
