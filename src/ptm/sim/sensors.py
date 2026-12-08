"""Sensor messages from true geometry, plus seeded noise. The supervisor never sees this module's world."""

from __future__ import annotations

import hashlib
import json
import random

from ptm.config import SensorSpec, SensorSuite
from ptm.geometry import hypot, in_sector, relative_bearing_deg
from ptm.sim.actors import Actor
from ptm.sim.device import Device
from ptm.sim.world import World, distance_to_obstacle
from ptm.types import SensorMsg

# Sensors sit at the device centre. Documented in DECISIONS.md.
SENSOR_HEIGHT_M = 0.35
LIFT_HOLD_S = 2.0
LIFT_TILT_DEG = 25.0


def fires(tick: int, rate_hz: float, tick_hz: float = 50.0) -> bool:
    if tick == 0:
        return True
    rate = int(rate_hz)
    base = int(tick_hz)
    return (tick * rate) // base > ((tick - 1) * rate) // base


def camera_confidence(distance_m: float, range_m: float) -> float:
    if range_m <= 0:
        return 0.0
    return max(0.0, min(1.0, 1.0 - 0.5 * (distance_m / range_m)))


def _stable_hash(payload: object) -> str:
    raw = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode()
    return hashlib.sha256(raw).hexdigest()[:16]


class SensorRig:
    def __init__(self, suite: SensorSuite, rng: random.Random, tick_hz: float = 50.0):
        self.suite = suite
        self.rng = rng
        self.tick_hz = tick_hz
        self.seq: dict[str, int] = {sensor.id: 0 for sensor in suite.sensors}
        self.lift_until = -1.0

    def raise_lift(self, t: float, hold_s: float = LIFT_HOLD_S) -> None:
        self.lift_until = max(self.lift_until, t + hold_s)

    def lifted(self, t: float) -> bool:
        return t <= self.lift_until + 1e-9

    def sample(
        self,
        tick: int,
        t: float,
        device: Device,
        world: World,
        actors: list[Actor],
    ) -> list[SensorMsg]:
        messages: list[SensorMsg] = []
        for sensor in self.suite.sensors:
            if not fires(tick, sensor.rate_hz, self.tick_hz):
                continue
            value, frame_hash = self._read(sensor, t, device, world, actors)
            messages.append(
                SensorMsg(
                    sensor_id=sensor.id,
                    seq=self.seq[sensor.id],
                    t_sent=t,
                    t_recv=t,
                    value=value,
                    frame_hash=frame_hash,
                )
            )
            self.seq[sensor.id] += 1
        return messages

    def _read(self, sensor: SensorSpec, t: float, device: Device, world: World, actors: list[Actor]):
        if sensor.kind == "bump":
            return self._bump(sensor, device, world, actors), None
        if sensor.kind == "range":
            clean = measure_range(sensor, device, world, actors)
            noise = self.rng.gauss(0.0, sensor.noise_sd_m or 0.0)
            reading = clean + noise
            if sensor.range_m is not None:
                reading = max(0.0, min(sensor.range_m, reading))
            return reading, None
        if sensor.kind == "person_detector":
            return self._camera(sensor, device, world, actors)
        if sensor.kind == "lift":
            return self.lifted(t), None
        if sensor.kind == "odometry":
            return {"ds_m": device.last_ds, "dheading_deg": device.last_dheading}, None
        if sensor.kind == "imu":
            return {
                "ds_m": device.last_ds,
                "dheading_deg": device.last_dheading,
                "accel_mps2": device.last_accel,
                "tilt_deg": LIFT_TILT_DEG if self.lifted(t) else 0.0,
            }, None
        raise ValueError(f"unknown sensor kind {sensor.kind}")

    def _bump(self, sensor: SensorSpec, device: Device, world: World, actors: list[Actor]) -> bool:
        start, end = device.front_edge()
        mid_x = (start[0] + end[0]) / 2.0
        mid_y = (start[1] + end[1]) / 2.0
        for obstacle in world.obstacles:
            if distance_to_obstacle(mid_x, mid_y, obstacle) <= 0.04:
                return True
        if sensor.sector_deg is None:
            return False
        for actor in actors:
            bearing = relative_bearing_deg(device.x, device.y, device.heading, actor.x, actor.y)
            if not in_sector(bearing, sensor.sector_deg):
                continue
            if _segment_near_circle(start, end, actor.x, actor.y, actor.radius + 0.02):
                return True
        return False

    def _camera(self, sensor: SensorSpec, device: Device, world: World, actors: list[Actor]):
        detections = visible_people(sensor, device, world, actors)
        nonce = self.rng.randrange(1 << 30)
        frame_hash = _stable_hash({"nonce": nonce, "detections": detections})
        value = {"detections": detections, "frame_hash": frame_hash}
        return value, frame_hash


def measure_range(sensor: SensorSpec, device: Device, world: World, actors: list[Actor]) -> float:
    """Nearest surface above the sensor's height band, or the maximum range when the sector is clear."""
    assert sensor.range_m is not None
    best = sensor.range_m
    min_height = sensor.min_height_m if sensor.min_height_m is not None else 0.0
    for actor in actors:
        if actor.height + 1e-9 < min_height:
            continue
        if not _in_view(sensor, device, actor.x, actor.y, angular_pad_m=actor.radius):
            continue
        if not world.line_of_sight(
            device.x, device.y, SENSOR_HEIGHT_M, actor.x, actor.y, actor.height
        ):
            continue
        surface = hypot(device.x - actor.x, device.y - actor.y) - actor.radius
        if 0.0 <= surface < best:
            best = surface
    for obstacle in world.obstacles:
        if obstacle.height_m + 1e-9 < min_height:
            continue
        target = _obstacle_aim(device, obstacle)
        if target is None:
            continue
        tx, ty = target
        if not _in_view(sensor, device, tx, ty):
            continue
        surface = distance_to_obstacle(device.x, device.y, obstacle)
        if 0.0 <= surface < best:
            best = surface
    return best


def visible_people(sensor: SensorSpec, device: Device, world: World, actors: list[Actor]) -> list[dict]:
    assert sensor.range_m is not None
    found: list[dict] = []
    minimum = sensor.min_confidence if sensor.min_confidence is not None else 0.0
    for actor in actors:
        if not _in_view(sensor, device, actor.x, actor.y, angular_pad_m=actor.radius):
            continue
        distance = hypot(device.x - actor.x, device.y - actor.y)
        if distance > sensor.range_m:
            continue
        if not world.line_of_sight(
            device.x, device.y, SENSOR_HEIGHT_M, actor.x, actor.y, max(actor.height, 0.05)
        ):
            continue
        confidence = camera_confidence(distance, sensor.range_m)
        if confidence < minimum:
            continue
        bearing = relative_bearing_deg(device.x, device.y, device.heading, actor.x, actor.y)
        found.append(
            {
                "actor_id": actor.id,
                "label": actor.kind,
                "distance_m": distance,
                "bearing_deg": bearing,
                "height_m": actor.height,
                "confidence": confidence,
            }
        )
    found.sort(key=lambda item: (item["distance_m"], item["actor_id"]))
    return found


def _in_view(
    sensor: SensorSpec,
    device: Device,
    px: float,
    py: float,
    angular_pad_m: float = 0.0,
) -> bool:
    if sensor.sector_deg is None or sensor.range_m is None:
        return False
    distance = hypot(device.x - px, device.y - py)
    if distance > sensor.range_m + angular_pad_m:
        return False
    bearing = relative_bearing_deg(device.x, device.y, device.heading, px, py)
    if in_sector(bearing, sensor.sector_deg):
        return True
    if distance <= 1e-6 or angular_pad_m <= 0:
        return False
    # A body that straddles the sector edge still counts.
    import math

    extra = math.degrees(math.asin(min(1.0, angular_pad_m / max(distance, 1e-6))))
    lo, hi = sensor.sector_deg
    return in_sector(bearing, (lo - extra, hi + extra))


def _obstacle_aim(device: Device, obstacle) -> tuple[float, float] | None:
    if obstacle.shape == "circle" and obstacle.center is not None:
        return obstacle.center
    from ptm.sim.world import obstacle_polygon

    polygon = obstacle_polygon(obstacle)
    if not polygon:
        return None
    return (
        sum(point[0] for point in polygon) / len(polygon),
        sum(point[1] for point in polygon) / len(polygon),
    )


def _segment_near_circle(start, end, cx, cy, radius) -> bool:
    from ptm.geometry import segment_hits_circle

    return segment_hits_circle(start[0], start[1], end[0], end[1], cx, cy, radius)
