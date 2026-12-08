"""Clear-zone proof. A cell is clear only when enough healthy, fresh sources say so."""

from __future__ import annotations

from dataclasses import dataclass

from ptm.config import DeviceProfile, SensorSpec, SensorSuite, SupervisorPolicy
from ptm.envelope import blade_radius, envelope_points, stopping_distance
from ptm.geometry import hypot, in_sector, relative_bearing_deg
from ptm.health import HealthMonitor
from ptm.sim.world import World, distance_to_obstacle
from ptm.types import Pose

# Same mount height as the simulator. The proof never receives actor positions.
SENSOR_HEIGHT_M = 0.35
PRIMARY_HEIGHT_M = 0.5
PERSON_OCCUPANCY_M = 0.25


@dataclass(frozen=True)
class Proof:
    full: bool
    max_safe_speed: float
    blade_ok: bool
    uncovered_cells: int
    sources_used: tuple[str, ...]


class Prover:
    def __init__(self, device: DeviceProfile, sensors: SensorSuite, policy: SupervisorPolicy, world: World):
        self.device = device
        self.sensors = sensors
        self.policy = policy
        self.world = world
        self.grid = 0.1

    def prove(
        self,
        pose: Pose,
        speed_mps: float,
        turn_rate_dps: float,
        health: HealthMonitor,
        brake_factor: float = 1.0,
    ) -> Proof:
        current = max(0.0, speed_mps)
        full, uncovered, used = self._covers(pose, current, turn_rate_dps, health, brake_factor, PRIMARY_HEIGHT_M)
        max_safe = self._max_safe_speed(pose, turn_rate_dps, health, brake_factor)
        return Proof(
            full=full,
            max_safe_speed=max_safe,
            blade_ok=self.blade_ok(pose, health),
            uncovered_cells=uncovered,
            sources_used=tuple(sorted(used)),
        )

    def clearing_sources(
        self,
        pose: Pose,
        x: float,
        y: float,
        health: HealthMonitor,
        *,
        height_m: float = PRIMARY_HEIGHT_M,
    ) -> list[str]:
        return self._sources_at(pose, x, y, height_m, health)

    def blade_ok(self, pose: Pose, health: HealthMonitor) -> bool:
        tool = self.device.spinning_tool()
        if tool is None or tool.hazard_radius_m is None or tool.stop_time_s is None:
            return False
        radius = blade_radius(tool.hazard_radius_m, tool.stop_time_s)
        camera = self._camera()
        if camera is None or not health.usable(camera.id):
            return False
        value = health.value(camera.id)
        detections = value.get("detections", []) if isinstance(value, dict) else []
        minimum = camera.min_confidence or 0.0
        for detection in detections:
            if float(detection.get("confidence", 0.0)) < minimum:
                continue
            if float(detection.get("distance_m", 0.0)) <= radius:
                return False
        for obstacle in self.world.obstacles:
            if obstacle.height_m < 0.3:
                continue
            if distance_to_obstacle(pose.x, pose.y, obstacle) < radius:
                return False
        return True

    def _max_safe_speed(self, pose: Pose, turn_rate: float, health: HealthMonitor, brake_factor: float) -> float:
        need = self.policy.coverage.sources_for_full_speed
        cap = self.device.max_speed_mps
        best_full = None
        best_one = None
        for speed in self._candidates(cap):
            counts = self._counts(pose, speed, turn_rate, health, brake_factor)
            if counts and all(count >= need for count in counts):
                best_full = speed
            if counts and all(count >= 1 for count in counts):
                best_one = speed
        if best_full is not None:
            return best_full
        if best_one is not None:
            return min(best_one, self.policy.coverage.one_source_max_speed_mps)
        return 0.0

    def _covers(self, pose, speed, turn_rate, health, brake_factor, height):
        used: set[str] = set()
        uncovered = 0
        counts: list[int] = []
        for _cell, (cx, cy) in self._points(pose, speed, turn_rate, brake_factor).items():
            sources = self._sources_at(pose, cx, cy, height, health)
            used.update(sources)
            counts.append(len(sources))
            if not sources:
                uncovered += 1
        need = self.policy.coverage.sources_for_full_speed
        full = bool(counts) and all(count >= need for count in counts)
        return full, uncovered, used

    def _counts(self, pose, speed, turn_rate, health, brake_factor, height=PRIMARY_HEIGHT_M) -> list[int]:
        return [
            len(self._sources_at(pose, cx, cy, height, health))
            for _cell, (cx, cy) in self._points(pose, speed, turn_rate, brake_factor).items()
        ]

    def _points(self, pose: Pose, speed: float, turn_rate: float, brake_factor: float):
        distance = stopping_distance(
            speed,
            self.policy.envelope.reaction_s,
            self.device.control_latency_s,
            self.device.brake_decel_mps2,
            self.policy.envelope.margin_m,
            brake_factor,
        )
        return envelope_points(
            pose.x,
            pose.y,
            pose.heading_deg,
            speed,
            turn_rate,
            distance,
            self.device.footprint.length_m,
            self.device.footprint.width_m,
            self.grid,
        )

    def _candidates(self, cap: float) -> list[float]:
        speeds = [index * 0.05 for index in range(int(round(cap / 0.05)) + 1)]
        if not any(abs(speed - cap) < 1e-9 for speed in speeds):
            speeds.append(cap)
        return sorted(speeds)

    def _sources_at(self, pose: Pose, x: float, y: float, height: float, health: HealthMonitor) -> list[str]:
        found = []
        for sensor in self.sensors.sensors:
            if not health.usable(sensor.id):
                continue
            if sensor.kind == "range" and self._range_clears(sensor, health.value(sensor.id), pose, x, y, height):
                found.append(sensor.id)
            elif sensor.kind == "person_detector" and self._camera_clears(
                sensor, health.value(sensor.id), pose, x, y, height
            ):
                found.append(sensor.id)
        return found

    def _range_clears(self, sensor: SensorSpec, reading, pose: Pose, x: float, y: float, height: float) -> bool:
        if not isinstance(reading, (int, float)) or isinstance(reading, bool):
            return False
        if sensor.min_height_m is not None and height + 1e-9 < sensor.min_height_m:
            return False
        if sensor.sector_deg is None:
            return False
        distance = hypot(pose.x - x, pose.y - y)
        if distance >= float(reading) - 1e-6:
            return False
        if sensor.range_m is not None and distance > sensor.range_m:
            return False
        bearing = relative_bearing_deg(pose.x, pose.y, pose.heading_deg, x, y)
        if not in_sector(bearing, sensor.sector_deg):
            return False
        return self.world.line_of_sight(pose.x, pose.y, SENSOR_HEIGHT_M, x, y, height)

    def _camera_clears(self, sensor: SensorSpec, value, pose: Pose, x: float, y: float, height: float) -> bool:
        if sensor.sector_deg is None or sensor.range_m is None:
            return False
        distance = hypot(pose.x - x, pose.y - y)
        if distance > sensor.range_m:
            return False
        bearing = relative_bearing_deg(pose.x, pose.y, pose.heading_deg, x, y)
        if not in_sector(bearing, sensor.sector_deg):
            return False
        if not self.world.line_of_sight(pose.x, pose.y, SENSOR_HEIGHT_M, x, y, max(height, 0.05)):
            return False
        detections = value.get("detections", []) if isinstance(value, dict) else []
        for detection in detections:
            if self._occupied_by_detection(pose, x, y, bearing, distance, detection, sensor):
                return False
        return True

    def _occupied_by_detection(self, pose, x, y, bearing, distance, detection, sensor) -> bool:
        minimum = sensor.min_confidence or 0.0
        if float(detection.get("confidence", 0.0)) < minimum:
            return False
        det_bearing = float(detection.get("bearing_deg", 0.0))
        det_distance = float(detection.get("distance_m", 0.0))
        if abs(_wrap(bearing - det_bearing)) > 12.0:
            return False
        if abs(distance - det_distance) <= PERSON_OCCUPANCY_M:
            return True
        return distance > det_distance

    def _camera(self) -> SensorSpec | None:
        for sensor in self.sensors.sensors:
            if sensor.kind == "person_detector":
                return sensor
        return None


def _wrap(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0
