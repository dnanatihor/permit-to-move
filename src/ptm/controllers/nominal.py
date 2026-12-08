"""Lane mower and bounce vacuum. The same controller drives every safety configuration."""

from __future__ import annotations

import math

from ptm.config import DeviceProfile
from ptm.geometry import boundary_distance, hypot, wrap_deg
from ptm.sim.device import Device
from ptm.sim.world import World
from ptm.types import ActuatorCmd, Command

LANE_SPACING_M = 0.4
LANE_INSET_M = 0.6
# Gentle enough that the stopping arc stays inside the forward sensors.
MAX_TURN_DPS = 20.0
AVOID_RANGE_M = 0.5
AVOID_TURN_DPS = 90.0


class NominalController:
    def __init__(self, device: DeviceProfile, world: World):
        self.profile = device
        self.world = world
        self.mower = device.name != "vacuum"
        self.task: str | None = None
        self.mode = "idle"
        self.reverse_left = 0.0
        self.reverse_time = 0.0
        self.turn_left = 0.0
        self.turn_sign = 1.0
        self.latest: dict[str, object] = {}
        self.min_x, self.max_x, self.lanes = _lanes(world.lawn)
        self.lane_index = 0
        self.direction = 1

    def accept(self, command: Command) -> None:
        if command.cmd in {"start_task", "resume"}:
            self.task = "mow"
            if self.mode == "idle":
                self.mode = "run"
        elif command.cmd in {"pause", "stop"}:
            self.task = None
            self.mode = "idle"
        elif command.cmd == "go_home":
            self.task = "home"
            self.mode = "run"

    def observe(self, messages) -> None:
        for message in messages:
            self.latest[message.sensor_id] = message.value

    def command(self, device: Device, dt: float) -> ActuatorCmd:
        if self.task is None or self.mode == "idle":
            return ActuatorCmd(0.0, 0.0, False)
        self._pick_lane(device)
        if self.mower:
            return self._mower(device, dt)
        return self._vacuum(device, dt)

    def _blade(self) -> bool:
        return self.task == "mow"

    def _mower(self, device: Device, dt: float) -> ActuatorCmd:
        bump = self.latest.get("bump_front") is True
        if self.mode == "run" and bump:
            self.mode = "reverse"
            self.reverse_left = 0.3
            self.reverse_time = 0.0
        if self.mode == "reverse":
            self.reverse_time += dt
            moved = max(0.0, -device.last_ds)
            self.reverse_left -= moved
            if self.reverse_left <= 0.0 or self.reverse_time >= 1.0:
                self.mode = "turn"
                self.turn_left = 90.0
                self.turn_sign = 1.0
            return ActuatorCmd(-0.3, 0.0, False)
        if self.mode == "turn":
            rate = MAX_TURN_DPS * self.turn_sign
            self.turn_left -= abs(rate) * dt
            if self.turn_left <= 0.0:
                self.mode = "run"
            return ActuatorCmd(0.12, rate, self._blade())
        avoid = self._avoid()
        if avoid is not None:
            return avoid
        return self._track(device, self.profile.max_speed_mps)

    def _avoid(self) -> ActuatorCmd | None:
        left = _range(self.latest.get("sonar_left"))
        right = _range(self.latest.get("sonar_right", self.latest.get("range_front")))
        if left is None and right is None:
            return None
        left_v = left if left is not None else 99.0
        right_v = right if right is not None else 99.0
        if left_v >= AVOID_RANGE_M and right_v >= AVOID_RANGE_M:
            return None
        # Turn away from the nearer return. Positive turn rate is left.
        rate = AVOID_TURN_DPS if left_v < right_v else -AVOID_TURN_DPS
        return ActuatorCmd(0.25, rate, self._blade())

    def _vacuum(self, device: Device, dt: float) -> ActuatorCmd:
        if self.mode == "turn":
            rate = 60.0 * self.turn_sign
            self.turn_left -= abs(rate) * dt
            if self.turn_left <= 0.0:
                self.mode = "run"
            return ActuatorCmd(0.1, rate, self._blade())
        edge = boundary_distance(device.x, device.y, self.world.lawn)
        front = _range(self.latest.get("range_front", self.latest.get("sonar_left")))
        bump = self.latest.get("bump_front") is True
        if bump or (front is not None and front < 0.35) or edge < 0.35:
            self.mode = "turn"
            self.turn_left = 110.0
            self.turn_sign = 1.0 if edge >= 0.35 or device.heading < 180 else -1.0
            return ActuatorCmd(0.0, 60.0 * self.turn_sign, self._blade())
        steer = 0.0
        if edge < 0.7:
            steer = 12.0
        return ActuatorCmd(self.profile.max_speed_mps, steer, self._blade())

    def _track(self, device: Device, cruise: float) -> ActuatorCmd:
        target_x, target_y = self._target()
        dx = target_x - device.x
        dy = target_y - device.y
        if hypot(dx, dy) < 0.4:
            self.direction *= -1
            self.lane_index = (self.lane_index + 1) % len(self.lanes)
            target_x, target_y = self._target()
            dx = target_x - device.x
            dy = target_y - device.y
        desired = math.degrees(math.atan2(dy, dx))
        error = wrap_deg(desired - device.heading)
        turn = max(-MAX_TURN_DPS, min(MAX_TURN_DPS, error * 2.0))
        speed = 0.15 if abs(error) > 25.0 else cruise
        return ActuatorCmd(speed, turn, self._blade())

    def _target(self) -> tuple[float, float]:
        y = self.lanes[self.lane_index]
        x = self.max_x if self.direction > 0 else self.min_x
        return x, y

    def _pick_lane(self, device: Device) -> None:
        if self.lanes and self.mode == "run" and not hasattr(self, "_picked"):
            self.lane_index = min(range(len(self.lanes)), key=lambda index: abs(self.lanes[index] - device.y))
            self._picked = True


def _lanes(lawn) -> tuple[float, float, list[float]]:
    xs = [point[0] for point in lawn]
    ys = [point[1] for point in lawn]
    min_x = min(xs) + LANE_INSET_M
    max_x = max(xs) - LANE_INSET_M
    min_y = min(ys) + LANE_INSET_M
    max_y = max(ys) - LANE_INSET_M
    if max_x <= min_x:
        min_x, max_x = min(xs) + 0.2, max(xs) - 0.2
    if max_y <= min_y:
        min_y, max_y = min(ys) + 0.2, max(ys) - 0.2
    lanes = []
    y = min_y
    while y <= max_y + 1e-6:
        lanes.append(y)
        y += LANE_SPACING_M
    if not lanes:
        lanes = [(min_y + max_y) / 2.0]
    return min_x, max_x, lanes


def _range(value) -> float | None:
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        return float(value)
    return None
