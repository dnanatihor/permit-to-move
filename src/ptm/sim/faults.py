"""Apply a scenario fault schedule to an already-generated sensor stream."""

from __future__ import annotations

import copy
from dataclasses import replace

from ptm.config import FaultSpec
from ptm.types import SensorMsg


class FaultInjector:
    def __init__(self, faults: list[FaultSpec], dt: float):
        self.faults = list(faults)
        self.dt = dt
        self._last_frame: dict[str, SensorMsg] = {}
        self._held: list[tuple[float, SensorMsg]] = []

    def apply(self, t: float, messages: list[SensorMsg]) -> list[SensorMsg]:
        emitted: list[SensorMsg] = []
        for message in messages:
            active = [fault for fault in self.faults if fault.sensor == message.sensor_id and _active(fault, t)]
            current = message
            skip = False
            frozen = any(fault.mode == "frozen_frame" for fault in active)
            if frozen and message.frame_hash is not None:
                remembered = self._last_frame.get(message.sensor_id)
                if remembered is None:
                    self._last_frame[message.sensor_id] = message
                    remembered = message
                current = replace(
                    current,
                    value=copy.deepcopy(remembered.value),
                    frame_hash=remembered.frame_hash,
                )
            for fault in active:
                if fault.mode == "dropout":
                    skip = True
                elif fault.mode == "stuck_at":
                    current = replace(current, value=copy.deepcopy(fault.value), frame_hash=None)
                elif fault.mode == "stale":
                    delay = fault.delay_s or 0.0
                    self._held.append((t + delay, current))
                    skip = True
                elif fault.mode == "spike" and _spike_due(fault, t, self.dt):
                    current = replace(current, value=copy.deepcopy(fault.value))
                elif fault.mode == "detector_miss":
                    current = _drop_actor(current, fault.actor)
                elif fault.mode == "odom_slip":
                    current = _scale_odometry(current, fault.factor if fault.factor is not None else 3.0)
                elif fault.mode == "clock_skew":
                    current = replace(current, t_sent=current.t_sent + (fault.offset_s or 0.0))
            if message.frame_hash is not None and not frozen and not skip:
                self._last_frame[message.sensor_id] = current
            if not skip:
                emitted.append(_strip_actor_id(current))
        ready = [(when, message) for when, message in self._held if when <= t + 1e-9]
        self._held = [(when, message) for when, message in self._held if when > t + 1e-9]
        for _when, message in ready:
            emitted.append(_strip_actor_id(replace(message, t_recv=t)))
        return emitted


def _active(fault: FaultSpec, t: float) -> bool:
    if t + 1e-9 < fault.t:
        return False
    if fault.duration_s is not None and t > fault.t + fault.duration_s + 1e-9:
        return False
    return True


def _spike_due(fault: FaultSpec, t: float, dt: float) -> bool:
    period = fault.period_s if fault.period_s is not None else (1.0 / 3.0)
    if period <= 0:
        return False
    index = int((t - fault.t) / period)
    if t <= fault.t + 1e-12:
        return True
    previous = int((t - dt - fault.t) / period)
    return index != previous


def _drop_actor(message: SensorMsg, actor_id: str | None) -> SensorMsg:
    if not isinstance(message.value, dict) or "detections" not in message.value or actor_id is None:
        return message
    value = copy.deepcopy(message.value)
    value["detections"] = [item for item in value["detections"] if item.get("actor_id") != actor_id]
    return replace(message, value=value)


def _scale_odometry(message: SensorMsg, factor: float) -> SensorMsg:
    if not isinstance(message.value, dict) or "ds_m" not in message.value:
        return message
    value = dict(message.value)
    value["ds_m"] = float(value["ds_m"]) * factor
    return replace(message, value=value)


def _strip_actor_id(message: SensorMsg) -> SensorMsg:
    if not isinstance(message.value, dict) or "detections" not in message.value:
        return message
    value = copy.deepcopy(message.value)
    cleaned = []
    for item in value["detections"]:
        cleaned.append({key: item[key] for key in item if key != "actor_id"})
    value["detections"] = cleaned
    return replace(message, value=value)
