"""Shared messages. Simulation time only; nothing here reads a clock."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any


@dataclass(frozen=True)
class SensorMsg:
    sensor_id: str
    seq: int
    t_sent: float
    t_recv: float
    value: Any
    frame_hash: str | None = None


@dataclass(frozen=True)
class Command:
    """A command from a controller, schedule, agent or cloud.

    ``t`` is the simulated time the command was issued. ``args`` holds
    parameters such as the zone. ``signed`` is meaningful for cloud commands.
    """

    source: str
    cmd: str
    args: dict = field(default_factory=dict)
    signed: bool = False
    t: float = 0.0


@dataclass(frozen=True)
class ActuatorCmd:
    speed_mps: float
    turn_rate_dps: float
    blade_on: bool


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    heading_deg: float


@dataclass(frozen=True)
class Event:
    t: float
    kind: str
    data: dict
