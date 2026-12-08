"""Stop sequencer. The blade brake is commanded immediately, then the wheels, then hold.

A lift cuts both actuators in the same tick.
"""

from __future__ import annotations

from ptm.types import ActuatorCmd


class StopSequencer:
    def __init__(self) -> None:
        self.active = False
        self.lift = False
        self.t_trigger: float | None = None
        self.reason = ""
        self.blade_brake_t: float | None = None
        self.wheels_stopped_t: float | None = None
        self.blade_stopped_t: float | None = None

    def trigger(self, t: float, reason: str, *, lift: bool = False) -> None:
        if not self.active:
            self.active = True
            self.t_trigger = t
            self.reason = reason
            self.blade_brake_t = t
        if lift:
            self.lift = True
            self.reason = reason
            self.wheels_stopped_t = t
            self.blade_stopped_t = t

    def command(self) -> ActuatorCmd:
        # Blade off first. Wheel speed command is zero so the device brakes, unless a lift already cut it.
        return ActuatorCmd(0.0, 0.0, False)

    def observe(self, t: float, speed_mps: float, blade_level: float) -> None:
        if not self.active:
            return
        if self.blade_stopped_t is None and blade_level <= 1e-9:
            self.blade_stopped_t = t
        if self.wheels_stopped_t is None and abs(speed_mps) <= 0.01:
            self.wheels_stopped_t = t

    def reset(self) -> None:
        self.active = False
        self.lift = False
        self.t_trigger = None
        self.reason = ""
        self.blade_brake_t = None
        self.wheels_stopped_t = None
        self.blade_stopped_t = None
