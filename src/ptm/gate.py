"""Actuator gate on its own clock. Nothing reaches the motors without a valid permit."""

from __future__ import annotations

from ptm.permit import Permit
from ptm.stop import StopSequencer
from ptm.types import ActuatorCmd


class ActuatorGate:
    def __init__(self, stop: StopSequencer | None = None):
        self.stop = stop if stop is not None else StopSequencer()
        self.seen_permit = False

    def tick(
        self,
        t: float,
        command: ActuatorCmd,
        permit: Permit | None,
        *,
        immediate_cut: bool = False,
    ) -> ActuatorCmd:
        if immediate_cut:
            self.stop.trigger(t, "lift", lift=True)
            return self.stop.command()
        if self.stop.active:
            return self.stop.command()
        if permit is not None and permit.valid_at(t):
            self.seen_permit = True
            speed = command.speed_mps
            # A forward permit does not authorise reverse. The rear envelope is not proven.
            if speed < 0.0:
                speed = 0.0
            speed = min(speed, permit.max_speed)
            blade = bool(command.blade_on and permit.blade_allowed)
            return ActuatorCmd(speed, command.turn_rate_dps, blade)
        if self.seen_permit:
            self.stop.trigger(t, "no_permit")
            return self.stop.command()
        return ActuatorCmd(0.0, 0.0, False)
