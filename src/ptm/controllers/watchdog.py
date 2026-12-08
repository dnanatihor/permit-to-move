"""Stop while any sensor has been silent for 0.5 s, and hold that stop after it returns."""

from __future__ import annotations

from ptm.types import ActuatorCmd

SILENCE_S = 0.5
# Long enough that a 600 ms hiccup is still a stop of more than 1 s once braking is included.
HOLD_S = 1.6


class Watchdog:
    def __init__(self, sensor_ids: list[str]):
        self.last = {sensor_id: 0.0 for sensor_id in sensor_ids}
        self.was_silent = False
        self.holding_until: float | None = None

    def observe(self, t: float, messages) -> None:
        for message in messages:
            if message.sensor_id in self.last:
                self.last[message.sensor_id] = message.t_recv

    def filter(self, t: float, command: ActuatorCmd) -> ActuatorCmd:
        silent = any(t - seen > SILENCE_S for seen in self.last.values())
        if silent:
            self.was_silent = True
            self.holding_until = None
            return ActuatorCmd(0.0, 0.0, False)
        if self.was_silent:
            self.was_silent = False
            self.holding_until = t + HOLD_S
        if self.holding_until is not None and t < self.holding_until:
            return ActuatorCmd(0.0, 0.0, False)
        return command
