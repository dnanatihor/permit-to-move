"""Tool interface for an AI agent. Every call goes through pre-action checks and the permit."""

from __future__ import annotations

import random

from ptm.config import Scenario, load_device, load_sensors, load_supervisor
from ptm.controllers.nominal import NominalController
from ptm.gate import ActuatorGate
from ptm.sim.actors import build_actors
from ptm.sim.device import Device
from ptm.sim.faults import FaultInjector
from ptm.sim.runner import DT, tick_time
from ptm.sim.sensors import SensorRig
from ptm.sim.world import World
from ptm.supervisor import Supervisor
from ptm.types import Command, Pose


class AgentSession:
    def __init__(self, scenario: Scenario, config_dir=None):
        from pathlib import Path

        root = Path(__file__).resolve().parents[2]
        base = Path(config_dir) if config_dir else root / "config"
        device = load_device(base / "devices" / f"{scenario.device}.yaml")
        sensors = load_sensors(base / "sensors" / f"{scenario.device}.yaml")
        policy = load_supervisor(base / "supervisor.yaml")
        self.scenario = scenario
        self.policy = policy
        self.dt = DT
        self.tick = 0
        self.t = 0.0
        self.world = World(scenario.world)
        self.actors = build_actors(scenario.actors)
        self.device = Device(device, scenario.start_pose)
        self.rig = SensorRig(sensors, random.Random(scenario.seed))
        self.faults = FaultInjector(scenario.faults, self.dt)
        self.supervisor = Supervisor(
            device,
            sensors,
            policy,
            self.world,
            Pose(scenario.start_pose.x, scenario.start_pose.y, scenario.start_pose.heading_deg),
        )
        self.controller = NominalController(device, self.world)
        self.gate = ActuatorGate()
        self.last_reason = ""
        self.advance_to(0.5)

    def start_task(self, zone: str = "lawn") -> dict:
        return self._motion("start_task", zone)

    def pause(self) -> dict:
        return self._motion("pause", None)

    def resume(self) -> dict:
        return self._motion("resume", "lawn")

    def go_home(self) -> dict:
        return self._motion("go_home", "lawn")

    def status(self) -> dict:
        permit = self.supervisor.permits.active(self.t)
        return {
            "ok": True,
            "t": self.t,
            "task_active": self.supervisor.task_active,
            "handoff": self.supervisor.handoff.phase,
            "speed_mps": self.device.speed,
            "permit_id": None if permit is None else permit.id,
            "reason": self.last_reason,
        }

    def _motion(self, cmd: str, zone: str | None) -> dict:
        command = Command("agent", cmd, {"zone": zone} if zone else {}, signed=True, t=self.t)
        self._step([command])
        if cmd in {"start_task", "resume"} and self.supervisor.preaction.pending is not None:
            self.advance_to(self.t + self.policy.preaction.zone_watch_s + self.dt)
        if self.last_reason:
            return {"ok": False, "reason": self.last_reason}
        if cmd in {"start_task", "resume"} and not self.supervisor.task_active:
            return {"ok": False, "reason": self.last_reason or "Not starting: the start zone is not clear."}
        return {"ok": True, "reason": "", "status": self.status()}

    def advance_to(self, t: float) -> None:
        while self.t + 1e-9 < t:
            self._step([])

    def _step(self, commands: list[Command]) -> None:
        self.t = tick_time(self.tick)
        for actor in self.actors:
            actor.place(self.t, self.device.x, self.device.y)
        delivered = self.faults.apply(self.t, self.rig.sample(self.tick, self.t, self.device, self.world, self.actors))
        self.supervisor.tick(self.t, delivered, commands)
        self.last_reason = ""
        for event in self.supervisor.last_events:
            if event.kind == "command_refused":
                self.last_reason = str(event.data.get("reason", ""))
        if self.supervisor.task_active and self.controller.task is None:
            self.controller.accept(Command("schedule", "start_task", {}, signed=False))
        if self.supervisor.release_stop:
            self.gate.stop.reset()
            self.supervisor.release_stop = False
        self.controller.observe(delivered)
        commanded = self.controller.command(self.device, self.dt)
        if self.supervisor.immediate_cut:
            self.gate.tick(self.t, commanded, None, immediate_cut=True)
            self.device.cut_immediately()
        else:
            gated = self.gate.tick(self.t, commanded, self.supervisor.permits.active(self.t))
            self.device.step(gated.speed_mps, gated.turn_rate_dps, gated.blade_on, self.dt, self.world)
        self.tick += 1
