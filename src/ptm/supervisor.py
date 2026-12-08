"""50 Hz loop. Sensor evidence in, a permit or a withheld permit out.

Tick order: ingest, health, motion estimate, envelope and proof, pre-action,
permit, handoff, audit. The gate runs in the device model on its own tick.
"""

from __future__ import annotations

import math

from ptm.audit import AuditLog
from ptm.config import DeviceProfile, SensorSuite, SupervisorPolicy
from ptm.handoff import Handoff
from ptm.health import HealthMonitor
from ptm.permit import Permit, PermitIssuer
from ptm.preaction import Preaction
from ptm.proof import Prover
from ptm.sim.world import World
from ptm.types import Command, Event, Pose, SensorMsg

TILT_CUT_DEG = 20.0


class Supervisor:
    def __init__(
        self,
        device: DeviceProfile,
        sensors: SensorSuite,
        policy: SupervisorPolicy,
        world: World,
        start_pose: Pose,
        *,
        derate: bool = True,
        audit: AuditLog | None = None,
    ):
        self.device = device
        self.sensors = sensors
        self.policy = policy
        self.world = world
        self.derate = derate
        self.audit = audit if audit is not None else AuditLog()
        self.health = HealthMonitor(sensors, policy.health, max_speed_mps=device.max_speed_mps)
        self.prover = Prover(device, sensors, policy, world)
        self.permits = PermitIssuer(policy.permit_ttl_s)
        self.handoff = Handoff(policy.handoff)
        camera = next((sensor.id for sensor in sensors.sensors if sensor.kind == "person_detector"), None)
        self.preaction = Preaction(
            policy.preaction,
            list(policy.no_go_zones),
            [sensor.id for sensor in sensors.sensors],
            camera,
        )
        self.pose = start_pose
        self.speed = 0.0
        self.turn_rate = 0.0
        self._last_t: float | None = None
        self.task_active = False
        self.immediate_cut = False
        self.release_stop = False
        self.last_proof = None
        self.last_events: list[Event] = []
        self._issued_once = False
        self._last_max = device.max_speed_mps
        self.hold_until_resume = False
        self._blocked_since = None

    def __call__(self, t: float, messages: list[SensorMsg], commands: list[Command]) -> dict:
        return self.tick(t, messages, commands)

    def tick(self, t: float, messages: list[SensorMsg], commands: list[Command]) -> dict:
        events: list[Event] = []
        events.extend(self.health.update(t, messages))
        self._estimate(t, messages)
        self.immediate_cut = self._lift_demanded()
        zone = self._active_zone(commands)
        self.preaction.observe(t, self.health, self.pose, zone)
        for command in commands:
            if command.cmd in {"pause", "stop"}:
                self.task_active = False
            result, extra = self._command(t, command, zone)
            events.extend(extra)
            if result is not None and result.ok and command.cmd in {"start_task", "resume"}:
                events.extend(self._accept_motion(t, command.cmd))
        if self.preaction.pending is not None:
            pending = self.preaction.pending
            result, extra = self.preaction.poll(
                t,
                self.health,
                zone,
                handoff_ready=self._handoff_ready(pending),
            )
            events.extend(extra)
            if result is not None and result.ok:
                events.extend(self._accept_motion(t, pending.cmd))
        proof = self.prover.prove(
            self.pose,
            max(self.speed, 0.0),
            self.turn_rate,
            self.health,
            self.world.brake_factor(self.pose.x, self.pose.y),
        )
        self.last_proof = proof
        permit = self._permit(t, proof, events)
        if self.handoff.phase == "STOPPED":
            events.extend(self.handoff.tick(t))
        for event in events:
            self.audit.event(event)
        self.last_events = events
        return self._decision(permit)

    def _command(self, t: float, command: Command, zone):
        if command.cmd not in {"start_task", "resume"}:
            result, events = self.preaction.submit(t, command, self.health, zone, handoff_ready=True)
            return result, events
        result, events = self.preaction.submit(
            t,
            command,
            self.health,
            zone,
            handoff_ready=self._handoff_ready(command),
        )
        return result, events

    def _handoff_ready(self, command: Command) -> bool:
        if command.cmd != "resume":
            return True
        if not self.handoff.active:
            return True
        return self.handoff.can_resume()

    def _accept_motion(self, t: float, cmd: str) -> list[Event]:
        self.task_active = True
        if cmd == "resume" and self.handoff.can_resume():
            self.hold_until_resume = False
            self.release_stop = True
            return self.handoff.mark_resumed(t)
        return []

    def _permit(self, t: float, proof, events: list[Event]) -> Permit | None:
        if self.immediate_cut:
            self._withhold(t, proof, "lift", events)
            return None
        if not self.task_active:
            return None
        if self.hold_until_resume or (self.handoff.active and not self.handoff.can_resume()):
            self._withhold(t, proof, "handoff", events)
            return None
        max_speed = proof.max_safe_speed
        blocked = (not self.derate and max_speed < self.device.max_speed_mps - 1e-6) or max_speed <= 1e-6
        if blocked:
            if self._blocked_since is None:
                self._blocked_since = t
            # A single swept-turn glitch must not latch a handoff. A person or a
            # shed that stays unprovable does.
            if t - self._blocked_since >= 0.5:
                reason = "full_proof" if not self.derate else "envelope"
                self._withhold(t, proof, reason, events)
            return None
        self._blocked_since = None
        if max_speed < self.device.max_speed_mps - 1e-6 and abs(max_speed - self._last_max) > 1e-6:
            events.append(Event(t, "derate", {"max_speed": max_speed}))
        self._last_max = max_speed
        permit = self.permits.issue(t, max_speed, proof.blade_ok and not self.immediate_cut)
        self._issued_once = True
        return permit

    def _withhold(self, t: float, proof, reason: str, events: list[Event]) -> None:
        if not self._issued_once or not self.task_active:
            return
        if self.handoff.phase == "IDLE" and reason != "handoff":
            self.hold_until_resume = True
            events.extend(self.handoff.on_stop(t, reason))
            events.append(
                Event(
                    t,
                    "permit_lapse",
                    {"reason": reason, "uncovered_cells": proof.uncovered_cells},
                )
            )

    def _lift_demanded(self) -> bool:
        if "lift" in self.health.tracks and self.health.value("lift") is True:
            return True
        imu = self.health.value("imu") if "imu" in self.health.tracks else None
        if isinstance(imu, dict) and float(imu.get("tilt_deg", 0.0)) >= TILT_CUT_DEG:
            return True
        return False

    def _estimate(self, t: float, messages: list[SensorMsg]) -> None:
        use_imu = "odom" in self.health.tracks and self.health.state("odom") != "HEALTHY"
        chosen = None
        for message in messages:
            if use_imu and message.sensor_id == "imu":
                chosen = message.value
            elif not use_imu and message.sensor_id == "odom":
                chosen = message.value
        if not isinstance(chosen, dict) or "ds_m" not in chosen:
            self._last_t = t
            return
        ds = float(chosen["ds_m"])
        dheading = float(chosen.get("dheading_deg", 0.0))
        if self._last_t is not None and t > self._last_t:
            self.speed = ds / (t - self._last_t)
            self.turn_rate = dheading / (t - self._last_t)
        heading = math.radians(self.pose.heading_deg)
        self.pose = Pose(
            self.pose.x + ds * math.cos(heading),
            self.pose.y + ds * math.sin(heading),
            (self.pose.heading_deg + dheading) % 360.0,
        )
        self._last_t = t

    def _active_zone(self, commands: list[Command]):
        for command in commands:
            zone = command.args.get("zone") if command.args else None
            if isinstance(zone, list) and len(zone) >= 3:
                return [(float(point[0]), float(point[1])) for point in zone]
            if zone == "lawn" or zone is None:
                return list(self.world.lawn)
        if self.preaction.pending is not None:
            return list(self.world.lawn)
        return list(self.world.lawn)

    def _decision(self, permit: Permit | None) -> dict:
        return {
            "permit_id": None if permit is None else permit.id,
            "max_speed": 0.0 if permit is None else permit.max_speed,
            "blade_allowed": False if permit is None else permit.blade_allowed,
            "health": self.health.states(),
            "handoff": self.handoff.phase,
            "immediate_cut": self.immediate_cut,
            "task_active": self.task_active,
        }

