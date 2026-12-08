"""Checks every start and resume before anything moves."""

from __future__ import annotations

import math
from dataclasses import dataclass

from ptm.config import PreactionPolicy
from ptm.geometry import Point, point_in_polygon
from ptm.health import HEALTHY
from ptm.types import Command, Event, Pose

PointList = list[Point]


@dataclass(frozen=True)
class CheckResult:
    ok: bool
    pending: bool
    reason: str


class Preaction:
    def __init__(self, policy: PreactionPolicy, no_go_zones: list[PointList], sensor_ids: list[str], camera_id: str | None):
        self.policy = policy
        self.no_go_zones = no_go_zones
        self.sensor_ids = sensor_ids
        self.camera_id = camera_id
        self.zone_clear_since: float | None = None
        self.last_person: tuple[float, str] | None = None
        self.pending: Command | None = None
        self.accepted = False

    def observe(self, t: float, health, pose: Pose, zone: PointList | None) -> None:
        """Update the zone watch from the latest camera sample. An unusable camera is not clear."""
        if self.camera_id is None or not health.usable(self.camera_id):
            self.zone_clear_since = None
            return
        value = health.value(self.camera_id)
        label = _person_in_zone(pose, value, zone)
        if label is not None:
            self.last_person = (t, label)
            self.zone_clear_since = None
            return
        if self.zone_clear_since is None:
            self.zone_clear_since = t

    def evaluate(self, t: float, command: Command, health, zone: PointList | None, *, handoff_ready: bool = True) -> CheckResult:
        verb = "resuming" if command.cmd == "resume" else "starting"
        if command.source == "cloud" and self.policy.remote_require_signed and not command.signed:
            return CheckResult(False, False, f"Not {verb}: the cloud command is not signed.")
        if command.cmd == "resume" and not handoff_ready:
            return CheckResult(False, False, "Not resuming: waiting for a person to acknowledge.")
        failed = [sensor_id for sensor_id in self.sensor_ids if health.state(sensor_id) == "FAILED"]
        if failed:
            return CheckResult(False, False, f"Not {verb}: self-test failed.")
        if self.last_person is not None:
            seen_t, label = self.last_person
            age = t - seen_t
            if age <= self.policy.person_recently_seen_s:
                seconds = int(round(age))
                return CheckResult(
                    False,
                    False,
                    f"Not {verb}: a {label} was seen on the lawn {seconds} s ago.",
                )
        unhealthy = [sensor_id for sensor_id in self.sensor_ids if health.state(sensor_id) != HEALTHY]
        if unhealthy:
            name = unhealthy[0].replace("_", " ")
            return CheckResult(False, False, f"Not {verb}: the {name} sensor is not healthy.")
        if zone is not None and _zone_hits_no_go(zone, self.no_go_zones):
            return CheckResult(False, False, f"Not {verb}: the target is inside a no-go zone.")
        watched = 0.0 if self.zone_clear_since is None else t - self.zone_clear_since
        if watched + 1e-9 < self.policy.zone_watch_s:
            return CheckResult(
                False,
                True,
                f"Not {verb}: the start zone has not been clear for {self.policy.zone_watch_s:.0f} s.",
            )
        return CheckResult(True, False, "")

    def submit(
        self,
        t: float,
        command: Command,
        health,
        zone: PointList | None,
        *,
        handoff_ready: bool = True,
    ) -> tuple[CheckResult, list[Event]]:
        if command.cmd not in {"start_task", "resume"}:
            self.accepted = command.cmd in {"pause", "stop", "go_home"}
            return CheckResult(True, False, ""), []
        result = self.evaluate(t, command, health, zone, handoff_ready=handoff_ready)
        events: list[Event] = []
        if result.ok:
            self.pending = None
            self.accepted = True
            return result, events
        if result.pending:
            self.pending = command
            self.accepted = False
            return result, events
        self.pending = None
        self.accepted = False
        events.append(
            Event(t, "command_refused", {"source": command.source, "cmd": command.cmd, "reason": result.reason})
        )
        events.append(Event(t, "handoff_alert", {"channel": "local_beep_and_light", "cause": "command_refused"}))
        return result, events

    def poll(self, t: float, health, zone: PointList | None, *, handoff_ready: bool = True) -> tuple[CheckResult | None, list[Event]]:
        if self.pending is None:
            return None, []
        return self.submit(t, self.pending, health, zone, handoff_ready=handoff_ready)


PERSON_LABELS = {"adult", "child", "toddler", "lying_person", "person"}


def _person_in_zone(pose: Pose, value, zone: PointList | None) -> str | None:
    if not isinstance(value, dict):
        return None
    for detection in value.get("detections", []):
        label = str(detection.get("label", "person"))
        if label not in PERSON_LABELS:
            continue
        distance = float(detection.get("distance_m", 0.0))
        bearing = math.radians(pose.heading_deg + float(detection.get("bearing_deg", 0.0)))
        px = pose.x + distance * math.cos(bearing)
        py = pose.y + distance * math.sin(bearing)
        if zone is None or point_in_polygon(px, py, zone):
            return label
    return None


def _zone_hits_no_go(zone: PointList, no_go: list[PointList]) -> bool:
    for blocked in no_go:
        for x, y in zone:
            if point_in_polygon(x, y, blocked):
                return True
        for x, y in blocked:
            if point_in_polygon(x, y, zone):
                return True
    return False
