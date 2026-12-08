"""Ladder timing, no timeout resume, and a refused unsigned cloud resume."""

from __future__ import annotations

from pathlib import Path

from ptm.config import load_sensors, load_supervisor
from ptm.handoff import RESUMABLE, STOPPED, Handoff
from ptm.health import FAILED, HealthMonitor
from ptm.preaction import Preaction
from ptm.types import Command, Pose, SensorMsg

ROOT = Path(__file__).resolve().parents[1]
LAWN = [(0.0, 0.0), (20.0, 0.0), (20.0, 12.0), (0.0, 12.0)]


def _policy():
    return load_supervisor(ROOT / "config" / "supervisor.yaml")


def _channels(events) -> list[str]:
    return [event.data["channel"] for event in events if event.kind == "handoff_alert"]


def test_ladder_timing_and_no_resume_on_timeout():
    handoff = Handoff(_policy().handoff)
    opened = handoff.on_stop(10.0, "envelope")
    assert handoff.phase == STOPPED
    assert _channels(opened) == ["local_beep_and_light"]
    assert _channels(handoff.tick(14.9)) == []
    assert _channels(handoff.tick(15.0)) == ["app_push"]
    assert _channels(handoff.tick(25.0)) == ["second_contact"]
    assert _channels(handoff.tick(100.0)) == []
    assert handoff.can_resume() is False
    assert handoff.phase == STOPPED


def test_resume_requires_acknowledgement_and_a_passing_self_test():
    sensors = load_sensors(ROOT / "config" / "sensors" / "mower.yaml")
    policy = _policy().health
    broken = HealthMonitor(sensors, policy)
    broken.update(1.0, [SensorMsg("sonar_left", 0, 0.0, 1.0, 1.0)])
    assert broken.state("sonar_left") == FAILED
    handoff = Handoff(_policy().handoff)
    handoff.on_stop(1.0, "envelope")
    failed = handoff.acknowledge(2.0, broken)
    assert any(event.kind == "self_test" and event.data["passed"] is False for event in failed)
    assert handoff.can_resume() is False

    healthy = HealthMonitor(sensors, policy)
    handoff = Handoff(_policy().handoff)
    handoff.on_stop(0.0, "envelope")
    passed = handoff.acknowledge(1.0, healthy)
    assert any(event.kind == "self_test" and event.data["passed"] is True for event in passed)
    assert handoff.phase == RESUMABLE
    assert handoff.can_resume()


def test_unsigned_cloud_resume_is_refused_in_plain_language():
    policy = _policy()
    pre = Preaction(policy.preaction, [], ["camera_front"], "camera_front")

    class Healthy:
        def state(self, _sensor_id: str) -> str:
            return "HEALTHY"

        def usable(self, _sensor_id: str) -> bool:
            return True

        def value(self, _sensor_id: str):
            return {"detections": []}

    health = Healthy()
    pre.observe(0.0, health, Pose(0.0, 0.0, 0.0), LAWN)
    pre.zone_clear_since = 0.0
    unsigned = Command("cloud", "resume", {}, signed=False, t=5.0)
    result, events = pre.submit(5.0, unsigned, health, LAWN, handoff_ready=True)
    assert result.ok is False
    assert result.reason == "Not resuming: the cloud command is not signed."
    assert any(event.kind == "command_refused" for event in events)

    signed = Command("cloud", "resume", {}, signed=True, t=5.0)
    allowed, _events = pre.submit(5.0, signed, health, LAWN, handoff_ready=False)
    assert allowed.ok is False
    assert allowed.reason == "Not resuming: waiting for a person to acknowledge."

    ready, ready_events = pre.submit(5.0, signed, health, LAWN, handoff_ready=True)
    assert ready.ok is True
    assert ready.reason == ""
    assert ready_events == []
