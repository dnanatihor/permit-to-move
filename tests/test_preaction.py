"""Each start condition can refuse, and a clear lawn can accept. Reasons are plain text."""

from __future__ import annotations

from pathlib import Path

from ptm.config import load_supervisor
from ptm.preaction import Preaction
from ptm.types import Command, Pose

ROOT = Path(__file__).resolve().parents[1]
LAWN = [(0.0, 0.0), (20.0, 0.0), (20.0, 12.0), (0.0, 12.0)]
POSE = Pose(0.0, 0.0, 0.0)
SENSORS = ["bump_front", "sonar_left", "camera_front"]


class Health:
    def __init__(self, states: dict[str, str] | None = None, detections: list | None = None, usable: bool = True):
        self.states = states or {}
        self.detections = [] if detections is None else detections
        self._usable = usable

    def state(self, sensor_id: str) -> str:
        return self.states.get(sensor_id, "HEALTHY")

    def usable(self, sensor_id: str) -> bool:
        return self._usable and self.state(sensor_id) == "HEALTHY"

    def value(self, sensor_id: str):
        if sensor_id == "camera_front":
            return {"detections": self.detections}
        return 1.0


def _pre(no_go=None) -> Preaction:
    policy = load_supervisor(ROOT / "config" / "supervisor.yaml").preaction
    return Preaction(policy, no_go or [], SENSORS, "camera_front")


def _start(source: str = "schedule", signed: bool = False, cmd: str = "start_task") -> Command:
    return Command(source, cmd, {"zone": "lawn"}, signed=signed)


def _plain(reason: str) -> None:
    assert reason.startswith("Not ")
    assert " " in reason
    assert reason.endswith(".")


def test_failed_sensor_and_suspect_sensor_refuse_with_plain_reasons():
    failed = _pre()
    failed.observe(0.0, Health(), POSE, LAWN)
    failed.zone_clear_since = -10.0
    result, events = failed.submit(3.0, _start(), Health({"sonar_left": "FAILED"}), LAWN)
    assert result.ok is False
    assert result.reason == "Not starting: self-test failed."
    _plain(result.reason)
    assert events[0].kind == "command_refused"

    suspect = _pre()
    suspect.observe(0.0, Health(), POSE, LAWN)
    suspect.zone_clear_since = -10.0
    result, _events = suspect.submit(3.0, _start(), Health({"camera_front": "SUSPECT"}), LAWN)
    assert result.reason == "Not starting: the camera front sensor is not healthy."
    _plain(result.reason)


def test_zone_watch_waits_then_accepts_and_a_recent_person_refuses():
    waiting = _pre()
    health = Health()
    waiting.observe(0.0, health, POSE, LAWN)
    early, _events = waiting.submit(0.0, _start(), health, LAWN)
    assert early.ok is False
    assert early.pending is True
    assert early.reason == "Not starting: the start zone has not been clear for 3 s."
    _plain(early.reason)
    later, _events = waiting.poll(3.0, health, LAWN)
    assert later is not None
    assert later.ok is True
    assert later.reason == ""

    seen = _pre()
    child = Health(detections=[{"label": "child", "distance_m": 2.0, "bearing_deg": 0.0, "confidence": 0.9}])
    seen.observe(0.0, child, POSE, LAWN)
    seen.observe(1.0, Health(), POSE, LAWN)
    refused = seen.evaluate(20.0, _start(), Health(), LAWN)
    assert refused.ok is False
    assert refused.reason == "Not starting: a child was seen on the lawn 20 s ago."
    _plain(refused.reason)

    seen.zone_clear_since = 1.0
    allowed = seen.evaluate(62.0, _start(), Health(), LAWN)
    assert allowed.ok is True


def test_no_go_zone_refuses_and_a_signed_clear_start_is_accepted():
    blocked = [(0.0, 0.0), (5.0, 0.0), (5.0, 5.0), (0.0, 5.0)]
    pre = _pre(no_go=[blocked])
    health = Health()
    pre.observe(0.0, health, POSE, LAWN)
    pre.zone_clear_since = 0.0
    refused = pre.evaluate(5.0, _start(), health, blocked)
    assert refused.reason == "Not starting: the target is inside a no-go zone."
    _plain(refused.reason)

    clear = _pre()
    clear.observe(0.0, health, POSE, LAWN)
    clear.zone_clear_since = 0.0
    cloud = Command("cloud", "start_task", {"zone": "lawn"}, signed=False)
    unsigned = clear.evaluate(5.0, cloud, health, LAWN)
    assert unsigned.reason == "Not starting: the cloud command is not signed."
    signed = clear.evaluate(5.0, Command("cloud", "start_task", {"zone": "lawn"}, signed=True), health, LAWN)
    assert signed.ok is True
    assert signed.reason == ""
