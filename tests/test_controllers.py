"""The nominal controller runs under each safety configuration."""

from __future__ import annotations

from pathlib import Path

from ptm.config import (
    CommandSpec,
    PoseSpec,
    Scenario,
    WorldSpec,
    load_device,
    load_sensors,
    load_supervisor,
)
from ptm.sim.runner import run_configured

ROOT = Path(__file__).resolve().parents[1]


def _scenario() -> Scenario:
    return Scenario(
        id="C",
        title="controller smoke",
        device="mower",
        seed=1,
        duration_s=4.0,
        world=WorldSpec(lawn=[(0, 0), (12, 0), (12, 8), (0, 8)]),
        start_pose=PoseSpec(1.0, 1.0, 0.0),
        commands=[CommandSpec(t=0.0, source="schedule", cmd="start_task", zone="lawn")],
    )


def _speed_at(records, t: float) -> float:
    ticks = [record for record in records if record["type"] == "tick" and abs(record["t"] - t) < 1e-9]
    return ticks[0]["device"]["speed_mps"]


def test_reactive_starts_immediately_and_permit_waits_for_the_zone_watch():
    device = load_device(ROOT / "config" / "devices" / "mower.yaml")
    sensors = load_sensors(ROOT / "config" / "sensors" / "mower.yaml")
    policy = load_supervisor(ROOT / "config" / "supervisor.yaml")
    scenario = _scenario()
    reactive = run_configured(scenario, device, sensors, policy, "reactive")
    permit = run_configured(scenario, device, sensors, policy, "permit")
    assert _speed_at(reactive, 1.0) > 0.05
    assert _speed_at(permit, 1.0) == 0.0
    assert _speed_at(permit, 3.5) > 0.05
    assert all(record["ground_truth"]["contact"] is False for record in permit if record["type"] == "tick")
