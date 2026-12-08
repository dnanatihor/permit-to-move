"""Cells clear only with enough healthy sources. Occlusion and the low band are special."""

from __future__ import annotations

from pathlib import Path

from ptm.config import Obstacle, WorldSpec, load_device, load_sensors, load_supervisor
from ptm.health import HealthMonitor
from ptm.proof import Prover
from ptm.sim.world import World
from ptm.types import Pose, SensorMsg

ROOT = Path(__file__).resolve().parents[1]


def _stack(world: World | None = None):
    device = load_device(ROOT / "config" / "devices" / "mower.yaml")
    sensors = load_sensors(ROOT / "config" / "sensors" / "mower.yaml")
    policy = load_supervisor(ROOT / "config" / "supervisor.yaml")
    if world is None:
        world = World(WorldSpec(lawn=[(0, 0), (20, 0), (20, 12), (0, 12)]))
    return device, sensors, policy, world


def _msg(sensor_id: str, value, frame_hash: str | None = None, t_sent: float = 0.0) -> SensorMsg:
    return SensorMsg(sensor_id, 0, t_sent, 0.0, value, frame_hash)


def _health(sensors, *, ranges: dict | None = None, detections=None, fail: str | None = None) -> HealthMonitor:
    policy = load_supervisor(ROOT / "config" / "supervisor.yaml").health
    mon = HealthMonitor(sensors, policy, max_speed_mps=0.5)
    ranges = ranges or {}
    detection_value = {"detections": detections or []}
    messages = []
    for sensor in sensors.sensors:
        if sensor.kind == "range":
            messages.append(_msg(sensor.id, ranges.get(sensor.id, sensor.range_m)))
        elif sensor.kind == "person_detector":
            messages.append(_msg(sensor.id, detection_value, frame_hash="frame-0"))
        elif sensor.kind == "bump":
            messages.append(_msg(sensor.id, False))
        elif sensor.kind == "lift":
            messages.append(_msg(sensor.id, False))
        elif sensor.kind == "odometry":
            messages.append(_msg(sensor.id, {"ds_m": 0.0, "dheading_deg": 0.0}))
        elif sensor.kind == "imu":
            messages.append(_msg(sensor.id, {"ds_m": 0.0, "dheading_deg": 0.0, "accel_mps2": 0.0, "tilt_deg": 0.0}))
    mon.update(0.0, messages)
    if fail is not None:
        mon.update(0.0, [_msg(fail, 1.0, t_sent=-1.0)])
    return mon


def test_open_envelope_is_fully_proven_and_one_source_derates():
    device, sensors, policy, world = _stack()
    prover = Prover(device, sensors, policy, world)
    pose = Pose(0.0, 0.0, 0.0)
    health = _health(sensors)
    proof = prover.prove(pose, 0.5, 0.0, health)
    assert proof.full
    assert proof.max_safe_speed == 0.5
    assert proof.uncovered_cells == 0
    assert proof.blade_ok
    assert "camera_front" in proof.sources_used
    assert "sonar_left" in proof.sources_used

    blind = _health(sensors, fail="sonar_left")
    derated = prover.prove(pose, 0.5, 0.0, blind)
    assert derated.full is False
    assert derated.max_safe_speed == policy.coverage.one_source_max_speed_mps

    dark = _health(sensors, fail="camera_front")
    dark.update(0.0, [_msg("sonar_left", 1.0, t_sent=-1.0)])
    dark.update(0.0, [_msg("sonar_right", 1.0, t_sent=-1.0)])
    stopped = prover.prove(pose, 0.5, 0.0, dark)
    assert stopped.max_safe_speed == 0.0
    assert stopped.blade_ok is False


def test_occluded_cells_are_never_clear():
    shed = Obstacle(
        shape="rect",
        height_m=2.0,
        name="shed",
        polygon=[(0.8, -0.4), (1.1, -0.4), (1.1, 0.4), (0.8, 0.4)],
    )
    world = World(WorldSpec(lawn=[(0, 0), (10, 0), (10, 10), (0, 10)], obstacles=[shed]))
    device, sensors, policy, _empty = _stack()
    prover = Prover(device, sensors, policy, world)
    pose = Pose(0.0, 0.0, 0.0)
    health = _health(sensors)
    behind = prover.clearing_sources(pose, 1.4, 0.0, health)
    assert behind == []
    ahead = prover.clearing_sources(pose, 0.4, 0.0, health)
    assert len(ahead) >= 2


def test_low_cells_are_covered_by_the_camera_only():
    device, sensors, policy, world = _stack()
    prover = Prover(device, sensors, policy, world)
    pose = Pose(0.0, 0.0, 0.0)
    health = _health(sensors)
    low = prover.clearing_sources(pose, 0.5, 0.0, health, height_m=0.10)
    assert low == ["camera_front"]
    standing = prover.clearing_sources(pose, 0.5, 0.0, health, height_m=0.5)
    assert "sonar_left" in standing
    assert "camera_front" in standing


def test_a_detected_person_occupies_their_cells_and_drops_the_blade():
    device, sensors, policy, world = _stack()
    prover = Prover(device, sensors, policy, world)
    pose = Pose(0.0, 0.0, 0.0)
    person = [{"label": "child", "distance_m": 1.0, "bearing_deg": 0.0, "height_m": 1.1, "confidence": 0.9}]
    health = _health(sensors, detections=person)
    occupied = prover.clearing_sources(pose, 1.0, 0.0, health)
    assert "camera_front" not in occupied
    near = prover.clearing_sources(pose, 0.4, 0.0, health)
    assert "camera_front" in near
    proof = prover.prove(pose, 0.2, 0.0, health)
    assert proof.blade_ok is False
