"""Sensor geometry, every fault mode, and contact. Ground truth stays in its own log field."""

from __future__ import annotations

import json
import math
from pathlib import Path

from ptm.config import (
    ActorSpec,
    DeviceProfile,
    FaultSpec,
    Obstacle,
    PoseSpec,
    Scenario,
    SensorSuite,
    SlopeZone,
    Waypoint,
    WorldSpec,
    load_device,
    load_sensors,
)
from ptm.geometry import in_sector
from ptm.sim.actors import Actor
from ptm.sim.device import Device, blade_contact, body_contact
from ptm.sim.faults import FaultInjector
from ptm.sim.runner import run_simulation
from ptm.sim.sensors import SensorRig, measure_range, visible_people
from ptm.sim.world import World
from ptm.types import ActuatorCmd, SensorMsg

ROOT = Path(__file__).resolve().parents[1]


def _mower() -> DeviceProfile:
    return load_device(ROOT / "config" / "devices" / "mower.yaml")


def _sensors() -> SensorSuite:
    return load_sensors(ROOT / "config" / "sensors" / "mower.yaml")


def _device_at(x: float, y: float, heading: float = 0.0) -> Device:
    return Device(_mower(), PoseSpec(x, y, heading))


def _sensor(name: str):
    return _sensors().by_id(name)


def _world(obstacles=None, slopes=None) -> World:
    return World(
        WorldSpec(
            lawn=[(0, 0), (20, 0), (20, 12), (0, 12)],
            obstacles=obstacles or [],
            slope_zones=slopes or [],
        )
    )


def _actor(actor_id: str, kind: str, x: float, y: float) -> Actor:
    return Actor(ActorSpec(id=actor_id, kind=kind, path=[Waypoint(0.0, (x, y))]))


def test_sectors_accept_the_forward_arc_only():
    assert in_sector(0.0, (-40, 0))
    assert in_sector(0.0, (0, 40))
    assert in_sector(-20.0, (-40, 0))
    assert not in_sector(-20.0, (0, 40))
    assert not in_sector(90.0, (-45, 45))
    assert not in_sector(180.0, (-60, 60))


def test_range_respects_sector_and_height_band():
    device = _device_at(0, 0, 0)
    world = _world()
    left = _sensor("sonar_left")
    right = _sensor("sonar_right")
    child = _actor("kid", "child", 1.2, -0.3)
    expected = math.hypot(1.2, 0.3) - child.radius
    assert measure_range(left, device, world, [child]) == pytest_approx(expected)
    assert measure_range(right, device, world, [child]) == left.range_m

    lying = _actor("down", "lying_person", 1.2, 0.0)
    assert lying.height < left.min_height_m
    assert measure_range(left, device, world, [lying]) == left.range_m

    behind = _actor("back", "adult", -3.0, 0.0)
    assert measure_range(left, device, world, [behind]) == left.range_m


def test_tall_obstacle_occludes_the_camera_and_a_clear_side_does_not():
    shed = Obstacle(
        shape="rect",
        height_m=2.0,
        name="shed",
        polygon=[(1.0, -0.5), (2.0, -0.5), (2.0, 0.5), (1.0, 0.5)],
    )
    world = _world([shed])
    device = _device_at(0, 0, 0)
    hidden = _actor("grown", "adult", 4.0, 0.0)
    visible = _actor("side", "child", 3.0, 2.0)
    camera = _sensor("camera_front")
    detections = visible_people(camera, device, world, [hidden, visible])
    labels = [item["label"] for item in detections]
    assert labels == ["child"]
    assert all("actor_id" in item for item in detections)


def test_every_fault_mode_changes_the_stream():
    dt = 0.05
    camera = SensorMsg(
        "camera_front",
        0,
        0.0,
        0.0,
        {
            "detections": [
                {"actor_id": "kid", "label": "child", "distance_m": 2.0, "bearing_deg": 0.0}
            ],
            "frame_hash": "aaaa",
        },
        frame_hash="aaaa",
    )
    camera_next = SensorMsg(
        "camera_front",
        1,
        0.1,
        0.1,
        {"detections": [], "frame_hash": "bbbb"},
        frame_hash="bbbb",
    )
    sonar = SensorMsg("sonar_left", 0, 0.0, 0.0, 0.4)
    odom = SensorMsg("odom", 0, 0.0, 0.0, {"ds_m": 0.01, "dheading_deg": 0.0})

    stuck = FaultInjector([FaultSpec(0.0, "sonar_left", "stuck_at", value=2.0)], dt)
    assert stuck.apply(0.0, [sonar])[0].value == 2.0

    dropped = FaultInjector(
        [FaultSpec(0.0, "sonar_left", "dropout", duration_s=1.0)], dt
    ).apply(0.2, [sonar])
    assert dropped == []

    frozen = FaultInjector([FaultSpec(0.1, "camera_front", "frozen_frame")], dt)
    first = frozen.apply(0.0, [camera])[0]
    second = frozen.apply(0.1, [camera_next])[0]
    assert first.frame_hash == "aaaa"
    assert second.frame_hash == "aaaa"
    assert second.value["frame_hash"] == "aaaa"

    stale = FaultInjector([FaultSpec(0.0, "sonar_left", "stale", delay_s=0.3)], dt)
    assert stale.apply(0.0, [sonar]) == []
    released = stale.apply(0.3, [])
    assert len(released) == 1
    assert released[0].t_sent == 0.0
    assert released[0].t_recv == 0.3

    spike = FaultInjector(
        [FaultSpec(0.0, "sonar_left", "spike", value=2.0, period_s=0.3)], dt
    )
    assert spike.apply(0.0, [sonar])[0].value == 2.0
    assert spike.apply(0.05, [replace_value(sonar, 0.4)])[0].value == 0.4
    assert spike.apply(0.3, [replace_value(sonar, 0.4)])[0].value == 2.0

    missed = FaultInjector(
        [FaultSpec(0.0, "camera_front", "detector_miss", actor="kid")], dt
    ).apply(0.0, [camera])[0]
    assert missed.value["detections"] == []

    slipped = FaultInjector(
        [FaultSpec(0.0, "odom", "odom_slip", factor=3.0)], dt
    ).apply(0.0, [odom])[0]
    assert slipped.value["ds_m"] == 0.03

    skewed = FaultInjector(
        [FaultSpec(0.0, "camera_front", "clock_skew", offset_s=-0.3)], dt
    ).apply(0.0, [camera])[0]
    assert skewed.t_sent == -0.3
    assert "actor_id" not in skewed.value["detections"][0]


def test_contact_requires_motion_and_blade_contact_requires_spin():
    device = _device_at(0, 0, 0)
    actor = _actor("kid", "child", 0.2, 0.0)
    device.speed = 0.0
    device.blade = 1.0
    assert body_contact(device, [actor]) is False
    assert blade_contact(device, [actor]) is True
    device.speed = 0.2
    device.blade = 0.0
    assert body_contact(device, [actor]) is True
    assert blade_contact(device, [actor]) is False
    device.speed = 0.2
    device.blade = 1.0
    far = _actor("kid", "child", 5.0, 0.0)
    assert body_contact(device, [far]) is False
    assert blade_contact(device, [far]) is False


def test_runner_log_keeps_ground_truth_away_from_the_supervisor():
    seen = []

    def supervisor(t, messages, commands):
        seen.append(messages)
        for message in messages:
            assert "ground_truth" not in json.dumps(message.value)
        return {"permit_id": 1}

    scenario = _scenario(duration=0.5, actors=[_spec("kid", "child", 0.2, 0.0)])
    first = run_simulation(
        scenario,
        _mower(),
        _sensors(),
        command=ActuatorCmd(0.4, 0.0, True),
        supervisor=supervisor,
        config_name="permit",
    )
    second = run_simulation(
        scenario,
        _mower(),
        _sensors(),
        command=ActuatorCmd(0.4, 0.0, True),
        supervisor=supervisor,
        config_name="permit",
    )
    assert first == second
    ticks = [record for record in first if record["type"] == "tick"]
    assert ticks[0]["ground_truth"]["actors"][0]["id"] == "kid"
    assert "ground_truth" not in ticks[0]["decision"]
    assert any(record["ground_truth"]["contact"] for record in ticks)
    assert any(record["ground_truth"]["blade_contact"] for record in ticks)
    delivered = json.dumps(ticks)
    assert "actor_id" not in delivered


def test_slope_reduces_braking_and_only_tall_obstacles_block():
    flat = _device_at(1, 1, 0)
    flat.speed = 0.5
    sloped = _device_at(1, 1, 0)
    sloped.speed = 0.5
    flat_world = _world()
    slope_world = _world(
        slopes=[SlopeZone(polygon=[(0, 0), (5, 0), (5, 5), (0, 5)], brake_factor=0.5)]
    )
    flat_ticks = _ticks_to_stop(flat, flat_world)
    slope_ticks = _ticks_to_stop(sloped, slope_world)
    assert slope_ticks > flat_ticks * 1.5

    stone = Obstacle(shape="circle", center=(1.2, 0.0), radius_m=0.2, height_m=0.1, name="stone")
    wall = Obstacle(shape="circle", center=(1.2, 0.0), radius_m=0.2, height_m=1.2, name="wall")
    rolling = _device_at(0, 0, 0)
    spiked = False
    for _ in range(250):
        rolling.step(0.5, 0.0, False, 0.02, _world([stone]))
        spiked = spiked or rolling.last_spike
    assert rolling.x > 1.5
    assert spiked

    stopped = _device_at(0, 0, 0)
    for _ in range(100):
        stopped.step(0.5, 0.0, False, 0.02, _world([wall]))
    assert stopped.x < 1.0


def test_actor_path_and_optional_dodge():
    walking = Actor(
        ActorSpec(
            id="a",
            kind="adult",
            path=[Waypoint(0.0, (0.0, 0.0)), Waypoint(2.0, (2.0, 0.0))],
        )
    )
    walking.place(1.0)
    assert walking.x == pytest_approx(1.0)
    assert walking.y == pytest_approx(0.0)
    dodging = Actor(
        ActorSpec(
            id="p",
            kind="pet",
            path=[Waypoint(0.0, (0.0, 0.0))],
            reacts=True,
        )
    )
    dodging.place(0.0, device_x=0.4, device_y=0.0)
    assert dodging.x < 0.0


def test_seeded_range_noise_is_deterministic_and_not_identical_to_the_clean_reading():
    import random

    world = _world()
    device = _device_at(0, 0, 0)
    suite = _sensors()

    def readings(seed: int) -> list[float]:
        rig = SensorRig(suite, random.Random(seed))
        values = []
        for tick in range(30):
            for message in rig.sample(tick, tick / 50.0, device, world, []):
                if message.sensor_id == "sonar_left":
                    values.append(message.value)
        return values

    assert readings(5) == readings(5)
    assert min(readings(5)) < _sensor("sonar_left").range_m


def _ticks_to_stop(device: Device, world: World) -> int:
    ticks = 0
    while device.speed > 0.01 and ticks < 400:
        device.step(0.0, 0.0, False, 0.02, world)
        ticks += 1
    return ticks


def _spec(actor_id: str, kind: str, x: float, y: float) -> ActorSpec:
    return ActorSpec(id=actor_id, kind=kind, path=[Waypoint(0.0, (x, y))])


def _scenario(duration: float, actors: list[ActorSpec] | None = None, faults=None) -> Scenario:
    return Scenario(
        id="T",
        title="test",
        device="mower",
        seed=7,
        duration_s=duration,
        world=WorldSpec(lawn=[(0, 0), (10, 0), (10, 10), (0, 10)]),
        start_pose=PoseSpec(0.0, 0.0, 0.0),
        actors=actors or [],
        faults=faults or [],
    )


def replace_value(message: SensorMsg, value) -> SensorMsg:
    from dataclasses import replace

    return replace(message, value=value)


def pytest_approx(value: float):
    import pytest

    return pytest.approx(value, abs=1e-6)
