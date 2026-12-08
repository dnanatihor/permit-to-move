"""Every shipped config and scenario loads; unknown keys and bad modes raise."""

from __future__ import annotations

from pathlib import Path

import pytest
import yaml
from ptm.config import (
    ACTOR_KINDS,
    FAULT_MODES,
    ConfigError,
    load_device,
    load_scenario,
    load_sensors,
    load_shipped_scenario,
    load_supervisor,
)

ROOT = Path(__file__).resolve().parents[1]


def test_shipped_devices_sensors_and_supervisor_load():
    devices = sorted(path.name for path in (ROOT / "config" / "devices").glob("*.yaml"))
    sensors = sorted(path.name for path in (ROOT / "config" / "sensors").glob("*.yaml"))
    assert devices == ["mower.yaml", "vacuum.yaml"]
    assert sensors == ["mower.yaml", "vacuum.yaml"]
    mower = load_device(ROOT / "config" / "devices" / "mower.yaml")
    vacuum = load_device(ROOT / "config" / "devices" / "vacuum.yaml")
    assert mower.max_speed_mps == 0.5
    assert mower.brake_decel_mps2 == 1.0
    assert mower.actuators["blade"].stop_time_s == 2.0
    assert vacuum.max_speed_mps == 0.3
    assert vacuum.brake_decel_mps2 == 1.5
    assert vacuum.actuators["side_brush"].stop_time_s == 0.5
    mower_sensors = load_sensors(ROOT / "config" / "sensors" / "mower.yaml")
    vacuum_sensors = load_sensors(ROOT / "config" / "sensors" / "vacuum.yaml")
    assert {sensor.id for sensor in mower_sensors.sensors} >= {
        "bump_front",
        "sonar_left",
        "sonar_right",
        "camera_front",
        "lift",
        "odom",
        "imu",
    }
    assert any(sensor.kind == "person_detector" for sensor in vacuum_sensors.sensors)
    policy = load_supervisor(ROOT / "config" / "supervisor.yaml")
    assert policy.tick_hz == 50
    assert policy.permit_ttl_s == 0.2
    assert policy.coverage.sources_for_full_speed == 2
    assert policy.health.motion_sources == ["odom", "imu"]
    assert [step.channel for step in policy.handoff.ladder] == [
        "local_beep_and_light",
        "app_push",
        "second_contact",
    ]


def test_every_scenario_file_loads_and_validates():
    paths = sorted((ROOT / "scenarios").rglob("*.yaml"))
    assert paths, "expected at least the H03 scenario"
    for path in paths:
        scenario = load_shipped_scenario(path)
        assert scenario.id
        assert scenario.device in {"mower", "vacuum"}
        for actor in scenario.actors:
            assert actor.kind in ACTOR_KINDS
        for fault in scenario.faults:
            assert fault.mode in FAULT_MODES


def test_h03_matches_the_spec_example():
    scenario = load_shipped_scenario(ROOT / "scenarios" / "hazards" / "H03_stuck_bump.yaml")
    assert scenario.id == "H03"
    assert scenario.seed == 2026
    assert scenario.faults[0].mode == "stuck_at"
    assert scenario.faults[0].value is False
    assert scenario.actors[0].kind == "child"
    assert scenario.human is not None
    assert scenario.human.ack_delay_s == 8.0
    assert scenario.expect["permit"]["harm"] is False


def test_unknown_keys_raise(tmp_path: Path):
    device = {
        "version": 1,
        "name": "mower",
        "footprint": {"shape": "rect", "length_m": 0.6, "width_m": 0.45},
        "max_speed_mps": 0.5,
        "brake_decel_mps2": 1.0,
        "control_latency_s": 0.04,
        "actuators": {"wheels": {}},
        "surprise": 1,
    }
    path = tmp_path / "device.yaml"
    path.write_text(yaml.safe_dump(device), encoding="utf-8")
    with pytest.raises(ConfigError, match="unknown keys"):
        load_device(path)

    sensor = {
        "version": 1,
        "sensors": [
            {
                "id": "bump_front",
                "kind": "bump",
                "rate_hz": 50,
                "sector_deg": [-60, 60],
                "max_age_s": 0.1,
                "release_within_s": 0.5,
                "extra": True,
            }
        ],
    }
    path = tmp_path / "sensors.yaml"
    path.write_text(yaml.safe_dump(sensor), encoding="utf-8")
    with pytest.raises(ConfigError, match="unknown keys"):
        load_sensors(path)

    policy_path = ROOT / "config" / "supervisor.yaml"
    policy = yaml.safe_load(policy_path.read_text(encoding="utf-8"))
    policy["invented"] = True
    path = tmp_path / "supervisor.yaml"
    path.write_text(yaml.safe_dump(policy), encoding="utf-8")
    with pytest.raises(ConfigError, match="unknown keys"):
        load_supervisor(path)


def test_fault_modes_and_actor_kinds_are_rejected(tmp_path: Path):
    scenario = {
        "id": "X",
        "title": "bad",
        "device": "mower",
        "seed": 1,
        "duration_s": 5,
        "world": {"lawn": [[0, 0], [5, 0], [5, 5]]},
        "start_pose": {"x": 1, "y": 1, "heading_deg": 0},
        "actors": [{"id": "a", "kind": "dragon", "path": [{"t": 0, "at": [1, 1]}]}],
    }
    path = tmp_path / "bad_actor.yaml"
    path.write_text(yaml.safe_dump(scenario), encoding="utf-8")
    with pytest.raises(ConfigError, match="actor kind"):
        load_scenario(path, devices_dir=ROOT / "config" / "devices")

    scenario["actors"] = [{"id": "a", "kind": "adult", "path": [{"t": 0, "at": [1, 1]}]}]
    scenario["faults"] = [{"t": 1, "sensor": "sonar_left", "mode": "haunted"}]
    path.write_text(yaml.safe_dump(scenario), encoding="utf-8")
    with pytest.raises(ConfigError, match="fault mode"):
        load_scenario(path, devices_dir=ROOT / "config" / "devices")


def test_slope_zones_and_required_fault_fields(tmp_path: Path):
    scenario = {
        "id": "H13",
        "title": "slope",
        "device": "mower",
        "seed": 3,
        "duration_s": 10,
        "world": {
            "lawn": [[0, 0], [10, 0], [10, 8], [0, 8]],
            "slope_zones": [
                {
                    "polygon": [[2, 2], [6, 2], [6, 6], [2, 6]],
                    "brake_factor": 0.5,
                }
            ],
        },
        "start_pose": {"x": 1, "y": 1, "heading_deg": 0},
        "faults": [
            {"t": 0.0, "sensor": "sonar_left", "mode": "stale", "delay_s": 0.8},
            {"t": 0.0, "sensor": "camera_front", "mode": "detector_miss", "actor": "adult"},
            {"t": 0.0, "sensor": "camera_front", "mode": "clock_skew", "offset_s": -0.3},
            {"t": 0.0, "sensor": "bump_front", "mode": "stuck_at", "value": False},
        ],
        "human": {"notices": ["local_beep_and_light"], "ack_delay_s": None},
    }
    path = tmp_path / "slope.yaml"
    path.write_text(yaml.safe_dump(scenario), encoding="utf-8")
    loaded = load_scenario(path, devices_dir=ROOT / "config" / "devices")
    assert loaded.world.slope_zones[0].brake_factor == 0.5
    assert len(loaded.world.slope_zones[0].polygon) == 4
    assert loaded.human is not None
    assert loaded.human.ack_delay_s is None

    scenario["world"]["slope_zones"][0]["grade"] = 5
    path.write_text(yaml.safe_dump(scenario), encoding="utf-8")
    with pytest.raises(ConfigError, match="unknown keys"):
        load_scenario(path, devices_dir=ROOT / "config" / "devices")

    scenario["world"]["slope_zones"] = [
        {"polygon": [[0, 0], [1, 0], [1, 1]], "brake_factor": 0.5}
    ]
    scenario["faults"] = [{"t": 0.0, "sensor": "sonar_left", "mode": "stale"}]
    path.write_text(yaml.safe_dump(scenario), encoding="utf-8")
    with pytest.raises(ConfigError, match="delay_s"):
        load_scenario(path, devices_dir=ROOT / "config" / "devices")


def test_unknown_device_and_bad_sensor_kind(tmp_path: Path):
    scenario = {
        "id": "Z",
        "title": "no device",
        "device": "helicopter",
        "seed": 1,
        "duration_s": 1,
        "world": {"lawn": [[0, 0], [1, 0], [1, 1]]},
        "start_pose": {"x": 0, "y": 0, "heading_deg": 0},
    }
    path = tmp_path / "s.yaml"
    path.write_text(yaml.safe_dump(scenario), encoding="utf-8")
    with pytest.raises(ConfigError, match="unknown device"):
        load_scenario(path, devices_dir=ROOT / "config" / "devices")

    sensors = {"version": 1, "sensors": [{"id": "x", "kind": "lidar", "rate_hz": 10}]}
    path = tmp_path / "sensors.yaml"
    path.write_text(yaml.safe_dump(sensors), encoding="utf-8")
    with pytest.raises(ConfigError, match="sensor kind"):
        load_sensors(path)
