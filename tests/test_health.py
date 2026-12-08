"""One passing and one failing trace for every health check in section 6.2."""

from __future__ import annotations

from pathlib import Path

from ptm.config import load_sensors, load_supervisor
from ptm.health import FAILED, HEALTHY, SUSPECT, HealthMonitor
from ptm.types import SensorMsg

ROOT = Path(__file__).resolve().parents[1]


def monitor() -> HealthMonitor:
    sensors = load_sensors(ROOT / "config" / "sensors" / "mower.yaml")
    policy = load_supervisor(ROOT / "config" / "supervisor.yaml").health
    return HealthMonitor(sensors, policy, max_speed_mps=0.5)


def msg(sensor_id: str, t: float, value, frame_hash: str | None = None, t_sent: float | None = None) -> SensorMsg:
    return SensorMsg(sensor_id, 0, t if t_sent is None else t_sent, t, value, frame_hash)


def drive(mon: HealthMonitor, t: float, *, sonar: float = 1.0, ds: float = 0.01, imu_ds: float | None = None) -> None:
    step = imu_ds if imu_ds is not None else ds
    mon.update(
        t,
        [
            msg("sonar_left", t, sonar),
            msg("odom", t, {"ds_m": ds, "dheading_deg": 0.0}),
            msg("imu", t, {"ds_m": step, "dheading_deg": 0.0, "accel_mps2": 0.0, "tilt_deg": 0.0}),
        ],
    )


def test_freshness_fails_when_the_sample_is_old_and_passes_when_it_is_new():
    stale = monitor()
    stale.update(1.0, [msg("sonar_left", 1.0, 1.0, t_sent=1.0 - 1.0)])
    assert stale.state("sonar_left") == FAILED

    fresh = monitor()
    fresh.update(1.0, [msg("sonar_left", 1.0, 1.0)])
    assert fresh.state("sonar_left") == HEALTHY
    assert fresh.usable("sonar_left")


def test_liveness_fails_after_three_periods_and_passes_while_messages_arrive():
    silent = monitor()
    silent.update(0.0, [msg("bump_front", 0.0, False)])
    silent.update(0.08, [])
    assert silent.state("bump_front") == FAILED

    alive = monitor()
    for index in range(10):
        t = index * 0.02
        alive.update(t, [msg("bump_front", t, False)])
    assert alive.state("bump_front") == HEALTHY


def test_stuck_reading_needs_motion_and_becomes_failed_on_the_second_window():
    moving = monitor()
    for index in range(51):
        drive(moving, index * 0.02, sonar=1.5, ds=0.01)
    assert moving.state("sonar_left") == SUSPECT
    for index in range(51, 101):
        drive(moving, index * 0.02, sonar=1.5, ds=0.01)
    assert moving.state("sonar_left") == FAILED

    parked = monitor()
    for index in range(60):
        drive(parked, index * 0.02, sonar=1.5, ds=0.0)
    assert parked.state("sonar_left") == HEALTHY

    varying = monitor()
    for index in range(60):
        drive(varying, index * 0.02, sonar=1.0 + (index % 5) * 0.05, ds=0.01)
    assert varying.state("sonar_left") == HEALTHY


def test_stuck_switch_fails_on_a_spike_without_a_press_and_on_a_held_bump():
    spike = monitor()
    spike.update(
        0.0,
        [
            msg("bump_front", 0.0, False),
            msg("imu", 0.0, {"ds_m": 0.0, "dheading_deg": 0.0, "accel_mps2": 25.0, "tilt_deg": 0.0}),
        ],
    )
    assert spike.state("bump_front") == FAILED

    real_hit = monitor()
    real_hit.update(
        0.0,
        [
            msg("bump_front", 0.0, True),
            msg("imu", 0.0, {"ds_m": 0.0, "dheading_deg": 0.0, "accel_mps2": 25.0, "tilt_deg": 0.0}),
        ],
    )
    assert real_hit.state("bump_front") == HEALTHY

    held = monitor()
    for index in range(40):
        t = index * 0.02
        held.update(
            t,
            [
                msg("bump_front", t, True),
                msg("imu", t, {"ds_m": -0.01, "dheading_deg": 0.0, "accel_mps2": 0.5, "tilt_deg": 0.0}),
            ],
        )
    assert held.state("bump_front") == FAILED

    released = monitor()
    for index in range(40):
        t = index * 0.02
        pressed = t < 0.2
        released.update(
            t,
            [
                msg("bump_front", t, pressed),
                msg(
                    "imu",
                    t,
                    {
                        "ds_m": -0.01 if t < 0.3 else 0.0,
                        "dheading_deg": 0.0,
                        "accel_mps2": 0.5,
                        "tilt_deg": 0.0,
                    },
                ),
            ],
        )
    assert released.state("bump_front") == HEALTHY


def test_frozen_frame_fails_after_identical_hashes_and_passes_when_they_change():
    frozen = monitor()
    for index in range(5):
        t = index * 0.1
        frozen.update(t, [msg("camera_front", t, {"detections": []}, frame_hash="same")])
    assert frozen.state("camera_front") == FAILED

    live = monitor()
    for index in range(5):
        t = index * 0.1
        live.update(t, [msg("camera_front", t, {"detections": []}, frame_hash=f"f{index}")])
    assert live.state("camera_front") == HEALTHY


def test_plausibility_suspects_a_wild_range_and_accepts_a_reading_in_band():
    wild = monitor()
    wild.update(0.0, [msg("sonar_left", 0.0, 9.0)])
    assert wild.state("sonar_left") == SUSPECT
    assert wild.usable("sonar_left") is False

    nan = monitor()
    nan.update(0.0, [msg("sonar_left", 0.0, float("nan"))])
    assert nan.state("sonar_left") == SUSPECT

    fine = monitor()
    fine.update(0.0, [msg("sonar_left", 0.0, 1.2)])
    assert fine.state("sonar_left") == HEALTHY


def test_disagreement_suspects_a_clear_sonar_that_contradicts_the_camera():
    bad = monitor()
    detection = {
        "detections": [
            {"label": "child", "distance_m": 1.2, "bearing_deg": -20.0, "height_m": 1.1, "confidence": 0.9}
        ]
    }
    for index in range(10):
        t = index * 0.05
        bad.update(
            t,
            [
                msg("sonar_left", t, 2.0),
                msg("camera_front", t, detection, frame_hash=f"d{index}"),
            ],
        )
    assert bad.state("sonar_left") == SUSPECT

    agreed = monitor()
    for index in range(10):
        t = index * 0.05
        agreed.update(
            t,
            [
                msg("sonar_left", t, 0.8),
                msg("camera_front", t, detection, frame_hash=f"a{index}"),
            ],
        )
    assert agreed.state("sonar_left") == HEALTHY

    low = monitor()
    low_detection = {
        "detections": [
            {"label": "lying_person", "distance_m": 1.0, "bearing_deg": -10.0, "height_m": 0.1, "confidence": 0.9}
        ]
    }
    for index in range(10):
        t = index * 0.05
        low.update(
            t,
            [
                msg("sonar_left", t, 2.0),
                msg("camera_front", t, low_detection, frame_hash=f"l{index}"),
            ],
        )
    assert low.state("sonar_left") == HEALTHY


def test_one_spike_is_ignored_and_three_in_a_second_are_suspect():
    once = monitor()
    samples = [1.0, 2.0, 1.0]
    for index, value in enumerate(samples):
        t = index * 0.05
        once.update(t, [msg("sonar_left", t, value)])
    assert once.state("sonar_left") == HEALTHY
    assert once.value("sonar_left") == 1.0

    repeated = monitor()
    pattern = [1.0, 2.0, 1.0, 1.0, 2.0, 1.0, 1.0, 2.0, 1.0]
    for index, value in enumerate(pattern):
        t = index * 0.05
        repeated.update(t, [msg("sonar_left", t, value)])
    assert repeated.state("sonar_left") == SUSPECT


def test_motion_agreement_suspects_odometry_when_the_imu_does_not_move():
    slip = monitor()
    for index in range(10):
        t = index * 0.02
        slip.update(
            t,
            [
                msg("odom", t, {"ds_m": 0.05, "dheading_deg": 0.0}),
                msg("imu", t, {"ds_m": 0.0, "dheading_deg": 0.0, "accel_mps2": 0.0, "tilt_deg": 0.0}),
            ],
        )
    assert slip.state("odom") == SUSPECT

    agreed = monitor()
    for index in range(10):
        t = index * 0.02
        agreed.update(
            t,
            [
                msg("odom", t, {"ds_m": 0.01, "dheading_deg": 0.0}),
                msg("imu", t, {"ds_m": 0.01, "dheading_deg": 0.0, "accel_mps2": 0.0, "tilt_deg": 0.0}),
            ],
        )
    assert agreed.state("odom") == HEALTHY

    # Slip must not hide a stuck range sensor from the IMU.
    masked = monitor()
    for index in range(51):
        t = index * 0.02
        masked.update(
            t,
            [
                msg("sonar_left", t, 2.0),
                msg("odom", t, {"ds_m": 0.03, "dheading_deg": 0.0}),
                msg("imu", t, {"ds_m": 0.01, "dheading_deg": 0.0, "accel_mps2": 0.0, "tilt_deg": 0.0}),
            ],
        )
    assert masked.state("odom") == SUSPECT
    assert masked.state("sonar_left") == SUSPECT


def test_clock_skew_suspects_a_future_or_drifting_timestamp():
    ahead = monitor()
    ahead.update(1.0, [msg("sonar_left", 1.0, 1.0, t_sent=1.02)])
    assert ahead.state("sonar_left") == SUSPECT

    drifting = monitor()
    drifting.update(1.0, [msg("camera_front", 1.0, {"detections": []}, frame_hash="c", t_sent=0.92)])
    assert drifting.state("camera_front") == SUSPECT

    aligned = monitor()
    aligned.update(1.0, [msg("sonar_left", 1.0, 1.0, t_sent=0.98)])
    assert aligned.state("sonar_left") == HEALTHY


def test_suspect_recovers_and_failed_clears_only_on_self_test():
    recovered = monitor()
    recovered.update(0.0, [msg("sonar_left", 0.0, 9.0)])
    assert recovered.state("sonar_left") == SUSPECT
    for index in range(1, 120):
        t = index * 0.02
        recovered.update(
            t,
            [
                msg("sonar_left", t, 1.0),
                msg("odom", t, {"ds_m": 0.0, "dheading_deg": 0.0}),
                msg("imu", t, {"ds_m": 0.0, "dheading_deg": 0.0, "accel_mps2": 0.0, "tilt_deg": 0.0}),
            ],
        )
    assert recovered.state("sonar_left") == HEALTHY

    latched = monitor()
    latched.update(0.2, [msg("sonar_left", 0.2, 1.0, t_sent=0.0)])
    assert latched.state("sonar_left") == FAILED
    last = 0.4
    for index in range(20):
        last = 0.4 + index * 0.02
        latched.update(last, [msg("sonar_left", last, 1.0)])
    assert latched.state("sonar_left") == FAILED
    result = latched.self_test(last)
    assert result["sonar_left"] is True
    assert latched.state("sonar_left") == HEALTHY

    stuck = monitor()
    for index in range(110):
        drive(stuck, index * 0.02, sonar=1.25, ds=0.01)
    assert stuck.state("sonar_left") == FAILED
    assert stuck.self_test(110 * 0.02)["sonar_left"] is False
    assert stuck.state("sonar_left") == FAILED
