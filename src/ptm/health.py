"""Per-sensor health. SUSPECT evidence is not used. FAILED clears only on self-test."""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from ptm.config import HealthPolicy, SensorSpec, SensorSuite
from ptm.geometry import in_sector
from ptm.types import Event, SensorMsg

HEALTHY = "HEALTHY"
SUSPECT = "SUSPECT"
FAILED = "FAILED"

# An IMU acceleration at or above this is a collision spike. Braking is about 1 m/s².
COLLISION_ACCEL_MPS2 = 10.0
# t_sent more than this far from the supervisor clock is skew, unless freshness already failed it.
CLOCK_SKEW_S = 0.05
# Three spikes inside this window mark the range sensor suspect.
SPIKE_REPEAT = 3
SPIKE_WINDOW_S = 1.0
# A range reading this close to its maximum counts as "clear" for disagreement.
CLEAR_FRACTION = 0.85
# Wheels and the IMU disagree when odometry's extra travel exceeds both of these.
SLIP_EXTRA_M = 0.05
SLIP_RATIO = 1.5
# Fastest catalogue actor. Used only as a physical bound on how fast a range can change.
FASTEST_ACTOR_MPS = 2.0
LIVENESS_PERIODS = 3.0


@dataclass
class _Track:
    sensor: SensorSpec
    state: str = HEALTHY
    history: list[tuple[float, object]] = field(default_factory=list)
    adopted: object = None
    pending_spike: tuple[float, float] | None = None
    spike_times: list[float] = field(default_factory=list)
    stuck_since: float | None = None
    recover_since: float | None = None
    backoff_since: float | None = None
    hashes: list[str] = field(default_factory=list)
    reason: str = ""


class HealthMonitor:
    """HEALTHY, SUSPECT, FAILED. Evidence from SUSPECT or FAILED sensors is not usable."""

    def __init__(
        self,
        sensors: SensorSuite,
        policy: HealthPolicy,
        *,
        max_speed_mps: float = 0.5,
    ):
        self.policy = policy
        self.max_speed_mps = max_speed_mps
        self.tracks = {sensor.id: _Track(sensor) for sensor in sensors.sensors}
        self._slip = False

    def state(self, sensor_id: str) -> str:
        return self.tracks[sensor_id].state

    def states(self) -> dict[str, str]:
        return {sensor_id: track.state for sensor_id, track in self.tracks.items()}

    def usable(self, sensor_id: str) -> bool:
        track = self.tracks[sensor_id]
        return track.state == HEALTHY and track.adopted is not None

    def value(self, sensor_id: str):
        return self.tracks[sensor_id].adopted

    def update(self, t: float, messages: list[SensorMsg]) -> list[Event]:
        for message in messages:
            track = self.tracks.get(message.sensor_id)
            if track is None:
                continue
            self._ingest(track, t, message)
        self._slip = self._motion_disagrees(t)
        events: list[Event] = []
        for sensor_id in self.tracks:
            events.extend(self._apply(sensor_id, t, testing=False))
        return events

    def self_test(self, t: float) -> dict[str, bool]:
        """Clear FAILED only when the recent evidence would be HEALTHY on its own."""
        results: dict[str, bool] = {}
        for sensor_id, track in self.tracks.items():
            if track.state != FAILED:
                results[sensor_id] = True
                continue
            level, _reason = self._level(sensor_id, t)
            if level is None:
                track.state = HEALTHY
                track.recover_since = None
                track.stuck_since = None
                track.reason = "self_test"
                results[sensor_id] = True
            else:
                results[sensor_id] = False
        return results

    def _ingest(self, track: _Track, t: float, message: SensorMsg) -> None:
        track.history.append((message.t_recv, message.value))
        horizon = t - 3.0
        track.history = [(ts, value) for ts, value in track.history if ts >= horizon]
        track.history_sent = getattr(track, "history_sent", [])
        track.history_sent.append((message.t_recv, message.t_sent, message.value))
        track.history_sent = [item for item in track.history_sent if item[0] >= horizon]
        if message.frame_hash is not None:
            track.hashes.append(message.frame_hash)
            track.hashes = track.hashes[-max(self.policy.frozen_frames, 1) * 2 :]
        if track.sensor.kind == "range" and isinstance(message.value, (int, float)) and not isinstance(message.value, bool):
            self._adopt_range(track, t, float(message.value))
        else:
            track.adopted = message.value

    def _adopt_range(self, track: _Track, t: float, value: float) -> None:
        noise = track.sensor.noise_sd_m or 0.0
        adopted = track.adopted if isinstance(track.adopted, (int, float)) else None
        previous_t = track.history[-2][0] if len(track.history) >= 2 else None
        dt = max(1.0 / track.sensor.rate_hz, (t - previous_t) if previous_t is not None else 0.0)
        limit = (self.max_speed_mps + FASTEST_ACTOR_MPS) * dt + 2.0 * noise
        band = 2.0 * noise
        if track.pending_spike is not None and abs(value - track.pending_spike[1]) <= band + 1e-9:
            track.spike_times.append(track.pending_spike[0])
            track.pending_spike = None
            track.adopted = value
            return
        if adopted is not None and abs(value - float(adopted)) > limit:
            if track.pending_spike is not None:
                track.adopted = value
                track.pending_spike = None
            else:
                track.pending_spike = (t, float(adopted))
            return
        track.pending_spike = None
        track.adopted = value

    def _apply(self, sensor_id: str, t: float, testing: bool) -> list[Event]:
        track = self.tracks[sensor_id]
        if track.state == FAILED and not testing:
            return []
        level, reason = self._level(sensor_id, t)
        previous = track.state
        if level == FAILED:
            track.state = FAILED
            track.recover_since = None
            track.reason = reason
        elif level == SUSPECT:
            track.state = SUSPECT
            track.recover_since = None
            track.reason = reason
        elif track.state == SUSPECT:
            if track.recover_since is None:
                track.recover_since = t
            elif t - track.recover_since >= self.policy.recover_after_s:
                track.state = HEALTHY
                track.recover_since = None
                track.reason = "recovered"
        else:
            track.state = HEALTHY
            track.reason = ""
        if track.state == previous:
            return []
        return [
            Event(
                t,
                "health_change",
                {
                    "sensor_id": sensor_id,
                    "previous": previous,
                    "state": track.state,
                    "reason": track.reason,
                },
            )
        ]

    def _level(self, sensor_id: str, t: float) -> tuple[str | None, str]:
        track = self.tracks[sensor_id]
        sensor = track.sensor
        worst: str | None = None
        reason = ""

        def consider(level: str | None, why: str) -> None:
            nonlocal worst, reason
            if level is None:
                return
            if worst == FAILED:
                return
            if level == FAILED or worst is None:
                worst = level
                reason = why

        consider(*self._freshness_and_clock(track, t))
        consider(*self._liveness(track, t))
        if sensor.kind == "range":
            consider(*self._stuck_reading(track, t))
            consider(*self._plausibility(track))
            consider(*self._spike(track, t))
            consider(*self._disagreement(track, t))
        if sensor.kind == "bump":
            consider(*self._stuck_switch(track, t))
        if sensor.kind == "person_detector":
            consider(*self._frozen(track))
        if sensor.kind == "odometry" and self._slip:
            consider(SUSPECT, "motion_agreement")
        return worst, reason

    def _freshness_and_clock(self, track: _Track, t: float) -> tuple[str | None, str]:
        sent = getattr(track, "history_sent", [])
        if not sent:
            return None, ""
        t_recv, t_sent, _value = sent[-1]
        age = t - t_sent
        # Age is freshness. Skew is the offset at arrival, not how long the sample has been sitting.
        if track.sensor.max_age_s is not None and age > track.sensor.max_age_s:
            return FAILED, "freshness"
        if t_sent > t + 1e-6 or (t_recv - t_sent) > CLOCK_SKEW_S:
            return SUSPECT, "clock_skew"
        return None, ""

    def _liveness(self, track: _Track, t: float) -> tuple[str | None, str]:
        period = LIVENESS_PERIODS / track.sensor.rate_hz
        if not track.history:
            if t > period:
                return FAILED, "liveness"
            return None, ""
        if t - track.history[-1][0] > period:
            return FAILED, "liveness"
        return None, ""

    def _stuck_reading(self, track: _Track, t: float) -> tuple[str | None, str]:
        window = self.policy.stuck_window_s
        if t + 1e-9 < window:
            track.stuck_since = None
            return None, ""
        noise = track.sensor.noise_sd_m or 0.0
        samples = [
            float(value)
            for ts, value in track.history
            if t - window <= ts <= t + 1e-9 and isinstance(value, (int, float)) and not isinstance(value, bool)
        ]
        if len(samples) < 2:
            track.stuck_since = None
            return None, ""
        spread = max(samples) - min(samples)
        mean = sum(samples) / len(samples)
        variance = sum((sample - mean) ** 2 for sample in samples) / len(samples)
        # A stuck_at value is constant. Live noise, including a saturated clear look,
        # spreads by about noise_sd; requiring the deviation to sit well inside that
        # band avoids calling a healthy sonar stuck. See DECISIONS.md.
        unchanged = spread <= 2.0 * noise + 1e-9 and variance <= (0.05 * max(noise, 1e-6)) ** 2
        travelled = self._confirmed_travel(t, window)
        if unchanged and travelled:
            if track.stuck_since is None:
                track.stuck_since = t
            if t - track.stuck_since >= window - 1e-9:
                return FAILED, "stuck_reading"
            return SUSPECT, "stuck_reading"
        track.stuck_since = None
        return None, ""

    def _confirmed_travel(self, t: float, window: float) -> bool:
        imu = self._travel("imu", t, window)
        odom = self._travel("odom", t, window)
        need = self.policy.stuck_min_travel_m
        if self._slip or ( "odom" in self.tracks and self.tracks["odom"].state == SUSPECT):
            return imu >= need
        return imu >= need and odom >= need

    def _travel(self, sensor_id: str, t: float, window: float) -> float:
        track = self.tracks.get(sensor_id)
        if track is None:
            return 0.0
        total = 0.0
        for ts, value in track.history:
            if t - window <= ts <= t + 1e-9 and isinstance(value, dict) and "ds_m" in value:
                total += abs(float(value["ds_m"]))
        return total

    def _motion_disagrees(self, t: float) -> bool:
        window = self.policy.stuck_window_s
        if "odom" not in self.tracks or "imu" not in self.tracks:
            return False
        odom = self._travel("odom", t, window)
        imu = self._travel("imu", t, window)
        return odom > imu + SLIP_EXTRA_M and odom > imu * SLIP_RATIO

    def _plausibility(self, track: _Track) -> tuple[str | None, str]:
        if not track.history:
            return None, ""
        value = track.history[-1][1]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(float(value)):
            return SUSPECT, "plausibility"
        if track.sensor.range_m is None:
            return None, ""
        if float(value) < 0.0 or float(value) > 1.2 * track.sensor.range_m:
            return SUSPECT, "plausibility"
        return None, ""

    def _spike(self, track: _Track, t: float) -> tuple[str | None, str]:
        recent = [ts for ts in track.spike_times if t - ts <= SPIKE_WINDOW_S]
        track.spike_times = recent
        if len(recent) >= SPIKE_REPEAT:
            return SUSPECT, "spike"
        return None, ""

    def _disagreement(self, track: _Track, t: float) -> tuple[str | None, str]:
        camera = self._camera()
        if camera is None or track.sensor.sector_deg is None or track.sensor.range_m is None:
            return None, ""
        window = self.policy.disagreement_window_s
        if t + 1e-9 < window:
            return None, ""
        samples = [
            (ts, float(value))
            for ts, value in track.history
            if t - window <= ts <= t + 1e-9 and isinstance(value, (int, float)) and not isinstance(value, bool)
        ]
        if not samples or samples[0][0] > t - window + 1.0 / track.sensor.rate_hz + 1e-6:
            return None, ""
        clear = all(value >= CLEAR_FRACTION * track.sensor.range_m for _ts, value in samples)
        if not clear:
            return None, ""
        if not self._person_in_band(camera, track.sensor, t, window):
            return None, ""
        return SUSPECT, "disagreement"

    def _person_in_band(self, camera: _Track, sonar: SensorSpec, t: float, window: float) -> bool:
        min_height = sonar.min_height_m if sonar.min_height_m is not None else 0.0
        minimum = camera.sensor.min_confidence if camera.sensor.min_confidence is not None else 0.0
        for ts, value in camera.history:
            if ts < t - window - 1e-9 or not isinstance(value, dict):
                continue
            for detection in value.get("detections", []):
                height = float(detection.get("height_m", 0.0))
                if height < min_height:
                    continue
                if float(detection.get("confidence", 0.0)) < minimum:
                    continue
                bearing = float(detection.get("bearing_deg", 999.0))
                if sonar.sector_deg is not None and in_sector(bearing, sonar.sector_deg):
                    return True
        return False

    def _camera(self) -> _Track | None:
        for track in self.tracks.values():
            if track.sensor.kind == "person_detector":
                return track
        return None

    def _stuck_switch(self, track: _Track, t: float) -> tuple[str | None, str]:
        pressed = None
        if track.history and isinstance(track.history[-1][1], bool):
            pressed = track.history[-1][1]
        accel = self._latest_accel(t)
        if accel is not None and accel >= COLLISION_ACCEL_MPS2 and pressed is not True:
            return FAILED, "stuck_switch"
        release = track.sensor.release_within_s
        reversing = self._latest_ds("imu", t) < -1e-4 or self._latest_ds("odom", t) < -1e-4
        if pressed is True and reversing:
            if track.backoff_since is None:
                track.backoff_since = t
        if pressed is not True:
            track.backoff_since = None
        if (
            pressed is True
            and track.backoff_since is not None
            and release is not None
            and t - track.backoff_since > release
        ):
            return FAILED, "stuck_switch"
        return None, ""

    def _latest_accel(self, t: float) -> float | None:
        track = self.tracks.get("imu")
        if track is None or not track.history:
            return None
        ts, value = track.history[-1]
        if t - ts > 0.1 or not isinstance(value, dict):
            return None
        return float(value.get("accel_mps2", 0.0))

    def _latest_ds(self, sensor_id: str, t: float) -> float:
        track = self.tracks.get(sensor_id)
        if track is None or not track.history:
            return 0.0
        ts, value = track.history[-1]
        if t - ts > 0.1 or not isinstance(value, dict):
            return 0.0
        return float(value.get("ds_m", 0.0))

    def _frozen(self, track: _Track) -> tuple[str | None, str]:
        need = self.policy.frozen_frames
        if len(track.hashes) < need:
            return None, ""
        recent = track.hashes[-need:]
        if all(item == recent[0] for item in recent):
            return FAILED, "frozen_frame"
        return None, ""
