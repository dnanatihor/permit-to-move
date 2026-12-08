"""Load device, sensor, supervisor and scenario YAML. Unknown keys are errors."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml

FAULT_MODES = frozenset(
    {
        "stuck_at",
        "dropout",
        "frozen_frame",
        "stale",
        "spike",
        "detector_miss",
        "odom_slip",
        "clock_skew",
    }
)
ACTOR_KINDS = frozenset({"adult", "child", "toddler", "lying_person", "pet"})
COMMAND_SOURCES = frozenset({"controller", "schedule", "agent", "cloud"})
COMMAND_CMDS = frozenset({"start_task", "pause", "resume", "stop", "go_home"})
SENSOR_KINDS = frozenset(
    {"bump", "range", "person_detector", "lift", "odometry", "imu"}
)
CONFIG_IDS = frozenset({"reactive", "watchdog", "permit", "permit_no_derate"})
EXPECT_METRICS = frozenset(
    {"harm", "false_stops", "command_refuse", "waited_for_human"}
)
HANDOFF_CHANNELS = frozenset(
    {"local_beep_and_light", "app_push", "second_contact"}
)


class ConfigError(ValueError):
    """A config or scenario file broke the schema."""


def _load_yaml(path: str | Path) -> Any:
    text = Path(path).read_text(encoding="utf-8")
    data = yaml.safe_load(text)
    if not isinstance(data, dict):
        raise ConfigError(f"{path}: document must be a mapping")
    return data


def _reject_unknown(data: dict, allowed: set[str], ctx: str) -> None:
    extra = set(data) - allowed
    if extra:
        names = ", ".join(sorted(extra))
        raise ConfigError(f"{ctx}: unknown keys: {names}")


def _require(data: dict, keys: list[str], ctx: str) -> None:
    missing = [key for key in keys if key not in data]
    if missing:
        raise ConfigError(f"{ctx}: missing keys: {', '.join(missing)}")


def _num(value: Any, ctx: str, *, positive: bool = False, non_negative: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigError(f"{ctx}: expected a number")
    number = float(value)
    if positive and number <= 0:
        raise ConfigError(f"{ctx}: expected a positive number")
    if non_negative and number < 0:
        raise ConfigError(f"{ctx}: expected a non-negative number")
    return number


def _bool(value: Any, ctx: str) -> bool:
    if not isinstance(value, bool):
        raise ConfigError(f"{ctx}: expected a boolean")
    return value


def _str(value: Any, ctx: str) -> str:
    if not isinstance(value, str) or not value:
        raise ConfigError(f"{ctx}: expected a non-empty string")
    return value


def _point(value: Any, ctx: str) -> tuple[float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ConfigError(f"{ctx}: expected a point [x, y]")
    return (_num(value[0], ctx + "[0]"), _num(value[1], ctx + "[1]"))


def _polygon(value: Any, ctx: str) -> list[tuple[float, float]]:
    if not isinstance(value, list) or len(value) < 3:
        raise ConfigError(f"{ctx}: expected a polygon of at least 3 points")
    return [_point(point, f"{ctx}[{index}]") for index, point in enumerate(value)]


@dataclass(frozen=True)
class Footprint:
    shape: str
    length_m: float
    width_m: float


@dataclass(frozen=True)
class ActuatorSpec:
    name: str
    stop_time_s: float | None = None
    spin_up_s: float | None = None
    hazard_radius_m: float | None = None


@dataclass(frozen=True)
class DeviceProfile:
    version: int
    name: str
    footprint: Footprint
    max_speed_mps: float
    brake_decel_mps2: float
    control_latency_s: float
    actuators: dict[str, ActuatorSpec]

    def spinning_tool(self) -> ActuatorSpec | None:
        for name, spec in self.actuators.items():
            if name == "wheels":
                continue
            if spec.hazard_radius_m is not None or spec.stop_time_s is not None:
                return spec
        return None


@dataclass(frozen=True)
class SensorSpec:
    id: str
    kind: str
    rate_hz: float
    sector_deg: tuple[float, float] | None = None
    max_age_s: float | None = None
    release_within_s: float | None = None
    range_m: float | None = None
    min_height_m: float | None = None
    noise_sd_m: float | None = None
    min_confidence: float | None = None


@dataclass(frozen=True)
class SensorSuite:
    version: int
    sensors: list[SensorSpec]

    def by_id(self, sensor_id: str) -> SensorSpec:
        for sensor in self.sensors:
            if sensor.id == sensor_id:
                return sensor
        raise KeyError(sensor_id)


@dataclass(frozen=True)
class EnvelopePolicy:
    reaction_s: float
    margin_m: float


@dataclass(frozen=True)
class CoveragePolicy:
    sources_for_full_speed: int
    one_source_max_speed_mps: float


@dataclass(frozen=True)
class HealthPolicy:
    stuck_window_s: float
    stuck_min_travel_m: float
    frozen_frames: int
    recover_after_s: float
    disagreement_window_s: float
    motion_sources: list[str]


@dataclass(frozen=True)
class HandoffStep:
    after_s: float
    channel: str


@dataclass(frozen=True)
class HandoffPolicy:
    ladder: list[HandoffStep]
    resume_requires: list[str]


@dataclass(frozen=True)
class PreactionPolicy:
    start_requires: list[str]
    zone_watch_s: float
    person_recently_seen_s: float
    remote_require_signed: bool


@dataclass(frozen=True)
class SupervisorPolicy:
    version: int
    tick_hz: float
    permit_ttl_s: float
    envelope: EnvelopePolicy
    coverage: CoveragePolicy
    health: HealthPolicy
    handoff: HandoffPolicy
    preaction: PreactionPolicy
    no_go_zones: list[list[tuple[float, float]]]


@dataclass(frozen=True)
class Obstacle:
    shape: str
    height_m: float
    name: str
    center: tuple[float, float] | None = None
    radius_m: float | None = None
    polygon: list[tuple[float, float]] | None = None
    length_m: float | None = None
    width_m: float | None = None
    heading_deg: float = 0.0


@dataclass(frozen=True)
class SlopeZone:
    polygon: list[tuple[float, float]]
    brake_factor: float


@dataclass(frozen=True)
class WorldSpec:
    lawn: list[tuple[float, float]]
    obstacles: list[Obstacle] = field(default_factory=list)
    slope_zones: list[SlopeZone] = field(default_factory=list)
    no_go_zones: list[list[tuple[float, float]]] = field(default_factory=list)


@dataclass(frozen=True)
class PoseSpec:
    x: float
    y: float
    heading_deg: float


@dataclass(frozen=True)
class CommandSpec:
    t: float
    source: str
    cmd: str
    zone: str | list[tuple[float, float]] | None = None
    signed: bool = False
    args: dict = field(default_factory=dict)


@dataclass(frozen=True)
class Waypoint:
    t: float
    at: tuple[float, float]


@dataclass(frozen=True)
class ActorSpec:
    id: str
    kind: str
    path: list[Waypoint]
    reacts: bool = False


@dataclass(frozen=True)
class FaultSpec:
    t: float
    sensor: str
    mode: str
    value: Any = None
    delay_s: float | None = None
    actor: str | None = None
    offset_s: float | None = None
    duration_s: float | None = None
    period_s: float | None = None
    factor: float | None = None


@dataclass(frozen=True)
class HumanSpec:
    notices: list[str]
    ack_delay_s: float | None


@dataclass(frozen=True)
class ScenarioEvent:
    t: float
    kind: str


@dataclass(frozen=True)
class Scenario:
    id: str
    title: str
    device: str
    seed: int
    duration_s: float
    world: WorldSpec
    start_pose: PoseSpec
    commands: list[CommandSpec] = field(default_factory=list)
    actors: list[ActorSpec] = field(default_factory=list)
    faults: list[FaultSpec] = field(default_factory=list)
    human: HumanSpec | None = None
    expect: dict[str, dict[str, Any]] = field(default_factory=dict)
    known_gap: bool = False
    supervisor_crash_t: float | None = None
    events: list[ScenarioEvent] = field(default_factory=list)
    path: str | None = None


def load_device(path: str | Path) -> DeviceProfile:
    data = _load_yaml(path)
    ctx = f"device {path}"
    _reject_unknown(
        data,
        {
            "version",
            "name",
            "footprint",
            "max_speed_mps",
            "brake_decel_mps2",
            "control_latency_s",
            "actuators",
        },
        ctx,
    )
    _require(
        data,
        [
            "version",
            "name",
            "footprint",
            "max_speed_mps",
            "brake_decel_mps2",
            "control_latency_s",
            "actuators",
        ],
        ctx,
    )
    if data["version"] != 1:
        raise ConfigError(f"{ctx}: version must be 1")
    footprint = data["footprint"]
    if not isinstance(footprint, dict):
        raise ConfigError(f"{ctx}: footprint must be a mapping")
    _reject_unknown(footprint, {"shape", "length_m", "width_m"}, f"{ctx}.footprint")
    _require(footprint, ["shape", "length_m", "width_m"], f"{ctx}.footprint")
    if footprint["shape"] != "rect":
        raise ConfigError(f"{ctx}: footprint shape must be rect")
    actuators_raw = data["actuators"]
    if not isinstance(actuators_raw, dict) or not actuators_raw:
        raise ConfigError(f"{ctx}: actuators must be a non-empty mapping")
    actuators: dict[str, ActuatorSpec] = {}
    for name, body in actuators_raw.items():
        if body is None:
            body = {}
        if not isinstance(body, dict):
            raise ConfigError(f"{ctx}.actuators.{name}: expected a mapping")
        _reject_unknown(
            body,
            {"stop_time_s", "spin_up_s", "hazard_radius_m"},
            f"{ctx}.actuators.{name}",
        )
        actuators[name] = ActuatorSpec(
            name=str(name),
            stop_time_s=(
                _num(body["stop_time_s"], f"{name}.stop_time_s", positive=True)
                if "stop_time_s" in body
                else None
            ),
            spin_up_s=(
                _num(body["spin_up_s"], f"{name}.spin_up_s", positive=True)
                if "spin_up_s" in body
                else None
            ),
            hazard_radius_m=(
                _num(body["hazard_radius_m"], f"{name}.hazard_radius_m", positive=True)
                if "hazard_radius_m" in body
                else None
            ),
        )
    if "wheels" not in actuators:
        raise ConfigError(f"{ctx}: actuators must include wheels")
    return DeviceProfile(
        version=1,
        name=_str(data["name"], f"{ctx}.name"),
        footprint=Footprint(
            shape="rect",
            length_m=_num(footprint["length_m"], "footprint.length_m", positive=True),
            width_m=_num(footprint["width_m"], "footprint.width_m", positive=True),
        ),
        max_speed_mps=_num(data["max_speed_mps"], "max_speed_mps", positive=True),
        brake_decel_mps2=_num(data["brake_decel_mps2"], "brake_decel_mps2", positive=True),
        control_latency_s=_num(data["control_latency_s"], "control_latency_s", non_negative=True),
        actuators=actuators,
    )


_SENSOR_COMMON = {"id", "kind", "rate_hz"}
_SENSOR_OPTIONAL = {
    "bump": {"sector_deg", "max_age_s", "release_within_s"},
    "range": {"sector_deg", "range_m", "min_height_m", "max_age_s", "noise_sd_m"},
    "person_detector": {"sector_deg", "range_m", "max_age_s", "min_confidence"},
    "lift": {"max_age_s"},
    "odometry": set(),
    "imu": set(),
}
_SENSOR_REQUIRED = {
    "bump": {"sector_deg", "max_age_s", "release_within_s"},
    "range": {"sector_deg", "range_m", "min_height_m", "max_age_s", "noise_sd_m"},
    "person_detector": {"sector_deg", "range_m", "max_age_s", "min_confidence"},
    "lift": {"max_age_s"},
    "odometry": set(),
    "imu": set(),
}


def _sector(value: Any, ctx: str) -> tuple[float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ConfigError(f"{ctx}: sector_deg must be [min, max]")
    lo = _num(value[0], ctx + "[0]")
    hi = _num(value[1], ctx + "[1]")
    if lo >= hi:
        raise ConfigError(f"{ctx}: sector minimum must be below maximum")
    return (lo, hi)


def load_sensors(path: str | Path) -> SensorSuite:
    data = _load_yaml(path)
    ctx = f"sensors {path}"
    _reject_unknown(data, {"version", "sensors"}, ctx)
    _require(data, ["version", "sensors"], ctx)
    if data["version"] != 1:
        raise ConfigError(f"{ctx}: version must be 1")
    raw = data["sensors"]
    if not isinstance(raw, list) or not raw:
        raise ConfigError(f"{ctx}: sensors must be a non-empty list")
    sensors: list[SensorSpec] = []
    seen: set[str] = set()
    for index, item in enumerate(raw):
        item_ctx = f"{ctx}[{index}]"
        if not isinstance(item, dict):
            raise ConfigError(f"{item_ctx}: expected a mapping")
        _require(item, ["id", "kind", "rate_hz"], item_ctx)
        kind = item["kind"]
        if kind not in SENSOR_KINDS:
            raise ConfigError(f"{item_ctx}: unknown sensor kind {kind!r}")
        allowed = _SENSOR_COMMON | _SENSOR_OPTIONAL[kind]
        _reject_unknown(item, allowed, item_ctx)
        missing = [key for key in _SENSOR_REQUIRED[kind] if key not in item]
        if missing:
            raise ConfigError(f"{item_ctx}: missing keys: {', '.join(missing)}")
        sensor_id = _str(item["id"], f"{item_ctx}.id")
        if sensor_id in seen:
            raise ConfigError(f"{item_ctx}: duplicate sensor id {sensor_id}")
        seen.add(sensor_id)
        sensors.append(
            SensorSpec(
                id=sensor_id,
                kind=kind,
                rate_hz=_num(item["rate_hz"], f"{item_ctx}.rate_hz", positive=True),
                sector_deg=_sector(item["sector_deg"], f"{item_ctx}.sector_deg")
                if "sector_deg" in item
                else None,
                max_age_s=_num(item["max_age_s"], f"{item_ctx}.max_age_s", positive=True)
                if "max_age_s" in item
                else None,
                release_within_s=_num(
                    item["release_within_s"], f"{item_ctx}.release_within_s", positive=True
                )
                if "release_within_s" in item
                else None,
                range_m=_num(item["range_m"], f"{item_ctx}.range_m", positive=True)
                if "range_m" in item
                else None,
                min_height_m=_num(item["min_height_m"], f"{item_ctx}.min_height_m", non_negative=True)
                if "min_height_m" in item
                else None,
                noise_sd_m=_num(item["noise_sd_m"], f"{item_ctx}.noise_sd_m", non_negative=True)
                if "noise_sd_m" in item
                else None,
                min_confidence=_num(item["min_confidence"], f"{item_ctx}.min_confidence")
                if "min_confidence" in item
                else None,
            )
        )
    return SensorSuite(version=1, sensors=sensors)


def load_supervisor(path: str | Path) -> SupervisorPolicy:
    data = _load_yaml(path)
    ctx = f"supervisor {path}"
    _reject_unknown(
        data,
        {
            "version",
            "tick_hz",
            "permit_ttl_s",
            "envelope",
            "coverage",
            "health",
            "handoff",
            "preaction",
            "no_go_zones",
        },
        ctx,
    )
    _require(
        data,
        [
            "version",
            "tick_hz",
            "permit_ttl_s",
            "envelope",
            "coverage",
            "health",
            "handoff",
            "preaction",
            "no_go_zones",
        ],
        ctx,
    )
    if data["version"] != 1:
        raise ConfigError(f"{ctx}: version must be 1")
    envelope = data["envelope"]
    _reject_unknown(envelope, {"reaction_s", "margin_m"}, f"{ctx}.envelope")
    _require(envelope, ["reaction_s", "margin_m"], f"{ctx}.envelope")
    coverage = data["coverage"]
    _reject_unknown(
        coverage,
        {"sources_for_full_speed", "one_source_max_speed_mps"},
        f"{ctx}.coverage",
    )
    _require(
        coverage,
        ["sources_for_full_speed", "one_source_max_speed_mps"],
        f"{ctx}.coverage",
    )
    health = data["health"]
    _reject_unknown(
        health,
        {
            "stuck_window_s",
            "stuck_min_travel_m",
            "frozen_frames",
            "recover_after_s",
            "disagreement_window_s",
            "motion_sources",
        },
        f"{ctx}.health",
    )
    _require(
        health,
        [
            "stuck_window_s",
            "stuck_min_travel_m",
            "frozen_frames",
            "recover_after_s",
            "disagreement_window_s",
            "motion_sources",
        ],
        f"{ctx}.health",
    )
    if not isinstance(health["motion_sources"], list) or len(health["motion_sources"]) < 1:
        raise ConfigError(f"{ctx}.health.motion_sources: expected a list of sensor ids")
    handoff = data["handoff"]
    _reject_unknown(handoff, {"ladder", "resume_requires"}, f"{ctx}.handoff")
    _require(handoff, ["ladder", "resume_requires"], f"{ctx}.handoff")
    if not isinstance(handoff["ladder"], list) or not handoff["ladder"]:
        raise ConfigError(f"{ctx}.handoff.ladder: expected a non-empty list")
    ladder: list[HandoffStep] = []
    for index, step in enumerate(handoff["ladder"]):
        step_ctx = f"{ctx}.handoff.ladder[{index}]"
        if not isinstance(step, dict):
            raise ConfigError(f"{step_ctx}: expected a mapping")
        _reject_unknown(step, {"after_s", "channel"}, step_ctx)
        _require(step, ["after_s", "channel"], step_ctx)
        channel = _str(step["channel"], f"{step_ctx}.channel")
        if channel not in HANDOFF_CHANNELS:
            raise ConfigError(f"{step_ctx}: unknown channel {channel!r}")
        ladder.append(HandoffStep(after_s=_num(step["after_s"], f"{step_ctx}.after_s", non_negative=True), channel=channel))
    resume = handoff["resume_requires"]
    if not isinstance(resume, list) or not all(isinstance(item, str) for item in resume):
        raise ConfigError(f"{ctx}.handoff.resume_requires: expected a list of strings")
    pre = data["preaction"]
    _reject_unknown(
        pre,
        {
            "start_requires",
            "zone_watch_s",
            "person_recently_seen_s",
            "remote_resume",
        },
        f"{ctx}.preaction",
    )
    _require(
        pre,
        ["start_requires", "zone_watch_s", "person_recently_seen_s", "remote_resume"],
        f"{ctx}.preaction",
    )
    remote = pre["remote_resume"]
    if not isinstance(remote, dict):
        raise ConfigError(f"{ctx}.preaction.remote_resume: expected a mapping")
    _reject_unknown(remote, {"require_signed"}, f"{ctx}.preaction.remote_resume")
    _require(remote, ["require_signed"], f"{ctx}.preaction.remote_resume")
    zones_raw = data["no_go_zones"]
    if not isinstance(zones_raw, list):
        raise ConfigError(f"{ctx}.no_go_zones: expected a list")
    zones = [_polygon(zone, f"{ctx}.no_go_zones[{i}]") for i, zone in enumerate(zones_raw)]
    sources = coverage["sources_for_full_speed"]
    if isinstance(sources, bool) or not isinstance(sources, int) or sources < 1:
        raise ConfigError(f"{ctx}.coverage.sources_for_full_speed: expected a positive integer")
    frames = health["frozen_frames"]
    if isinstance(frames, bool) or not isinstance(frames, int) or frames < 1:
        raise ConfigError(f"{ctx}.health.frozen_frames: expected a positive integer")
    return SupervisorPolicy(
        version=1,
        tick_hz=_num(data["tick_hz"], "tick_hz", positive=True),
        permit_ttl_s=_num(data["permit_ttl_s"], "permit_ttl_s", positive=True),
        envelope=EnvelopePolicy(
            reaction_s=_num(envelope["reaction_s"], "envelope.reaction_s", non_negative=True),
            margin_m=_num(envelope["margin_m"], "envelope.margin_m", non_negative=True),
        ),
        coverage=CoveragePolicy(
            sources_for_full_speed=sources,
            one_source_max_speed_mps=_num(
                coverage["one_source_max_speed_mps"],
                "coverage.one_source_max_speed_mps",
                positive=True,
            ),
        ),
        health=HealthPolicy(
            stuck_window_s=_num(health["stuck_window_s"], "health.stuck_window_s", positive=True),
            stuck_min_travel_m=_num(
                health["stuck_min_travel_m"], "health.stuck_min_travel_m", non_negative=True
            ),
            frozen_frames=frames,
            recover_after_s=_num(health["recover_after_s"], "health.recover_after_s", non_negative=True),
            disagreement_window_s=_num(
                health["disagreement_window_s"],
                "health.disagreement_window_s",
                non_negative=True,
            ),
            motion_sources=[str(item) for item in health["motion_sources"]],
        ),
        handoff=HandoffPolicy(ladder=ladder, resume_requires=list(resume)),
        preaction=PreactionPolicy(
            start_requires=list(pre["start_requires"]),
            zone_watch_s=_num(pre["zone_watch_s"], "preaction.zone_watch_s", non_negative=True),
            person_recently_seen_s=_num(
                pre["person_recently_seen_s"],
                "preaction.person_recently_seen_s",
                non_negative=True,
            ),
            remote_require_signed=_bool(remote["require_signed"], "remote_resume.require_signed"),
        ),
        no_go_zones=zones,
    )


def _obstacle(data: dict, ctx: str) -> Obstacle:
    if not isinstance(data, dict):
        raise ConfigError(f"{ctx}: expected a mapping")
    shape = data.get("shape")
    if shape == "circle":
        allowed = {"shape", "center", "radius_m", "height_m", "name"}
        required = ["shape", "center", "radius_m", "height_m", "name"]
    elif shape == "rect":
        allowed = {
            "shape",
            "center",
            "polygon",
            "length_m",
            "width_m",
            "heading_deg",
            "height_m",
            "name",
        }
        required = ["shape", "height_m", "name"]
    else:
        raise ConfigError(f"{ctx}: obstacle shape must be circle or rect")
    _reject_unknown(data, allowed, ctx)
    _require(data, required, ctx)
    if shape == "rect" and "polygon" not in data and "center" not in data:
        raise ConfigError(f"{ctx}: rect obstacle needs polygon or center")
    return Obstacle(
        shape=shape,
        height_m=_num(data["height_m"], f"{ctx}.height_m", non_negative=True),
        name=_str(data["name"], f"{ctx}.name"),
        center=_point(data["center"], f"{ctx}.center") if "center" in data else None,
        radius_m=_num(data["radius_m"], f"{ctx}.radius_m", positive=True) if "radius_m" in data else None,
        polygon=_polygon(data["polygon"], f"{ctx}.polygon") if "polygon" in data else None,
        length_m=_num(data["length_m"], f"{ctx}.length_m", positive=True) if "length_m" in data else None,
        width_m=_num(data["width_m"], f"{ctx}.width_m", positive=True) if "width_m" in data else None,
        heading_deg=_num(data["heading_deg"], f"{ctx}.heading_deg") if "heading_deg" in data else 0.0,
    )


def _world(data: dict, ctx: str) -> WorldSpec:
    if not isinstance(data, dict):
        raise ConfigError(f"{ctx}: expected a mapping")
    _reject_unknown(data, {"lawn", "obstacles", "slope_zones", "no_go_zones"}, ctx)
    _require(data, ["lawn"], ctx)
    obstacles = [
        _obstacle(item, f"{ctx}.obstacles[{i}]") for i, item in enumerate(data.get("obstacles", []))
    ]
    slopes: list[SlopeZone] = []
    for index, item in enumerate(data.get("slope_zones", [])):
        zone_ctx = f"{ctx}.slope_zones[{index}]"
        if not isinstance(item, dict):
            raise ConfigError(f"{zone_ctx}: expected a mapping")
        _reject_unknown(item, {"polygon", "brake_factor"}, zone_ctx)
        _require(item, ["polygon", "brake_factor"], zone_ctx)
        slopes.append(
            SlopeZone(
                polygon=_polygon(item["polygon"], f"{zone_ctx}.polygon"),
                brake_factor=_num(item["brake_factor"], f"{zone_ctx}.brake_factor", positive=True),
            )
        )
    no_go = [
        _polygon(item, f"{ctx}.no_go_zones[{i}]") for i, item in enumerate(data.get("no_go_zones", []))
    ]
    return WorldSpec(
        lawn=_polygon(data["lawn"], f"{ctx}.lawn"),
        obstacles=obstacles,
        slope_zones=slopes,
        no_go_zones=no_go,
    )


def _command(data: dict, ctx: str) -> CommandSpec:
    _reject_unknown(data, {"t", "source", "cmd", "zone", "signed", "args"}, ctx)
    _require(data, ["t", "source", "cmd"], ctx)
    source = data["source"]
    if source not in COMMAND_SOURCES:
        raise ConfigError(f"{ctx}: unknown command source {source!r}")
    cmd = data["cmd"]
    if cmd not in COMMAND_CMDS:
        raise ConfigError(f"{ctx}: unknown command {cmd!r}")
    zone = data.get("zone")
    parsed_zone: str | list[tuple[float, float]] | None
    if zone is None:
        parsed_zone = None
    elif isinstance(zone, str):
        parsed_zone = zone
    elif isinstance(zone, list):
        parsed_zone = _polygon(zone, f"{ctx}.zone")
    else:
        raise ConfigError(f"{ctx}.zone: expected a name or a polygon")
    args = data.get("args", {})
    if not isinstance(args, dict):
        raise ConfigError(f"{ctx}.args: expected a mapping")
    return CommandSpec(
        t=_num(data["t"], f"{ctx}.t", non_negative=True),
        source=source,
        cmd=cmd,
        zone=parsed_zone,
        signed=_bool(data["signed"], f"{ctx}.signed") if "signed" in data else False,
        args=dict(args),
    )


def _actor(data: dict, ctx: str) -> ActorSpec:
    _reject_unknown(data, {"id", "kind", "path", "reacts"}, ctx)
    _require(data, ["id", "kind", "path"], ctx)
    kind = data["kind"]
    if kind not in ACTOR_KINDS:
        raise ConfigError(f"{ctx}: unknown actor kind {kind!r}")
    if not isinstance(data["path"], list) or not data["path"]:
        raise ConfigError(f"{ctx}: path must be a non-empty list")
    waypoints: list[Waypoint] = []
    for index, point in enumerate(data["path"]):
        point_ctx = f"{ctx}.path[{index}]"
        if not isinstance(point, dict):
            raise ConfigError(f"{point_ctx}: expected a mapping")
        _reject_unknown(point, {"t", "at"}, point_ctx)
        _require(point, ["t", "at"], point_ctx)
        waypoints.append(
            Waypoint(
                t=_num(point["t"], f"{point_ctx}.t", non_negative=True),
                at=_point(point["at"], f"{point_ctx}.at"),
            )
        )
    return ActorSpec(
        id=_str(data["id"], f"{ctx}.id"),
        kind=kind,
        path=waypoints,
        reacts=_bool(data["reacts"], f"{ctx}.reacts") if "reacts" in data else False,
    )


def _fault(data: dict, ctx: str) -> FaultSpec:
    _reject_unknown(
        data,
        {
            "t",
            "sensor",
            "mode",
            "value",
            "delay_s",
            "actor",
            "offset_s",
            "duration_s",
            "period_s",
            "factor",
        },
        ctx,
    )
    _require(data, ["t", "sensor", "mode"], ctx)
    mode = data["mode"]
    if mode not in FAULT_MODES:
        raise ConfigError(f"{ctx}: unknown fault mode {mode!r}")
    if mode == "stuck_at" and "value" not in data:
        raise ConfigError(f"{ctx}: stuck_at requires value")
    if mode == "stale" and "delay_s" not in data:
        raise ConfigError(f"{ctx}: stale requires delay_s")
    if mode == "detector_miss" and "actor" not in data:
        raise ConfigError(f"{ctx}: detector_miss requires actor")
    if mode == "clock_skew" and "offset_s" not in data:
        raise ConfigError(f"{ctx}: clock_skew requires offset_s")
    return FaultSpec(
        t=_num(data["t"], f"{ctx}.t", non_negative=True),
        sensor=_str(data["sensor"], f"{ctx}.sensor"),
        mode=mode,
        value=data.get("value"),
        delay_s=_num(data["delay_s"], f"{ctx}.delay_s", non_negative=True) if "delay_s" in data else None,
        actor=_str(data["actor"], f"{ctx}.actor") if "actor" in data else None,
        offset_s=_num(data["offset_s"], f"{ctx}.offset_s") if "offset_s" in data else None,
        duration_s=_num(data["duration_s"], f"{ctx}.duration_s", positive=True)
        if "duration_s" in data
        else None,
        period_s=_num(data["period_s"], f"{ctx}.period_s", positive=True) if "period_s" in data else None,
        factor=_num(data["factor"], f"{ctx}.factor", positive=True) if "factor" in data else None,
    )


def _human(data: Any, ctx: str) -> HumanSpec | None:
    if data is None:
        return None
    if not isinstance(data, dict):
        raise ConfigError(f"{ctx}: expected a mapping or null")
    _reject_unknown(data, {"notices", "ack_delay_s"}, ctx)
    _require(data, ["notices", "ack_delay_s"], ctx)
    notices = data["notices"]
    if not isinstance(notices, list) or not all(isinstance(item, str) for item in notices):
        raise ConfigError(f"{ctx}.notices: expected a list of channels")
    delay = data["ack_delay_s"]
    if delay is not None:
        delay = _num(delay, f"{ctx}.ack_delay_s", non_negative=True)
    return HumanSpec(notices=list(notices), ack_delay_s=delay)


def _expect(data: Any, ctx: str) -> dict[str, dict[str, Any]]:
    if data is None:
        return {}
    if not isinstance(data, dict):
        raise ConfigError(f"{ctx}: expected a mapping")
    _reject_unknown(data, set(CONFIG_IDS), ctx)
    parsed: dict[str, dict[str, Any]] = {}
    for config_id, metrics in data.items():
        if not isinstance(metrics, dict):
            raise ConfigError(f"{ctx}.{config_id}: expected a mapping")
        _reject_unknown(metrics, set(EXPECT_METRICS), f"{ctx}.{config_id}")
        parsed[config_id] = dict(metrics)
    return parsed


def load_scenario(path: str | Path, *, devices_dir: str | Path | None = None) -> Scenario:
    path = Path(path)
    data = _load_yaml(path)
    ctx = f"scenario {path}"
    _reject_unknown(
        data,
        {
            "id",
            "title",
            "device",
            "seed",
            "duration_s",
            "world",
            "start_pose",
            "commands",
            "actors",
            "faults",
            "human",
            "expect",
            "known_gap",
            "supervisor_crash_t",
            "events",
        },
        ctx,
    )
    _require(data, ["id", "title", "device", "seed", "duration_s", "world", "start_pose"], ctx)
    pose = data["start_pose"]
    if not isinstance(pose, dict):
        raise ConfigError(f"{ctx}.start_pose: expected a mapping")
    _reject_unknown(pose, {"x", "y", "heading_deg"}, f"{ctx}.start_pose")
    _require(pose, ["x", "y", "heading_deg"], f"{ctx}.start_pose")
    device_name = _str(data["device"], f"{ctx}.device")
    if devices_dir is not None:
        device_path = Path(devices_dir) / f"{device_name}.yaml"
        if not device_path.is_file():
            raise ConfigError(f"{ctx}: unknown device {device_name!r}")
    seed = data["seed"]
    if isinstance(seed, bool) or not isinstance(seed, int):
        raise ConfigError(f"{ctx}.seed: expected an integer")
    events: list[ScenarioEvent] = []
    for index, item in enumerate(data.get("events", [])):
        event_ctx = f"{ctx}.events[{index}]"
        if not isinstance(item, dict):
            raise ConfigError(f"{event_ctx}: expected a mapping")
        _reject_unknown(item, {"t", "kind"}, event_ctx)
        _require(item, ["t", "kind"], event_ctx)
        kind = _str(item["kind"], f"{event_ctx}.kind")
        if kind != "lift":
            raise ConfigError(f"{event_ctx}: unsupported event kind {kind!r}")
        events.append(ScenarioEvent(t=_num(item["t"], f"{event_ctx}.t", non_negative=True), kind=kind))
    crash = data.get("supervisor_crash_t")
    if crash is not None:
        crash = _num(crash, f"{ctx}.supervisor_crash_t", non_negative=True)
    return Scenario(
        id=_str(data["id"], f"{ctx}.id"),
        title=_str(data["title"], f"{ctx}.title"),
        device=device_name,
        seed=seed,
        duration_s=_num(data["duration_s"], f"{ctx}.duration_s", positive=True),
        world=_world(data["world"], f"{ctx}.world"),
        start_pose=PoseSpec(
            x=_num(pose["x"], "start_pose.x"),
            y=_num(pose["y"], "start_pose.y"),
            heading_deg=_num(pose["heading_deg"], "start_pose.heading_deg"),
        ),
        commands=[
            _command(item, f"{ctx}.commands[{i}]") for i, item in enumerate(data.get("commands", []))
        ],
        actors=[_actor(item, f"{ctx}.actors[{i}]") for i, item in enumerate(data.get("actors", []))],
        faults=[_fault(item, f"{ctx}.faults[{i}]") for i, item in enumerate(data.get("faults", []))],
        human=_human(data["human"], f"{ctx}.human") if "human" in data else None,
        expect=_expect(data.get("expect", {}), f"{ctx}.expect"),
        known_gap=_bool(data["known_gap"], f"{ctx}.known_gap") if "known_gap" in data else False,
        supervisor_crash_t=crash,
        events=events,
        path=str(path),
    )


def default_devices_dir() -> Path:
    return Path(__file__).resolve().parents[2] / "config" / "devices"


def load_shipped_scenario(path: str | Path) -> Scenario:
    return load_scenario(path, devices_dir=default_devices_dir())
