"""Replay a recorded sensor stream through a fresh supervisor."""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path

from ptm.audit import canon
from ptm.config import load_device, load_sensors, load_shipped_scenario, load_supervisor
from ptm.supervisor import Supervisor
from ptm.types import Command, Pose, SensorMsg

ROOT = Path(__file__).resolve().parents[2]
COMPARE_FIELDS = ("permit_id", "max_speed", "blade_allowed", "health", "handoff", "task_active")


@dataclass
class ReplayResult:
    ok: bool
    mode: str
    message: str
    tick: int | None = None
    t: float | None = None


def load_jsonl(path: str | Path) -> list[dict]:
    rows = []
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        if line.strip():
            rows.append(json.loads(line))
    return rows


def prepare(header: dict, policy_path: str | Path | None = None):
    """Fresh supervisor for a log header. Replay always allows derating."""
    scenario = _scenario_for(header["scenario_id"])
    device = load_device(ROOT / "config" / "devices" / f"{scenario.device}.yaml")
    sensors = load_sensors(ROOT / "config" / "sensors" / f"{scenario.device}.yaml")
    policy = load_supervisor(policy_path or (ROOT / "config" / "supervisor.yaml"))
    world_pose = Pose(scenario.start_pose.x, scenario.start_pose.y, scenario.start_pose.heading_deg)
    from ptm.sim.world import World

    supervisor = Supervisor(device, sensors, policy, World(scenario.world), world_pose, derate=True)
    return scenario, device, supervisor


def step_row(supervisor: Supervisor, scenario, row: dict) -> dict:
    t = float(row["t"])
    if _has_ack(row) and supervisor.handoff.phase == "STOPPED":
        supervisor.handoff.acknowledge(t, supervisor.health)
    if scenario.supervisor_crash_t is not None and t + 1e-9 >= scenario.supervisor_crash_t:
        return supervisor._decision(supervisor.permits.active(t))
    return supervisor.tick(t, _messages(row), _commands(row))


def replay_log(path: str | Path, policy_path: str | Path | None = None) -> ReplayResult:
    records = load_jsonl(path)
    scenario, _device, supervisor = prepare(records[0], policy_path)
    counterfactual = policy_path is not None
    lapse_t: float | None = None
    for row in records:
        if row.get("type") != "tick":
            continue
        decision = step_row(supervisor, scenario, row)
        t = float(row["t"])
        if counterfactual:
            if lapse_t is None and _lapsed(decision, row):
                lapse_t = t
            continue
        if not _same(decision, row["decision"]):
            return ReplayResult(
                False,
                "exact",
                f"decision differs at tick {row['tick']} t={t}",
                tick=row["tick"],
                t=t,
            )
    if counterfactual:
        if lapse_t is None:
            return ReplayResult(True, "counterfactual", "the new configuration would not have lapsed the permit")
        return ReplayResult(
            True,
            "counterfactual",
            f"would have lapsed the permit at t={lapse_t:.2f} s",
            t=lapse_t,
        )
    return ReplayResult(True, "exact", "every decision matches")


def _scenario_for(scenario_id: str):
    for path in sorted((ROOT / "scenarios").rglob("*.yaml")):
        scenario = load_shipped_scenario(path)
        if scenario.id == scenario_id:
            return scenario
    raise FileNotFoundError(f"no scenario with id {scenario_id}")


def _messages(row: dict) -> list[SensorMsg]:
    messages = []
    for item in row.get("sensors", []):
        messages.append(
            SensorMsg(
                sensor_id=item["sensor_id"],
                seq=int(item["seq"]),
                t_sent=float(item["t_sent"]),
                t_recv=float(item["t_recv"]),
                value=item["value"],
                frame_hash=item.get("frame_hash"),
            )
        )
    return messages


def _commands(row: dict) -> list[Command]:
    commands = []
    for item in row.get("commands", []):
        commands.append(
            Command(
                source=item["source"],
                cmd=item["cmd"],
                args={"zone": "lawn"},
                signed=bool(item.get("signed", False)),
                t=float(item["t"]),
            )
        )
    return commands


def _has_ack(row: dict) -> bool:
    return any(event.get("kind") == "ack" for event in row.get("events", []))


def _lapsed(decision: dict, row: dict) -> bool:
    """The new policy first withholds motion the recording still permitted."""
    logged = row["decision"]
    new = float(decision.get("max_speed") or 0.0)
    old = float(logged.get("max_speed") or 0.0)
    return old > 0.2 and new <= 0.2


def _same(decision: dict, logged: dict) -> bool:
    left = json.loads(canon({key: decision.get(key) for key in COMPARE_FIELDS}))
    right = json.loads(canon({key: logged.get(key) for key in COMPARE_FIELDS}))
    return left == right
