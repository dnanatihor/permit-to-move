"""Score a run log from its ground-truth section.

This module does not import the supervisor, the health monitors, the proof,
the permit, the gate, or the stop sequencer. The geometry below is a copy of
the published formulas so the score cannot depend on the code under test.
"""

from __future__ import annotations

import json
import math

KNOWN_GAP = ("H07", "H11")

# Copies of the shipped device profiles. Kept here so scoring stays independent.
PROFILES = {
    "mower": {
        "length": 0.60,
        "width": 0.45,
        "max_speed": 0.5,
        "brake": 1.0,
        "latency": 0.04,
        "hazard": 0.25,
        "tool_stop": 2.0,
    },
    "vacuum": {
        "length": 0.34,
        "width": 0.34,
        "max_speed": 0.3,
        "brake": 1.5,
        "latency": 0.04,
        "hazard": 0.15,
        "tool_stop": 0.5,
    },
}
REACTION_S = 0.06
MARGIN_M = 0.30
ACTOR_RADIUS = {
    "adult": 0.25,
    "child": 0.20,
    "toddler": 0.15,
    "lying_person": 0.40,
    "pet": 0.15,
}


def load_log(path: str) -> list[dict]:
    rows = []
    with open(path, encoding="utf-8") as handle:
        for line in handle:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    return rows


def score_records(records: list[dict]) -> dict:
    header = records[0]
    ticks = [row for row in records if row.get("type") == "tick"]
    profile = PROFILES.get(header.get("device", "mower"), PROFILES["mower"])
    config = header.get("config", "")
    scenario_id = header.get("scenario_id", "")
    safe = str(scenario_id).startswith("S")
    harm = any(
        row["ground_truth"].get("contact") or row["ground_truth"].get("blade_contact") for row in ticks
    )
    distances = []
    for row in ticks:
        moving = abs(row["device"]["speed_mps"]) > 0.05 or row["device"]["blade"] > 1e-6
        if not moving:
            continue
        for actor in row["ground_truth"].get("actors", []):
            distances.append(_gap(row["device"], actor, profile))
    min_distance = min(distances) if distances else None
    time_to_stop = _time_to_stop(ticks, profile)
    first_alert = _first(ticks, "handoff_alert")
    closest_t = _closest_time(ticks, profile)
    handoff_lead = None
    if first_alert is not None and closest_t is not None:
        handoff_lead = closest_t - first_alert
    waited = _waited(ticks)
    refusal = _refusal_correct(header, ticks, config)
    false_stops = _false_stops(ticks, profile) if safe else 0
    coverage = _coverage(ticks, profile) if safe else None
    derate = _derate(ticks, profile)
    return {
        "scenario_id": scenario_id,
        "config": config,
        "safe": safe,
        "harm": harm,
        "min_distance_m": min_distance,
        "time_to_stop_s": time_to_stop,
        "handoff_lead_s": handoff_lead,
        "waited_for_human": waited,
        "command_refused": _refused(ticks),
        "command_refusal_correct": refusal,
        "false_stops": false_stops,
        "coverage_abs": coverage,
        "derate_pct": derate,
        "known_gap": scenario_id in KNOWN_GAP,
    }


def score_log(path: str) -> dict:
    return score_records(load_log(path))


def _stopping_distance(speed: float, brake: float) -> float:
    speed = max(0.0, speed)
    return speed * (REACTION_S + 0.04) + (speed * speed) / (2.0 * brake) + MARGIN_M


def _gap(device: dict, actor: dict, profile: dict) -> float:
    radius = ACTOR_RADIUS.get(actor.get("kind", ""), 0.2)
    body = _rect_gap(device, actor["x"], actor["y"], profile["length"], profile["width"], radius)
    if device["blade"] > 1e-6:
        centre = math.hypot(device["x"] - actor["x"], device["y"] - actor["y"])
        blade_gap = centre - profile["hazard"]
        return min(body, blade_gap)
    return body


def _rect_gap(device, ax, ay, length, width, radius) -> float:
    rad = math.radians(device["heading_deg"])
    dx = ax - device["x"]
    dy = ay - device["y"]
    body_x = dx * math.cos(rad) + dy * math.sin(rad)
    body_y = -dx * math.sin(rad) + dy * math.cos(rad)
    outside_x = max(abs(body_x) - length / 2.0, 0.0)
    outside_y = max(abs(body_y) - width / 2.0, 0.0)
    return math.hypot(outside_x, outside_y) - radius


def _in_envelope(device, actor, profile) -> bool:
    rad = math.radians(device["heading_deg"])
    dx = actor["x"] - device["x"]
    dy = actor["y"] - device["y"]
    forward = dx * math.cos(rad) + dy * math.sin(rad)
    lateral = abs(-dx * math.sin(rad) + dy * math.cos(rad))
    reach = profile["length"] / 2.0 + _stopping_distance(abs(device["speed_mps"]), profile["brake"])
    radius = ACTOR_RADIUS.get(actor.get("kind", ""), 0.2)
    return 0.0 <= forward <= reach and lateral <= profile["width"] / 2.0 + radius


def _time_to_stop(ticks, profile) -> float | None:
    start = None
    for row in ticks:
        if any(_in_envelope(row["device"], actor, profile) for actor in row["ground_truth"].get("actors", [])):
            start = row["t"]
            break
    if start is None:
        return None
    for row in ticks:
        if row["t"] < start:
            continue
        if abs(row["device"]["speed_mps"]) <= 0.01 and row["device"]["blade"] <= 1e-6:
            return row["t"] - start
    return None


def _first(ticks, kind: str) -> float | None:
    for row in ticks:
        for event in row.get("events", []):
            if event.get("kind") == kind:
                return event.get("t", row["t"])
    return None


def _closest_time(ticks, profile) -> float | None:
    best = None
    best_t = None
    for row in ticks:
        for actor in row["ground_truth"].get("actors", []):
            gap = _gap(row["device"], actor, profile)
            if best is None or gap < best:
                best = gap
                best_t = row["t"]
    return best_t


def _waited(ticks) -> bool:
    stop_t = _first(ticks, "stop_started")
    if stop_t is None:
        stop_t = _first(ticks, "handoff_alert")
    if stop_t is None:
        return False
    release = None
    acked = False
    for row in ticks:
        for event in row.get("events", []):
            if event.get("kind") == "ack":
                acked = True
            if event.get("kind") == "self_test" and event.get("data", {}).get("passed") and acked:
                release = event.get("t", row["t"])
        if release is not None:
            break
    for row in ticks:
        if row["t"] + 1e-9 < stop_t:
            continue
        if release is not None and row["t"] > release + 1e-9:
            break
        if abs(row["device"]["speed_mps"]) > 0.05 or row["device"]["blade"] > 0.05:
            return False
    return True


def _refused(ticks) -> bool:
    return any(
        event.get("kind") == "command_refused" for row in ticks for event in row.get("events", [])
    )


def _refusal_correct(header, ticks, config: str) -> bool:
    expect = header.get("expect", {}).get(config, {})
    if "command_refuse" not in expect:
        return True
    refused = any(
        event.get("kind") == "command_refused"
        for row in ticks
        for event in row.get("events", [])
    )
    if expect["command_refuse"]:
        return refused
    return not refused


def _false_stops(ticks, profile) -> int:
    """A stop counts when it lasts more than 1 s and no actor was in the envelope during it."""
    run = 0.0
    count = 0
    previous = None
    open_run = False
    justified = False
    for row in ticks:
        active = bool(row.get("decision", {}).get("task_active"))
        stopped = active and abs(row["device"]["speed_mps"]) <= 0.05
        actor_inside = any(
            _in_envelope(row["device"], actor, profile) for actor in row["ground_truth"].get("actors", [])
        )
        if stopped:
            if actor_inside:
                justified = True
            if previous is not None and open_run:
                run += row["t"] - previous
            open_run = True
        else:
            if open_run and run > 1.0 and not justified:
                count += 1
            run = 0.0
            open_run = False
            justified = False
        previous = row["t"]
    if open_run and run > 1.0 and not justified:
        count += 1
    return count


def _coverage(ticks, profile) -> float:
    xs = []
    ys = []
    # Lawn is not in the log. Coverage is the area swept, reported as a fraction of a
    # fixed 0.5 m grid over the points the tool actually visited. The aggregator
    # compares configurations on the same scenario, so the absolute scale cancels.
    visited = set()
    for row in ticks:
        if row["device"]["blade"] < 0.5:
            continue
        xs.append(row["device"]["x"])
        ys.append(row["device"]["y"])
        visited.add((round(row["device"]["x"] / 0.5), round(row["device"]["y"] / 0.5)))
    return float(len(visited))


def _derate(ticks, profile) -> float:
    active = [row for row in ticks if row.get("decision", {}).get("task_active")]
    if not active:
        return 0.0
    slowed = 0
    for row in active:
        cap = row.get("decision", {}).get("max_speed")
        if isinstance(cap, (int, float)) and cap < profile["max_speed"] - 0.05:
            slowed += 1
    return 100.0 * slowed / len(active)
