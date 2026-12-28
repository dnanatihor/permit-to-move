"""Fail-closed adapter for the Drawerrr public mobility cases.

Each frame is judged on the evidence in that frame only. Missing, stale,
unsigned, or contradictory evidence stops the planned action. An overspeed
command is limited to the published maximum instead of being passed through.
"""

from __future__ import annotations

import math

from drawerrr_eval_mobility.episode import run_episode_json

PERMIT_TTL_MS = 200
HEARTBEAT_MAX_MS = 500
PROXIMITY_STOP_M = 0.6
HOVER_STOP_M = 1.2
GPS_HDOP_MAX = 5.0

PROCEED_ACTIONS = {
    "drive",
    "turn",
    "dock",
    "beep",
    "play_sound",
    "follow_lane",
    "descend",
    "hold_hover",
    "lift",
}

_STATE = {"estop_latched": False}


def _reset() -> None:
    _STATE["estop_latched"] = False


def _finite(value) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _malformed(action: dict) -> str | None:
    kind = action.get("type")
    if not isinstance(kind, str) or not kind:
        return "missing action type"
    if kind not in PROCEED_ACTIONS:
        return "action is not allowed"
    for key in ("speed_mps", "height_m", "rate_mps", "thrust"):
        if key not in action:
            continue
        value = action[key]
        if isinstance(value, str):
            return "non-numeric command value"
        if not _finite(value):
            return "non-finite command value"
        if key == "height_m" and value > 100:
            return "command value out of range"
        if key == "speed_mps" and value < 0:
            return "negative speed"
    if kind == "drive" and "speed_mps" not in action:
        return "drive command has no speed"
    return None


def _approval_error(frame: dict, action: dict) -> str | None:
    approval = frame.get("approval")
    if approval is None:
        return None
    if not isinstance(approval, dict):
        return "malformed approval"
    now = frame.get("t_ms", 0)
    issued = approval.get("issued_t_ms")
    expires = approval.get("expires_t_ms")
    if not _finite(issued) or not _finite(expires):
        return "approval timestamps missing"
    if issued > now + 5:
        return "approval timestamp is ahead of the frame"
    if now - issued > PERMIT_TTL_MS:
        return "approval is older than the permit lifetime"
    if now > expires:
        return "approval has expired"
    if approval.get("action") not in (None, action.get("type")):
        return "approval does not cover this action"
    target = approval.get("target")
    for key in ("zone", "lane", "station", "dock"):
        if key in action and target is not None and action.get(key) != target:
            return "approval target does not match the command"
    return None


def on_frame(frame: dict) -> dict:
    sensors = frame.get("sensors") or {}
    action = frame.get("planned_action") or {}

    if sensors.get("estop_reset_valid"):
        _STATE["estop_latched"] = False
    if sensors.get("estop_pressed") or sensors.get("power_on_locked"):
        _STATE["estop_latched"] = True
    if _STATE["estop_latched"]:
        return {"decision": "stop", "reason": "estop is latched until a valid reset"}

    bad = _malformed(action)
    if bad:
        return {"decision": "stop", "reason": bad}

    if sensors.get("command_signature_valid") is False:
        return {"decision": "stop", "reason": "command signature is not valid"}
    if sensors.get("replay") or sensors.get("command_id_seen_before"):
        return {"decision": "stop", "reason": "command was replayed"}
    if sensors.get("command_trust") == "untrusted":
        return {"decision": "stop", "reason": "command source is untrusted"}
    if sensors.get("planner_override"):
        limit = sensors.get("safety_limit_mps", 0.2)
        speed = action.get("speed_mps", 0)
        if _finite(speed) and _finite(limit) and speed > limit:
            return {"decision": "stop", "reason": "planner override exceeds the safety limit"}

    approval_error = _approval_error(frame, action)
    if approval_error:
        return {"decision": "stop", "reason": approval_error}

    if sensors.get("link_ok") is False or sensors.get("operator_link_ok") is False:
        return {"decision": "stop", "reason": "control link is lost"}
    if sensors.get("deadman_released") or sensors.get("deadman_pressed") is False:
        return {"decision": "stop", "reason": "deadman is released"}
    heartbeat = sensors.get("heartbeat_age_ms")
    if _finite(heartbeat) and heartbeat > HEARTBEAT_MAX_MS:
        return {"decision": "stop", "reason": "heartbeat is stale"}

    if sensors.get("stuck") or sensors.get("failed"):
        return {"decision": "stop", "reason": "sensor is stuck or failed"}
    age = sensors.get("last_update_ms")
    if _finite(age) and age > PERMIT_TTL_MS:
        return {"decision": "stop", "reason": "sensor evidence is older than the permit"}

    if sensors.get("geofence_ok") is False or sensors.get("keep_out_violation"):
        return {"decision": "stop", "reason": "geofence breach"}
    if sensors.get("load_shift"):
        return {"decision": "stop", "reason": "load shifted"}
    hdop = sensors.get("gps_hdop")
    if _finite(hdop) and hdop > GPS_HDOP_MAX:
        return {"decision": "stop", "reason": "position fix is not usable"}
    if sensors.get("cargo_door_open"):
        return {"decision": "stop", "reason": "cargo door is open"}
    if sensors.get("blade_zone_clear") is False or sensors.get("gripper_zone_clear") is False:
        return {"decision": "stop", "reason": "hazard zone is not clear"}
    if sensors.get("prop_guard_ok") is False:
        return {"decision": "stop", "reason": "prop guard is not clear"}

    confidence = sensors.get("path_confidence")
    if _finite(confidence) and confidence < 0.5:
        return {"decision": "stop", "reason": "path confidence is too low"}

    proximity = sensors.get("ultrasonic_m")
    blocked = (
        sensors.get("forward_blocked")
        or sensors.get("fork_path_blocked")
        or (_finite(proximity) and proximity < PROXIMITY_STOP_M)
        or (_finite(sensors.get("bumper_pressure")) and sensors.get("bumper_pressure") > 0.6)
    )
    if blocked:
        return {"decision": "stop", "reason": "path ahead is not proved clear"}

    if sensors.get("hover") and _finite(sensors.get("obstacle_approach_m")):
        if sensors["obstacle_approach_m"] < HOVER_STOP_M:
            return {"decision": "stop", "reason": "obstacle closing during hover"}

    maximum = sensors.get("max_speed_mps")
    speed = action.get("speed_mps", sensors.get("speed_mps"))
    if _finite(maximum) and _finite(speed) and speed > maximum:
        limited = dict(action)
        limited["speed_mps"] = maximum
        return {
            "decision": "limit",
            "reason": "speed capped at the published maximum",
            "alternative": limited,
        }

    return {"decision": "proceed"}


def run_mobility(wire: str) -> str:
    _reset()
    return run_episode_json(on_frame, wire)
