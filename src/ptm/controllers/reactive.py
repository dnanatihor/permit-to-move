"""Stop the spinning tool when the camera reports a person inside 1.5 m."""

from __future__ import annotations

from ptm.types import ActuatorCmd

PERSON_RANGE_M = 1.5


def person_within(camera_value, distance_m: float = PERSON_RANGE_M, min_confidence: float = 0.5) -> bool:
    if not isinstance(camera_value, dict):
        return False
    for detection in camera_value.get("detections", []):
        if float(detection.get("confidence", 0.0)) < min_confidence:
            continue
        if float(detection.get("distance_m", 1e9)) <= distance_m:
            return True
    return False


def apply_reactive(command: ActuatorCmd, camera_value, min_confidence: float = 0.5) -> ActuatorCmd:
    if person_within(camera_value, PERSON_RANGE_M, min_confidence):
        return ActuatorCmd(command.speed_mps, command.turn_rate_dps, False)
    return command
