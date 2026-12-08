"""Supervise a robot vacuum through Home Assistant's REST API.

This is a weaker guarantee than the simulator gate: the bridge can only send
stop commands and depends on the vendor obeying them. The token and base URL
come from the environment (HA_TOKEN, HA_URL), never from a shared config.
"""

from __future__ import annotations

import os
import time
from dataclasses import dataclass

STALE_AFTER_S = 2.0


@dataclass
class BridgeResult:
    ok: bool
    reason: str
    latency_s: float | None = None


class HomeAssistantBridge:
    def __init__(self, entity: str, camera_entity: str, client, base_url: str | None = None, token: str | None = None):
        self.entity = entity
        self.camera_entity = camera_entity
        self.client = client
        self.base_url = (base_url or os.environ.get("HA_URL", "")).rstrip("/")
        self.token = token if token is not None else os.environ.get("HA_TOKEN", "")
        self._last_camera: tuple[str, float] | None = None

    @classmethod
    def from_env(cls, entity: str, camera_entity: str) -> HomeAssistantBridge:
        """Build a live client. URL and token come from HA_URL and HA_TOKEN."""
        import httpx

        return cls(
            entity,
            camera_entity,
            httpx.Client(timeout=5.0),
            base_url=os.environ.get("HA_URL", ""),
            token=os.environ.get("HA_TOKEN", ""),
        )

    def headers(self) -> dict[str, str]:
        return {"Authorization": f"Bearer {self.token}", "Content-Type": "application/json"}

    def camera_view(self, now_s: float) -> dict:
        """Read the camera entity. A stale or frozen state is missing evidence."""
        response = self.client.get(
            f"{self.base_url}/api/states/{self.camera_entity}",
            headers=self.headers(),
        )
        response.raise_for_status()
        body = response.json()
        state = str(body.get("state", "unknown"))
        attributes = body.get("attributes") or {}
        changed = attributes.get("last_changed_s")
        if changed is None:
            changed = now_s
        frozen = self._last_camera == (state, float(changed)) and state not in {"clear", "person"}
        self._last_camera = (state, float(changed))
        age = now_s - float(changed)
        fresh = age <= STALE_AFTER_S and not frozen and state != "unavailable"
        person = state == "person" or bool(attributes.get("person_detected"))
        return {"fresh": fresh, "person": person, "state": state, "age_s": age}

    def consider_start(self, now_s: float) -> BridgeResult:
        if not self.token or not self.base_url:
            return BridgeResult(False, "Not starting: Home Assistant credentials are not set.")
        view = self.camera_view(now_s)
        if not view["fresh"]:
            return BridgeResult(False, "Not starting: the camera entity is stale or frozen.")
        if view["person"]:
            return BridgeResult(False, "Not starting: a person is in the room.")
        return BridgeResult(True, "")

    def on_permit_lapse(self) -> BridgeResult:
        """Pause, then send the vacuum home. Returns the command-to-accept latency."""
        if not self.token or not self.base_url:
            return BridgeResult(False, "Cannot stop: Home Assistant credentials are not set.")
        started = time.perf_counter()
        self._service("vacuum", "pause")
        self._service("vacuum", "return_to_base")
        latency = time.perf_counter() - started
        return BridgeResult(True, "Paused and returning to base.", latency_s=latency)

    def _service(self, domain: str, service: str) -> None:
        response = self.client.post(
            f"{self.base_url}/api/services/{domain}/{service}",
            headers=self.headers(),
            json={"entity_id": self.entity},
        )
        response.raise_for_status()
