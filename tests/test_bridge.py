"""Home Assistant bridge against a mocked REST client."""

from __future__ import annotations

from ptm.bridges.homeassistant import HomeAssistantBridge


class Response:
    def __init__(self, payload: dict, status: int = 200):
        self._payload = payload
        self.status_code = status

    def json(self):
        return self._payload

    def raise_for_status(self):
        if self.status_code >= 400:
            raise RuntimeError(f"HTTP {self.status_code}")


class FakeClient:
    def __init__(self, camera: dict):
        self.camera = camera
        self.posts: list[str] = []

    def get(self, url, headers=None):
        assert headers["Authorization"] == "Bearer test-token"
        assert url.endswith("/api/states/camera.living_room")
        return Response(self.camera)

    def post(self, url, headers=None, json=None):
        assert json["entity_id"] == "vacuum.living_room"
        self.posts.append(url)
        return Response([])


def _bridge(camera: dict) -> tuple[HomeAssistantBridge, FakeClient]:
    client = FakeClient(camera)
    bridge = HomeAssistantBridge(
        "vacuum.living_room",
        "camera.living_room",
        client,
        base_url="http://ha.local:8123",
        token="test-token",
    )
    return bridge, client


def test_stale_camera_refuses_and_a_person_refuses():
    stale, _client = _bridge(
        {"state": "clear", "attributes": {"last_changed_s": 0.0, "person_detected": False}}
    )
    result = stale.consider_start(now_s=10.0)
    assert result.ok is False
    assert "stale" in result.reason

    occupied, _client = _bridge(
        {"state": "person", "attributes": {"last_changed_s": 9.5, "person_detected": True}}
    )
    result = occupied.consider_start(now_s=10.0)
    assert result.ok is False
    assert "person" in result.reason


def test_clear_camera_allows_and_a_lapse_sends_pause_then_home():
    bridge, client = _bridge(
        {"state": "clear", "attributes": {"last_changed_s": 9.8, "person_detected": False}}
    )
    assert bridge.consider_start(now_s=10.0).ok is True
    result = bridge.on_permit_lapse()
    assert result.ok is True
    assert result.latency_s is not None and result.latency_s >= 0
    assert client.posts[0].endswith("/api/services/vacuum/pause")
    assert client.posts[1].endswith("/api/services/vacuum/return_to_base")
