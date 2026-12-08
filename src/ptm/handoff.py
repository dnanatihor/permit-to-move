"""Escalation ladder. The device never resumes on a timeout."""

from __future__ import annotations

from ptm.config import HandoffPolicy
from ptm.types import Event

IDLE = "IDLE"
STOPPED = "STOPPED"
ACKED = "ACKED"
SELF_TEST = "SELF_TEST"
RESUMABLE = "RESUMABLE"


class Handoff:
    def __init__(self, policy: HandoffPolicy):
        self.policy = policy
        self.phase = IDLE
        self.t_stop: float | None = None
        self.reason = ""
        self.sent: list[str] = []
        self.self_test_passed: bool | None = None

    @property
    def active(self) -> bool:
        return self.phase != IDLE

    def can_resume(self) -> bool:
        return self.phase == RESUMABLE

    def on_stop(self, t: float, reason: str) -> list[Event]:
        if self.phase != IDLE:
            return []
        self.phase = STOPPED
        self.t_stop = t
        self.reason = reason
        self.self_test_passed = None
        return [Event(t, "stop_started", {"reason": reason})] + self._due(t)

    def tick(self, t: float) -> list[Event]:
        if self.phase != STOPPED or self.t_stop is None:
            return []
        return self._due(t)

    def acknowledge(self, t: float, health) -> list[Event]:
        """A person acknowledged. Self-test runs immediately. Failure stays stopped."""
        if self.phase != STOPPED:
            return []
        self.phase = ACKED
        events = [Event(t, "ack", {"source": "local"})]
        self.phase = SELF_TEST
        results = dict(health.self_test(t))
        passed = all(results.values()) if results else False
        self.self_test_passed = passed
        events.append(Event(t, "self_test", {"passed": passed, "sensors": results}))
        if passed:
            self.phase = RESUMABLE
        else:
            self.phase = STOPPED
        return events

    def mark_resumed(self, t: float) -> list[Event]:
        if self.phase != RESUMABLE:
            return []
        self.phase = IDLE
        self.t_stop = None
        self.sent = []
        self.self_test_passed = None
        return [Event(t, "resume", {})]

    def _due(self, t: float) -> list[Event]:
        assert self.t_stop is not None
        events = []
        elapsed = t - self.t_stop
        for step in self.policy.ladder:
            if step.channel in self.sent:
                continue
            if elapsed + 1e-9 >= step.after_s:
                self.sent.append(step.channel)
                events.append(Event(t, "handoff_alert", {"channel": step.channel}))
        return events
