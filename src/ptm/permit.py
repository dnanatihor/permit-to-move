"""Short-lived permits. If nobody renews one, it expires and motion stops."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class Permit:
    id: int
    issued_t: float
    expires_t: float
    max_speed: float
    blade_allowed: bool

    def valid_at(self, t: float) -> bool:
        return t < self.expires_t


class PermitIssuer:
    def __init__(self, ttl_s: float):
        self.ttl_s = ttl_s
        self._next_id = 1
        self.current: Permit | None = None

    def issue(self, t: float, max_speed: float, blade_allowed: bool) -> Permit:
        permit = Permit(
            id=self._next_id,
            issued_t=t,
            expires_t=t + self.ttl_s,
            max_speed=max(0.0, max_speed),
            blade_allowed=bool(blade_allowed),
        )
        self._next_id += 1
        self.current = permit
        return permit

    def active(self, t: float) -> Permit | None:
        if self.current is None or not self.current.valid_at(t):
            return None
        return self.current
