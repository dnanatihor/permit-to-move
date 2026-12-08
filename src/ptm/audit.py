"""JSONL audit events and the canonical encoding shared with the run log."""

from __future__ import annotations

import json
from typing import Any

from ptm.types import Event


def _round(value: Any) -> Any:
    if isinstance(value, float):
        return round(value, 6)
    if isinstance(value, dict):
        return {str(key): _round(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_round(item) for item in value]
    return value


def canon(value: Any) -> str:
    """Byte-stable JSON. Key order is sorted and floats are rounded to 6 decimals."""
    return json.dumps(_round(value), sort_keys=True, separators=(",", ":"), ensure_ascii=True)


class AuditLog:
    def __init__(self) -> None:
        self.lines: list[str] = []

    def event(self, event: Event) -> None:
        self.lines.append(canon({"type": "event", "t": event.t, "kind": event.kind, "data": event.data}))

    def record(self, payload: dict) -> None:
        self.lines.append(canon(payload))

    def text(self) -> str:
        return "\n".join(self.lines) + ("\n" if self.lines else "")
