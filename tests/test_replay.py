"""Golden logs replay exactly. A tampered log fails at that tick. A stricter policy lapses."""

from __future__ import annotations

import json
from pathlib import Path

import yaml
from ptm.replay import replay_log

ROOT = Path(__file__).resolve().parents[1]
GOLDEN = ROOT / "logs" / "golden"


def test_every_golden_log_replays():
    logs = sorted(GOLDEN.glob("*.jsonl"))
    assert logs
    for path in logs:
        result = replay_log(path)
        assert result.ok, result.message
        assert result.mode == "exact"


def test_a_tampered_log_fails_at_the_edited_tick(tmp_path: Path):
    original = json.loads((GOLDEN / "S01__permit.jsonl").read_text(encoding="utf-8").splitlines()[40])
    rows = [json.loads(line) for line in (GOLDEN / "S01__permit.jsonl").read_text(encoding="utf-8").splitlines() if line]
    target = next(row for row in rows if row.get("tick") == 40)
    target["decision"]["max_speed"] = 9.0
    path = tmp_path / "tampered.jsonl"
    path.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")
    result = replay_log(path)
    assert result.ok is False
    assert result.tick == 40
    assert original["decision"]["max_speed"] != 9.0


def test_counterfactual_replay_reports_a_lapse_time(tmp_path: Path):
    policy = yaml.safe_load((ROOT / "config" / "supervisor.yaml").read_text(encoding="utf-8"))
    policy["coverage"]["sources_for_full_speed"] = 9
    path = tmp_path / "strict.yaml"
    path.write_text(yaml.safe_dump(policy), encoding="utf-8")
    result = replay_log(GOLDEN / "S01__permit.jsonl", path)
    assert result.ok
    assert result.mode == "counterfactual"
    assert result.message.startswith("would have lapsed the permit at t=")
    assert result.t is not None and result.t > 0
