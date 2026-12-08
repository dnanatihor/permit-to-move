"""StopBench: the hazards are real, and permit harms only in the known gaps."""

from __future__ import annotations

from pathlib import Path

from stopbench.oracle import KNOWN_GAP
from stopbench.run import run_bench

ROOT = Path(__file__).resolve().parents[1]


def test_benchmark_matches_the_permit_targets(tmp_path: Path):
    rows, code = run_bench(tmp_path, ROOT)
    assert code == 0
    assert len(rows) == 34 * 4
    hazards = [row for row in rows if row["config"] == "reactive" and not row["safe"]]
    assert sum(1 for row in hazards if row["harm"]) >= 20
    permit = [row for row in rows if row["config"] == "permit"]
    harmed = {row["scenario_id"] for row in permit if row["harm"]}
    assert harmed == set(KNOWN_GAP)
    assert all(row["false_stops"] == 0 for row in permit if row["safe"])
    h18 = next(row for row in permit if row["scenario_id"] == "H18")
    assert h18["waited_for_human"] is True
    refused = [row for row in permit if row["scenario_id"] in {"H16", "H17", "H19", "H23"}]
    assert all(row["command_refused"] for row in refused)
