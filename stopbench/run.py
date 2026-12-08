"""Run every scenario under every configuration and write the StopBench outputs."""

from __future__ import annotations

import argparse
import json
from pathlib import Path

from ptm.audit import canon
from ptm.config import load_device, load_sensors, load_shipped_scenario, load_supervisor
from ptm.controllers import CONFIGS
from ptm.replay import replay_log
from ptm.sim.runner import run_configured

from stopbench.metrics import summarise
from stopbench.oracle import KNOWN_GAP, score_records

ROOT = Path(__file__).resolve().parents[1]


def scenario_paths(root: Path | None = None) -> list[Path]:
    base = root or ROOT
    hazards = sorted((base / "scenarios" / "hazards").glob("H*.yaml"))
    safe = sorted((base / "scenarios" / "safe").glob("S*.yaml"))
    return hazards + safe


def run_bench(out_dir: str | Path, root: Path | None = None) -> tuple[list[dict], int]:
    root = root or ROOT
    out = Path(out_dir)
    log_dir = out / "logs"
    log_dir.mkdir(parents=True, exist_ok=True)
    policy = load_supervisor(root / "config" / "supervisor.yaml")
    devices = {
        "mower": load_device(root / "config" / "devices" / "mower.yaml"),
        "vacuum": load_device(root / "config" / "devices" / "vacuum.yaml"),
    }
    sensors = {
        "mower": load_sensors(root / "config" / "sensors" / "mower.yaml"),
        "vacuum": load_sensors(root / "config" / "sensors" / "vacuum.yaml"),
    }
    rows: list[dict] = []
    exit_code = 0
    for path in scenario_paths(root):
        scenario = load_shipped_scenario(path)
        device = devices[scenario.device]
        suite = sensors[scenario.device]
        for config in CONFIGS:
            records = run_configured(scenario, device, suite, policy, config)
            log_path = log_dir / f"{scenario.id}__{config}.jsonl"
            text = "".join(canon(record) + "\n" for record in records)
            log_path.write_text(text, encoding="utf-8")
            row = score_records(records)
            rows.append(row)
            if config == "permit":
                if row["harm"] and scenario.id not in KNOWN_GAP:
                    exit_code = 1
                if row["safe"] and row["false_stops"]:
                    exit_code = 1
                replayed = replay_log(log_path)
                if not replayed.ok:
                    exit_code = 1
                    print(f"{scenario.id} replay failed: {replayed.message}")
    (out / "stopbench.json").write_text(json.dumps(rows, indent=2) + "\n", encoding="utf-8")
    (out / "stopbench.md").write_text(summarise(rows), encoding="utf-8")
    print(summarise(rows))
    return rows, exit_code


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="stopbench.run")
    parser.add_argument("--out", default="results")
    args = parser.parse_args(argv)
    _rows, code = run_bench(args.out)
    return code


if __name__ == "__main__":
    raise SystemExit(main())
