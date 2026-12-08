"""`ptm` command line."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

from ptm.audit import canon
from ptm.config import load_device, load_sensors, load_shipped_scenario, load_supervisor
from ptm.replay import replay_log
from ptm.sim.runner import run_configured


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="ptm")
    sub = parser.add_subparsers(dest="command")

    run = sub.add_parser("run", help="Run one scenario")
    run.add_argument("scenario")
    run.add_argument("--config", default="permit")
    run.add_argument("--log", required=True)

    replay = sub.add_parser("replay", help="Replay a log through the supervisor")
    replay.add_argument("log")
    replay.add_argument("--config", default=None, help="Supervisor policy for a counterfactual replay")

    render = sub.add_parser("render", help="Render a run log to a GIF")
    render.add_argument("log")
    render.add_argument("--out", required=True)

    imported = sub.add_parser("import", help="Convert a device CSV into a run log")
    imported.add_argument("csv")
    imported.add_argument("--out", required=True)
    imported.add_argument("--scenario", default=None)

    mcp = sub.add_parser("mcp", help="Serve the agent tools over stdio MCP")
    mcp.add_argument("--scenario", required=True)

    sub.add_parser("demo", help="Run the showcase scenarios")
    showcase = sub.add_parser("render-showcase", help="Render the showcase GIFs")
    showcase.add_argument("--out", default="results/gifs")

    bridge = sub.add_parser("bridge", help="Supervise a real device")
    bridge.add_argument("target", choices=["ha"])
    bridge.add_argument("--entity", required=True)
    bridge.add_argument("--camera", default="camera.living_room")

    args = parser.parse_args(argv)
    if args.command == "run":
        return _run(args)
    if args.command == "replay":
        return _replay(args)
    if args.command == "render":
        from ptm.render import render_log

        render_log(args.log, args.out)
        print(args.out)
        return 0
    if args.command == "import":
        return _import_csv(args.csv, args.out, args.scenario)
    if args.command == "mcp":
        from ptm.mcp_server import serve

        return serve(args.scenario)
    if args.command == "demo":
        from ptm.demo import main as demo_main

        return demo_main()
    if args.command == "render-showcase":
        from ptm.demo import render_showcase

        return render_showcase(args.out)
    if args.command == "bridge":
        return _bridge(args)
    parser.print_help()
    return 2


def _bridge(args) -> int:
    import time

    from ptm.bridges.homeassistant import HomeAssistantBridge

    bridge = HomeAssistantBridge.from_env(args.entity, args.camera)
    result = bridge.consider_start(time.time())
    print(result.reason or "Start would be allowed.")
    if result.ok:
        return 0
    stopped = bridge.on_permit_lapse()
    if stopped.latency_s is not None:
        print(f"{stopped.reason} latency {stopped.latency_s * 1000:.0f} ms")
    else:
        print(stopped.reason)
    return 1


def _run(args) -> int:
    scenario = load_shipped_scenario(args.scenario)
    root = Path(__file__).resolve().parents[2] / "config"
    device = load_device(root / "devices" / f"{scenario.device}.yaml")
    sensors = load_sensors(root / "sensors" / f"{scenario.device}.yaml")
    policy = load_supervisor(root / "supervisor.yaml")
    records = run_configured(scenario, device, sensors, policy, args.config)
    text = "".join(canon(row) + "\n" for row in records)
    destination = Path(args.log)
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(text, encoding="utf-8")
    print(destination)
    return 0


def _replay(args) -> int:
    result = replay_log(args.log, args.config)
    print(result.message)
    return 0 if result.ok else 1


def _import_csv(csv_path: str, out: str, scenario: str | None) -> int:
    """Convert t,sensor_id,value,t_sent rows into a JSONL log."""
    scenario_id = "S01"
    if scenario:
        scenario_id = load_shipped_scenario(scenario).id
    ticks: dict[float, list[dict]] = {}
    with open(csv_path, encoding="utf-8", newline="") as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            t = float(row["t"])
            value = _parse_value(row["value"])
            ticks.setdefault(t, []).append(
                {
                    "sensor_id": row["sensor_id"],
                    "seq": len(ticks[t]),
                    "t_sent": float(row["t_sent"]) if row.get("t_sent") else t,
                    "t_recv": t,
                    "value": value,
                    "frame_hash": value.get("frame_hash") if isinstance(value, dict) else None,
                }
            )
    records = [{"type": "header", "scenario_id": scenario_id, "device": "mower", "config": "permit", "seed": 0, "version": "import"}]
    for index, t in enumerate(sorted(ticks)):
        records.append(
            {
                "type": "tick",
                "tick": index,
                "t": t,
                "sensors": ticks[t],
                "commands": [],
                "events": [],
                "decision": {
                    "permit_id": None,
                    "max_speed": 0.0,
                    "blade_allowed": False,
                    "health": {},
                    "handoff": "IDLE",
                    "task_active": False,
                },
                "device": {"x": 0.0, "y": 0.0, "heading_deg": 0.0, "speed_mps": 0.0, "blade": 0.0},
                "ground_truth": {"actors": [], "contact": False, "blade_contact": False},
            }
        )
    destination = Path(out)
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text("".join(canon(row) + "\n" for row in records), encoding="utf-8")
    print(destination)
    return 0


def _parse_value(text: str):
    lowered = text.strip().lower()
    if lowered == "true":
        return True
    if lowered == "false":
        return False
    try:
        return float(text) if "." in text or "e" in lowered else int(text)
    except ValueError:
        return json.loads(text)


if __name__ == "__main__":
    raise SystemExit(main())
