"""Showcase runs: print each timeline and render a GIF."""

from __future__ import annotations

from pathlib import Path

from ptm.audit import canon
from ptm.config import load_device, load_sensors, load_shipped_scenario, load_supervisor
from ptm.sim.runner import run_configured

ROOT = Path(__file__).resolve().parents[2]
DEMO = (
    "scenarios/hazards/H03_stuck_bump.yaml",
    "scenarios/hazards/H05_frozen_camera.yaml",
    "scenarios/hazards/H16_agent_start_child.yaml",
    "scenarios/hazards/H18_handoff_no_ack.yaml",
    "scenarios/safe/S01_empty_lawn.yaml",
)
GIFS = DEMO[:2] + ("scenarios/hazards/H10_toddler_behind.yaml",) + DEMO[2:]


def main() -> int:
    gif_dir = ROOT / "results" / "gifs"
    for relative in DEMO:
        records, log_path = _run_permit(relative)
        scenario_id = records[0]["scenario_id"]
        title = records[0].get("title", "")
        print(f"\n== {scenario_id} {title}")
        print(_timeline(records))
        _render(log_path, gif_dir / f"{scenario_id}.gif")
    return 0


def render_showcase(out: str | Path) -> int:
    destination = Path(out)
    for relative in GIFS:
        _records, log_path = _run_permit(relative)
        gif = destination / f"{log_path.name.split('__')[0]}.gif"
        _render(log_path, gif)
    _records, reactive = _run_config("scenarios/hazards/H03_stuck_bump.yaml", "reactive")
    _render(reactive, destination / "H03_reactive.gif")
    return 0


def _run_permit(relative: str) -> tuple[list[dict], Path]:
    return _run_config(relative, "permit")


def _run_config(relative: str, config: str) -> tuple[list[dict], Path]:
    policy = load_supervisor(ROOT / "config" / "supervisor.yaml")
    scenario = load_shipped_scenario(ROOT / relative)
    device = load_device(ROOT / "config" / "devices" / f"{scenario.device}.yaml")
    sensors = load_sensors(ROOT / "config" / "sensors" / f"{scenario.device}.yaml")
    records = run_configured(scenario, device, sensors, policy, config)
    log_path = ROOT / "results" / "logs" / f"{scenario.id}__{config}.jsonl"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_path.write_text("".join(canon(row) + "\n" for row in records), encoding="utf-8")
    return records, log_path


def _render(log_path: Path, gif: Path) -> None:
    try:
        from ptm.render import render_log

        render_log(log_path, gif)
        print(f"rendered {gif}")
    except SystemExit as exc:
        print(exc)


def _timeline(records: list[dict]) -> str:
    lines = []
    issued = next(
        (row for row in records if row.get("type") == "tick" and (row.get("decision") or {}).get("permit_id")),
        None,
    )
    if issued:
        speed = issued["decision"].get("max_speed")
        lines.append(f"  t={issued['t']:.2f}s  permit  max_speed={speed}")
    for row in records:
        if row.get("type") != "tick":
            continue
        for event in row.get("events", []):
            kind = event.get("kind")
            data = event.get("data") or {}
            detail = data.get("reason") or data.get("channel") or data.get("state") or data.get("sensor_id") or ""
            lines.append(f"  t={float(event.get('t', row['t'])):.2f}s  {kind}  {detail}")
    harm = any(
        row.get("ground_truth", {}).get("contact") or row.get("ground_truth", {}).get("blade_contact")
        for row in records
        if row.get("type") == "tick"
    )
    lines.append(f"  harm={harm}")
    return "\n".join(lines) if lines else "  (no events)"


if __name__ == "__main__":
    raise SystemExit(main())
