"""Top-down GIF of a run. Reads the log and replays the supervisor for the envelope colours."""

from __future__ import annotations

from pathlib import Path

from ptm.replay import load_jsonl


def render_log(path: str | Path, out: str | Path, fps: int = 10) -> Path:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from PIL import Image
    except ImportError as exc:
        raise SystemExit("rendering needs the render extra: pip install -e '.[render]'") from exc

    records = load_jsonl(path)
    ticks = [row for row in records if row.get("type") == "tick"]
    header = records[0]
    frames = ticks[:: max(1, int(round(50 / fps)))] or ticks[:1]
    images = []
    for row in frames:
        figure, axis = plt.subplots(figsize=(6.4, 4.8), dpi=80)
        _draw(axis, row, header)
        figure.canvas.draw()
        width, height = figure.canvas.get_width_height()
        buffer = figure.canvas.buffer_rgba()
        image = Image.frombytes("RGBA", (width, height), buffer).convert("RGB")
        images.append(image)
        plt.close(figure)
    destination = Path(out)
    destination.parent.mkdir(parents=True, exist_ok=True)
    images[0].save(
        destination,
        save_all=True,
        append_images=images[1:],
        duration=int(1000 / fps),
        loop=0,
    )
    return destination


def _draw(axis, row: dict, header: dict) -> None:
    device = row["device"]
    axis.set_aspect("equal")
    axis.set_title(f"{header.get('scenario_id', '')}  t={row['t']:.1f}s")
    for actor in row.get("ground_truth", {}).get("actors", []):
        axis.plot(actor["x"], actor["y"], "o", color="#c45c26", markersize=6)
    axis.plot(device["x"], device["y"], "s", color="#1f4b3a", markersize=8)
    decision = row.get("decision", {})
    permit = decision.get("permit_id")
    colour = "#2e7d32" if permit else "#b71c1c"
    axis.plot([0.0, 2.0 if permit else 0.4], [-0.6, -0.6], color=colour, linewidth=8)
    health = decision.get("health") or {}
    axis.text(0.0, -1.1, " ".join(f"{name[:4]}:{state[:1]}" for name, state in list(health.items())[:4]), fontsize=7)
    alerts = [event.get("data", {}).get("channel", "") for event in row.get("events", []) if event.get("kind") == "handoff_alert"]
    if alerts:
        axis.text(0.0, -1.6, "alert " + ",".join(alerts), fontsize=7, color="#b71c1c")
    axis.set_xlim(-1, 18)
    axis.set_ylim(-2, 12)
    axis.set_xlabel("m")
