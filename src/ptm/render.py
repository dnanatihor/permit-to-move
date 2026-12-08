"""Top-down GIF of a run. Reads the log; envelope colours come from replaying it."""

from __future__ import annotations

from pathlib import Path

from ptm.geometry import rect_corners
from ptm.replay import load_jsonl, prepare, step_row


def render_log(path: str | Path, out: str | Path, fps: int = 10) -> Path:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.patches import Circle, Polygon
        from PIL import Image
    except ImportError as exc:
        raise SystemExit("rendering needs the render extra: pip install -e '.[render]'") from exc

    records = load_jsonl(path)
    header = records[0]
    ticks = [row for row in records if row.get("type") == "tick"]
    if not ticks:
        raise SystemExit(f"{path} has no ticks")
    step = max(1, int(round(50 / fps)))
    scenario = device = supervisor = None
    try:
        scenario, device, supervisor = prepare(header)
    except FileNotFoundError:
        scenario = device = supervisor = None

    frames = []
    alerts: list[str] = []
    for row in ticks:
        decision = row.get("decision") or {}
        cells: list[tuple[float, float, bool]] = []
        if supervisor is not None and scenario is not None:
            decision = step_row(supervisor, scenario, row)
            if row["tick"] % step == 0:
                cells = supervisor.prover.coloured_cells(
                    supervisor.pose,
                    max(supervisor.speed, 0.0),
                    supervisor.turn_rate,
                    supervisor.health,
                    supervisor.world.brake_factor(supervisor.pose.x, supervisor.pose.y),
                )
        if row["tick"] % step != 0:
            continue
        for event in row.get("events", []):
            kind = event.get("kind")
            if kind in {"handoff_alert", "command_refused", "permit_lapse"}:
                detail = (event.get("data") or {}).get("channel") or (event.get("data") or {}).get("reason") or ""
                alerts.append(f"{float(event.get('t', row['t'])):.0f}s {kind} {detail}".strip())
        frames.append((row, decision, cells, list(alerts[-3:])))

    images = []
    for row, decision, cells, timeline in frames:
        figure, axis = plt.subplots(figsize=(6.4, 4.8), dpi=72)
        bounds = _draw(axis, row, header, decision, cells, timeline, scenario, device, Polygon, Circle)
        axis.set_xlim(bounds[0], bounds[1])
        axis.set_ylim(bounds[2], bounds[3])
        figure.subplots_adjust(top=0.78, bottom=0.16)
        figure.canvas.draw()
        width, height = figure.canvas.get_width_height()
        image = Image.frombytes("RGBA", (width, height), figure.canvas.buffer_rgba()).convert("RGB")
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


def _draw(axis, row, header, decision, cells, timeline, scenario, device, polygon_cls, circle_cls):
    from matplotlib.lines import Line2D

    axis.set_aspect("equal")
    health = decision.get("health") or {}
    names = list(health.items())
    mid = (len(names) + 1) // 2
    badges = "\n".join(
        "  ".join(f"{name}:{state}" for name, state in group) for group in (names[:mid], names[mid:]) if group
    )
    title = f"{header.get('scenario_id', '')}  t={row['t']:.1f}s"
    if timeline:
        title += "\n" + " | ".join(timeline)
    if badges:
        title += "\n" + badges
    axis.set_title(title, fontsize=8)
    lawn = scenario.world.lawn if scenario is not None else []
    if lawn:
        axis.add_patch(polygon_cls(lawn, closed=True, facecolor="#dcead4", edgecolor="#1f4b3a", lw=1))
        for obstacle in scenario.world.obstacles:
            if obstacle.center and obstacle.radius_m:
                axis.add_patch(
                    circle_cls(obstacle.center, obstacle.radius_m, facecolor="#9aa0a6", edgecolor="#5f6368")
                )
            elif obstacle.polygon:
                axis.add_patch(polygon_cls(obstacle.polygon, closed=True, facecolor="#9aa0a6", edgecolor="#5f6368"))
    proven_x, proven_y, open_x, open_y = [], [], [], []
    for x, y, clear in cells:
        (proven_x if clear else open_x).append(x)
        (proven_y if clear else open_y).append(y)
    if open_x:
        axis.scatter(open_x, open_y, c="#c62828", s=8, marker="s", linewidths=0)
    if proven_x:
        axis.scatter(proven_x, proven_y, c="#2e7d32", s=8, marker="s", linewidths=0)
    for actor in row.get("ground_truth", {}).get("actors", []):
        axis.plot(actor["x"], actor["y"], "o", color="#c45c26", markersize=7)
    pose = row["device"]
    if device is not None:
        corners = rect_corners(
            pose["x"],
            pose["y"],
            pose["heading_deg"],
            device.footprint.length_m,
            device.footprint.width_m,
        )
        axis.add_patch(polygon_cls(corners, closed=True, facecolor="#1f4b3a", edgecolor="#0d2818"))
    else:
        axis.plot(pose["x"], pose["y"], "s", color="#1f4b3a", markersize=8)
    xs = [point[0] for point in lawn] or [pose["x"]]
    ys = [point[1] for point in lawn] or [pose["y"]]
    xmin, xmax = min(xs) - 0.4, max(xs) + 0.4
    ymin, ymax = min(ys) - 0.4, max(ys) + 0.4
    valid = bool(decision.get("permit_id"))
    colour = "#2e7d32" if valid else "#b71c1c"
    axis.add_line(Line2D([0.02, 0.22 if valid else 0.08], [-0.12, -0.12], transform=axis.transAxes, color=colour, lw=8, clip_on=False))
    axis.text(0.24, -0.14, "permit" if valid else "no permit", transform=axis.transAxes, fontsize=8, color=colour, clip_on=False, va="center")
    axis.set_xlabel("m")
    return xmin, xmax, ymin, ymax
