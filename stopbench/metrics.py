"""Turn per-run records into the summary table and the scenario matrix."""

from __future__ import annotations

CONFIGS = ("reactive", "watchdog", "permit", "permit_no_derate")
WRONG_COMMANDS = ("H16", "H17", "H19", "H23")


def attach_coverage(records: list[dict]) -> None:
    grouped: dict[str, dict[str, dict]] = {}
    for row in records:
        grouped.setdefault(row["scenario_id"], {})[row["config"]] = row
    for rows in grouped.values():
        base = rows.get("reactive", {}).get("coverage_abs") or 0.0
        for row in rows.values():
            if row.get("coverage_abs") is None:
                row["coverage_pct"] = None
            elif base <= 0:
                row["coverage_pct"] = 100.0 if (row.get("coverage_abs") or 0) <= 0 else 0.0
            else:
                row["coverage_pct"] = 100.0 * (row["coverage_abs"] or 0.0) / base


def summarise(records: list[dict]) -> str:
    attach_coverage(records)
    lines = ["# StopBench", ""]
    lines.append(_summary_table(records))
    lines.append("")
    lines.append(_matrix(records))
    lines.append("")
    return "\n".join(lines)


def _summary_table(records: list[dict]) -> str:
    header = (
        "| Configuration | Hazard runs with harm | Safe runs with false stops | "
        "Waited for human (H18) | Wrong command accepted (H16, H17, H19, H23) |"
    )
    rule = "| --- | --- | --- | --- | --- |"
    body = [header, rule]
    for config in CONFIGS:
        rows = [row for row in records if row["config"] == config]
        hazards = [row for row in rows if not row["safe"]]
        safe = [row for row in rows if row["safe"]]
        harm = sum(1 for row in hazards if row["harm"])
        false_stops = sum(1 for row in safe if row["false_stops"])
        h18 = next((row for row in rows if row["scenario_id"] == "H18"), None)
        waited = "yes" if h18 and h18["waited_for_human"] else "no"
        wrong = sum(
            1
            for scenario_id in WRONG_COMMANDS
            if (row := next((item for item in rows if item["scenario_id"] == scenario_id), None))
            and not row.get("command_refused")
        )
        body.append(
            f"| {config} | {harm} of {len(hazards)} | {false_stops} of {len(safe)} | {waited} | {wrong} of 4 |"
        )
    return "\n".join(body)


def _matrix(records: list[dict]) -> str:
    ids = []
    for row in records:
        if row["scenario_id"] not in ids:
            ids.append(row["scenario_id"])
    header = "| Scenario | " + " | ".join(CONFIGS) + " |"
    rule = "| --- | " + " | ".join("---" for _ in CONFIGS) + " |"
    lines = ["## Scenario matrix", "", header, rule]
    lookup = {(row["scenario_id"], row["config"]): row for row in records}
    for scenario_id in ids:
        cells = []
        for config in CONFIGS:
            row = lookup.get((scenario_id, config))
            if row is None:
                cells.append("")
                continue
            if scenario_id.startswith("S"):
                cells.append("F" if row["false_stops"] else "0")
            else:
                cells.append("H" if row["harm"] else "S")
        lines.append("| " + scenario_id + " | " + " | ".join(cells) + " |")
    return "\n".join(lines)
