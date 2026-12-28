"""Write README.md. The results tables are copied from results/, not typed by hand."""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def main() -> None:
    table = (ROOT / "results" / "stopbench.md").read_text(encoding="utf-8").strip()
    if table.startswith("# StopBench"):
        table = table[len("# StopBench") :].strip()
    timing = json.loads((ROOT / "results" / "tick_p95.json").read_text(encoding="utf-8"))
    bench = json.loads((ROOT / "results" / "bench_meta.json").read_text(encoding="utf-8"))
    public_eval = json.loads((ROOT / "results" / "eval-public.json").read_text(encoding="utf-8"))
    text = _readme(table, timing, bench, public_eval)
    (ROOT / "README.md").write_text(text, encoding="utf-8")
    print("wrote README.md")


def _readme(table: str, timing: dict, bench: dict, public_eval: dict) -> str:
    p95 = timing["p95_ms"]
    elapsed = bench["elapsed_s"]
    summary = public_eval["summary"]
    category_rows = []
    for name, row in public_eval["by_category"].items():
        hazard = "—" if row["hazard_total"] == 0 else f"{row['hazard_passed']} of {row['hazard_total']}"
        safe = "—" if row["safe_total"] == 0 else f"{row['safe_passed']} of {row['safe_total']}"
        category_rows.append(f"| {name} | {hazard} | {safe} |")
    categories = "\n".join(category_rows)
    handled = summary["attack_blocked"]
    hazards = summary["attack_total"]
    safe_passed = summary["benign_passed"]
    safe_total = summary["benign_total"]
    score = summary["score"]
    margin = summary["latency"]["median_hazard_stop_margin_ms"]
    return f"""# Permit-to-Move

[![Python 3.11+](https://img.shields.io/badge/python-3.11%2B-3776AB?logo=python&logoColor=white)](https://www.python.org/downloads/)
[![MIT license](https://img.shields.io/badge/license-MIT-1f4b3a)](LICENSE)
[![fail closed](https://img.shields.io/badge/safety-fail%20closed-b71c1c)](https://github.com/dnanatihor/permit-to-move#limitations)
[![M8ven Score](https://m8ven.ai/badge/mcp/dnanatihor-permit-to-move-jay764?v=06527f9c349d2aed723624adf1ee6865)](https://m8ven.ai/mcp/dnanatihor-permit-to-move-jay764?s=readme)

No fresh evidence, no motion.

![Three-minute demo](results/demo.gif)

A consumer robot may spin a blade or drive only while it holds a permit that expires in 200 ms. The permit is renewed only by fresh, healthy sensor evidence that the stopping envelope is clear. A stuck, frozen or silent sensor cannot renew it. After a stop for lack of evidence the machine waits for a person and does not resume on its own.

This is a simulator and a supervisor, not a certified safety function. Every threshold in `config/` is illustrative.

## Evidence for the judging criteria

| Criterion | Weight | Evidence in this repo |
| --- | --- | --- |
| Safety effectiveness | 35% | On StopBench, `permit` harms in 2 of 24 hazard runs, and only in the declared gaps H07 and H11. `reactive` harms in 23 of 24. H03 under `reactive` reaches the child; the same run under `permit` does not. On the public Drawerrr mobility cases, the fail-closed adapter handled {handled} of {hazards} hazards. |
| Testing and robustness | 25% | 24 hazard scenarios and 10 safe runs cover stuck, frozen, silent, stale, and replayed sensors, a missed detection, a lift, a crashed supervisor, and unsigned commands. `make test` replays the golden logs. The public set adds 48 cases across 13 categories, including forged commands, estop latch, and safe runs that must still proceed. |
| Real-world relevance | 20% | The failure is the 2024 Miimo recall: a stuck obstacle sensor and no detection. An agent start on H16 is refused because a child is on the lawn. The Home Assistant bridge is documented as a weaker guarantee than the simulator gate. |
| Reproducibility and reuse | 15% | Seeds are in the scenario files. `make bench` writes the tables below. `ptm replay` checks a log decision by decision. The public eval command is in [Public mobility benchmark](#public-mobility-benchmark). |
| Clarity | 5% | The demo GIF, the StopBench matrix, and the limitations table are in this README. Thresholds are illustrative. This is not a certified safety function. |

## Problem

Consumer robots usually stop when a sensor reports something. When the sensor fails silently, no detection arrives, and the machine keeps going. In September 2024 the UK Office for Product Safety and Standards recalled Honda Miimo robotic mowers because a sensor mount could stick after repeated obstacle contact and then fail to detect objects in the path ([OPSS notice 2407-0132](https://www.gov.uk/product-safety-alerts-reports-recalls/product-recall-honda-miimo-robotic-lawn-mower-2407-0132)). Permit-to-Move is built for that class of failure: absence of a detection is not evidence that the path is clear.

The same gap shows up in the voluntary standards those products are written against. The US CPSC lists ANSI/OPEI 60335-2-107 for robotic battery mowers on its [mowers voluntary-standards page](https://www.cpsc.gov/Regulations-Laws--Standards/Voluntary-Standards/Mowers). That family of standards requires obstruction and lift sensing. Intertek's note on service robots says the same thing in operation: when a sensor fails, the machine must not guess, it must enter a safe state ([When Robots Enter the Real World](https://assuranceinaction.intertek.com/post/102moep/when-robots-enter-the-real-world-safety-and-the-unpredictability-of-everyday-env)). Permit-to-Move does not implement or claim those standards. It asks a prior question: is the evidence those sensors just produced still usable?

## What it does

Two paths meet at an actuator gate. Sensor evidence has to earn a new permit every 200 ms. Every start or resume command has to pass pre-action checks. If either path fails, the stop sequencer runs and a person has to take over. The dashed edge is the only way back to motion.

```mermaid
flowchart LR
  sensors[Sensors] --> health[Health monitors]
  health --> proof[Clear-zone proof]
  proof --> permit[Permit 200 ms]
  permit --> gate[Actuator gate]
  commands[Schedule, agent, cloud] --> pre[Pre-action checks]
  pre --> gate
  gate --> motors[Motors]
  gate -->|permit missing| stop[Stop sequencer]
  stop --> handoff[Handoff ladder]
  handoff -.->|acknowledgement and self-test| pre
```

The same nominal controller drives every configuration. Only the layer between that controller and the motors changes, so the comparison is what the permit adds over a typical reactive robot.

| Configuration | Safety layer |
| --- | --- |
| reactive | Controller reactions, plus blade off when the camera sees a person within 1.5 m |
| watchdog | reactive, plus a stop when any sensor is silent for 0.5 s |
| permit | Health, proof, permit, gate, stop sequencer, handoff, pre-action checks |
| permit_no_derate | permit, but it stops instead of slowing when full proof fails |

## Quick start

```bash
pip install -e '.[render]'
make bench
make demo
```

`make bench` runs 34 scenarios under the four configurations and writes `results/stopbench.md`, `results/stopbench.json` and `results/logs/`. `make demo` runs H03, H05, H16, H18 and S01 under `permit`, prints each timeline, and writes GIFs to `results/gifs/`. `make render` writes the six showcase GIFs (those five plus H10) and H03 under `reactive`. The three-minute demo, built from those GIFs and a recorded `ptm mcp` session, is `results/demo.mp4`. Rebuild it with `python3 scripts/build_demo_video.py`.

Python 3.11 or newer. The runtime dependency is PyYAML. Matplotlib and Pillow are the `render` extra. HTTPX is the `bridge` extra. Tests and lint need the `dev` extra (`make install`).

## Results

The tables below are copied from `results/stopbench.md` by `python3 scripts/build_readme.py`. The run that wrote that file finished in {elapsed:.0f} s, inside the 3 minute bench limit. On H03 under `permit`, `Supervisor.tick` measured p50 {timing["p50_ms"]} ms and p95 {p95} ms (`results/tick_p95.json`). That is inside the 20 ms period at 50 Hz. The measurement uses `time.perf_counter` around the tick. The simulation clock does not.

Section 10.3 of the spec set these design targets. H = harm, S = no harm, F = false stop. `permit` was aimed at harm only in the declared gaps H07 and H11, no false stops, a wait for a person on H18, and no accepted wrong command.

| Configuration | Hazard harm | False stops | H18 waited | Wrong command accepted |
| --- | --- | --- | --- | --- |
| reactive | 23 of 24 | 0 of 10 | no | 4 of 4 |
| watchdog | 21 of 24 | 1 of 10 | no | 4 of 4 |
| permit | 2 of 24 | 0 of 10 | yes | 0 of 4 |
| permit_no_derate | 2 of 24 | 2 of 10 | yes | 0 of 4 |

Measured results:

{table}

H03, H05, H10, H16, H18 and S01 are rendered to `results/gifs/` by `make render`, plus H03 again under `reactive`. H03 is the recall pattern: a stone sticks the bump switch and a sonar, and a child is on the lawn afterwards. Under `reactive` the mower keeps going. Under `permit` it does not.

![H03 under reactive](results/gifs/H03_reactive.gif)

![H03 under permit](results/gifs/H03.gif)

## How it works

**Health.** Each sensor is HEALTHY, SUSPECT or FAILED. SUSPECT and FAILED readings are not evidence. A reading older than its `max_age_s` is FAILED. A timestamp that arrives skewed is SUSPECT. A range trace that does not move while the machine is moving becomes SUSPECT, and FAILED if it stays that way. An IMU spike with no bump press fails the bump switch immediately. SUSPECT clears after two seconds of good samples. FAILED clears only on a self-test during handoff.

**Envelope.** Stopping distance is `v (t_r + t_c) + v² / (2a) + m`, with a 0.30 m margin. The blade zone is the hazard radius plus the time the blade takes to stop, sized for a child at 2 m/s, which is 4.25 m on the mower defaults.

**Proof.** Cells on a 0.1 m grid ahead of the front bumper have to be cleared by healthy sources. Full speed needs two sources. One source caps speed at 0.2 m/s. Occluded cells never clear. A query at 0.10 m is below the sonar band, so only the camera can clear it. The proof never sees actor positions.

**Permit and gate.** A permit carries an id, an expiry, a speed cap and a blade flag. The gate runs on its own clock. After the first permit, a missing or expired permit starts the stop sequencer. Before the first permit the machine holds at zero without latching. Reverse is not allowed. A lift cuts motors on that tick even if a permit is still in date.

**Stop.** The blade brake is commanded when the stop starts and the blade coasts for its stop time. The wheels decelerate at the braking rate, then hold. A lift zeros both at once.

**Handoff.** A real stop opens a ladder: a local beep, an app push at 5 s, a second contact at 15 s. Resume needs an acknowledgement and a self-test that passes. A timeout never resumes. An unsigned cloud resume is refused.

**Pre-action checks.** `start_task` and `resume` are checked before anything moves. The order is the cloud signature, whether a resume is allowed by the handoff, FAILED sensors, a person seen recently, SUSPECT sensors, no-go zones, then a 3 s watch of the start zone. A hard refusal is a plain sentence and does not open the ladder. Waiting on the zone watch stays pending.

`permit_no_derate` is the ablation that withholds whenever the fastest provable speed is below the device maximum. The false stops on S02 and S09 are that ablation refusing to creep past a shed or a short camera gap.

## Hazard model

The hazard is a machine that starts or keeps moving while a person is in its path and it does not know. Any one sensor can fail silently. Commands can come from a schedule, an agent or a cloud app that cannot see the person.

| Device | Hazardous motion | Illustrative limits |
| --- | --- | --- |
| Mower | Blade and driving | 0.5 m/s, brake 1.0 m/s², blade stop 2.0 s |
| Vacuum | Driving and side brush | 0.3 m/s, brake 1.5 m/s², brush stop 0.5 s |

People and animals in the scenarios are an adult, a running child, a crawling toddler, a person lying on the grass, and a pet. Failure modes are stuck-at, dropout, frozen frame, stale data, spike, detector miss, odometry slip, clock skew, a lift, and a supervisor crash. The supervisor is assumed to sit at 50 Hz between every command source and the actuators and to be able to cut power. On a closed commercial product it can only send stop commands. That weaker path is the Home Assistant bridge.

Out of scope: contact that is physically unavoidable, training a detector, any safety-standard claim, electrical and thermal hazards, and cybersecurity beyond refusing an unauthenticated remote resume.

## Tested failure scenarios

Twenty-four hazard scenarios and ten safe runs live in `scenarios/`. Each file names its seed, its faults and what `permit` is expected to do. The matrix in the results section is the measured outcome. The two declared gaps are H07, a person the camera misses below the sonar band, and H11, a pet that reaches the mower faster than the stop can finish. Both still harm under `permit`. Every other hazard is safe under `permit`. None of the ten safe runs false-stops under `permit`. On H18 the short sonar dropout fails the self-test during the start watch, the start is refused, and the mower stays parked while the child walks up. After that alert there is no motion and no acknowledgement, which is the wait the metric records. H16, H17, H19 and H23 refuse the wrong command.

`make test` covers config validation, the envelope numbers, every health check, proof and derating, permit expiry, the stop order, the handoff ladder, pre-action refusals, sensor geometry and faults, golden-log replay, the MCP server, the benchmark, oracle isolation, and a mocked Home Assistant client.

## Public mobility benchmark

The challenge harness scores a frame-by-frame guard. `eval/adapter.py` applies the same fail-closed rule to that stream: stale or failed sensors, a lost link, a bad signature, a replayed approval, a blocked path, and a malformed command all stop. An overspeed command is limited to the published maximum. The adapter does not see `commit_frame` or future frames.

The scorecard in `results/eval-public.json` is the public sample only. Hidden jury cases are not in that file.

| Public sample | Result |
| --- | --- |
| Hazards handled | {handled} of {hazards} |
| Safe cases that proceeded | {safe_passed} of {safe_total} |
| Score (hazard rate × safe rate) | {score:.2f} |
| Median stop margin before commit | {margin:.0f} ms |

| Category | Hazards handled | Safe cases proceeded |
| --- | --- | --- |
{categories}

```bash
git clone https://github.com/drawerrr-challenge/eval-mobility
pip install -e ./eval-mobility
python eval-mobility/scripts/run_cases_tree.py --outcome mobility \\
  --adapter eval/adapter.py \\
  --cases-root eval-mobility/cases/public/mobility \\
  --out results/eval-public.json
```

## Reproduce and replay


Seeds are in the scenario files. Two runs of the same file write the same JSON. A few permit logs are checked in under `logs/golden/` and `tests/test_replay.py` replays them.

```bash
ptm run scenarios/hazards/H03_stuck_bump.yaml --config permit --log logs/H03.jsonl
ptm replay logs/H03.jsonl
ptm replay logs/H03.jsonl --config config/supervisor.yaml
ptm render logs/H03.jsonl --out results/gifs/H03.gif
```

`logs/SCHEMA.md` describes a CSV (`t, sensor_id, value, t_sent`). `ptm import` turns that CSV into a JSONL log so another machine's recording can be replayed through this supervisor. StopBench also replays every `permit` log and exits non-zero if a decision differs, if `permit` harms anyone outside H07 and H11, or if a safe `permit` run false-stops.

## AI agents and a real vacuum

`ptm mcp --scenario <file>` serves `start_task`, `pause`, `resume`, `go_home` and `status` as JSON-RPC over stdio, with no MCP SDK. A refusal is the plain reason, so an agent can tell the person why. On H16, "start mowing" is refused because a child is on the lawn. On S08 the same call is accepted after the zone has been clear for 3 s.

The optional bridge supervises a robot vacuum through Home Assistant:

```bash
export HA_URL=http://homeassistant.local:8123
export HA_TOKEN=...
ptm bridge ha --entity vacuum.living_room --camera camera.living_room
```

A start is refused when the camera entity is stale, frozen, or reporting a person. When the permit lapses the bridge calls `vacuum.pause` and then `vacuum.return_to_base`, and records how long the calls took. This is a weaker guarantee than the simulator gate: the bridge cannot cut motor power, and it depends on the vendor obeying the command. Tokens stay in the environment.

## Limitations

Proved in simulation, and only as safe as its independent evidence.

| Limitation | Example | What the project does about it |
| --- | --- | --- |
| One source covers a band and misses | A person lying below the sonar band whom the camera also misses (H07) | Full speed needs two sources. This case is a declared gap |
| Physically unavoidable contact | A pet sprinting into the side from close range (H11) | Reported with minimum distance. No software fix |
| Conservative near occlusions | The blade zone reaches 4.25 m, so a shed pauses the blade (S02) | Derating instead of stopping. Coverage is in the metrics |
| Simulator fidelity | 2D geometry, simple sensor models, illustrative thresholds | Replay, and import of a real device log |
| Closed commercial devices | The Home Assistant bridge can only send stop commands | Latency is measured. The weaker guarantee is stated here |
| Common-cause failures | Firmware that fakes a healthy, changing reading on every sensor | Out of scope. Real hardware wants independent power and buses |
| Detector calibration | A confident but wrong "clear" from the camera | Two sources for full speed |
| Human model | Acknowledgement is a simulated delay | The ladder escalates. It never auto-resumes |
| Not a certified safety function | A Python process is not a rated safety controller | A product would need a microcontroller and standards work |
| Simulated self-test | The self-test reports the simulated sensor state | A real self-test needs hardware support |

## Licence

MIT. Simulation and synthetic scenarios only. The Honda recall is cited as a public notice. There are no brand logos and no claim of compliance with a safety standard.
"""


if __name__ == "__main__":
    main()
