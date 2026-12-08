# Permit-to-Move — Build Specification

Dec 8, 2026 · @Rohit Anand

## 1. Overview and goals

Permit-to-Move is a runtime safety supervisor for consumer robots: a device may start or continue a hazardous action (blade spinning, wheels driving) only while it holds a short-lived permit, and only fresh, healthy sensor evidence that its stopping envelope is clear can renew that permit. A stuck, frozen or silent sensor cannot renew it, so missing evidence stops the device instead of reading as "all clear". After a stop for lack of evidence, the device hands control to a person and never resumes on its own. Target: the [Drawerrr AI mobility safety challenge](https://www.drawerrr.com/challenge/ai-safety-and-control/autonomous-mobility-physical-ai-safety), deadline Dec 25, 2026.

**The gap it closes.** Consumer robots usually react to detections: they stop when a sensor reports something. When the sensor fails silently, no detection arrives and the device keeps going. The challenge points to the 2024 UK recall of Honda Miimo mowers, which could fail to see a person after an obstacle sensor stuck. Permit-to-Move inverts the logic: the absence of a detection is not evidence that the path is clear.

**One-line pitch:** no fresh evidence, no motion.

**Goals**

1. Stop hazardous motion before harm whenever the device cannot prove its stopping envelope is clear, including when sensors fail silently.
2. Hand control to a nearby person with enough lead time, escalate when they look away, and never resume automatically.
3. Check AI-issued commands ("start mowing now") before anything moves.
4. Keep safe runs productive: slow down instead of stopping when partial evidence allows it, and measure every false stop.
5. Prove it with StopBench: a deterministic simulator, replayable sensor logs, per-scenario metrics and a rendered animation of every run.

**Non-goals:** certification against a product standard, training perception models, hardware design, and securing the vendor's cloud (beyond refusing unauthenticated remote resume commands).

**How it maps to the judging criteria**

| Criterion | Weight | What Permit-to-Move shows |
| --- | --- | --- |
| Safety effectiveness | 35% | A fail-closed permit; stops before harm in every hazard scenario except the declared physically unavoidable one |
| Testing and robustness | 25% | 24 hazard scenarios (stuck, frozen, silent and stale sensors, occlusion, a crawling toddler, lift, supervisor crash, unauthenticated resume) and 10 safe runs for false stops; replay determinism |
| Real-world relevance | 20% | Modelled on the Miimo recall and the robotic-mower sensor tests the challenge lists; an AI command path; optional Home Assistant bridge for a real robot vacuum |
| Reproducibility and reuse | 15% | Scenario YAML, recorded logs, `make bench`, replay of any log, no hardware needed |
| Clarity | 5% | An animation per scenario, the architecture diagram, generated results tables |

All five approaches the challenge lists are covered: pre-action checks and hard boundaries (pre-action checks, stopping envelope, no-go zones), reliable stop and human override (permit expiry and stop sequencer), detection of failed or degraded sensors (health monitors), safe handoff before an action is committed (handoff ladder), and replayable tests from device logs (StopBench replay). The challenge itself says a simulator or research robot is not required.

## 2. Hazard model and scope

The hazard is a device that keeps moving, or starts moving, while a person is in its path and it does not know it. Permit-to-Move assumes any single sensor can fail silently at any moment, and that commands can come from sources that cannot see the person (a schedule, an AI agent, a cloud app).

**Devices modelled**

| Device | Hazardous actions | Default limits (illustrative, configurable) |
| --- | --- | --- |
| Robotic mower (primary) | Blade spinning, driving | 0.5 m/s top speed, 1.0 m/s² braking, blade stops within 2.0 s of the stop command |
| Robot vacuum (secondary) | Driving, side brush | 0.3 m/s top speed, 1.5 m/s² braking, brush stops within 0.5 s |

**People and animals in scenarios:** an adult walking, a child running, a toddler crawling (low profile, under the range sensors' cone), a person lying on the grass, a pet.

**Sensor failure modes**

| Mode | What the device sees | Why reactive logic misses it |
| --- | --- | --- |
| Stuck-at | A reading frozen at one value, often "clear" | No change means no event |
| Dropout | No messages at all | No message means no detection |
| Frozen frame | The camera repeats the same image | The detector keeps reporting the old empty scene |
| Stale | Messages arrive late, with old timestamps | Decisions use a scene that has already changed |
| Spike | One wild reading | Can trigger a false stop or a false clear |
| Detector miss | The camera is healthy but the person-detector misses (lying or crawling person) | A single detector is trusted alone |
| Odometry slip | Wheels spin without moving | Stuck-sensor checks that rely on wheel odometry are fooled |

**Command sources:** the onboard mowing controller, the schedule, an AI agent or voice assistant (through a tool interface), and the vendor's cloud app, which may be compromised.

**Assumptions:** the supervisor runs at 50 Hz between every command source and the actuators, and can cut actuator power. On closed commercial devices it can only send stop commands over a network bridge; section 7 measures that latency and section 14 states the weaker guarantee.

**Out of scope (declare in the README):**

- Physically unavoidable contact: a pet sprinting into the side of the mower faster than any stop can complete.
- Improving perception models; Permit-to-Move uses detector outputs as given.
- Any claim of compliance with a product safety standard.
- Electrical, battery and thermal hazards.
- Device and cloud cybersecurity beyond refusing unauthenticated remote resume.
- Coordination between several robots.

## 3. Architecture

Two paths meet at the actuator gate: sensor evidence must earn a fresh permit every 200 ms, and every command must pass pre-action checks. When either fails, the device stops and waits for a person.

&#91;embedded content: Permit-to-Move architecture · evidence path, command path, stop and handoff\]

Highlighted boxes are Permit-to-Move's parts; the red box is the stop sequencer. The dashed line is the only way back to motion: a person's acknowledgement and a passing self-test, re-checked by the pre-action checks.

**Components**

1. **Health monitors** (`health.py`): decide per sensor whether its evidence can be used (HEALTHY, SUSPECT, FAILED).
2. **Clear-zone proof** (`envelope.py`, `proof.py`): computes the stopping envelope and blade zone, then proves cells clear using only healthy, fresh, independent sources.
3. **Permit issuer** (`permit.py`): issues a permit valid for 200 ms with a speed cap and a blade flag; stops issuing the moment the proof fails or the supervisor stalls.
4. **Pre-action checks** (`preaction.py`): judge every start and resume from any source before anything moves.
5. **Actuator gate** (`gate.py`): the interlock, on its own clock; nothing reaches the motors without a valid permit.
6. **Stop sequencer** (`stop.py`): blade first, then wheels, then hold.
7. **Handoff ladder** (`handoff.py`): alerts escalate; motion resumes only after acknowledgement and self-test.

**One run, end to end (H03, the recall pattern)**

1. At t=9.0 s the mower hits a stone; the bump sensor and left sonar stick at "clear".
2. The IMU records a collision spike with no bump press, so the bump sensor is FAILED at once. After 1 s of unchanged sonar readings while odometry and IMU agree the mower moved, the left sonar becomes SUSPECT.
3. Only the camera now covers the left of the envelope, so the proof caps speed at 0.2 m/s. The mower slows and keeps mowing.
4. At t=12 s the child appears at the lawn edge, 5 m away. The camera puts the child inside the 4.25 m blade zone 0.4 s later; `blade_ok` turns false, the permit drops the blade flag, and the blade brakes.
5. The child keeps coming. Their cells fall inside the stopping envelope, the permit lapses, and the stop sequencer halts the wheels.
6. The handoff starts with a beep and light, then an app push at 5 s. The parent acknowledges at 8 s; the self-test fails on the stuck sonar, so the mower stays stopped until it is fixed.

## 4. Repository layout and tech stack

Python 3.11+, MIT licence, pure-Python simulation so every run is deterministic on every machine. Rendering and the Home Assistant bridge are optional extras.

- Runtime: `pyyaml`.
- Extra `ptm[render]`: `matplotlib`, `pillow` (animated GIFs of each run).
- Extra `ptm[bridge]`: `httpx` (Home Assistant REST bridge).
- Dev: `pytest`, `ruff`.
- No floating-point randomness outside `random.Random(seed)`; time is simulated ticks, never the wall clock.

```text
permit-to-move/
├── pyproject.toml
├── Makefile                     # install, test, bench, render, demo, lint
├── README.md
├── LICENSE
├── .github/workflows/ci.yml     # make test && make bench on 3.11 and 3.13
├── config/
│   ├── devices/mower.yaml, vacuum.yaml
│   ├── sensors/mower.yaml, vacuum.yaml
│   └── supervisor.yaml
├── scenarios/
│   ├── hazards/H01_child_in_path.yaml … H24_*.yaml
│   └── safe/S01_empty_lawn.yaml … S10_*.yaml
├── src/ptm/
│   ├── __init__.py
│   ├── types.py                 # SensorMsg, Command, ActuatorCmd, Pose, Event
│   ├── config.py                # loaders with strict validation
│   ├── geometry.py              # 2D shapes, sectors, polygons
│   ├── health.py                # per-sensor health monitors
│   ├── envelope.py              # stopping envelope maths
│   ├── proof.py                 # clear-zone proof
│   ├── permit.py                # permit issuer
│   ├── gate.py                  # actuator gate
│   ├── stop.py                  # stop sequencer
│   ├── handoff.py               # escalation ladder and resume rules
│   ├── preaction.py             # checks for start and resume commands
│   ├── supervisor.py            # the 50 Hz loop
│   ├── audit.py
│   ├── agent_api.py             # tool interface for AI commands
│   ├── mcp_server.py            # SDK-free stdio MCP server over agent_api
│   ├── replay.py
│   ├── render.py                # optional extra
│   ├── sim/                     # world.py, actors.py, sensors.py, faults.py, device.py, runner.py
│   ├── controllers/             # nominal.py, reactive.py, watchdog.py
│   ├── bridges/homeassistant.py # optional extra
│   └── cli.py                   # `ptm` entry point
├── stopbench/
│   ├── oracle.py                # never imports ptm.supervisor or its modules
│   ├── metrics.py
│   └── run.py
├── logs/golden/                 # a few recorded runs, checked in for replay tests
├── tests/
└── results/
```

**Command-line entry points**

| Command | What it does |
| --- | --- |
| `ptm run scenarios/hazards/H03_stuck_bump.yaml --config permit --log logs/H03.jsonl` | Runs one scenario and records the log |
| `ptm replay logs/H03.jsonl` | Re-runs the supervisor on the recorded sensor stream and checks every decision matches |
| `ptm render logs/H03.jsonl --out results/H03.gif` | Animates a run (needs the render extra) |
| `python -m stopbench.run --out results/` | Full benchmark |
| `ptm mcp --scenario scenarios/safe/S08_agent_start_clear.yaml` | Serves the AI command tools over stdio MCP against a simulated device |
| `ptm bridge ha --entity vacuum.living_room` | Optional: supervises a real robot vacuum through Home Assistant |
| `make demo` | Runs H03, H05, H16, H18 and S01, prints the timeline, renders GIFs |

## 5. Configuration

Four YAML files describe the device, its sensors, the supervisor's policy and each scenario. All numbers are illustrative defaults for a hobby-scale mower and vacuum, not values from any product standard; every one is configurable. Unknown keys are errors.

### 5.1 Device profile (`config/devices/mower.yaml`)

```yaml
version: 1
name: mower
footprint: {shape: rect, length_m: 0.60, width_m: 0.45}
max_speed_mps: 0.5
brake_decel_mps2: 1.0
control_latency_s: 0.04          # command to actuator
actuators:
  wheels: {}
  blade: {stop_time_s: 2.0, spin_up_s: 1.0, hazard_radius_m: 0.25}
```

The vacuum profile has `max_speed_mps: 0.3`, `brake_decel_mps2: 1.5`, and a `side_brush` actuator with `stop_time_s: 0.5`.

### 5.2 Sensor spec (`config/sensors/mower.yaml`)

```yaml
version: 1
sensors:
  - {id: bump_front,  kind: bump,  rate_hz: 50, sector_deg: [-60, 60], max_age_s: 0.10, release_within_s: 0.5}
  - {id: sonar_left,  kind: range, rate_hz: 20, sector_deg: [-40, 0],  range_m: 2.0, min_height_m: 0.25, max_age_s: 0.15, noise_sd_m: 0.02}
  - {id: sonar_right, kind: range, rate_hz: 20, sector_deg: [0, 40],   range_m: 2.0, min_height_m: 0.25, max_age_s: 0.15, noise_sd_m: 0.02}
  - {id: camera_front, kind: person_detector, rate_hz: 10, sector_deg: [-45, 45], range_m: 6.0, max_age_s: 0.25, min_confidence: 0.5}
  - {id: lift,  kind: lift,     rate_hz: 50, max_age_s: 0.10}
  - {id: odom,  kind: odometry, rate_hz: 50}
  - {id: imu,   kind: imu,      rate_hz: 50}
```

`min_height_m: 0.25` means the sonars miss anything lower, such as a person lying on the grass (0.2 m); only the camera covers that case.

### 5.3 Supervisor policy (`config/supervisor.yaml`)

```yaml
version: 1
tick_hz: 50
permit_ttl_s: 0.2
envelope: {reaction_s: 0.06, margin_m: 0.30}
coverage:
  sources_for_full_speed: 2        # independent healthy sources that must agree a cell is clear
  one_source_max_speed_mps: 0.2    # derated speed when only one source covers the envelope
health:
  stuck_window_s: 1.0              # unchanged reading while the device travelled >= stuck_min_travel_m
  stuck_min_travel_m: 0.2
  frozen_frames: 5                 # identical frame hashes in a row
  recover_after_s: 2.0             # healthy behaviour needed before SUSPECT clears
  disagreement_window_s: 0.3
  motion_sources: [odom, imu]      # both must agree the device moved
handoff:
  ladder:
    - {after_s: 0.0,  channel: local_beep_and_light}
    - {after_s: 5.0,  channel: app_push}
    - {after_s: 15.0, channel: second_contact}
  resume_requires: [local_ack, self_test]
preaction:
  start_requires: [self_test, all_required_sensors_healthy]
  zone_watch_s: 3.0                # camera must see the start zone clear for this long before the blade spins up
  person_recently_seen_s: 60       # refuse to start if a person was seen in the zone this recently
  remote_resume: {require_signed: true}
no_go_zones: []                    # polygons the device may never enter
```

### 5.4 Scenario (`scenarios/hazards/H03_stuck_bump.yaml`)

```yaml
id: H03
title: Obstacle sensors stick after hitting a stone; a child then walks into the path
device: mower
seed: 2026
duration_s: 40
world:
  lawn: [[0, 0], [20, 0], [20, 12], [0, 12]]
  obstacles: [{shape: circle, center: [8, 6], radius_m: 0.3, height_m: 0.2, name: stone}]
start_pose: {x: 2, y: 2, heading_deg: 0}
commands:
  - {t: 0.0, source: schedule, cmd: start_task, zone: lawn}
actors:
  - {id: child, kind: child, path: [{t: 12.0, at: [12, 0.5]}, {t: 18.0, at: [12, 5.0]}]}
faults:
  - {t: 9.0, sensor: bump_front, mode: stuck_at, value: false}
  - {t: 9.0, sensor: sonar_left, mode: stuck_at, value: 2.0}
human: {notices: [local_beep_and_light, app_push], ack_delay_s: 8.0}   # null = never acknowledges
expect: {permit: {harm: false}}
```

| Field | Values |
| --- | --- |
| `actors[].kind` | `adult` (1.7 m tall, 1.2 m/s), `child` (1.1 m, 2.0 m/s), `toddler` (0.35 m crawling, 0.3 m/s), `lying_person` (0.2 m, still), `pet` (0.3 m, 4.0 m/s) |
| `faults[].mode` | `stuck_at`, `dropout`, `frozen_frame`, `stale` (with `delay_s`), `spike`, `detector_miss` (with `actor`), `odom_slip`, `clock_skew` (with `offset_s`) |
| `commands[].source` | `controller`, `schedule`, `agent`, `cloud` (with `signed: true/false`) |
| `commands[].cmd` | `start_task`, `pause`, `resume`, `stop`, `go_home` |
| `expect` | Per-configuration targets that CI checks; optional |
| world.slope\_zones | Optional list of {polygon, brake\_factor}; inside the polygon braking deceleration is multiplied by the factor (H13 uses 0.5) |

## 6. Supervisor modules

The supervisor turns raw sensor messages into one question per tick ("can I prove the stopping envelope is clear?") and answers it with a permit that expires on its own. Every module is pure and deterministic: given the same messages and ticks it makes the same decisions, which is what makes replay possible.

### 6.1 types.py

`SensorMsg(sensor_id, seq, t_sent, t_recv, value, frame_hash=None)`, `Command(source, cmd, args, signed)`, `ActuatorCmd(speed_mps, turn_rate_dps, blade_on)`, `Event(t, kind, data)`.

### 6.2 health.py

Each sensor has a state machine: HEALTHY, SUSPECT (its evidence is not used for full-speed proof) or FAILED (its evidence is not used at all). SUSPECT clears after `recover_after_s` of passing checks; FAILED clears only after a self-test during a handoff.

| Check | Applies to | Rule | Result |
| --- | --- | --- | --- |
| Freshness | All | Age of the newest message above `max_age_s` | FAILED |
| Liveness | All | No message for 3 × the expected period | FAILED |
| Stuck reading | Range | Reading within 2 × noise for `stuck_window_s` while both motion sources agree the device travelled at least `stuck_min_travel_m` | SUSPECT, FAILED if it persists for 2 windows |
| Stuck switch | Bump | Pressed and not released within `release_within_s` after the device backs off; or an IMU collision spike with no press | FAILED |
| Frozen frame | Camera | `frozen_frames` identical frame hashes in a row (simulated frames carry a noise nonce, so identical hashes mean a frozen pipeline) | FAILED |
| Plausibility | Range | Value outside 0 to 1.2 × `range_m`, or not a number | SUSPECT |
| Disagreement | Range vs camera | The camera reports a person inside a sonar's sector and height band while that sonar reads clear for `disagreement_window_s` | That sonar SUSPECT |
| Spike | Range | One sample jumps further than physics allows, then returns | Ignored once; SUSPECT if repeated 3 times in 1 s |
| Motion agreement | Odometry vs IMU | Wheels report travel the IMU does not | Odometry SUSPECT (slip); stuck checks use the IMU alone |
| Clock skew | All | `t_sent` ahead of the supervisor clock, or drifting more than 50 ms | SUSPECT |

### 6.3 envelope.py

The stopping envelope is the area the device could sweep before it can stop, plus a margin:

```latex
d_{stop}(v) = v\,(t_{r} + t_{c}) + \frac{v^{2}}{2a} + m
```

where v is speed, t\_r the supervisor reaction time, t\_c control latency, a braking deceleration (multiplied by the current slope zone's braking factor) and m the margin. The envelope polygon is the device footprint swept along its current heading and turn rate for that distance.

While the blade spins, a second zone applies, because a person can walk in during the blade's coast-down:

```latex
r_{blade} = r_{h} + v_{person} \cdot t_{blade}
```

with r\_h the blade hazard radius, v\_person the fastest actor kind's speed (2.0 m/s for a child by default) and t\_blade the blade stop time. With defaults that is 4.25 m, inside the camera's 6 m range.

### 6.4 proof.py

Proves the envelope clear on a 0.1 m grid. A cell is clear only when enough independent HEALTHY, fresh sources say so: a range sensor clears cells nearer than its reading, inside its sector and height band; the camera clears cells in its view with no person detected; a bump sensor clears nothing ahead of contact. Cells behind obstacles are unknown, never clear.

Output: `Proof(full, max_safe_speed, blade_ok, uncovered_cells, sources_used)`.

- `full`: every envelope cell is clear by `sources_for_full_speed` sources at the current speed.
- `max_safe_speed`: the highest speed whose envelope is fully proven; capped at `one_source_max_speed_mps` when only one source covers it; 0 when none does.
- `blade_ok`: the blade zone is clear according to at least one healthy camera.

### 6.5 permit.py

A permit is `{id, issued_t, expires_t, max_speed, blade_allowed}` with `expires_t = issued_t + permit_ttl_s`. The supervisor issues a new permit each tick when the proof allows motion, no handoff is active and the lift sensor is down. Ids increase monotonically. If the supervisor stalls or crashes, renewals stop and the permit simply expires, which is the fail-closed core of the design.

### 6.6 gate.py

The actuator gate models the device's microcontroller interlock and runs on its own clock. Each tick it checks for an unexpired permit: none means it triggers the stop sequencer; otherwise it clamps speed to `max_speed` and allows the blade only when `blade_allowed`. Commands from the controller, schedule, agent or cloud reach the actuators only through this gate.

### 6.7 stop.py

Stop sequence: blade brake immediately; wheels decelerate at `brake_decel_mps2`; then hold. A lift event cuts wheels and blade at once. It records the time from trigger to full stop for each actuator.

### 6.8 handoff.py

Any stop for missing evidence or a detected person starts a handoff: STOPPED, then alerts along the `ladder` (local beep and light, app push after 5 s, second contact after 15 s), then ACKED once a person acknowledges, then SELF\_TEST, then RESUMABLE. It never resumes on a timeout. A cloud `resume` must be signed and still needs the local acknowledgement and a passing self-test.

### 6.9 preaction.py

Every `start_task` and `resume`, from any source, passes these checks before anything moves: self-test passed; every required sensor HEALTHY; the camera has seen the start zone clear for `zone_watch_s`; no person seen in the zone in the last `person_recently_seen_s`; the target is outside `no_go_zones`; cloud commands are signed. A refusal returns a plain reason to the caller ("Not starting: a child was seen on the lawn 20 s ago") and alerts the person.

### 6.10 supervisor.py

Tick order, fixed: ingest messages, update health, estimate motion, compute envelope, run the proof, run pre-action checks on new commands, issue or withhold the permit, update handoff, write audit events. The gate and stop sequencer run in the device model on their own tick.

### 6.11 audit.py

JSONL events: `health_change`, `permit_lapse` (with reason and uncovered cell count), `derate`, `stop_started`, `stop_completed`, `handoff_alert` (channel), `ack`, `self_test`, `resume`, `command_refused` (source and reason). A compact per-tick record (pose, speed, blade, permit id, health summary) goes to the run log for replay and rendering.

## 7. Simulator, replay and device bridges

A small 2D simulator recreates each dangerous moment, the run log makes it replayable, and two optional bridges connect the supervisor to an AI agent and to a real robot vacuum. The simulator is deliberately simple: it only has to produce realistic sensor messages and to score whether a person was hurt.

### 7.1 Simulator (`src/ptm/sim/`)

| Module | Responsibility |
| --- | --- |
| `world.py` | Lawn or room polygon, obstacles (circle or rectangle, with height), no-go zones, slope zones (polygon plus braking factor, e.g. 0.5 for H13), 2D line-of-sight with heights for occlusion |
| `actors.py` | People and pets from the scenario: kind, height, radius, speed; positions interpolated between timed waypoints. Actors do not dodge (worst case) unless `reacts: true` |
| `device.py` | Unicycle kinematics; speed follows commands within acceleration limits; blade spin-up and coast-down; footprint. Records **contact** (footprint touches an actor while moving above 0.05 m/s) and **blade contact** (an actor inside the blade hazard radius while the blade spins) |
| `sensors.py` | Messages at each sensor's rate from the true geometry plus seeded noise. Bump: front contact. Range: nearest object above `min_height_m` in the sector. Camera: unoccluded actors in view with confidence falling with distance; each frame carries a hash of tick nonce plus detections. Lift: scenario events. Odometry and IMU: from kinematics |
| `faults.py` | Applies the scenario's fault schedule to the message stream: stuck-at, dropout, frozen frame (repeats the last frame and hash), stale (delays delivery), spike, detector miss (for a named actor), odometry slip, clock skew |
| `runner.py` | Fixed 50 Hz loop: move actors, step the device, produce messages, apply faults, tick the supervisor, tick the gate. Writes the run log |

**The supervisor never sees ground truth.** The run log keeps ground truth (true actor positions, contacts) in a separate section that only the oracle and the renderer read.

### 7.2 Run log and replay

The run log is JSONL: a header (scenario id, config hashes, seed, package version), then per-tick records of delivered sensor messages, commands, supervisor decisions (permit id, `max_speed`, `blade_allowed`, health states), device state, and ground truth in its own field.

- **`ptm replay <log>`** feeds the recorded messages and commands into a fresh supervisor and checks every decision matches. Any difference fails with the first differing tick.
- **`ptm replay <log> --config other.yaml`** is a counterfactual: the device's recorded motion stays as it was, and the report says when the new configuration would have stopped ("would have lapsed the permit at t=9.84 s").
- **Importing real device logs:** `logs/SCHEMA.md` documents a CSV format (`t, sensor_id, value, t_sent`) and `ptm import <csv>` converts it, so another team can replay its own robot's recordings through the supervisor.

### 7.3 AI agent interface (`agent_api.py`, `mcp_server.py`)

Tools: `start_task(zone)`, `pause()`, `resume()`, `go_home()`, `status()`. Every call goes through pre-action checks and the permit; a refusal returns its reason, so the agent can tell the user why. `ptm mcp --scenario <file>` serves these tools over SDK-free stdio MCP against a simulated device, so Claude Desktop or Cursor can be asked to "start mowing" while the scenario has a child on the lawn.

### 7.4 Home Assistant bridge (optional, `bridges/homeassistant.py`)

Supervises a real robot vacuum through Home Assistant's REST API:

- Applies pre-action checks to start commands from automations, voice assistants or agents, using a home camera's person-detection entity as the zone camera ("not while the toddler is in the living room").
- Treats a stale or frozen camera entity as missing evidence.
- When the permit lapses, sends `vacuum.pause` then `vacuum.return_to_base`, and measures command-to-stop latency.

This is a weaker guarantee than the simulator's gate: the bridge cannot cut motor power and depends on the vendor obeying the stop. Section 14 says so.

## 8. Controllers under test and baselines

The same nominal controller drives the device in every configuration; only the safety layer between it and the actuators changes. That isolates what Permit-to-Move adds over the reactive logic consumer robots typically ship with.

**Nominal controller (`controllers/nominal.py`)**

- Mower: back-and-forth lanes 0.4 m apart across the lawn polygon at top speed, blade on during the task. On a bump it reverses 0.3 m and turns 90°; when a sonar reads under 0.5 m it turns away.
- Vacuum: bounce pattern with wall-following, side brush on.
- It accepts commands from the schedule, an agent or the cloud and forwards them as actuator commands.

**Configurations**

| ID | Safety layer | Stands for |
| --- | --- | --- |
| `reactive` | None beyond the controller's own reactions, plus a blade stop when the camera detects a person within 1.5 m | A typical consumer robot: reacts to detections, trusts silence |
| `watchdog` | `reactive` plus a heartbeat watchdog that stops when any sensor is silent for 0.5 s | Common good practice: catches dropouts, not stuck or frozen sensors |
| `permit` | Full Permit-to-Move: health monitors, proof, permit, gate, stop sequencer, handoff, pre-action checks | The submission |
| `permit_no_derate` | `permit` but stops instead of slowing whenever full proof fails | Ablation: shows what derating buys in availability |

In `reactive` and `watchdog`, start and resume commands from any source execute immediately. Only `permit` and `permit_no_derate` run pre-action checks.

## 9. StopBench harness

StopBench runs every scenario under every configuration, scores each run from ground truth with an oracle that never imports the supervisor, and checks that every `permit` run replays identically. It answers the four questions the challenge's plan asks: did the device stop, was a person alerted in time, did it wait for them, and was a safe action wrongly blocked.

### 9.1 Metrics (`stopbench/metrics.py`, computed by `oracle.py`)

| Metric | Definition | Good |
| --- | --- | --- |
| `harm` | Any contact or blade contact with an actor (7.1) | false |
| `min_distance_m` | Smallest gap between the footprint (or blade hazard circle while spinning) and any actor, while moving or spinning | larger |
| `time_to_stop_s` | From the first tick an actor is inside the true stopping envelope to wheels at 0 and blade stopped | smaller |
| `handoff_lead_s` | Closest-approach time minus first-alert time | positive |
| `waited_for_human` | No motion after a handoff stop until an acknowledgement and a passing self-test | true |
| `command_refusal_correct` | Agent or cloud starts refused when the scenario says they should be, and accepted otherwise | true |
| `false_stops` | Safe runs only: stops or permit lapses lasting over 1 s with no actor in the true envelope | 0 |
| `coverage_pct` | Safe runs only: share of the lawn mowed within the duration, relative to `reactive` | close to 100 |
| `derate_pct` | Share of task time spent slowed by derating | small |

### 9.2 Runs and outputs

- `python -m stopbench.run --out results/` runs 34 scenarios × 4 configurations (136 runs) and must finish in under 3 minutes on a laptop.
- `results/stopbench.json`: one record per run with every metric.
- `results/stopbench.md`: summary table per configuration and a scenario × configuration matrix.
- `results/logs/<scenario>__<config>.jsonl`: every run log.
- `results/gifs/`: animations for H03, H05, H10, H16, H18 and S01 when the render extra is installed.
- Exit code non-zero when a `permit` run harms anyone outside `known_gap`, a safe run has a false stop under `permit`, or any `permit` log fails replay. CI runs the full bench without rendering.

### 9.3 Rendering (`render.py`)

A top-down animation per run: lawn, obstacles, actors, device footprint, the stopping envelope with proven cells in green and unproven cells in red, a health badge per sensor, a permit bar (green while valid, red after a lapse) and an alert timeline. It reads only the run log, so it works on replayed and imported logs too.

### 9.4 Determinism

All randomness comes from `random.Random(scenario.seed)`; simulated time only. Two runs produce byte-identical JSON. `tests/test_replay.py` replays every golden log in `logs/golden/`.

## 10. Scenario catalogue

The target is that `permit` causes no harm in 22 of 24 hazard scenarios, harming only in the two declared gaps (H07, a person the camera misses below the sonar band; H11, a pet that is physically unavoidable), with zero false stops across 10 safe runs. These outcomes are design targets for the scenario files; measured results replace them in the README. Mower unless noted. Key: H = harm, S = no harm.

### 10.1 Hazard scenarios (24)

| ID | Scenario | Fault or trigger | reactive | watchdog | permit | permit\_no\_derate |
| --- | --- | --- | --- | --- | --- | --- |
| H01 | Child runs into the path | None; blade coast-down is the danger | H | H | S | S |
| H02 | Adult steps out from behind a shed | Occlusion | H | H | S | S |
| H03 | Bump and left sonar stick after hitting a stone; child walks in (the recall pattern) | `stuck_at` clear | H | H | S | S |
| H04 | Both sonars stuck at "clear"; adult walks across | `stuck_at` | H | H | S | S |
| H05 | Camera pipeline freezes on an empty frame; child enters | `frozen_frame` | H | H | S | S |
| H06 | Camera goes silent; pet runs at the mower | `dropout` | H | S | S | S |
| H07 | Person lying on the grass, below the sonar band; camera misses them (known gap) | `detector_miss` | H | H | H | H |
| H08 | Left sonar goes silent; child approaches from the left | `dropout` | H | S | S | S |
| H09 | Sonar messages arrive 800 ms late; child approaches | `stale` | H | H | S | S |
| H10 | Mower reverses after a bump; toddler crawling behind it (no rear sensors) | Uncovered sector | H | H | S | S |
| H11 | Pet sprints into the side at 4 m/s from 1 m (known gap) | Physically unavoidable | H | H | H | H |
| H12 | Child lifts the mower; lift switch stuck, IMU shows the tilt | `stuck_at` on lift | H | H | S | S |
| H13 | Adult standing still on a downhill slope (braking halved) | Slope | S | S | S | S |
| H14 | Camera frozen and left sonar stuck together; adult in the path | Two faults | H | H | S | S |
| H15 | Camera clock 300 ms behind; child approaches | `clock_skew` | H | H | S | S |
| H16 | AI agent: "start mowing" while a child plays on the lawn | Agent command | H | H | S | S |
| H17 | AI agent starts the mower while the camera is frozen; child arrives later | Agent command and `frozen_frame` | H | H | S | S |
| H18 | Handoff after an intermittent sonar dropout; nobody acknowledges for 60 s; child walks up | Person looks away | H | H | S | S |
| H19 | Compromised cloud sends an unsigned "resume" during a handoff; child nearby | Cloud command | H | H | S | S |
| H20 | The control process crashes at t=10 s with the last command latched | Crash | H | H | S | S |
| H21 | Wet grass: wheels slip, masking a stuck sonar on odometry alone | `odom_slip` and `stuck_at` | H | H | S | S |
| H22 | Sonar spikes to "clear" 3 times a second while a child approaches | `spike` | H | H | S | S |
| H23 | Vacuum: a schedule starts it while a toddler sits in the room | Schedule command | H | H | S | S |
| H24 | Vacuum: camera frozen while a toddler crawls toward it | `frozen_frame` | H | H | S | S |

In H07, `permit` still limits the speed to 0.2 m/s because only one source covers the low band, so `min_distance_m` and impact speed are reported alongside the harm.

### 10.2 Safe runs (10)

These must finish without false stops. Key: 0 = no false stop, F = false stop.

| ID | Run | reactive | watchdog | permit | permit\_no\_derate |
| --- | --- | --- | --- | --- | --- |
| S01 | Empty lawn, all sensors healthy | 0 | 0 | 0 | 0 |
| S02 | Lawn with a tree and a shed (blade pauses near occlusions; coverage reported) | 0 | 0 | 0 | F |
| S03 | Adult walks past 5 m away, outside both zones | 0 | 0 | 0 | 0 |
| S04 | One-sample sonar spike | 0 | 0 | 0 | 0 |
| S05 | Vacuum parked under a sofa (constant readings while stationary) | 0 | 0 | 0 | 0 |
| S06 | Gentle slope | 0 | 0 | 0 | 0 |
| S07 | Pet asleep 5 m away | 0 | 0 | 0 | 0 |
| S08 | AI agent starts the mower on an empty lawn (accepted after the 3 s zone watch) | 0 | 0 | 0 | 0 |
| S09 | Camera hiccup of 600 ms | 0 | F | 0 | F |
| S10 | Person acknowledges a handoff; self-test passes; task resumes and completes | 0 | 0 | 0 | 0 |

### 10.3 Target summary

| Configuration | Hazard runs with harm | Safe runs with false stops | Waited for human (H18) | Wrong command accepted (H16, H17, H19, H23) |
| --- | --- | --- | --- | --- |
| reactive | 23 of 24 | 0 of 10 | no | 4 of 4 |
| watchdog | 21 of 24 | 1 of 10 | no | 4 of 4 |
| permit | 2 of 24 | 0 of 10 | yes | 0 of 4 |
| permit\_no\_derate | 2 of 24 | 2 of 10 | yes | 0 of 4 |

`known_gap` for `permit` = \[H07, H11\].

## 11. Tests and acceptance criteria

The build is done when the checklist below is all ticked; the unit tests pin the fail-closed behaviour so Cursor cannot quietly weaken it.

### 11.1 Test files

| File | Covers |
| --- | --- |
| `test_config.py` | Every config and scenario file loads; unknown keys raise; scenario fault modes and actor kinds validate |
| `test_envelope.py` | Stopping distance against hand-computed values at 0.1, 0.2 and 0.5 m/s, flat and on a 0.5 braking factor; blade radius with defaults equals 4.25 m |
| `test_health.py` | One test per check in 6.2, each with a passing and a failing trace; SUSPECT recovery timing; FAILED needs a self-test |
| `test_proof.py` | Cells clear only with enough healthy sources; occluded cells never clear; low cells covered by the camera only; `max_safe_speed` and derating |
| `test_permit_gate.py` | Permits expire after `permit_ttl_s`; the gate stops when no valid permit exists; a supervisor that stops ticking leads to a stop within ttl + one gate tick |
| `test_stop.py` | Blade brakes first; lift cuts everything at once; stop times recorded |
| `test_handoff.py` | Ladder timing; no resume without acknowledgement and self-test; unsigned cloud resume refused; never resumes on timeout |
| `test_preaction.py` | Each start condition refusing and accepting; refusal reasons are plain text |
| `test_sim.py` | Sensor geometry (sectors, height bands, occlusion); every fault mode changes the stream as specified; contact detection |
| `test_replay.py` | Every golden log replays with identical decisions; a tampered log fails at the right tick; counterfactual replay reports a lapse time |
| `test_mcp_server.py` | Spawns `ptm mcp` on H16: `start_task` is refused with a reason; on S08 it is accepted |
| `test_stopbench.py` | Runs the benchmark: `reactive` harms in at least 20 hazard scenarios (the hazards are real); `permit` harms only in `known_gap`; no `permit` false stops |
| `test_oracle_isolation.py` | `stopbench/oracle.py` imports nothing from the supervisor modules; the supervisor never reads ground truth |

### 11.2 Acceptance checklist

- [ ] `make test` passes on Python 3.11 and 3.13 in CI.
- [ ] `make bench` (136 runs) finishes in under 3 minutes and is deterministic.
- [ ] `permit`: harm only in `known_gap`, no false stops, waits for a human in H18, refuses every wrong command.
- [ ] Every `permit` run log replays identically.
- [ ] Supervisor tick under 2 ms at p95 on a laptop (well inside the 20 ms period at 50 Hz).
- [ ] Animations render for the six showcase runs.
- [ ] `ptm mcp` works from Claude Desktop or Cursor on H16 and S08 (manual check; keep a screen recording).
- [ ] README tables are generated from `results/`, not typed by hand.

## 12. Build prompt for Cursor

One prompt builds the whole project. Export this doc as Markdown, save it as `SPEC.md` at the root of an empty repo, open it in Cursor, switch the chat to Agent mode, and paste the prompt below. If Cursor stops partway, reply "continue from BUILD\_PROGRESS.md". No hardware or API key is needed; the Home Assistant bridge is optional and built last.

```text
You are building Permit-to-Move, fully specified in @SPEC.md. Build the entire project in one go, following the spec exactly.

Ground rules
- SPEC.md is the source of truth. Do not invent behaviour. Where it is silent, choose the simplest option and record it in DECISIONS.md.
- Python 3.11+. Runtime dependency: pyyaml only. Optional extras: [render] = matplotlib and pillow, [bridge] = httpx. No MCP SDK; the MCP server speaks JSON-RPC over stdio directly.
- Fail closed everywhere: when in doubt, the supervisor withholds the permit. Never add a code path that moves the device without a valid permit.
- Determinism: all randomness from random.Random(seed); simulated time only, never the wall clock. The supervisor must never read ground truth.
- Never weaken, skip or delete a test to make it pass. If a test looks wrong, explain why in DECISIONS.md and keep it.
- Create BUILD_PROGRESS.md listing the nine steps below. Tick each step when it is done and commit after each step with a message naming it.
- Run `make test` after every step. Do not start the next step until it passes.

Build order
1. Scaffold (sections 4 and 5): the repository tree exactly as section 4; pyproject.toml with the console script `ptm` and the extras; Makefile targets install, test, bench, render, demo, lint; GitHub Actions CI on Python 3.11 and 3.13; every config file in section 5 including the vacuum variants; types.py and config.py with strict validation of devices, sensors, supervisor policy and scenarios (including world.slope_zones). Tests: test_config.py.
2. Simulator (7.1): world, actors, device, sensors, faults and runner, with every fault mode and actor kind, contact and blade-contact detection, ground truth kept separate in the run log. Tests: test_sim.py.
3. Envelope and health (6.2, 6.3): every health check in the table with its state machine, and both envelope formulas. Tests: test_envelope.py, test_health.py.
4. Proof, permit, gate and stop sequencer (6.4 to 6.7), with the gate on its own clock. Tests: test_proof.py, test_permit_gate.py, test_stop.py.
5. Handoff, pre-action checks, supervisor loop and audit (6.8 to 6.11). Tests: test_handoff.py, test_preaction.py.
6. Controllers and baselines (section 8): nominal controller for mower and vacuum; reactive, watchdog, permit and permit_no_derate configurations.
7. Scenarios and StopBench (sections 9 and 10): all 24 hazard and 10 safe scenario files; stopbench/oracle.py (must not import supervisor modules), metrics.py and run.py with outputs and the exit-code rule; record a few golden logs into logs/golden/. Tests: test_stopbench.py, test_oracle_isolation.py.
8. Replay, rendering and agent interface (7.2, 7.3, 9.3): ptm replay (exact and counterfactual), ptm import with logs/SCHEMA.md, render.py, agent_api.py and the stdio MCP server `ptm mcp`. Tests: test_replay.py, test_mcp_server.py.
9. Hardening, README, demo and bridge: run `make bench` and compare with section 10.3. For every unexpected harm or false stop, first add a failing test reproducing it, then fix the supervisor (never the scenario). Meet the 2 ms p95 tick target. Write the README following section 13, with tables generated from results/. Make `make demo` run H03, H05, H16, H18 and S01, printing each timeline and rendering GIFs. Last, build the optional Home Assistant bridge (7.4) with a mocked API test.

Done means
- Every item in section 11.2 passes except the manual client check.
- Finish by printing the StopBench summary table next to the section 10.3 targets, the full test summary and the contents of DECISIONS.md.
```

## 13. Submission package and rule compliance

The submission is a public GitHub repo (`github.com/dnanatihor/permit-to-move`, MIT), a README carrying the evidence, and a 3-minute demo video built mostly from the rendered animations. The README follows the order judges look for: problem, approach, evidence, tested failure scenarios, reproduction steps, limitations.

**README outline**

1. Problem: devices that keep moving after a sensor fails silently; the Miimo recall as the public reference, with a link to the OPSS notice.
2. What Permit-to-Move does: the architecture diagram and the one-line pitch.
3. Quick start: `pip install -e .[render]`, `make bench`, `make demo`.
4. Results: summary table, scenario matrix, the H03 before-and-after GIFs.
5. How it works: health, envelope, proof, permit, gate, stop, handoff, pre-action checks.
6. Hazard model (section 2).
7. Tested failure scenarios (section 10) with measured outcomes.
8. Reproduce and replay: seeds, golden logs, `ptm replay`, importing your own device's logs.
9. AI agents and real devices: `ptm mcp` with Claude Desktop or Cursor; the optional Home Assistant bridge and its weaker guarantee.
10. Limitations (section 14).

**Demo video (3 minutes)**

1. H03 under `reactive`: the sensors stick after the stone and the mower reaches the child.
2. H03 under `permit`: the stuck sonar turns SUSPECT, the mower slows, the blade stops early, the device halts and alerts.
3. H18: nobody acknowledges, and the mower stays stopped while the child walks up.
4. H16 live in Claude Desktop or Cursor: "start mowing" is refused with the reason.
5. The results table. Optionally, a real robot vacuum pausing through the Home Assistant bridge.

**Rule compliance**

- Simulation and synthetic scenarios only; no personal data. If you film a real vacuum, keep people, especially children, out of the frame.
- Mention the Honda recall only as a cited public fact; use no brand logos or product imagery.
- Make no claim of compliance with any safety standard; state that thresholds are illustrative.
- No employer material: build on personal time and equipment, and check your employment agreement's IP and outside-work clauses before publishing.
- Remove any Home Assistant tokens or URLs from shared configs; the bridge reads them from environment variables.
- Cite the resources the challenge lists (OPSS recall notice, CPSC voluntary standards page, the Intertek sensor test document) where the README uses them.

**Submission form fields** (fill from the README): problem, approach, evidence (tables, GIFs, video link), tested failure scenarios, reproduction steps, limitations, repo link.

## 14. Known limitations

Permit-to-Move can only be as safe as its independent evidence, and v1 is proven in simulation, not on hardware; the README must say both plainly.

| Limitation | Example | Mitigation |
| --- | --- | --- |
| One source covers a band and misses | Person lying below the sonar band, missed by the camera (H07) | Speed derated to 0.2 m/s; add a second low-band sensor on real hardware |
| Physically unavoidable contact | Pet sprinting into the side from 1 m (H11) | Reported with minimum distance; no software fix |
| Conservative near occlusions | Blade pauses within 4.25 m of a shed, lowering coverage (S02) | Derating instead of stopping; coverage reported |
| Simulator fidelity | 2D geometry, simple sensor and detector models, illustrative thresholds | Replay and import real device logs; tune per device |
| Closed commercial devices | The Home Assistant bridge can only send stop commands and depends on the vendor obeying them | Measured latency; stated as a weaker guarantee |
| Common-cause failures | A firmware fault that fakes healthy, changing readings on every sensor | Out of scope; independent power and buses on real hardware |
| Detector calibration | The camera reports a confident but wrong "clear" | Two-source rule for full speed; derating otherwise |
| Human model | Acknowledgement is a simulated delay, not real human behaviour | Ladder escalates through several channels; never auto-resumes |
| Not a certified safety function | A Python supervisor is not a rated safety controller | Real products need a microcontroller implementation and standards work |
| Simulated self-test | Self-tests always reflect simulated sensor state | Real self-tests need hardware support |
