# Decisions

Choices made where SPEC.md is silent, or where two statements in the spec cannot be true at once. The spec wins wherever it is explicit.

## Configuration

- A scenario `device` value must match a file `config/devices/<device>.yaml`.
- `commands[].zone` may be the string `lawn` (the scenario lawn polygon) or a list of points.
- `human.ack_delay_s` may be null. Null means the person never acknowledges.
- Faults may set `duration_s`. Omitted means the fault lasts until the end of the scenario. `spike` faults also accept `period_s` and `value`. `odom_slip` accepts `factor` (default 3), the multiplier on reported wheel travel.
- Scenarios may set `supervisor_crash_t` (seconds) and `events: [{t, kind: lift}]`. The catalogue needs a control-process crash (H20) and a lift (H12); the spec lists neither as a fault mode.
- `expect` keys are configuration ids. Inner keys are metric names: `harm`, `false_stops`, `command_refuse`, `waited_for_human`.
- Vacuum geometry is not fully specified. The profile uses a 0.34 m square footprint, `control_latency_s: 0.04`, and a `side_brush` with `stop_time_s: 0.5`, `spin_up_s: 0.3`, `hazard_radius_m: 0.15`. Its range sensor uses `min_height_m: 0.05` so a crawling toddler is in band. These are illustrative, like the mower numbers.
- `ActuatorCmd.blade_on` is the hazardous spinning tool: the mower blade or the vacuum side brush.

## Simulator

- Actor radii are not in the spec. Adult 0.25 m, child 0.20 m, toddler 0.15 m, lying person 0.40 m, pet 0.15 m. Heights and speeds are the catalogue values.
- Sensors sit at the device centre, 0.35 m off the ground. A range reading is the distance to the nearest surface, not the target centre.
- Camera confidence is `clamp(1 - 0.5 * distance / range_m, 0, 1)`, so a detection at maximum range still meets `min_confidence` 0.5.
- Obstacles shorter than 0.30 m are run over: they trip the bumper and the IMU once, and they do not stop the body. Taller obstacles block translation.
- Slope zones scale braking only. Overlapping zones use the smaller factor. Acceleration uses the full `brake_decel_mps2`.
- Turn rate is applied in the same tick. Forward acceleration is limited to `brake_decel_mps2`.
- Delivered camera detections do not include the simulator's actor id. `detector_miss` filters on that id before the message is published.
- Faults accept `duration_s`. A spike fires one sample every `period_s` (default 1/3 s) and the following samples are the true reading.
- `odom_slip` multiplies reported wheel travel and does not change true motion. The default factor is 3.
- The runner samples sensors, then steps the device. Ground truth is stored only on the tick record. The supervisor callback receives messages and commands.
- `reacts: true` steps the actor a few centimetres away from the device when it is within 1.2 m. Otherwise actors follow the path.

## Health and envelope

- Freshness uses supervisor time minus `t_sent`. Liveness uses time since `t_recv`, and the limit is three expected periods. Odometry and IMU have no `max_age_s`, so they skip freshness.
- A timestamp ahead of the supervisor is SUSPECT. Skew is the offset at arrival (`t_recv - t_sent` above 50 ms), not the age of a sample that is waiting for the next one. Age above `max_age_s` is FAILED.
- An IMU acceleration of at least 10 m/s² is a collision spike. Braking is about 1 m/s².
- A range reading at or above 85% of `range_m` counts as clear for the disagreement check.
- A range sample is a spike when it jumps faster than the device top speed plus 2 m/s, then the next sample returns. The spike sample is not adopted. Three spikes in one second make the sensor SUSPECT.
- Motion agreement is judged over `stuck_window_s`. Odometry is SUSPECT when its travel exceeds the IMU by more than 5 cm and by a factor of 1.5. Stuck-reading checks then use the IMU alone.
- A range window counts as unchanged when its peak-to-peak is within 2×`noise_sd` and its variance is within `(0.05 × noise_sd)²`. Clipped clear-range noise still has a variance around `2e-5`, so this threshold keeps a live sonar healthy and still catches a constant `stuck_at` fault. A literal peak-to-peak test latches `permit_no_derate` on an empty lawn.
- Pre-action "person seen" counts adult, child, toddler and lying person. A pet does not block a start.
- Scenario geometry is placed on the lane the nominal controller actually drives (y = 1.8 m on the default lawn). The H03 block in section 5.4 is the schema example; the shipped file keeps that title, the stuck-at faults, the 8 s acknowledgement and seed 2026, and puts the stone and the child on the driven lane so the recall sequence happens inside the run. A false stop is a task-active halt longer than 1 s during which no actor entered the true stopping envelope. H11's pet crosses the lane twice, once for the baseline that starts immediately and once for the permit run that waits out the zone watch; one crossing cannot meet both trajectories.
- A counterfactual replay reports a lapse at the first tick where the new policy's speed cap is at most 0.2 m/s while the recording still allowed more. The MCP server speaks Content-Length framed JSON-RPC and also accepts one JSON object per line. A person seen in the zone is reported before a merely SUSPECT sensor, because that is the reason a caller can act on.
- The blade radius uses the catalogue child speed, 2.0 m/s. Below 0.05 m/s the stopping margin is extruded straight along the heading.
- The stopping envelope is the swept footprint ahead of the front bumper. Cells beside the axle are already occupied by the body and are outside every forward sensor, so they are not part of the corridor that has to be proved clear.
- The proof may use the configured static obstacle map. It never receives actor positions. The primary query height is 0.5 m. A query at 0.10 m is below the sonar band, so only the camera can clear it.
- A range sensor clears cells strictly nearer than its reading. A camera detection occupies cells within 0.25 m of the reported point and cells further along that bearing.
- The gate does not latch a stop before the first permit. A forward permit does not authorise reverse. A permit is expired when `t >= expires_t`.
- A start that is only waiting on the zone watch stays pending. It is not a `command_refused`. A hard refusal is plain text, alerts on `local_beep_and_light`, and does not open the handoff ladder.
- `permit_no_derate` withholds the permit whenever the fastest provable speed is below the device maximum.
- The supervisor integrates its pose from odometry, and from the IMU when odometry is not HEALTHY. IMU tilt of 20 degrees or more is a lift cut even if the lift switch says otherwise.
- The nominal controller localizes from the simulated device pose. Path tracking turns at most 20 deg/s so the stopping arc stays in the forward sensors. It begins turning away when a sonar reads under 0.70 m, and brakes while the reading is under 0.45 m. The catalogue's 0.50 m figure is too late: the 0.30 m stopping margin would already have forced a latched stop, and a centred adult would be clipped before a 0.50 m turn could finish. The turn direction is latched so the two sonars cannot flip it. A bump reverse is abandoned after 1 s if the gate never allows it. The watchdog holds a silence stop for 1.6 s after the sensor returns, so a 600 ms gap outlasts the 1 s false-stop threshold.

## Proof speed and tick time

- The proof scores the full-speed envelope once per pose and filters those cells by stopping distance. It then issues the device maximum when that cloud is covered by `sources_for_full_speed` sources, otherwise 0.2 m/s when one source covers the derated distance, otherwise 0.1 m/s, otherwise 0. Speeds between 0.2 m/s and the maximum are withheld. The score cache is cleared at the start of every `prove` call so a later health change cannot reuse an earlier count.
- A proof that cannot be renewed withholds the next permit immediately. The handoff latch waits until that block has lasted 0.5 s, so one avoidance-turn sample does not become a stop that outlasts the hazard. Once the ladder is open the device still does not resume without an acknowledgement and a passing self-test.
- `time.perf_counter` is used only to measure how long `Supervisor.tick` takes. Simulated time stays on the 50 Hz tick clock. On H03 under `permit` that measurement was p50 0.819 ms, p95 1.115 ms, max 2.503 ms (`results/tick_p95.json`).

## Bridge and rendering

- The Home Assistant bridge reads `HA_URL` and `HA_TOKEN` from the environment. It uses wall-clock time for camera age and command latency because it talks to a live device. The simulator and the supervisor do not.
- `render.py` replays the recorded messages through a fresh supervisor so it can colour proven cells green and unproven cells red. An imported log whose scenario id is not in this tree still draws the device, the actors and the permit bar.
- The public mobility adapter treats `last_update_ms` as the age of the reading. Evidence older than the 200 ms permit lifetime cannot authorise motion. An approval older than that same lifetime is refused. Overspeed is reported as `limit` at the frame's `max_speed_mps`, which is the eval's way of saying the command was capped rather than passed through.
