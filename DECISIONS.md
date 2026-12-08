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
