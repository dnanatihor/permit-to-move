"""Fixed-rate loop. Ground truth is written only into the run log, never handed to a supervisor."""

from __future__ import annotations

from collections.abc import Callable

from ptm import __version__
from ptm.config import DeviceProfile, Scenario, SensorSuite
from ptm.sim.actors import build_actors
from ptm.sim.device import Device, blade_contact, body_contact
from ptm.sim.faults import FaultInjector
from ptm.sim.sensors import SensorRig
from ptm.sim.world import World
from ptm.types import ActuatorCmd, Command, Pose, SensorMsg

TICK_HZ = 50.0
DT = 1.0 / TICK_HZ

SupervisorFn = Callable[[float, list[SensorMsg], list[Command]], dict | None]
ControlFn = Callable[[float, list[SensorMsg], Device], ActuatorCmd]


def tick_time(tick: int, tick_hz: float = TICK_HZ) -> float:
    """Simulated time as an integer number of milliseconds, returned as seconds."""
    step_ms = int(round(1000.0 / tick_hz))
    return (tick * step_ms) / 1000.0


def run_simulation(
    scenario: Scenario,
    device_profile: DeviceProfile,
    sensors: SensorSuite,
    *,
    command: ActuatorCmd | None = None,
    control: ControlFn | None = None,
    supervisor: SupervisorFn | None = None,
    config_name: str = "sim",
    tick_hz: float = TICK_HZ,
) -> list[dict]:
    """Step one scenario. ``supervisor`` receives messages and commands only."""
    dt = 1.0 / tick_hz
    rng_seed = scenario.seed
    import random

    rng = random.Random(rng_seed)
    world = World(scenario.world)
    actors = build_actors(scenario.actors)
    device = Device(device_profile, scenario.start_pose)
    rig = SensorRig(sensors, rng, tick_hz=tick_hz)
    faults = FaultInjector(scenario.faults, dt)
    held_command = command if command is not None else ActuatorCmd(0.0, 0.0, False)
    total = int(round(scenario.duration_s * tick_hz))
    records: list[dict] = [
        {
            "type": "header",
            "scenario_id": scenario.id,
            "seed": scenario.seed,
            "config": config_name,
            "version": __version__,
            "device": device_profile.name,
        }
    ]
    pending = list(scenario.commands)
    for tick in range(total):
        t = tick_time(tick, tick_hz)
        for actor in actors:
            actor.place(t, device.x, device.y)
        for event in scenario.events:
            if event.kind == "lift" and abs(event.t - t) <= dt * 0.5 + 1e-9:
                rig.raise_lift(t)
                device.tilt_deg = 25.0
        if not rig.lifted(t):
            device.tilt_deg = 0.0
        raw = rig.sample(tick, t, device, world, actors)
        delivered = faults.apply(t, raw)
        due = _due_commands(pending, t, dt, tick)
        commands = [
            Command(
                source=item.source,
                cmd=item.cmd,
                args={"zone": item.zone} if item.zone is not None else dict(item.args),
                signed=item.signed,
                t=item.t,
            )
            for item in due
        ]
        decision = None
        if supervisor is not None:
            decision = supervisor(t, delivered, commands)
        if control is not None:
            held_command = control(t, delivered, device)
        device.step(held_command.speed_mps, held_command.turn_rate_dps, held_command.blade_on, dt, world)
        truth = {
            "actors": [
                {"id": actor.id, "kind": actor.kind, "x": actor.x, "y": actor.y, "height_m": actor.height}
                for actor in actors
            ],
            "contact": body_contact(device, actors),
            "blade_contact": blade_contact(device, actors),
        }
        records.append(
            {
                "type": "tick",
                "tick": tick,
                "t": t,
                "sensors": [_message_dict(message) for message in delivered],
                "commands": [
                    {"t": item.t, "source": item.source, "cmd": item.cmd, "signed": item.signed}
                    for item in commands
                ],
                "decision": decision,
                "device": {
                    "x": device.x,
                    "y": device.y,
                    "heading_deg": device.heading,
                    "speed_mps": device.speed,
                    "blade": device.blade,
                },
                "ground_truth": truth,
            }
        )
    return records


def _due_commands(pending, t: float, dt: float, tick: int):
    due = []
    keep = []
    for command in pending:
        if tick == 0 and command.t <= t + 1e-9:
            due.append(command)
        elif tick > 0 and t - dt < command.t <= t + 1e-9:
            due.append(command)
        else:
            keep.append(command)
    pending[:] = keep
    return due


def run_configured(
    scenario: Scenario,
    device_profile: DeviceProfile,
    sensors: SensorSuite,
    policy,
    config_name: str,
    *,
    tick_hz: float = TICK_HZ,
) -> list[dict]:
    """Run one scenario under reactive, watchdog, permit, or permit_no_derate."""
    import random

    from ptm.controllers.nominal import NominalController
    from ptm.controllers.reactive import apply_reactive
    from ptm.controllers.watchdog import Watchdog
    from ptm.gate import ActuatorGate
    from ptm.supervisor import Supervisor

    dt = 1.0 / tick_hz
    rng = random.Random(scenario.seed)
    world = World(scenario.world)
    actors = build_actors(scenario.actors)
    device = Device(device_profile, scenario.start_pose)
    rig = SensorRig(sensors, rng, tick_hz=tick_hz)
    faults = FaultInjector(scenario.faults, dt)
    permit_mode = config_name in {"permit", "permit_no_derate"}
    supervisor = None
    gate = None
    if permit_mode:
        supervisor = Supervisor(
            device_profile,
            sensors,
            policy,
            world,
            Pose(scenario.start_pose.x, scenario.start_pose.y, scenario.start_pose.heading_deg),
            derate=config_name != "permit_no_derate",
        )
        gate = ActuatorGate()
    controller = NominalController(device_profile, world)
    watchdog = Watchdog([sensor.id for sensor in sensors.sensors]) if config_name == "watchdog" else None
    human = _Human(scenario.human)
    total = int(round(scenario.duration_s * tick_hz))
    records: list[dict] = [
        {
            "type": "header",
            "scenario_id": scenario.id,
            "title": scenario.title,
            "seed": scenario.seed,
            "config": config_name,
            "version": __version__,
            "device": device_profile.name,
            "expect": scenario.expect,
            "known_gap": scenario.known_gap,
        }
    ]
    pending = list(scenario.commands)
    min_confidence = 0.5
    for sensor in sensors.sensors:
        if sensor.kind == "person_detector" and sensor.min_confidence is not None:
            min_confidence = sensor.min_confidence
    crashed = False
    for tick in range(total):
        t = tick_time(tick, tick_hz)
        for actor in actors:
            actor.place(t, device.x, device.y)
        for event in scenario.events:
            if event.kind == "lift" and abs(event.t - t) <= dt * 0.5 + 1e-9:
                rig.raise_lift(t)
        if not rig.lifted(t):
            device.tilt_deg = 0.0
        delivered = faults.apply(t, rig.sample(tick, t, device, world, actors))
        due_specs = _due_commands(pending, t, dt, tick)
        commands = [
            Command(
                source=item.source,
                cmd=item.cmd,
                args={"zone": item.zone} if item.zone is not None else dict(item.args),
                signed=item.signed,
                t=item.t,
            )
            for item in due_specs
        ]
        tick_events: list[dict] = []
        if permit_mode and supervisor is not None and gate is not None:
            if human.due(t):
                human.done = True
                for event in supervisor.handoff.acknowledge(t, supervisor.health):
                    tick_events.append(_event_dict(event))
            if scenario.supervisor_crash_t is not None and t + 1e-9 >= scenario.supervisor_crash_t:
                crashed = True
            if not crashed:
                decision = supervisor.tick(t, delivered, commands)
                for event in supervisor.last_events:
                    tick_events.append(_event_dict(event))
            else:
                decision = supervisor._decision(supervisor.permits.active(t))
            human.note(t, tick_events)
            if supervisor.task_active and controller.task is None:
                controller.accept(Command("schedule", "start_task", {}, signed=False))
            if supervisor.release_stop:
                gate.stop.reset()
                supervisor.release_stop = False
                controller.accept(Command("schedule", "resume", {}, signed=False))
            controller.observe(delivered)
            commanded = controller.command(device, dt)
            if supervisor.immediate_cut:
                gated = gate.tick(t, commanded, None, immediate_cut=True)
                device.cut_immediately()
            else:
                gated = gate.tick(t, commanded, supervisor.permits.active(t))
                device.step(gated.speed_mps, gated.turn_rate_dps, gated.blade_on, dt, world)
            gate.stop.observe(t, device.speed, device.blade)
        else:
            for command in commands:
                controller.accept(command)
                tick_events.append(
                    {"t": t, "kind": "command_accepted", "data": {"source": command.source, "cmd": command.cmd}}
                )
            controller.observe(delivered)
            commanded = controller.command(device, dt)
            camera = controller.latest.get("camera_front")
            commanded = apply_reactive(commanded, camera, min_confidence)
            if watchdog is not None:
                watchdog.observe(t, delivered)
                commanded = watchdog.filter(t, commanded)
            device.step(commanded.speed_mps, commanded.turn_rate_dps, commanded.blade_on, dt, world)
            decision = {
                "permit_id": None,
                "max_speed": None,
                "blade_allowed": commanded.blade_on,
                "health": {},
                "handoff": "IDLE",
                "immediate_cut": False,
                "task_active": controller.task is not None,
            }
        records.append(
            {
                "type": "tick",
                "tick": tick,
                "t": t,
                "sensors": [_message_dict(message) for message in delivered],
                "commands": [
                    {
                        "t": item.t,
                        "source": item.source,
                        "cmd": item.cmd,
                        "signed": item.signed,
                    }
                    for item in commands
                ],
                "events": tick_events,
                "decision": decision,
                "device": {
                    "x": device.x,
                    "y": device.y,
                    "heading_deg": device.heading,
                    "speed_mps": device.speed,
                    "blade": device.blade,
                },
                "ground_truth": {
                    "actors": [
                        {
                            "id": actor.id,
                            "kind": actor.kind,
                            "x": actor.x,
                            "y": actor.y,
                            "height_m": actor.height,
                        }
                        for actor in actors
                    ],
                    "contact": body_contact(device, actors),
                    "blade_contact": blade_contact(device, actors),
                },
            }
        )
    return records


class _Human:
    def __init__(self, spec):
        self.spec = spec
        self.ack_at: float | None = None
        self.done = False

    def note(self, t: float, events: list[dict]) -> None:
        if self.spec is None or self.done or self.spec.ack_delay_s is None or self.ack_at is not None:
            return
        for event in events:
            channel = event.get("data", {}).get("channel")
            if event.get("kind") == "handoff_alert" and channel in self.spec.notices:
                self.ack_at = t + self.spec.ack_delay_s
                return

    def due(self, t: float) -> bool:
        return self.ack_at is not None and not self.done and t + 1e-9 >= self.ack_at


def _event_dict(event) -> dict:
    return {"t": event.t, "kind": event.kind, "data": event.data}


def _message_dict(message: SensorMsg) -> dict:
    return {
        "sensor_id": message.sensor_id,
        "seq": message.seq,
        "t_sent": message.t_sent,
        "t_recv": message.t_recv,
        "value": message.value,
        "frame_hash": message.frame_hash,
    }
