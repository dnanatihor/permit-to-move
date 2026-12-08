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
from ptm.types import ActuatorCmd, Command, SensorMsg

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


def _message_dict(message: SensorMsg) -> dict:
    return {
        "sensor_id": message.sensor_id,
        "seq": message.seq,
        "t_sent": message.t_sent,
        "t_recv": message.t_recv,
        "value": message.value,
        "frame_hash": message.frame_hash,
    }
