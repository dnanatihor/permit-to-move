"""Blade brake is commanded first. A lift cuts both actuators at once."""

from __future__ import annotations

from pathlib import Path

from ptm.config import PoseSpec, WorldSpec, load_device
from ptm.sim.device import Device
from ptm.sim.world import World
from ptm.stop import StopSequencer

ROOT = Path(__file__).resolve().parents[1]


def _device() -> Device:
    return Device(load_device(ROOT / "config" / "devices" / "mower.yaml"), PoseSpec(0.0, 0.0, 0.0))


def _world() -> World:
    return World(WorldSpec(lawn=[(0, 0), (5, 0), (5, 5), (0, 5)]))


def test_blade_brakes_first_and_stop_times_are_recorded():
    device = _device()
    device.speed = 0.5
    device.blade = 1.0
    stop = StopSequencer()
    world = _world()
    stop.trigger(0.0, "envelope")
    command = stop.command()
    assert command.blade_on is False
    assert command.speed_mps == 0.0
    assert stop.blade_brake_t == 0.0

    t = 0.0
    dt = 0.02
    while t < 3.0 and (stop.wheels_stopped_t is None or stop.blade_stopped_t is None):
        device.step(command.speed_mps, command.turn_rate_dps, command.blade_on, dt, world)
        t = round(t + dt, 5)
        stop.observe(t, device.speed, device.blade)
        if t < 0.05:
            assert device.blade < 1.0
            assert device.speed > 0.4
    assert stop.wheels_stopped_t is not None
    assert stop.blade_stopped_t is not None
    assert stop.blade_brake_t < stop.wheels_stopped_t < stop.blade_stopped_t


def test_lift_cuts_wheels_and_blade_at_once():
    device = _device()
    device.speed = 0.5
    device.blade = 1.0
    stop = StopSequencer()
    stop.trigger(1.25, "lift", lift=True)
    assert stop.command().blade_on is False
    assert stop.command().speed_mps == 0.0
    device.cut_immediately()
    stop.observe(1.25, device.speed, device.blade)
    assert device.speed == 0.0
    assert device.blade == 0.0
    assert stop.wheels_stopped_t == 1.25
    assert stop.blade_stopped_t == 1.25
