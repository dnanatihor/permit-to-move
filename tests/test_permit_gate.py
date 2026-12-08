"""Permits expire, and a gate with no permit stops within one extra tick."""

from __future__ import annotations

from ptm.gate import ActuatorGate
from ptm.permit import PermitIssuer
from ptm.stop import StopSequencer
from ptm.types import ActuatorCmd


def test_permit_ids_increase_and_the_permit_expires_after_ttl():
    issuer = PermitIssuer(0.2)
    first = issuer.issue(0.0, 0.5, True)
    second = issuer.issue(0.02, 0.2, False)
    assert second.id > first.id
    assert first.expires_t == 0.2
    assert second.expires_t == 0.22
    assert issuer.active(0.2) is second
    assert issuer.active(0.22) is None


def test_gate_clamps_to_the_permit_and_stops_when_it_expires():
    issuer = PermitIssuer(0.2)
    gate = ActuatorGate(StopSequencer())
    held = gate.tick(0.0, ActuatorCmd(0.5, 0.0, True), None)
    assert held.speed_mps == 0.0
    assert held.blade_on is False
    assert gate.stop.active is False

    permit = issuer.issue(0.0, 0.5, True)
    moving = gate.tick(0.0, ActuatorCmd(0.8, 15.0, True), permit)
    assert moving.speed_mps == 0.5
    assert moving.turn_rate_dps == 15.0
    assert moving.blade_on is True

    slower = issuer.issue(0.02, 0.2, False)
    clamped = gate.tick(0.02, ActuatorCmd(0.5, 0.0, True), slower)
    assert clamped.speed_mps == 0.2
    assert clamped.blade_on is False

    reverse = gate.tick(0.04, ActuatorCmd(-0.3, 20.0, False), slower)
    assert reverse.speed_mps == 0.0

    expired = gate.tick(0.22, ActuatorCmd(0.5, 0.0, True), issuer.active(0.22))
    assert gate.stop.active
    assert gate.stop.reason == "no_permit"
    assert expired.speed_mps == 0.0
    assert expired.blade_on is False


def test_a_supervisor_that_stops_ticking_stops_the_gate_within_ttl_plus_one_tick():
    ttl = 0.2
    dt = 0.02
    issuer = PermitIssuer(ttl)
    gate = ActuatorGate()
    issuer.issue(0.0, 0.5, True)
    trigger = None
    for index in range(20):
        t = round(index * dt, 5)
        if index == 0:
            permit = issuer.active(t)
        else:
            permit = issuer.active(t)
        gate.tick(t, ActuatorCmd(0.5, 0.0, True), permit)
        if gate.stop.active and trigger is None:
            trigger = gate.stop.t_trigger
    assert trigger is not None
    assert trigger <= ttl + dt + 1e-9
