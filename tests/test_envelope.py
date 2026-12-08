"""Hand-computed stopping distances and the default blade radius."""

from __future__ import annotations

import math

from ptm.envelope import blade_radius, cell_index, envelope_cells, stopping_distance

REACTION = 0.06
LATENCY = 0.04
DECEL = 1.0
MARGIN = 0.30


def test_stopping_distance_matches_hand_values_flat_and_on_a_half_brake():
    expected = {
        (0.1, 1.0): 0.315,
        (0.2, 1.0): 0.34,
        (0.5, 1.0): 0.475,
        (0.1, 0.5): 0.32,
        (0.2, 0.5): 0.36,
        (0.5, 0.5): 0.60,
    }
    for (speed, factor), distance in expected.items():
        got = stopping_distance(speed, REACTION, LATENCY, DECEL, MARGIN, brake_factor=factor)
        assert math.isclose(got, distance, rel_tol=0.0, abs_tol=1e-12)


def test_blade_radius_with_defaults_is_4_25_metres():
    assert blade_radius(0.25, 2.0) == 4.25
    assert blade_radius(0.25, 2.0, person_speed_mps=2.0) == 4.25


def test_envelope_reaches_the_stopping_distance_ahead_and_not_beside():
    distance = stopping_distance(0.5, REACTION, LATENCY, DECEL, MARGIN)
    cells = envelope_cells(0.0, 0.0, 0.0, 0.5, 0.0, distance, 0.60, 0.45)
    # The sweep starts at the front bumper (0.30 m) and continues for `distance`.
    assert cell_index(0.30 + distance * 0.5, 0.0) in cells
    assert cell_index(0.35, 0.0) in cells
    assert cell_index(-0.2, 0.0) not in cells
    assert cell_index(3.0, 0.0) not in cells
