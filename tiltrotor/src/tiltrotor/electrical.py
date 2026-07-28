"""Electrical power-system spec — wire gauge, connectors, ESC and fuse ratings.

The BOM lists the components; this sizes the WIRING so the airframe is actually
buildable (undersized wire is a fire risk). All from the computed pack currents
(flight.battery_power_check): peak pack current sets the main lead and connector,
per-motor current sets the motor leads and ESC rating.
"""
from __future__ import annotations

import math

# AWG -> conservative power-transmission current rating (A), insulated/bundled.
_AWG_AMPS = [(20, 11), (18, 16), (16, 22), (14, 32), (12, 41), (10, 55), (8, 73), (6, 101)]
_CONNECTORS = [("XT30", 30), ("XT60", 60), ("XT90", 90), ("XT150", 150)]


def _pick_awg(current_A: float) -> int:
    for awg, cap in _AWG_AMPS:
        if cap >= current_A:
            return awg
    return _AWG_AMPS[-1][0]                      # thickest listed (else busbar territory)


def _pick_connector(current_A: float) -> str:
    for name, cap in _CONNECTORS:
        if cap >= current_A:
            return name
    return "busbar / anti-spark"


def electrical_spec(dv, inp, res) -> dict:
    from .flight import battery_power_check
    bp = battery_power_check(inp, res)
    v = bp["pack_voltage_V"]
    i_hover = bp["hover_current_A"]
    i_peak = bp["peak_current_A"]
    n = inp.n_rotors
    i_motor_peak = i_peak / n
    return {
        "pack_voltage_V": v,
        "cells_S": inp.battery_cells_S,
        "hover_current_A": i_hover,
        "peak_current_A": i_peak,
        "per_motor_peak_A": i_motor_peak,
        "hover_power_W": res.hover_power_W,
        "main_lead_AWG": _pick_awg(i_peak),
        "motor_lead_AWG": _pick_awg(i_motor_peak),
        "main_connector": _pick_connector(i_peak),
        "esc_rating_A": math.ceil(i_motor_peak * 1.3),      # +30% headroom per ESC
        "fuse_A": math.ceil(i_peak * 1.2),                  # main fuse / breaker
    }
