"""Mass estimate (conceptual level).

MTOW = payload + battery + structure + propulsion + avionics.

Battery mass is set by the mission energy (cruise endurance + hover budget),
and both power terms depend on MTOW, so mission.py closes this loop with a
fixed-point iteration. This module only provides the component estimates.

Coefficients are conceptual-design values with sources noted inline; they are
the first thing to tune against a real airframe.
"""
from __future__ import annotations

from functools import lru_cache

import aerosandbox as asb
import numpy as np

from .config import DesignVars, MaterialSpec
from .geometry import _trapezoid_chords

WING_AREAL_DENSITY = 2.5     # kg/m^2 built wing mass (foam-composite small UAV)
TAIL_AREAL_DENSITY = 2.0     # kg/m^2 built tail mass (thin stabiliser surfaces)
FUSELAGE_MASS_FRACTION = 0.12  # fuselage+booms as fraction of MTOW
AVIONICS_MASS_KG = 0.30      # FC, GPS, radio, wiring
BATTERY_SPECIFIC_ENERGY_WH_KG = 180.0  # LiPo pack, usable (~150-200 typical)
BATTERY_USABLE_FRACTION = 0.85          # don't drain below ~15%


@lru_cache(maxsize=32)
def _airfoil_props(name: str) -> tuple[float, float]:
    """(enclosed area / c^2, perimeter / c) for a unit-chord airfoil."""
    from .airfoils import resolve
    c = resolve(name).coordinates
    x, y = c[:, 0], c[:, 1]
    area = 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))  # shoelace
    perim = float(np.sum(np.hypot(np.diff(x), np.diff(y))))
    return float(area), perim


def printed_wing_mass_kg(dv: DesignVars, mat: MaterialSpec, area_m2: float | None = None) -> float:
    """Estimate a 3D-printed wing's mass: shell walls + gyroid infill.

    shell   = wetted surface area * (n_walls * line_width) * density
    interior = airfoil section area integrated over span (trapezoid closed form:
              integral c^2 dy = b*(Cr^2 + Cr*Ct + Ct^2)/3)
    infill  = (interior - shell) * infill_fraction * density
    Verified example (naca4412, S=0.152 m^2, b=1.46, taper 0.58, PLA 2 walls
    0.4 mm, 5% gyroid): shell 0.31 kg + infill 0.07 kg = 0.38 kg total.
    """
    area_m2 = dv.wing_area_m2 if area_m2 is None else area_m2
    af_area, af_perim = _airfoil_props(dv.airfoil)
    c_root, c_tip = _trapezoid_chords(area_m2, dv.span_m, dv.taper)
    b = dv.span_m

    t_shell = mat.n_walls * mat.line_width_mm / 1000.0        # m
    wetted = af_perim * area_m2                                # perim*c integ = perim_unit * S
    shell_vol = wetted * t_shell
    interior_vol = af_area * b * (c_root**2 + c_root * c_tip + c_tip**2) / 3.0
    infill_vol = max(interior_vol - shell_vol, 0.0) * mat.infill_fraction
    return (shell_vol + infill_vol) * mat.density_kg_m3


def wing_mass_kg(dv: DesignVars, mat: MaterialSpec | None = None) -> float:
    """Printed estimate when a material is given (and enabled), else areal density."""
    if mat is not None and mat.use_printed:
        if dv.wing_area_m2 <= 0:
            return 0.0
        # split across wings the same way geometry does (tandem = 2 x half-area)
        return printed_wing_mass_kg(dv, mat)
    return WING_AREAL_DENSITY * dv.wing_area_m2


def battery_mass_kg(energy_Wh: float) -> float:
    return energy_Wh / (BATTERY_SPECIFIC_ENERGY_WH_KG * BATTERY_USABLE_FRACTION)


def tail_mass_kg(tail_area_m2: float) -> float:
    return TAIL_AREAL_DENSITY * tail_area_m2


def mtow_kg(dv: DesignVars, payload_kg: float, battery_kg: float,
            rotor_mass_kg: float, mat: MaterialSpec | None = None,
            tail_kg: float = 0.0, calibration: float = 1.0) -> float:
    """Close the weight buildup. Fuselage scales with MTOW, so solve for it.

    MTOW = payload + battery + cal*(wing + tail) + propulsion + avionics + cal*f*MTOW
    => MTOW = (fixed terms) / (1 - cal*f)
    `calibration` scales printed structure to match a weighed build (see VALIDATION.md).
    """
    struct = calibration * (wing_mass_kg(dv, mat) + tail_kg)
    fixed = payload_kg + battery_kg + struct + rotor_mass_kg + AVIONICS_MASS_KG
    return fixed / (1.0 - calibration * FUSELAGE_MASS_FRACTION)
