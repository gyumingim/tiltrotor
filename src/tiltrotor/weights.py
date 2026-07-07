"""Mass estimate (conceptual level).

MTOW = payload + battery + structure + propulsion + avionics.

Battery mass is set by the mission energy (cruise endurance + hover budget),
and both power terms depend on MTOW, so mission.py closes this loop with a
fixed-point iteration. This module only provides the component estimates.

Coefficients are conceptual-design values with sources noted inline; they are
the first thing to tune against a real airframe.
"""
from __future__ import annotations

from .config import DesignVars

WING_AREAL_DENSITY = 2.5     # kg/m^2 built wing mass (foam-composite small UAV)
FUSELAGE_MASS_FRACTION = 0.12  # fuselage+booms as fraction of MTOW
AVIONICS_MASS_KG = 0.30      # FC, GPS, radio, wiring
BATTERY_SPECIFIC_ENERGY_WH_KG = 180.0  # LiPo pack, usable (~150-200 typical)
BATTERY_USABLE_FRACTION = 0.85          # don't drain below ~15%


def wing_mass_kg(dv: DesignVars) -> float:
    return WING_AREAL_DENSITY * dv.wing_area_m2


def battery_mass_kg(energy_Wh: float) -> float:
    return energy_Wh / (BATTERY_SPECIFIC_ENERGY_WH_KG * BATTERY_USABLE_FRACTION)


def mtow_kg(dv: DesignVars, payload_kg: float, battery_kg: float,
            rotor_mass_kg: float) -> float:
    """Close the weight buildup. Fuselage scales with MTOW, so solve for it.

    MTOW = payload + battery + wing + propulsion + avionics + f*MTOW
    => MTOW = (fixed terms) / (1 - f)
    """
    fixed = (payload_kg + battery_kg + wing_mass_kg(dv)
             + rotor_mass_kg + AVIONICS_MASS_KG)
    return fixed / (1.0 - FUSELAGE_MASS_FRACTION)
