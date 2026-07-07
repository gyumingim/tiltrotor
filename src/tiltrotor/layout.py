"""Constraint-driven layout: fuselage box, rotor positions, boom length.

These are NOT aerodynamically optimized — they are geometric/packaging rules:
  - Fuselage: a box sized to hold payload + battery + avionics (with margin).
  - CG: placed at 25% of the mean chord (standard subsonic neutral-point margin).
  - Rotors: longitudinally symmetric about the CG so hover thrust balances, and
            far enough fore/aft to clear the wing; laterally clear of the fuselage.
  - Booms: two side rails spanning the front-to-rear rotor pair.

All outputs in mm. Coordinate frame for the assembly: x = aft (downstream) from
the wing-root leading edge, y = lateral from the centreline.
"""
from __future__ import annotations

from dataclasses import dataclass

from .config import DesignInputs, DesignVars
from .mission import Result
from .weights import BATTERY_SPECIFIC_ENERGY_WH_KG, BATTERY_USABLE_FRACTION

MM = 1000.0
# Packaging assumptions (conceptual; first thing to tune against real hardware).
PAYLOAD_DENSITY = 700.0        # kg/m^3, mixed payload/electronics packing
BATTERY_DENSITY = 1900.0       # kg/m^3, LiPo pack (~180 Wh/kg, ~350 Wh/L)
AVIONICS_VOLUME_M3 = 5.0e-4    # 0.5 L for FC/GPS/radio/wiring
PACKING_MARGIN = 1.4           # empty space inside the fuselage
CLEARANCE_MM = 25.0            # prop-tip to structure clearance
# Fuselage box proportions: length : width : height
FUS_LEN_TO_H = 3.0
FUS_W_TO_H = 1.3


@dataclass
class Layout:
    x_cg_mm: float                      # aft of wing-root LE
    fus_len_mm: float
    fus_width_mm: float
    fus_height_mm: float
    rotor_radius_mm: float
    rotor_long_sep_mm: float            # front-to-rear rotor spacing (2*Lx)
    rotor_lat_sep_mm: float             # left-to-right spacing (2*boom_y)
    boom_len_mm: float
    boom_y_mm: float
    rotors_xy_mm: list                  # [(x, y), ...] 4 rotor hub centres
    total_length_mm: float              # nose (front prop) to tail (rear prop)


def compute_layout(dv: DesignVars, inp: DesignInputs, res: Result) -> Layout:
    mean_chord_mm = dv.mean_chord_m * MM
    R = dv.rotor_radius_m * MM

    # --- fuselage box from internal volume ---
    energy_Wh = res.battery_kg * BATTERY_SPECIFIC_ENERGY_WH_KG * BATTERY_USABLE_FRACTION
    v_payload = inp.mission.payload_kg / PAYLOAD_DENSITY
    v_batt = res.battery_kg / BATTERY_DENSITY
    v_int = (v_payload + v_batt + AVIONICS_VOLUME_M3) * PACKING_MARGIN  # m^3
    h = (v_int / (FUS_LEN_TO_H * FUS_W_TO_H)) ** (1 / 3)               # m
    fus_h, fus_w, fus_len = h * MM, FUS_W_TO_H * h * MM, FUS_LEN_TO_H * h * MM

    # --- CG at 25% mean chord (aft of wing-root LE) ---
    x_cg = 0.25 * mean_chord_mm

    # --- rotor longitudinal positions: symmetric about CG, clear of the wing ---
    Lx = 0.5 * mean_chord_mm + R + CLEARANCE_MM
    x_front = x_cg - Lx
    x_rear = x_cg + Lx

    # --- rotor lateral position: clear of the fuselage side ---
    boom_y = fus_w / 2 + R + CLEARANCE_MM

    rotors = [(x_front, +boom_y), (x_front, -boom_y),
              (x_rear, +boom_y), (x_rear, -boom_y)]
    boom_len = (x_rear - x_front) + 2 * R
    total_len = (x_rear + R) - (x_front - R)

    return Layout(
        x_cg_mm=x_cg, fus_len_mm=fus_len, fus_width_mm=fus_w, fus_height_mm=fus_h,
        rotor_radius_mm=R, rotor_long_sep_mm=2 * Lx, rotor_lat_sep_mm=2 * boom_y,
        boom_len_mm=boom_len, boom_y_mm=boom_y, rotors_xy_mm=rotors,
        total_length_mm=total_len,
    )
