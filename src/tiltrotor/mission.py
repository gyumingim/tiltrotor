"""Full-design evaluation: hover + cruise, weight closure, feasibility.

`evaluate` is the single entry point the optimizer calls. It:
  1. builds the airplane,
  2. iterates MTOW to convergence (battery mass <-> power <-> weight loop),
  3. sizes the battery to *meet* the target endurance, so the design's cost
     shows up as weight rather than as shortfall,
  4. returns metrics + a feasibility flag.

Tilt config enters cruise drag: FRONT2 leaves the rear rotors stopped, adding
parasite drag; ALL4 has none stopped. Hover applies a download penalty because
the rotor wake presses on the wing in a tiltrotor.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from . import aero, propulsion, weights
from .config import DesignInputs, DesignVars, TiltConfig
from .geometry import build_airplane

G = 9.81
HOVER_DOWNLOAD_FACTOR = 1.05         # thrust must beat weight by ~5% (wake on wing)
BASE_FUSELAGE_CDA_M2 = 0.012         # flat-plate equiv. drag area, small UAV body
STOPPED_ROTOR_CDA_PER_R2 = 0.05      # per stopped rotor: CDA = factor * R^2 (folded prop)
TAIL_CF = 0.010                      # skin-friction coeff for tail wetted-area drag


@dataclass
class Result:
    feasible: bool
    mtow_kg: float
    hover_power_W: float
    cruise_power_W: float
    cruise_LD: float
    battery_kg: float
    cruise_CL: float
    static_margin: float = 0.0   # 0 = no tail (neutral, FC-stabilized)
    reason: str = ""


def _n_stopped_rotors(inp: DesignInputs) -> int:
    if inp.tilt == TiltConfig.ALL4:
        return 0
    # FRONT2: the two front rotors tilt, the rest stop in cruise.
    return max(0, inp.n_rotors - 2)


def _cruise_extra_CDA(dv: DesignVars, inp: DesignInputs) -> float:
    n_stopped = _n_stopped_rotors(inp)
    stopped = n_stopped * STOPPED_ROTOR_CDA_PER_R2 * dv.rotor_radius_m ** 2
    return BASE_FUSELAGE_CDA_M2 + stopped


def evaluate(dv: DesignVars, inp: DesignInputs, max_iter: int = 40,
             tol: float = 1e-3) -> Result:
    ap = build_airplane(dv, n_wings=inp.n_wings)
    m = inp.mission
    atmo = aero._atmosphere(m.altitude_m)
    rho = atmo.density()
    extra_CDA = _cruise_extra_CDA(dv, inp)
    rotor_kg = propulsion.rotor_mass_kg(dv.rotor_radius_m, inp.n_rotors)
    endurance_h = m.target_endurance_min / 60.0
    hover_h = m.hover_time_min / 60.0

    # Tail (lazy import avoids the layout<->mission import cycle). Adds mass,
    # parasite drag, and sets the static margin. None for tandem / disabled.
    tail_kg, static_margin = 0.0, 0.0
    if inp.add_tail and inp.n_wings == 1:
        from .layout import compute_tail
        tail = compute_tail(dv, inp.target_static_margin)
        tail_kg = weights.tail_mass_kg(tail.S_h_m2 + tail.S_v_m2)
        extra_CDA += TAIL_CF * 2 * (tail.S_h_m2 + tail.S_v_m2)  # flat-plate wetted drag
        static_margin = tail.static_margin

    # The drag polar depends only on geometry and speed, not on weight, so
    # compute it once. The weight loop below just re-reads CD at the new
    # trim CL — this is what keeps the optimizer fast (1 AeroBuildup / eval).
    polar = aero.cruise_polar(ap, m.cruise_speed_ms, m.altitude_m, extra_CDA)
    s_ref = polar["s_ref"]
    q = 0.5 * rho * m.cruise_speed_ms ** 2

    # Fixed-point on MTOW. Seed with a light guess and let it grow.
    mtow = m.payload_kg * 2.0 + 1.0
    batt_kg = 0.0
    hover_P = cruise_P = cruise_CL = cruise_CD = 0.0

    for _ in range(max_iter):
        weight_N = mtow * G
        cruise_CL = weight_N / (q * s_ref)
        cruise_CD = aero.cd_at_cl(polar, cruise_CL)
        if not math.isfinite(cruise_CD) or cruise_CD <= 0:
            return Result(False, mtow, 0.0, 0.0, 0.0, 0.0, cruise_CL,
                          reason="cruise stalled (required CL exceeds CLmax)")

        hover_P = propulsion.hover_power_W(
            HOVER_DOWNLOAD_FACTOR * weight_N, dv.rotor_radius_m, inp.n_rotors, rho)
        drag_N = q * s_ref * cruise_CD
        cruise_P = propulsion.cruise_power_W(drag_N, m.cruise_speed_ms)

        energy_Wh = cruise_P * endurance_h + hover_P * hover_h
        batt_kg = weights.battery_mass_kg(energy_Wh)
        new_mtow = weights.mtow_kg(dv, m.payload_kg, batt_kg, rotor_kg,
                                   inp.material, tail_kg)

        if abs(new_mtow - mtow) < tol:
            mtow = new_mtow
            break
        mtow = new_mtow
    else:
        return Result(False, mtow, hover_P, cruise_P, cruise_CL / cruise_CD,
                      batt_kg, cruise_CL, reason="weight loop did not converge")

    return Result(
        feasible=True,
        mtow_kg=mtow,
        hover_power_W=hover_P,
        cruise_power_W=cruise_P,
        cruise_LD=cruise_CL / cruise_CD,
        battery_kg=batt_kg,
        cruise_CL=cruise_CL,
        static_margin=static_margin,
    )
