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
STOPPED_ROTOR_CDA_PER_R2 = 0.05      # per stopped rotor: CDA = factor * R^2 (folded prop)
TAIL_CF = 0.010                      # skin-friction coeff for tail wetted-area drag
TRANSITION_SPEED_FACTOR = 0.75       # representative mid-transition airspeed / stall speed
TRANSITION_CLMAX_FRAC = 0.9          # usable CL during transition (fraction of CLmax)
TRANSITION_MIN_ROTOR_FRAC = 0.3      # rotors always carry >= this fraction of weight
TRANSITION_HOVER_FLOOR = 0.8         # transition power >= this * hover (edgewise rotor losses)
MIN_CLIMB_HEIGHT_M = 50.0            # climb at least to a safe altitude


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
    transition_power_W: float = 0.0
    climb_power_W: float = 0.0
    reason: str = ""


def _n_stopped_rotors(inp: DesignInputs) -> int:
    if inp.tilt == TiltConfig.ALL4:
        return 0
    # FRONT2: the two front rotors tilt, the rest stop in cruise.
    return max(0, inp.n_rotors - 2)


FUS_SKIN_CF = 0.0045   # turbulent skin-friction coefficient (small-UAV Re)


def _fuselage_form_drag_CDA(inp: DesignInputs) -> float:
    """Streamlined-fuselage drag area from fineness ratio (no CFD).

    Sizes a pod from payload volume, then uses the Raymer form factor
    FF = 1 + 60/f^3 + f/400 (f = length/diameter) and wetted-area skin friction:
        CDA = Cf * FF * S_wet.
    This rewards slender (streamlined) bodies — the reason a real optimizer
    tapers the fuselage instead of leaving a box.
    """
    from .layout import (AVIONICS_VOLUME_M3, FUS_LEN_TO_H, FUS_W_TO_H,
                         PACKING_MARGIN, PAYLOAD_DENSITY)
    v_pay = 0.0 if inp.mission.payload_external else inp.mission.payload_kg / PAYLOAD_DENSITY
    v = (v_pay + 5e-4 + AVIONICS_VOLUME_M3) * PACKING_MARGIN
    h = (v / (FUS_LEN_TO_H * FUS_W_TO_H)) ** (1 / 3)
    L, W, H = FUS_LEN_TO_H * h, FUS_W_TO_H * h, h
    d_eq = 0.5 * (W + H)                       # equivalent diameter
    f = L / d_eq                               # fineness ratio
    FF = 1 + 60 / f ** 3 + f / 400             # Raymer form factor
    s_wet = math.pi * d_eq * L * 0.7           # streamlined-body wetted area
    return FUS_SKIN_CF * FF * s_wet


SLUNG_PAYLOAD_CD = 0.9        # bluff hanging body (box/pod); fair it to lower this


def _slung_payload_CDA(inp: DesignInputs) -> float:
    """Drag area of an externally slung payload (0 if carried inside).

    The mass gives a volume (payload density); a compact body's frontal area is
    ~volume^(2/3); a hanging bluff body has Cd~0.9. This is an ESTIMATE that scales
    with payload size — refine with the real payload's frontal area if known. It is
    large (often ~the whole airframe's parasitic drag), which is the real penalty of
    carrying a load in the airstream instead of inside a streamlined pod."""
    if not inp.mission.payload_external:
        return 0.0
    from .layout import PAYLOAD_DENSITY
    vol = inp.mission.payload_kg / PAYLOAD_DENSITY
    frontal_area = vol ** (2 / 3)
    return SLUNG_PAYLOAD_CD * frontal_area


def _cruise_extra_CDA(dv: DesignVars, inp: DesignInputs) -> float:
    n_stopped = _n_stopped_rotors(inp)
    stopped = n_stopped * STOPPED_ROTOR_CDA_PER_R2 * dv.rotor_radius_m ** 2
    return _fuselage_form_drag_CDA(inp) + stopped + _slung_payload_CDA(inp)


def evaluate(dv: DesignVars, inp: DesignInputs, max_iter: int = 40,
             tol: float = 1e-3) -> Result:
    ap = build_airplane(dv, n_wings=inp.n_wings)
    m = inp.mission
    atmo = aero._atmosphere(m.altitude_m)
    rho = atmo.density()
    extra_CDA = _cruise_extra_CDA(dv, inp)
    rotor_kg = propulsion.rotor_mass_kg(dv.rotor_radius_m, inp.n_rotors)
    download = propulsion.hover_download_factor(dv, inp)   # rotor wake on wing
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
    clmax = float(max(polar["CL"]))

    def hover_P_of(thrust_N):  # BEMT figure of merit, tilt download included by caller
        return propulsion.hover_power_W(
            thrust_N, dv.rotor_radius_m, inp.n_rotors, rho,
            tip_speed_ms=inp.rotor_tip_speed_ms, solidity=inp.rotor_solidity,
            blade_cd0=inp.blade_cd0)

    endurance_h, hover_h = m.target_endurance_min / 60, m.hover_time_min / 60
    trans_h = m.transition_time_min / 60
    climb_height = max(m.altitude_m, MIN_CLIMB_HEIGHT_M)
    climb_h = (climb_height / m.climb_rate_ms) / 3600

    # Fixed-point on MTOW. Seed with a light guess and let it grow.
    mtow = m.payload_kg * 2.0 + 1.0
    batt_kg = 0.0
    hover_P = cruise_P = trans_P = climb_P = cruise_CL = cruise_CD = 0.0

    for _ in range(max_iter):
        weight_N = mtow * G
        cruise_CL = weight_N / (q * s_ref)
        cruise_CD = aero.cd_at_cl(polar, cruise_CL) * inp.drag_margin  # (4) VLM under-predict
        if not math.isfinite(cruise_CD) or cruise_CD <= 0:
            return Result(False, mtow, 0.0, 0.0, 0.0, 0.0, cruise_CL,
                          reason="cruise stalled (required CL exceeds CLmax)")

        hover_P = hover_P_of(download * weight_N)
        drag_N = q * s_ref * cruise_CD
        cruise_P = propulsion.cruise_power_W(drag_N, m.cruise_speed_ms)

        # (8) climb: extra power to gain height at ROC
        climb_P = cruise_P + weight_N * m.climb_rate_ms / (
            propulsion.ETA_PROP_CRUISE * propulsion.ETA_MOTOR)

        # (2) transition: rotors carry weight not yet supported by the wing at
        # V = 1.3*Vstall; the residual vertical thrust sets the (usually peak) power.
        v_stall = math.sqrt(2 * weight_N / (rho * s_ref * clmax))
        v_trans = TRANSITION_SPEED_FACTOR * v_stall
        lift_wing = 0.5 * rho * v_trans ** 2 * s_ref * TRANSITION_CLMAX_FRAC * clmax
        thrust_vert = max(weight_N - lift_wing, TRANSITION_MIN_ROTOR_FRAC * weight_N)
        # tilted rotors are less efficient in forward flight -> floor near hover power
        trans_P = max(hover_P_of(download * thrust_vert),
                      TRANSITION_HOVER_FLOOR * hover_P)

        energy_Wh = (cruise_P * endurance_h + hover_P * hover_h
                     + trans_P * trans_h + climb_P * climb_h)
        batt_kg = weights.battery_mass_kg(energy_Wh / (1 - m.reserve_fraction))  # (8) reserve
        new_mtow = weights.mtow_kg(dv, m.payload_kg, batt_kg, rotor_kg,
                                   inp.material, tail_kg, inp.structure_calibration)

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
        transition_power_W=trans_P,
        climb_power_W=climb_P,
    )
