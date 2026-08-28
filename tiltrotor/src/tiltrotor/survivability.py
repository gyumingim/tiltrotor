"""Power-loss survivability — the height-velocity (HV) "dead-man's curve" and the
airplane-mode glide footprint after a TOTAL power loss.

This is the complement of `failure_modes.py`. That module answers the *partial*
failure question — one motor / one ESC out — and shows the quad-tiltrotor is
N-1 redundant (three rotors still lift, OEI cruise has thrust margin). What it
cannot answer is the loss of *all* propulsive power at once (a total battery /
bus / controller failure). That is the classic rotorcraft SAFETY deliverable:

  * HELICOPTER / HOVER mode: with FIXED-PITCH electric props there is no
    collective to flare, so effective autorotation is unavailable (stated
    honestly below). Survivability from a hover therefore depends almost
    entirely on HEIGHT — too low to hurt, or high enough to convert the fall
    into wing-borne flight. Between those lies an AVOID region: the low-speed
    knee of the classic HV ("dead-man's") curve. The physical basis is an
    energy balance — stored rotor kinetic energy ½·I·Ω² and the fall energy
    available to arrest the descent — following the energy method of
    Pegg, "An Investigation of the Helicopter Height-Velocity Diagram Showing
    Effects of Density Altitude and Gross Weight," NASA TN D-5153 (1969), and
    the rotor autorotation index (rotor KE normalised by weight × disk loading;
    see Leishman, *Principles of Helicopter Aerodynamics*).

  * AIRPLANE mode: once wing-borne the aircraft simply GLIDES at its L/D. A
    total power loss is benign — it reaches a ground footprint of radius
    altitude·(L/D) and can be flared onto its belly. This is the quadplane /
    tiltrotor survivability advantage and is quantified here.

Scope / honesty: this is a CONCEPTUAL, energy-based HV estimate — a point-mass
glide model, a fixed-pitch NO-autorotation assumption stated explicitly, and a
rotor-inertia estimate scaled from the propulsion mass model. It is meant to
flag the avoid region and the glide option, not to certify a real HV boundary
(which needs flight test / a full descent simulation).

Pure Python + numpy.
"""
from __future__ import annotations

import math

import numpy as np

from .flight import G, transition_corridor

# --- energy / survivability constants (all stated, none hand-tuned to a result) ---
OSWALD_E = 0.8                    # Oswald efficiency (matches mission/flight modules)
PROP_MASS_FRACTION = 0.20         # rotating prop share of the motor+ESC+prop group mass
# Fraction of stored rotor kinetic energy that can be traded into a flare cushion during
# an autorotative touchdown. This used to be a flat PICKED 0.10 with the note that "with
# no collective the physically defensible value is ~0". The tool now KNOWS whether the
# aircraft has collective (`DesignInputs.variable_pitch`), so the constant does not have
# to be picked any more — it follows the architecture:
#
#   fixed pitch     -> 0.0   trading rotor KE for lift needs collective; without it the
#                            rotor cannot convert stored energy into a flare at all.
#   variable pitch  -> 0.10  still picked, still a small non-zero upper bound; a proper
#                            collective flare energy balance (Leishman ch.5) would set it.
#
# It matters because the number it feeds is a SAFETY one: the height-velocity knee, the
# height below which losing power is survivable. Measured on the reference design the
# knee is 1.274 m at f = 0 and 1.473 m at f = 0.10 — so carrying 0.10 on a fixed-pitch
# aircraft claimed 16% more survivable height than the architecture can deliver.
CUSHION_FRACTION_FIXED_PITCH = 0.0
CUSHION_FRACTION_VARIABLE_PITCH = 0.10     # still picked; band 0..0.15
CUSHION_REALIZABLE_FRACTION = CUSHION_FRACTION_VARIABLE_PITCH   # module-level fallback


def cushion_fraction(inp) -> float:
    """The realizable flare-cushion fraction for THIS aircraft's rotor architecture."""
    if getattr(inp, "variable_pitch", False):
        return CUSHION_FRACTION_VARIABLE_PITCH
    return CUSHION_FRACTION_FIXED_PITCH
V_SURVIVABLE_TOUCHDOWN_MS = 5.0   # vertical impact a light-UAV structure/gear can absorb
V_GLIDE_LANDING_MAX_MS = 20.0     # max flared (belly) touchdown speed survivable for a small UAV
MIN_GLIDE_LD = 4.0                # PICKED classification cutoff: below this the airframe mushes
#                                   rather than glides (bound, not a derived threshold)
RECOVERY_SPEED_MARGIN = 1.3       # V_ref = 1.3*V_stall: the standard airworthiness stall
#                                   margin to re-establish safe wing-borne flight (FAR/CS-23
#                                   approach/reference speed). GROUNDED replacement for the old
#                                   blanket 1.5x dive markup — the recovery height is now the
#                                   energy height to this cited speed, inflated by a first-order
#                                   drag allowance from the design's OWN L/D (see below).


def _drag_polar_coeffs(dv, res) -> tuple[float, float]:
    """Back CD0 and the induced-drag factor K out of the converged cruise point.

    Same construction the mission/transition code uses: CD = CD0 + K·CL^2 with
    K = 1/(pi·e·AR). Returns (CD0, K). This keeps the glide model consistent with
    the drag the rest of the tool already predicts (no separate polar guess)."""
    K = 1.0 / (math.pi * OSWALD_E * dv.aspect_ratio)
    cruise_CD = res.cruise_CL / res.cruise_LD if res.cruise_LD > 0 else 0.05
    cd0 = max(cruise_CD - res.cruise_CL ** 2 * K, 1e-3)
    return cd0, K


def _rotor_energy(dv, inp, res, rho: float) -> dict:
    """Stored rotor kinetic energy and the autorotation index.

    Each rotor's blades are modelled as thin rods pivoted at the hub, so the
    rotating inertia is I = (1/3)·m_prop·R^2 (m_prop = the prop share of the
    motor+ESC+prop group mass from the propulsion model). Ω follows from the
    design tip speed, Ω = V_tip / R. The autorotation index AI = KE / (W·DL)
    is a RELATIVE stored-energy index (NOT strictly dimensionless in this SI form);
    it is meaningful only by comparison, so we report it against a reference: a
    well-autorotating light helicopter (R22-class) scores ~0.22 in this same SI
    formula, so a small fixed-pitch UAV rotor (~0.09) stores far less rotational
    energy. The low value is driven by the tiny rotor inertia; fixed pitch then
    INDEPENDENTLY removes the collective needed to exploit even that energy."""
    from . import propulsion
    R = dv.rotor_radius_m
    # The rotating mass is the BLADES, and they are now computed from their own
    # geometry and material rather than taken as a share of the motor group. Two errors
    # used to cancel here: PROP_MASS_FRACTION (0.20) multiplied a group mass that was
    # itself 2-3x light, landing near the right blade mass by coincidence (13.5 g
    # against a true 12.7 g). Coincidences do not survive their inputs being fixed.
    from .blade_structure import rotor_blades_mass_kg
    m_prop = rotor_blades_mass_kg(dv, inp)
    I_rotor = m_prop * R ** 2 / 3.0                       # thin-rod blades about the hub
    omega = inp.rotor_tip_speed_ms / R                    # rad/s
    ke_per_rotor = 0.5 * I_rotor * omega ** 2
    ke_total = inp.n_rotors * ke_per_rotor
    W = res.mtow_kg * G
    disk_area_total = inp.n_rotors * math.pi * R ** 2
    disk_loading = W / disk_area_total if disk_area_total > 0 else float("inf")
    autorotation_index = ke_total / (W * disk_loading) if W * disk_loading > 0 else 0.0
    return {
        "I_rotor_kg_m2": float(I_rotor),
        "omega_rad_s": float(omega),
        "rotor_rpm": float(omega * 60 / (2 * math.pi)),
        "rotor_ke_total_J": float(ke_total),
        "disk_loading_Nm2": float(disk_loading),
        "autorotation_index": float(autorotation_index),
        "autorotation_index_ref_r22": 0.22,          # R22-class light heli in the same SI form
        "autorotation_vs_ref": float(autorotation_index / 0.22),   # <1 => stores less than an R22
    }


def power_loss_survivability(dv, inp, res) -> dict:
    """Total-power-loss survivability: airplane-mode glide footprint + hover HV curve.

    Returns glide ratio, glide range/footprint from 100 m & 300 m, best-glide
    speed & sink rate, the HV avoid-region knee (height, speed) and recovery
    height, whether airplane-mode gives a benign glide-landing option (bool), the
    rotor-energy / autorotation basis, the redundancy tie-in, and an honest
    summary. All quantities are physically derived; none are certified numbers."""
    from . import aero, failure_modes

    if not res.feasible or res.cruise_LD <= 0:
        return {
            "feasible": False,
            "reason": "design infeasible / no cruise polar — survivability undefined",
            "glide_ratio": 0.0,
            "glide_range_from_100m_m": 0.0,
            "glide_range_from_300m_m": 0.0,
            "best_glide_speed_ms": 0.0,
            "hv_knee_height_m": 0.0,
            "airplane_glide_landing_viable": False,
        }

    rho = float(aero._atmosphere(inp.mission.altitude_m).density())
    W = res.mtow_kg * G
    S = dv.wing_area_m2

    # ---------------------------------------------------------------- AIRPLANE GLIDE
    # Glide ratio for the reported footprint = cruise L/D (a CONSERVATIVE choice):
    # range/footprint = altitude·(L/D). Flying the best-glide speed below (at the
    # slightly higher (L/D)_max) reaches marginally farther, so the footprint is a
    # lower bound.
    glide_ratio = float(res.cruise_LD)
    glide_range_100 = 100.0 * glide_ratio
    glide_range_300 = 300.0 * glide_ratio

    # Best-glide (min-drag) point from the design's own polar: CL_bg = sqrt(CD0/K),
    # (L/D)_max = 1/(2·sqrt(CD0·K)) — the speed to fly; reaches >= the (conservative) footprint.
    cd0, K = _drag_polar_coeffs(dv, res)
    ld_max = 1.0 / (2.0 * math.sqrt(cd0 * K)) if cd0 * K > 0 else glide_ratio
    cl_bg = math.sqrt(cd0 / K) if K > 0 else res.cruise_CL
    v_best_glide = math.sqrt(2 * W / (rho * S * cl_bg)) if cl_bg > 0 else 0.0
    glide_angle_deg = math.degrees(math.atan2(1.0, ld_max))
    sink_rate_best_glide = v_best_glide / math.sqrt(1.0 + ld_max ** 2)

    # Stall / touchdown speed (reuse the transition-corridor CLmax physics).
    tc = transition_corridor(dv, inp, res)
    v_stall = float(tc["v_stall_ms"])

    # Benign glide-landing option in airplane mode: it truly glides (not a brick)
    # AND the flared belly-touchdown speed is survivable for a light UAV.
    airplane_glide_landing_viable = bool(
        glide_ratio > MIN_GLIDE_LD and v_stall < V_GLIDE_LANDING_MAX_MS
    )

    # ---------------------------------------------------------------- HOVER HV CURVE
    rke = _rotor_energy(dv, inp, res, rho)
    ke_total = rke["rotor_ke_total_J"]

    # Low-speed knee: below this height a hover power loss is survivable. Fixed-pitch
    # => no autorotation, so the aircraft essentially free-falls; it touches down
    # below the survivable impact speed only up to h_ff = v_surv^2/(2g). A small,
    # honestly-limited fraction of the stored rotor KE adds an arresting "cushion"
    # (energy W·h to hold the aircraft), h_cushion = f·KE/W.
    h_freefall = V_SURVIVABLE_TOUCHDOWN_MS ** 2 / (2 * G)
    h_cushion_ideal = ke_total / W if W > 0 else 0.0            # if all KE were usable
    h_cushion_realizable = cushion_fraction(inp) * h_cushion_ideal
    hv_knee_height_m = h_freefall + h_cushion_realizable
    hv_knee_speed_ms = 0.0                                       # the knee sits at hover

    # Recovery height (grounded, not a blanket markup): the energy height to nose over
    # from near-zero (hover) and reach the airworthiness recovery speed V_ref =
    # 1.3*V_stall (FAR/CS-23), inflated by a first-order drag allowance 1/(L/D_max)
    # from the design's OWN glide polar — energy lost to drag scales with the drag/lift
    # ratio, so a draggier airframe needs more recovery height. Both pieces are cited /
    # computed (V_ref margin + real ld_max), replacing the old picked 1.5x.
    v_ref = RECOVERY_SPEED_MARGIN * v_stall
    drag_allowance = 1.0 + (1.0 / ld_max if ld_max > 0 else 0.0)
    recovery_height_m = drag_allowance * v_ref ** 2 / (2 * G)
    # Once already moving at/above stall you are wing-borne — no avoid region there.
    avoid_speed_max_ms = v_stall

    # The avoid region (unsurvivable band): height between the knee and the recovery
    # height, at low forward speed. It shrinks linearly to zero as forward speed
    # approaches v_stall (you need less height when you already carry speed).
    n = 21
    hv_speed_ms = np.linspace(0.0, v_stall, n)
    frac = 1.0 - hv_speed_ms / v_stall if v_stall > 0 else np.zeros(n)
    hv_avoid_upper_m = hv_knee_height_m + (recovery_height_m - hv_knee_height_m) * frac
    hv_avoid_lower_m = np.full(n, hv_knee_height_m)
    avoid_exists = bool(recovery_height_m > hv_knee_height_m)

    # ---------------------------------------------------------------- REDUNDANCY TIE-IN
    mo = failure_modes.motor_out_analysis(dv, inp, res)
    redundancy_note = (
        "단일/부분 고장(모터 1개·ESC 1개)은 failure_modes.motor_out_analysis 의 "
        "N-1 이중화로 커버됨 — 본 분석은 그 여집합인 '전 동력 상실'(전 모터/전 배터리) 전용."
    )

    # ---------------------------------------------------------------- HONEST SUMMARY
    summary = (
        f"전 동력 상실 생존성: 비행기모드는 활공비 {glide_ratio:.1f}로 "
        f"100 m에서 {glide_range_100/1000:.2f} km, 300 m에서 {glide_range_300/1000:.2f} km "
        f"반경을 활공해 벨리랜딩 가능"
        + ("(양호)" if airplane_glide_landing_viable else "(제한적)")
        + f". 호버모드는 고정피치라 오토로테이션 불가(저장에너지 지수 AI={rke['autorotation_index']:.2f} "
        f"= R22급 경헬기 ~0.22의 {rke['autorotation_vs_ref']:.0%} — 로터관성이 작아 저장KE 미미 + 고정피치라 "
        f"그마저 못 씀): 지면 근처 <{hv_knee_height_m:.1f} m 이하만 "
        f"완충 생존, {hv_knee_height_m:.1f}~{recovery_height_m:.1f} m 구간은 회피영역(치명), "
        f"{recovery_height_m:.1f} m 이상은 전방속도 전환→활공으로 생존."
    )

    return {
        "feasible": True,
        # --- airplane-mode glide ---
        "glide_ratio": glide_ratio,
        "glide_range_from_100m_m": float(glide_range_100),
        "glide_range_from_300m_m": float(glide_range_300),
        "glide_footprint_radius_100m_m": float(glide_range_100),  # reachable circle radius
        "glide_footprint_radius_300m_m": float(glide_range_300),
        "best_glide_speed_ms": float(v_best_glide),
        "best_glide_sink_rate_ms": float(sink_rate_best_glide),
        "best_glide_LD": float(ld_max),
        "glide_angle_deg": float(glide_angle_deg),
        "v_stall_ms": v_stall,
        "airplane_glide_landing_viable": airplane_glide_landing_viable,
        # --- helicopter/hover HV diagram ---
        "hv_knee_height_m": float(hv_knee_height_m),
        "hv_knee_speed_ms": float(hv_knee_speed_ms),
        "recovery_height_m": float(recovery_height_m),
        "avoid_speed_max_ms": float(avoid_speed_max_ms),
        "avoid_region_exists": avoid_exists,
        "hv_curve": {
            "speed_ms": hv_speed_ms.tolist(),
            "avoid_upper_height_m": hv_avoid_upper_m.tolist(),
            "avoid_lower_height_m": hv_avoid_lower_m.tolist(),
        },
        # --- energy basis (Pegg NASA TN D-5153; autorotation index) ---
        "rotor_ke_total_J": rke["rotor_ke_total_J"],
        "rotor_rpm": rke["rotor_rpm"],
        "omega_rad_s": rke["omega_rad_s"],
        "autorotation_index": rke["autorotation_index"],
        "autorotation_index_ref_r22": rke["autorotation_index_ref_r22"],
        "autorotation_vs_ref": rke["autorotation_vs_ref"],
        "disk_loading_Nm2": rke["disk_loading_Nm2"],
        "h_freefall_survivable_m": float(h_freefall),
        "h_cushion_ideal_m": float(h_cushion_ideal),
        "fixed_pitch_no_autorotation": True,
        # --- redundancy tie-in ---
        "single_motor_survivable": bool(mo["single_motor_survivable"]),
        "redundancy_note": redundancy_note,
        # --- provenance / honesty ---
        "assumptions": {
            "V_survivable_touchdown_ms": V_SURVIVABLE_TOUCHDOWN_MS,
            "V_glide_landing_max_ms": V_GLIDE_LANDING_MAX_MS,
            "cushion_realizable_fraction": CUSHION_REALIZABLE_FRACTION,
            "prop_mass_fraction": PROP_MASS_FRACTION,
            "recovery_speed_margin_Vref": RECOVERY_SPEED_MARGIN,
            "model": "conceptual energy-based HV; point-mass glide; fixed-pitch no autorotation",
            "references": [
                "Pegg, NASA TN D-5153 (1969) — HV diagram, energy method",
                "Leishman, Principles of Helicopter Aerodynamics — autorotation index",
            ],
        },
        "survivability_summary": summary,
    }
