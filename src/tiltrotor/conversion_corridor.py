"""Conversion corridor — the tiltrotor's defining flight-envelope deliverable.

A tiltrotor converts between HELICOPTER mode (nacelle 90 deg up, rotor-borne) and
AIRPLANE mode (nacelle 0 deg, wing-borne) by tilting the nacelles as it accelerates.
At every intermediate NACELLE ANGLE there is a SAFE AIRSPEED BAND:

  * too SLOW  -> the wing cannot yet carry its share of the weight: the aircraft
    must stay rotor-borne (stall / rotor-borne-handover floor)  ==> the LOW edge.
  * too FAST  -> proprotor whirl flutter, the structural/gust dive speed, or the
    installed power/thrust run out                              ==> the HIGH edge.

The CONVERSION CORRIDOR is the locus of (nacelle angle, airspeed) points that are
simultaneously TRIMMABLE and SAFE. A continuous corridor EXISTS only if, at every
nacelle angle from 90 deg to 0 deg, ``V_low < V_high`` — i.e. there is always an
airspeed you can hold while the nacelles swing down. If the band pinches shut at
any tilt, conversion is impossible and the aircraft is trapped in one mode. This is
THE picture the XV-15 / V-22 programmes put at the front of the flight-test plan
(Maisel et al., "The History of the XV-15 Tilt Rotor Research Aircraft", NASA
SP-2000-4517; the classic nacelle-angle-vs-airspeed corridor chart).

WHAT THIS ADDS OVER ``flight.transition_corridor``
--------------------------------------------------
``flight.transition_corridor`` / ``flight.simulate_transition`` already schedule the
tilt-vs-speed and check the THRUST and POWER margins of the accelerating aircraft.
They do NOT overlay the SAFETY LIMITS that bound the fast side of the corridor. This
module reuses their physics (installed thrust ``T_max``, momentum ``P_avail``, the
wing drag polar) and ADDS the three high-speed corridor boundaries the corridor
deliverable needs:

  1. proprotor WHIRL FLUTTER (``whirl_assessment`` / ``whirl_flutter``), scaled by the
     axial-inflow component ``V*cos(nacelle)`` so it bites hardest near AIRPLANE mode
     (low tilt, high axial inflow) and is not the limit in HELICOPTER mode (90 deg,
     edgewise flow) — exactly the physics of proprotor whirl flutter;
  2. the STRUCTURAL / gust DIVE speed ``V_D = 1.4*V_cruise`` (the same FAR/CS-23.629
     dive rule used across this tool, e.g. ``aeroelasticity`` / ``flight_envelope``);
  3. the POWER / THRUST limited maximum speed at each nacelle angle (drag must be
     beatable by the forward projection of the installed rotor thrust).

and the LOW edge from the wing stall / rotor-borne handover.

MODEL (honest, quasi-steady point trim at each nacelle angle)
-------------------------------------------------------------
Let ``b`` = nacelle angle from horizontal (90 deg helicopter, 0 deg airplane), ``V``
the airspeed, ``q = 1/2 rho V^2``, ``W`` the weight, ``S`` the wing area.

* LOW edge (rotor-borne -> wing-borne handover). The rotor group is hover-sized
  (thrust magnitude ~ W available for lift); at nacelle angle ``b`` its VERTICAL
  component holds ``W*sin(b)`` of the weight, so the WING must carry the remainder
  ``W_wing(b) = W*(1 - sin b)``. The low edge is the speed at which the wing, at its
  tilt-reduced maximum lift ``CLmax_eff(b) = CLmax*(1 - k*sin b)`` (rotor-wake
  immersion / high-incidence loss — the "cos(tilt-effect)" reduction), just carries
  that share:
        V_low(b) = sqrt( 2 * W_wing(b) / (rho * S * CLmax_eff(b)) ).
  At 90 deg the wing carries nothing (rotor-borne hover, V_low -> 0, reported at a
  small nominal floor); at 0 deg the wing carries all of ``W`` and ``V_low`` is the
  airplane-mode stall speed.

* HIGH edge = min( V_whirl(b), V_D, V_power(b) ):
    - V_whirl(b)   = V_whirl_flutter / cos(b)   (axial-inflow scaling; -> inf near
                     helicopter mode where flow through the disk is edgewise).
    - V_D          = 1.4 * V_cruise             (structural / gust dive speed).
    - V_power(b)   = largest V at which the rotor can still overcome drag and stay
                     within installed thrust ``T_max`` and momentum power ``P_avail``,
                     with the nacelle only able to point its thrust forward through a
                     limited fuselage-pitch authority (so a nacelle pointed steeply up
                     makes a poor propulsor -> a lower helicopter-mode ceiling).

HONEST SCOPE
------------
Quasi-steady POINT trim at each nacelle angle (no acceleration/tilt-rate dynamics —
``flight.simulate_transition`` covers the time history). Simplified rotor-borne <->
wing-borne LIFT SHARE (rotor thrust ~ W at the handover; no rotor/wing interference
beyond the CLmax immersion factor). Momentum-theory power ``P ~ P_hover*(T/W)^1.5``
inherited from ``flight.py``. The whirl-flutter speed is the codebase's conceptual
Houbolt-Reed/gimbal screen (see ``whirl_assessment``) mapped to nacelle angle by the
axial-inflow component — a REASONABLE first-order map, not a tilt-swept
rotor-dynamics analysis. One weight (MTOW), one altitude. This is a conceptual
FLIGHT-ENVELOPE screen, not CAMRAD/RCAS + full conversion trim.

References
----------
* Maisel, M.D., Giulianetti, D.J. & Dugan, D.C., "The History of the XV-15 Tilt
  Rotor Research Aircraft: From Concept to Flight," NASA SP-2000-4517 (2000) —
  the conversion corridor (nacelle angle vs airspeed) as the defining envelope.
* Johnson, W., "Rotorcraft Aeromechanics," Cambridge Univ. Press (2013) — proprotor
  whirl flutter and conversion aerodynamics.
* Kvaternik, R.G. & Kohn, J.S., "An Experimental and Analytical Investigation of
  Proprotor Whirl Flutter," NASA TP-1047 (1977).
* FAR/CS-23 §23.335 / §23.629 — design dive speed V_D and flutter/divergence
  clearance (the 1.4*V_C dive rule reused here).
"""
from __future__ import annotations

import math

import numpy as np

from .flight import TRANSITION_E, TW_CONTROL_TARGET

G = 9.81

# --- documented model constants (easy to audit) --------------------------------
DIVE_FACTOR = 1.4              # V_D / V_cruise (FAR/CS-23.629; matches aeroelasticity.py)
CLMAX_IMMERSED_LOSS = 0.5      # CLmax degradation of a wing section FULLY in the rotor
#                                downwash (downwash cuts effective AoA + promotes separation);
#                                anchored to tiltrotor wing-in-download data (~10-15% thrust
#                                download; a fully-washed section loses ~0.4-0.5 of CLmax).
#                                The wing's ACTUAL immersed fraction is geometry (see below), so
#                                the effective 90-deg knockdown k = f_immersed * CLMAX_IMMERSED_LOSS
#                                RESPONDS to rotor placement instead of a blanket constant. This
#                                replaces the old picked CLMAX_TILT_LOSS=0.20. See PROVENANCE_AUDIT.md.
PITCH_AUTHORITY_DEG = 15.0     # fuselage pitch that can redirect the nacelle thrust vector
V_LOW_FLOOR_MS = 0.5           # nominal min translational speed (helicopter-mode low edge ~0)
V_CEIL_FACTOR = 4.0            # power-sweep ceiling = this * V_cruise (well past every limit)


def _whirl_flutter_speed(dv, inp, res) -> tuple[float, str]:
    """The airplane-mode proprotor whirl-flutter onset speed (m/s).

    Prefers the definitive ``whirl_assessment`` governing case (gimbal flap whirl on
    the blade's OWN computed stiffness); falls back to the rigid Houbolt-Reed
    ``whirl_flutter`` screen, then to a large sentinel if neither is available. This
    is the AXIAL-flow (nacelle at 0 deg) flutter speed; the corridor maps it to the
    nacelle angle via the axial-inflow component below.
    """
    try:
        from .whirl_assessment import whirl_assessment
        wa = whirl_assessment(dv, inp, res)
        v = float(wa["governing_V_whirl_ms"])
        if math.isfinite(v) and v > 0:
            return v, "whirl_assessment(flap_real_nu, governing)"
    except Exception:
        pass
    try:
        from .whirl_flutter import whirl_flutter
        wf = whirl_flutter(dv, inp, res)
        v = float(wf["V_whirl_flutter_ms"])
        if math.isfinite(v) and v > 0:
            return v, "whirl_flutter(rigid Houbolt-Reed)"
    except Exception:
        pass
    return float("inf"), "none (no whirl model available)"


def _drag_N(V, q, S, CLmax_eff, W, cd0, e, AR, extra_CDA):
    """Trimmed drag at airspeed V: the wing carries what it can (<= W) and its induced
    drag plus the parasite area set the total drag the rotor must overcome."""
    if q <= 0:
        return 0.0, W  # (drag, wing lift) — at rest the wing makes nothing
    L = min(q * S * CLmax_eff, W)                 # wing lift, capped at the weight
    CL = L / (q * S)
    CD = cd0 + CL * CL / (math.pi * e * AR)
    D = q * S * CD + q * extra_CDA
    return D, L


def _power_limited_Vmax(b_deg, rho, S, CLmax_eff, W, cd0, e, AR, extra_CDA,
                        T_max, P_hover, P_avail, v_ceil, v_low):
    """Largest airspeed at nacelle angle ``b`` for which the rotor can still hold
    level flight within the installed thrust and momentum power.

    At each V the rotor must supply the vertical deficit ``T_z = W - L_wing`` and the
    forward drag ``D``. The nacelle points its thrust along ``b`` but the fuselage can
    pitch by ``PITCH_AUTHORITY_DEG`` to aim it, so the FORWARD thrust available is
    ``T_max*cos(max(0, b - pitch))`` and the VERTICAL thrust available is
    ``T_max*sin(min(90, b + pitch))``. Feasible while the thrust vector magnitude,
    each projected component, and the momentum power all stay within limits.
    """
    b = math.radians(b_deg)
    fwd_cap = T_max * math.cos(math.radians(max(0.0, b_deg - PITCH_AUTHORITY_DEG)))
    vert_cap = T_max * math.sin(math.radians(min(90.0, b_deg + PITCH_AUTHORITY_DEG)))
    v_max_ok = v_low
    for V in np.linspace(max(v_low, 1e-3), v_ceil, 120):
        q = 0.5 * rho * V * V
        D, L = _drag_N(V, q, S, CLmax_eff, W, cd0, e, AR, extra_CDA)
        T_z = max(0.0, W - L)
        T_req = math.hypot(T_z, D)
        P_req = P_hover * (T_req / W) ** 1.5 if W > 0 else 0.0
        feasible = (T_req <= T_max * 1.001 and D <= fwd_cap * 1.001
                    and T_z <= vert_cap * 1.001 and P_req <= P_avail * 1.001)
        if feasible:
            v_max_ok = float(V)
        else:
            break                                 # drag/power grow with V -> first fail bounds it
    return v_max_ok


def conversion_corridor(dv, inp, res, tilts_deg=None) -> dict:
    """The tiltrotor conversion corridor: the safe airspeed band at each nacelle angle.

    For each nacelle angle from 90 deg (helicopter) down to 0 deg (airplane), computes
    the LOW-speed edge (wing stall / rotor-borne handover) and the HIGH-speed edge
    (min of whirl flutter, structural dive speed, and the power/thrust limit), then
    reports whether a CONTINUOUS corridor exists, its narrowest point, and the limit
    binding the fast side there. See the module docstring for the model and scope.

    Parameters
    ----------
    dv  : DesignVars     wing planform + rotor geometry
    inp : DesignInputs   mission (cruise speed, altitude), rotor operating point
    res : mission Result MTOW, hover power, cruise CL / L/D (for the drag polar)
    tilts_deg : sequence of nacelle angles [deg]; default 90 -> 0 in 5 deg steps.

    Returns
    -------
    dict with per-tilt arrays (``tilts_deg``, ``V_low_ms``, ``V_high_ms``,
    ``width_ms``, ``high_edge_limit`` and the individual ``V_whirl_ms`` /
    ``V_struct_ms`` / ``V_power_ms`` candidates), ``corridor_exists`` (bool),
    ``narrowest`` (tilt / width / V_low / V_high / binding_limit), the reference
    speeds and installed limits, and provenance (method / idealizations / references).
    """
    import aerosandbox as asb
    from . import aero
    from .geometry import build_airplane
    from .mission import _cruise_extra_CDA

    if tilts_deg is None:
        tilts_deg = np.linspace(90.0, 0.0, 19)        # helicopter -> airplane, 5 deg steps
    tilts_deg = [float(t) for t in tilts_deg]

    # --- reference conditions (one weight, one altitude) ---------------------
    rho = float(asb.Atmosphere(altitude=inp.mission.altitude_m).density())
    W = res.mtow_kg * G
    S = dv.wing_area_m2
    AR = dv.aspect_ratio
    v_cruise = float(inp.mission.cruise_speed_ms)
    v_dive = DIVE_FACTOR * v_cruise                   # structural / gust dive speed

    # wing CLmax + reference area from the SAME AeroBuildup polar the tool uses
    ap = build_airplane(dv, n_wings=inp.n_wings)
    extra_CDA = _cruise_extra_CDA(dv, inp)
    polar = aero.cruise_polar(ap, v_cruise, inp.mission.altitude_m, extra_CDA)
    CLmax = float(np.max(polar["CL"]))
    S = float(polar["s_ref"])                         # keep lift + drag on one area

    # parasite-drag polar backed out of the converged cruise point (no hand-tuning)
    cruise_CD = res.cruise_CL / res.cruise_LD if res.cruise_LD > 0 else 0.05
    e = TRANSITION_E
    cd0 = max(cruise_CD - res.cruise_CL ** 2 / (math.pi * e * AR), 0.01)

    # installed thrust / power (reuse the flight.py control-margin definitions)
    T_max = TW_CONTROL_TARGET * W
    P_hover = res.hover_power_W
    P_avail = P_hover * TW_CONTROL_TARGET ** 1.5
    v_ceil = V_CEIL_FACTOR * v_cruise

    # airplane-mode whirl-flutter onset (mapped to nacelle angle per tilt below)
    v_whirl0, whirl_src = _whirl_flutter_speed(dv, inp, res)

    # 90-deg CLmax knockdown, GROUNDED IN GEOMETRY: the wing's rotor-wake-immersed
    # fraction (real overlap of the disks on the wing planform) times the per-immersed
    # CLmax loss, instead of a blanket picked value. For a quad with rotors fore/aft of
    # the wing this is small (the wing sits largely outside the wake); for a layout with
    # rotors over the wing it grows automatically.
    from .propulsion import wing_immersed_fraction
    f_immersed = wing_immersed_fraction(dv, inp)
    k_clmax = f_immersed * CLMAX_IMMERSED_LOSS

    v_stall_airplane = math.sqrt(2 * W / (rho * S * CLmax))   # 0 deg, wing carries all W

    tilts, V_low, V_high, width = [], [], [], []
    V_whirl, V_struct, V_power, high_limit = [], [], [], []
    corridor_exists = True

    for b_deg in tilts_deg:
        b = math.radians(b_deg)
        sinb, cosb = math.sin(b), math.cos(b)

        # --- LOW edge: wing stall / rotor-borne handover ---------------------
        CLmax_eff = CLmax * (1.0 - k_clmax * sinb)           # geometry-grounded wake-immersion loss
        W_wing = max(0.0, W * (1.0 - sinb))                  # share the wing must carry
        v_lo = math.sqrt(2 * W_wing / (rho * S * CLmax_eff)) if W_wing > 0 else 0.0
        v_lo = max(v_lo, V_LOW_FLOOR_MS)                     # helicopter-mode floor (~hover)

        # --- HIGH edge candidates -------------------------------------------
        # whirl flutter: onset when the AXIAL inflow V*cos(b) reaches v_whirl0.
        v_whirl = v_whirl0 / cosb if cosb > 0.05 else float("inf")
        v_struct = v_dive
        v_pow = _power_limited_Vmax(b_deg, rho, S, CLmax_eff, W, cd0, e, AR, extra_CDA,
                                    T_max, P_hover, P_avail, v_ceil, v_lo)

        candidates = {"whirl": v_whirl, "structural": v_struct, "power": v_pow}
        v_hi = min(candidates.values())
        binding = min(candidates, key=candidates.get)

        w = v_hi - v_lo
        if w <= 0:
            corridor_exists = False

        tilts.append(b_deg)
        V_low.append(v_lo); V_high.append(v_hi); width.append(w)
        V_whirl.append(v_whirl); V_struct.append(v_struct); V_power.append(v_pow)
        high_limit.append(binding)

    # narrowest (most binding) point of the corridor
    i_min = int(np.argmin(width))
    narrowest = {
        "tilt_deg": tilts[i_min],
        "width_ms": width[i_min],
        "V_low_ms": V_low[i_min],
        "V_high_ms": V_high[i_min],
        "binding_limit": high_limit[i_min],
    }

    return {
        # --- per-nacelle-angle corridor arrays -------------------------------
        "tilts_deg": tilts,
        "V_low_ms": V_low,
        "V_high_ms": V_high,
        "width_ms": width,
        "high_edge_limit": high_limit,
        "V_whirl_ms": V_whirl,
        "V_struct_ms": V_struct,
        "V_power_ms": V_power,

        # --- the verdict -----------------------------------------------------
        "corridor_exists": bool(corridor_exists),
        "narrowest": narrowest,

        # --- reference speeds / installed limits -----------------------------
        "V_stall_airplane_ms": v_stall_airplane,
        "V_cruise_ms": v_cruise,
        "V_dive_ms": v_dive,
        "V_whirl_flutter_ms": v_whirl0,
        "whirl_source": whirl_src,
        "CLmax": CLmax,
        "wing_immersed_fraction": float(f_immersed),   # geometry: wing area under the disks
        "clmax_knockdown_90deg": float(k_clmax),        # = f_immersed * CLMAX_IMMERSED_LOSS (grounded)
        "T_max_N": T_max,
        "P_avail_W": P_avail,
        "wing_area_m2": S,
        "weight_N": W,

        # --- provenance ------------------------------------------------------
        "method": ("Quasi-steady conversion corridor: per-nacelle-angle wing-stall / "
                   "rotor-borne-handover LOW edge and min(whirl flutter, structural "
                   "dive V_D, power/thrust) HIGH edge; reuses flight.py thrust/power "
                   "and the tool's whirl-flutter screen (axial-inflow mapped to tilt)"),
        "idealizations": [
            "quasi-steady POINT trim at each nacelle angle (no tilt-rate / accel "
            "dynamics — flight.simulate_transition covers the time history)",
            "simplified rotor-borne<->wing-borne lift share: rotor thrust ~ W at the "
            "handover, vertical component W*sin(nacelle) held by the rotor",
            "wing CLmax reduced by (1 - k*sin b) with k = wing-immersed-fraction "
            "(real disk/wing overlap geometry) * per-immersed CLmax loss — grounded in "
            "layout, not a blanket constant; still no detailed interference/download aero",
            "whirl-flutter speed = the tool's conceptual Houbolt-Reed / gimbal-flap "
            "screen, mapped to nacelle angle by the axial-inflow component V*cos(b) "
            "(a first-order map, not a tilt-swept rotor-dynamics analysis)",
            "momentum-theory power P ~ P_hover*(T/W)^1.5 (inherited from flight.py); "
            "one weight (MTOW), one altitude",
        ],
        "references": [
            "Maisel, Giulianetti & Dugan, 'The History of the XV-15 Tilt Rotor "
            "Research Aircraft,' NASA SP-2000-4517 (2000) — conversion corridor",
            "Johnson, 'Rotorcraft Aeromechanics' (2013) — proprotor whirl flutter",
            "Kvaternik & Kohn, NASA TP-1047 (1977) — proprotor whirl flutter",
            "FAR/CS-23 §23.335 / §23.629 — design dive speed V_D, flutter clearance",
        ],
    }
