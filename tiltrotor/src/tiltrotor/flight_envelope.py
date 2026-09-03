"""Flight envelope — the certified-style V-n (velocity-load-factor) diagram.

This is a SYNTHESIS module: it does not invent new physics, it wires together the
limit analyses the tool already computes into the one picture a military/CS-23
substantiation puts at the front of the loads chapter — the operating envelope.

What it assembles (all reused, single source per discipline):

  * Maneuver envelope — the aerodynamic stall boundary  n = q S CLmax / W  curved
    up to the structural limit load factor, and its negative-lift mirror.  The
    structural +n/-n caps are the SAME limit load factors ``loadcases.py`` uses to
    substantiate the wing (+3.5g / -1.5g maneuver cases).
  * Gust envelope — the discrete-gust load-factor lines  n = 1 +/- dn  at the gust
    reference speeds V_B, V_C, V_D, reusing the Pratt-Walker gust-alleviation
    factor K_g and mass ratio mu from ``gust.py`` (FAR/CS-23.341).
  * Key speeds — V_stall (n=1), the maneuver corner V_A = V_stall*sqrt(n_max),
    design cruise V_C and dive V_D, and the AEROELASTIC speed limits: divergence
    (``aeroelasticity.divergence_speed``) and flutter (``flutter_modal.flutter_pk``
    in its fast Docker-free fallback).  The envelope is only meaningful if flutter
    and divergence clear V_D (FAR 23.629 asks for a 1.15*V_D margin).

References
----------
* FAR/CS-23  §23.333 (flight envelope), §23.335 (design airspeeds V_A/V_B/V_C/V_D),
  §23.337 (limit maneuvering load factors), §23.341 (gust loads, Pratt formula),
  §23.629 (flutter/divergence clearance).
* Raymer, "Aircraft Design: A Conceptual Approach", ch. 14 (V-n diagram).
* Roskam, "Airplane Design" Part V, ch. 4 (the maneuver + gust V-n construction).
* Pratt & Walker, NACA Report 1206 (the discrete-gust alleviation factor).

Honest scope
------------
A CONCEPTUAL envelope at ONE weight (MTOW) and ONE altitude (mission altitude),
SYMMETRIC maneuvers only.  No rolling/asymmetric cases, no flaps-extended envelope,
no weight/CG sweep.  The negative-lift CLmax is taken as 0.6*CLmax (a standard
conceptual assumption — a cambered low-Re section makes less lift inverted).  The
FAR gust velocities (66/50/25 ft/s) are the manned light-aircraft design values and
are conservative for a small UAV; they are reported as-is so a gust-critical result
is visible rather than hidden.
"""
from __future__ import annotations

import math

import numpy as np

G = 9.81

# --- Negative-lift capability (conceptual assumption; see module docstring). ---
CLMAX_NEG_FRACTION = 0.60      # inverted CLmax ~ 0.6 * upright CLmax (cambered section)

# --- Dive-speed rule: V_D = DIVE_FACTOR * V_C  (matches aeroelasticity.py). -----
from .config import DIVE_FACTOR       # single source in config.py

# --- FAR/CS-23.333(c) discrete design gust velocities U_de, sea level..20 kft. --
FT_S = 0.3048                 # ft/s -> m/s
U_DE_VB_MS = 66.0 * FT_S      # 20.12 m/s  rough-air / max-gust-intensity speed V_B
U_DE_VC_MS = 50.0 * FT_S      # 15.24 m/s  design cruise V_C
U_DE_VD_MS = 25.0 * FT_S      #  7.62 m/s  design dive V_D

# Fallback structural limit load factors if loadcases.py cannot be parsed
# (these are exactly the +3.5g / -1.5g maneuver cases loadcases.py substantiates).
_N_MAX_FALLBACK = 3.5
_N_MIN_FALLBACK = -1.5


# CLmax is a pure function of the planform and the cruise condition -- it does not
# depend on the mission Result at all -- but getting it costs a full AeroBuildup polar.
# That was fine while `flight_envelope` was a report run once per design. It is not fine
# now that `optimize._constraint_penalty` calls `corner_speed_closure` on EVERY
# candidate: measured, the uncached call is 20.5 ms against a 36 ms total constraint
# evaluation, so it more than doubled the optimiser's inner loop. Same discipline as
# `prop_forward._BLADE_CACHE`: key on the inputs, answer is bit-identical.
_CLMAX_CACHE: dict = {}
_CLMAX_CACHE_MAX = 4096


def _clmax(dv, inp) -> tuple[float, float]:
    """Wing CLmax and reference area from the SAME AeroBuildup polar the rest of
    the tool uses for the stall speed (see ``ardupilot._stall_speed``)."""
    from . import aero
    from .geometry import build_airplane
    from .mission import _cruise_extra_CDA

    key = (round(dv.span_m, 6), round(dv.aspect_ratio, 6), round(dv.taper, 6),
           round(dv.sweep_deg, 6), round(dv.twist_deg, 6), dv.airfoil,
           round(dv.rotor_radius_m, 6), int(getattr(inp, "n_wings", 1)),
           round(inp.mission.cruise_speed_ms, 6), round(inp.mission.altitude_m, 3),
           bool(getattr(inp, "model_component_drag", True)),
           bool(getattr(inp, "hub_faired", True)))
    hit = _CLMAX_CACHE.get(key)
    if hit is not None:
        return hit

    ap = build_airplane(dv, n_wings=inp.n_wings, material=inp.material)
    polar = aero.cruise_polar(ap, inp.mission.cruise_speed_ms, inp.mission.altitude_m,
                              _cruise_extra_CDA(dv, inp))
    out = (float(np.max(polar["CL"])), float(polar["s_ref"]))
    if len(_CLMAX_CACHE) < _CLMAX_CACHE_MAX:
        _CLMAX_CACHE[key] = out
    return out


def _structural_limits(dv, inp, res) -> tuple[float, float]:
    """Positive/negative LIMIT load factors, reused from ``loadcases.py`` so the
    envelope caps match the wing substantiation exactly (no drift)."""
    try:
        from . import loadcases
        rows = loadcases.margin_of_safety_table(dv, inp, res)["rows"]
        pos = [r.load_factor for r in rows if r.name.startswith("maneuver +")]
        neg = [r.load_factor for r in rows if r.name.startswith("maneuver -")]
        n_max = max(pos) if pos else _N_MAX_FALLBACK
        n_min = -max(neg) if neg else _N_MIN_FALLBACK
        return float(n_max), float(n_min)
    except Exception:                                  # pragma: no cover - defensive
        return _N_MAX_FALLBACK, _N_MIN_FALLBACK


def _gust_slope(dv, inp, res, rho: float, WS: float) -> dict:
    """Pratt discrete-gust load-factor SLOPE  dn/(U_de*V) = K_g*rho*a/(2 W/S),
    reusing ``gust.pratt_gust_load``'s alleviation factor K_g, mass ratio mu and
    3-D lift-curve slope a.  The slope is independent of U_de and V, so one Pratt
    call gives every gust line."""
    from . import gust
    pr = gust.pratt_gust_load(dv, inp, res, U_de_ms=U_DE_VC_MS)
    Kg = pr["gust_alleviation_Kg"]
    a = pr["lift_slope_per_rad"]
    slope = Kg * rho * a / (2.0 * WS)                  # dn per (U_de[m/s] * V[m/s])
    return {"slope": slope, "Kg": Kg, "mu": pr["mass_ratio_mu"], "a": a}


def wing_cruise_CL(inp, res) -> float:
    """Cruise lift coefficient OF ONE WING, which is what the separation limit is about.

    `res.cruise_CL` is referenced to AeroSandbox's s_ref, and for `n_wings=2` that is the
    FIRST wing -- half the planform -- so the reported coefficient carries the whole
    aircraft's lift on half the area and comes back twice as large. Comparing that to
    `CRUISE_CL_SEPARATION_LIMIT`, which is a 3-D RANS result for ONE wing separating
    above CL ~ 0.8, failed every tandem design at CL 1.37 when each of its wings was
    actually working at 0.68.

    Tandem lift split is taken as even. That is the conceptual-design assumption --
    a real tandem carries more on the front wing -- and it is stated rather than hidden:
    the rear wing flies in the front wing's downwash and its true CL is lower, so an
    even split is the CONSERVATIVE side for the front wing.
    """
    n_wings = max(1, int(getattr(inp, "n_wings", 1)))
    return float(res.cruise_CL) / n_wings


def corner_speed_closure(dv, inp, res, rho: float | None = None) -> dict:
    """Does the V-n envelope CLOSE — is the manoeuvre corner inside the dive speed?

    V_A = V_stall*sqrt(n_max) is where the stall boundary meets the limit load factor;
    V_D = DIVE_FACTOR*V_C is where the envelope ends. If V_A > V_D the aircraft would
    have to fly PAST its dive speed to reach its own limit load, and the V-n diagram
    does not close. Rearranged, closure is a floor on cruise speed:

        V_C  >=  sqrt(n_max) / DIVE_FACTOR  *  V_stall

    This lives in its own cheap function because `optimize` needs it as a CONSTRAINT
    and `flight_envelope` needs it in the report, and the two must not be able to
    disagree. It was not a constraint for a long time: `envelope_ok` was computed and
    printed in the dossier while nothing read it, so the optimiser was free to chase
    cruise L/D by raising aspect ratio -- which at fixed SPAN shrinks the wing
    (S = b^2/AR), raises wing loading, and walks V_A straight through V_D. Measured on
    this aircraft at 20 m/s cruise, the envelope closes only up to AR 10; the design
    the optimiser had converged on (AR 13) missed by 5.9%.
    """
    # `rho` defaults to the MISSION altitude's density, not sea level. Three of the four
    # call sites -- including `optimize`, which uses this as a constraint -- left it out
    # and so evaluated the envelope at 1.225 whatever altitude the mission flies at. At
    # sea level that is exact; at 2000 m the reported slack is -0.009 against a true
    # -0.103, an eleven-fold understatement of an envelope that does not close.
    from . import aero
    rho = float(aero._atmosphere(inp.mission.altitude_m).density()) if rho is None else float(rho)
    W = float(res.mtow_kg) * G
    S_total = float(dv.span_m) ** 2 / float(dv.aspect_ratio)
    # V_stall must use the area CLmax is REFERENCED TO, not the geometric total. With
    # one wing they are the same. With `n_wings=2` they are not: `build_airplane` splits
    # the same total planform into a front and a rear wing, AeroSandbox reports s_ref as
    # the FIRST wing (half the area), and CLmax comes back on that basis (2.657 rather
    # than 1.329). Dividing the total-area wing loading by a half-area CLmax made
    # V_stall a factor of sqrt(2) too LOW -- measured 10.15 m/s against a consistent
    # 14.35 -- and that turned the tandem's V-n slack from +4.3% into +47.5%. The one
    # quantity that governs this whole design, flattered by a factor of two, in the one
    # configuration nothing tested.
    CLmax, S_ref = _clmax(dv, inp)
    n_max, _ = _structural_limits(dv, inp, res)
    V_stall = math.sqrt(2.0 * W / (rho * S_ref * CLmax))
    V_A = V_stall * math.sqrt(n_max)
    V_C = float(inp.mission.cruise_speed_ms)
    V_D = DIVE_FACTOR * V_C
    return {
        "V_stall": V_stall, "V_A": V_A, "V_C": V_C, "V_D": V_D,
        # wing loading on the GEOMETRIC total area (the physical quantity a reader
        # wants), and separately the reference area CLmax is on -- for one wing they
        # are equal, for a tandem they differ by 2 and mixing them is the bug above.
        "n_max": n_max, "CLmax": CLmax, "wing_loading_Nm2": W / S_total,
        "wing_area_total_m2": S_total, "clmax_reference_area_m2": S_ref,
        "closure_ratio": V_A / V_D if V_D > 0 else float("inf"),
        "closes": bool(V_A <= V_D),
        "cruise_speed_required_ms": math.sqrt(n_max) / DIVE_FACTOR * V_stall,
        # The two ways out, priced. Closure is V_stall*sqrt(n_max) <= DIVE_FACTOR*V_C,
        # so it can be bought with cruise speed OR with a lower manoeuvre limit -- and
        # on this aircraft the second is nearly free, because the wing is sized by the
        # design gust (n = 3.44), not by the manoeuvre case. Measured 2026-08-28 with
        # the wing safety factor unchanged: dropping 3.5 -> 3.0 on THIS airframe moves
        # system reliability 0.021 -> 0.073, and RE-OPTIMISING at 3.0 gives 0.010 ->
        # 0.365 with MTOW FALLING 6.80 -> 6.62 kg -- the optimiser spends the freed
        # margin on aspect ratio (10.4 -> 11.0) and the governing constraint moves off
        # the envelope onto structural_sf. (An earlier note here said 0.219; that was
        # measured before `cruise_cl_separation` joined the constraint set, and it is
        # precisely the constraint that governs at n = 3.0 -- a missing constraint makes
        # the lever it would block look bigger than it is.) Buying the same reliability
        # with aspect ratio alone cost 1.1 kg and broke the 7 kg ceiling. Reported so the
        # cheap lever is visible at the point where the constraint bites.
        "manoeuvre_limit_for_5pct_slack": (V_C * DIVE_FACTOR / 1.05 / V_stall) ** 2
                                          if V_stall > 0 else float("nan"),
        "manoeuvre_limit_used": n_max,
    }


def flight_envelope(dv, inp, res) -> dict:
    """Assemble the V-n flight envelope (maneuver + gust) with the aeroelastic
    speed limits overlaid.  See module docstring for scope and references.

    Returns a dict with the corner speeds, +/-n limits, sampled boundary arrays
    (plottable), the gust lines, the aeroelastic clearances, the binding speed
    limit, and an ``envelope_ok`` bool.
    """
    from . import aeroelasticity as ae
    from .flutter_modal import flutter_pk

    # --- reference conditions (one weight, one altitude) ---------------------
    import aerosandbox as asb
    rho = float(asb.Atmosphere(altitude=inp.mission.altitude_m).density())
    W = res.mtow_kg * G
    S = dv.wing_area_m2
    WS = W / S

    CLmax, s_ref = _clmax(dv, inp)
    CLmax_neg = CLMAX_NEG_FRACTION * CLmax

    # --- structural limit load factors (reused from loadcases.py) ------------
    n_max, n_min = _structural_limits(dv, inp, res)

    # --- key speeds ----------------------------------------------------------
    # Stall speed at n=1 (upright and inverted), corner speeds, cruise, dive.
    # Single source with the OPTIMISER's constraint: the corner speeds and the closure
    # test come from `corner_speed_closure` so a design cannot pass one and fail the other.
    _cl = corner_speed_closure(dv, inp, res, rho)
    V_stall, V_A, V_C, V_D = _cl["V_stall"], _cl["V_A"], _cl["V_C"], _cl["V_D"]
    V_stall_neg = math.sqrt(2.0 * W / (rho * S * CLmax_neg))
    V_A_neg = V_stall_neg * math.sqrt(abs(n_min))      # -manoeuvre corner (geometric)

    # --- gust envelope (Pratt lines at V_B, V_C, V_D) ------------------------
    g = _gust_slope(dv, inp, res, rho, WS)
    slope = g["slope"]

    def _n_gust(V: float, U_de: float, up: bool = True) -> float:
        dn = slope * U_de * V
        return 1.0 + dn if up else 1.0 - dn

    # V_B (design speed for max gust intensity, FAR 23.335(d)): not less than
    # V_S1*sqrt(n_g at V_C), need not exceed V_C.
    n_g_VC = _n_gust(V_C, U_DE_VC_MS, up=True)
    V_B = min(V_C, V_stall * math.sqrt(max(n_g_VC, 1.0)))

    gust_lines = []
    for name, V_ref, U_de in (("V_B", V_B, U_DE_VB_MS),
                              ("V_C", V_C, U_DE_VC_MS),
                              ("V_D", V_D, U_DE_VD_MS)):
        gust_lines.append({
            "name": name, "V_ms": V_ref, "U_de_ms": U_de,
            "n_up": _n_gust(V_ref, U_de, up=True),
            "n_dn": _n_gust(V_ref, U_de, up=False),
        })
    n_gust_max = max(l["n_up"] for l in gust_lines)
    n_gust_min = min(l["n_dn"] for l in gust_lines)

    # --- aeroelastic speed limits (reused, Docker-free) ----------------------
    V_div = float(ae.divergence_speed(dv, inp, res)["V_divergence_ms"])
    fl = flutter_pk(dv, inp, res, modal={"available": False})   # fast fallback path
    V_flutter = float(fl["V_flutter_ms"])
    flutter_clear = V_flutter > V_D
    divergence_clear = V_div > V_D

    # --- sampled MANEUVER boundary (closed polygon, within +/-n limits) ------
    # Positive limit(V):  min(n_max, (V/V_stall)^2)   [stall parabola -> flat top]
    # Negative limit(V):  stall parabola (capped at n_min) up to V_C, then a linear
    #                     ramp back to 0 at V_D (the negative dive line).
    Vgrid = np.linspace(0.0, V_D, 240)

    def _pos_limit(V):
        return min(n_max, (V / V_stall) ** 2)

    def _neg_limit(V):
        stall_n = max(n_min, -((V / V_stall_neg) ** 2))
        if V <= V_C:
            return stall_n
        n_at_VC = max(n_min, -((V_C / V_stall_neg) ** 2))
        return n_at_VC * (V_D - V) / (V_D - V_C)       # ramp to 0 at V_D

    pos_n = np.array([_pos_limit(v) for v in Vgrid])
    neg_n = np.array([_neg_limit(v) for v in Vgrid])
    # up the positive edge, across the dive line, back down the negative edge:
    man_V = np.concatenate([Vgrid, Vgrid[::-1]])
    man_n = np.concatenate([pos_n, neg_n[::-1]])

    # --- sampled GUST boundary (piecewise by gust reference speed) -----------
    # Upper boundary uses the roughest gust up to V_B, then the V_C gust, then the
    # V_D gust (U_de decreases with speed, so the envelope narrows).
    def _gust_U(V):
        if V <= V_B:
            return U_DE_VB_MS
        if V <= V_C:
            return U_DE_VC_MS
        return U_DE_VD_MS

    gust_up = np.array([_n_gust(v, _gust_U(v), up=True) for v in Vgrid])
    gust_dn = np.array([_n_gust(v, _gust_U(v), up=False) for v in Vgrid])
    gust_V = np.concatenate([Vgrid, Vgrid[::-1]])
    gust_n = np.concatenate([gust_up, gust_dn[::-1]])

    # --- combined operating envelope = outer hull of maneuver + gust ----------
    comb_up = np.maximum(pos_n, gust_up)
    comb_dn = np.minimum(neg_n, gust_dn)
    comb_V = np.concatenate([Vgrid, Vgrid[::-1]])
    comb_n = np.concatenate([comb_up, comb_dn[::-1]])

    # --- binding speed limit: the lowest of dive / flutter / divergence -------
    limit_speeds = {"V_D (dive)": V_D, "V_flutter": V_flutter, "V_divergence": V_div}
    binding_name = min(limit_speeds, key=limit_speeds.get)
    binding_speed = limit_speeds[binding_name]

    gust_governs = n_gust_max > n_max                  # gust load exceeds maneuver limit

    # --- overall verdict ------------------------------------------------------
    speeds_sane = (V_stall < V_A) and (V_stall < V_C <= V_D) and (V_A <= V_D) \
        and (n_max > 1.0) and (n_min < 0.0)
    envelope_ok = bool(flutter_clear and divergence_clear and speeds_sane)

    return {
        "speeds": {
            "V_stall": V_stall, "V_stall_neg": V_stall_neg,
            "V_A": V_A, "V_A_neg": V_A_neg,
            "V_B": V_B, "V_C": V_C, "V_D": V_D,
        },
        "load_factors": {
            "n_max": n_max, "n_min": n_min,
            "n_gust_max": n_gust_max, "n_gust_min": n_gust_min,
            "CLmax": CLmax, "CLmax_neg": CLmax_neg,
        },
        "gust": {
            "lines": gust_lines, "slope_per_msq": slope,
            "Kg": g["Kg"], "mu": g["mu"], "lift_slope_per_rad": g["a"],
            "governs": gust_governs,
        },
        "aeroelastic": {
            "V_divergence_ms": V_div, "V_flutter_ms": V_flutter,
            "flutter_source": fl.get("source"),
            "flutter_clear": flutter_clear, "divergence_clear": divergence_clear,
        },
        "binding_limit": {"name": binding_name, "speed_ms": binding_speed},
        "maneuver_boundary": {"V": man_V, "n": man_n},
        "gust_boundary": {"V": gust_V, "n": gust_n},
        "combined_boundary": {"V": comb_V, "n": comb_n},
        "corners": {
            "pos_stall_1g": (V_stall, 1.0),
            "pos_corner": (min(V_A, V_D), _pos_limit(min(V_A, V_D))),
            "pos_dive": (V_D, _pos_limit(V_D)),
            "neg_dive": (V_D, _neg_limit(V_D)),
            "neg_corner": (min(V_A_neg, V_C), _neg_limit(min(V_A_neg, V_C))),
        },
        "conditions": {
            "weight_N": W, "wing_area_m2": S, "wing_loading_Nm2": WS,
            "rho_kg_m3": rho, "altitude_m": inp.mission.altitude_m,
        },
        "envelope_ok": envelope_ok,
        "method": ("Conceptual symmetric V-n envelope at MTOW / mission altitude; "
                   "maneuver (stall+structural) & Pratt gust lines + aeroelastic limits"),
        "references": "FAR/CS-23 §333/335/337/341/629; Raymer ch.14; Roskam Pt.V ch.4",
    }
