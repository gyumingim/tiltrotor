"""Gust response — discrete-gust load factor and a 1-cosine time simulation.

Two standard conceptual methods, no CFD:

1. Pratt-Walker discrete gust (FAR/CS-23.341, see Raymer 5.3): the incremental
   load factor from a sharp vertical gust, with the gust-alleviation factor K_g
   that accounts for the aircraft not responding instantly:
       mu  = 2 (W/S) / (rho * g * MAC * a)          (mass ratio)
       K_g = 0.88 mu / (5.3 + mu)                    (alleviation)
       dn  = K_g * rho * U_de * V * a / (2 * W/S)     (load-factor increment)
   The most useful output is the INVERSE: the largest gust the wing (sized to a
   limit load factor) survives.

2. 1-cosine gust time simulation: march the plunge DOF through a 1-cosine gust of
   length H (FAR uses ~12.5-25 MAC). The wing sees alpha = (w_gust - z_dot)/V, so
   the aircraft's own plunge damps the response. Peak load factor from the transient
   cross-checks the Pratt formula from first principles (no AVL needed).
"""
from __future__ import annotations

import math

import aerosandbox as asb

G = 9.81
LIFT_SLOPE_E = 0.90       # span efficiency for the 3-D lift-curve-slope correction


def _lift_curve_slope(AR: float) -> float:
    """3-D wing lift-curve slope a = a0 / (1 + a0/(pi e AR)), a0 = 2*pi (per rad)."""
    a0 = 2 * math.pi
    return a0 / (1 + a0 / (math.pi * LIFT_SLOPE_E * AR))


def aircraft_lift_slope(dv, inp) -> float:
    """Whole-aircraft CL_alpha on the TOTAL wing area, per radian.

    For one wing this is the wing's own slope and nothing changes. For a TANDEM,
    `geometry.build_airplane` splits the same total area into two panels that each keep
    the full span, so each panel's aspect ratio is DOUBLE `dv.aspect_ratio` and its slope
    is higher -- but the rear panel flies in the front one's downwash and at a reduced
    dynamic pressure, so the area-weighted total comes out slightly LOWER than the
    monoplane's, not higher.

    Measured on the reference planform (AR 10.43): monoplane 5.273, tandem 5.032, a 4.6%
    difference. Using the monoplane number for a tandem over-states its gust load factor
    by the same amount -- conservative, but wrong, and this module's own gust margin is
    what governs the tandem once the envelope stops doing so.
    """
    if int(getattr(inp, "n_wings", 1)) != 2:
        return _lift_curve_slope(dv.aspect_ratio)

    from .config import REAR_WING_X_LE_OVER_ROOT
    from .geometry import _trapezoid_chords
    from .stability_buildup import downwash_gradient

    ar_panel = dv.span_m ** 2 / (dv.wing_area_m2 / 2.0)
    a_panel = _lift_curve_slope(ar_panel)
    c_root_half, _ = _trapezoid_chords(dv.wing_area_m2 / 2.0, dv.span_m, dv.taper)
    de_da = downwash_gradient(ar_panel, dv.taper,
                              REAR_WING_X_LE_OVER_ROOT * c_root_half, dv.span_m,
                              tail_height_m=0.0, sweep_c4_deg=dv.sweep_deg)
    eta_rear = 0.95                      # same as stability_buildup.tandem_neutral_point
    return 0.5 * a_panel + 0.5 * a_panel * eta_rear * (1.0 - de_da)


def pratt_gust_load(dv, inp, res, U_de_ms: float | None = None,
                    load_limit: float | None = None) -> dict:
    """Pratt-Walker discrete-gust load factor at cruise, plus the max survivable gust.

    `load_limit` defaults to `loadcases.MANOEUVRE_LIMIT_N` (read at call time), not to a
    copy of its value: the gust that drives the wing to its limit is only meaningful
    against the limit the wing is actually designed to.
    """
    from .loadcases import DESIGN_GUST_MS, MANOEUVRE_LIMIT_N
    load_limit = MANOEUVRE_LIMIT_N if load_limit is None else float(load_limit)
    U_de_ms = DESIGN_GUST_MS if U_de_ms is None else float(U_de_ms)
    rho = float(asb.Atmosphere(altitude=inp.mission.altitude_m).density())
    V = inp.mission.cruise_speed_ms
    S = dv.wing_area_m2
    W = res.mtow_kg * G
    WS = W / S
    MAC = dv.mean_chord_m
    a = aircraft_lift_slope(dv, inp)
    mu = 2 * WS / (rho * G * MAC * a)                 # mass ratio
    Kg = 0.88 * mu / (5.3 + mu)                        # gust alleviation factor
    dn = Kg * rho * U_de_ms * V * a / (2 * WS)         # load-factor increment
    n_total = 1 + dn
    # invert: gust that drives n to the structural limit
    U_max = (load_limit - 1) * 2 * WS / (Kg * rho * V * a) if Kg > 0 else 0.0
    return {
        "U_de_ms": U_de_ms, "lift_slope_per_rad": a,
        "mass_ratio_mu": mu, "gust_alleviation_Kg": Kg,
        "delta_n": dn, "n_total": n_total,
        "load_limit": load_limit, "within_limit": n_total <= load_limit,
        "max_survivable_gust_ms": U_max,
    }


def gust_response_1cosine(dv, inp, res, U_gust_ms: float | None = None,
                          gust_length_MAC: float = 25.0, dt: float = 0.002) -> dict:
    """Time-march the plunge response to a 1-cosine vertical gust; return the peak
    load factor and history. Cross-checks the Pratt formula from the raw EOM.

    `U_gust_ms` defaults to `loadcases.DESIGN_GUST_MS`, read at CALL time, so this and
    `pratt_gust_load` cannot be cross-checked against two different gusts."""
    from .loadcases import DESIGN_GUST_MS
    U_gust_ms = DESIGN_GUST_MS if U_gust_ms is None else float(U_gust_ms)
    rho = float(asb.Atmosphere(altitude=inp.mission.altitude_m).density())
    V = inp.mission.cruise_speed_ms
    S = dv.wing_area_m2
    W = res.mtow_kg * G
    m = res.mtow_kg
    MAC = dv.mean_chord_m
    a = aircraft_lift_slope(dv, inp)
    q = 0.5 * rho * V * V
    H = gust_length_MAC * MAC
    t_gust = H / V
    t_end = t_gust * 1.8                               # let the transient settle
    t, zdot = 0.0, 0.0                                 # aircraft vertical velocity (up +)
    ts, ns, wgs = [], [], []
    n_peak = 1.0
    steps = int(t_end / dt)
    for _ in range(steps):
        w_g = (U_gust_ms / 2) * (1 - math.cos(2 * math.pi * V * t / H)) if t < t_gust else 0.0
        alpha_rel = (w_g - zdot) / V                   # gust minus own plunge (damping)
        dL = q * S * a * alpha_rel
        n = 1 + dL / W
        n_peak = max(n_peak, n)
        ts.append(t); ns.append(n); wgs.append(w_g)
        zdot += (dL / m) * dt                          # plunge accel from the lift increment
        t += dt
    return {
        "U_gust_ms": U_gust_ms, "gust_length_m": H, "gust_duration_s": t_gust,
        "n_peak": n_peak, "delta_n_peak": n_peak - 1,
        "time_s": ts, "load_factor": ns, "gust_velocity_ms": wgs,
    }


def gust_summary(dv, inp, res, U_de_ms: float | None = None) -> dict:
    """Both methods together: Pratt vs the 1-cosine time sim (they should agree)."""
    from .loadcases import DESIGN_GUST_MS
    U_de_ms = DESIGN_GUST_MS if U_de_ms is None else float(U_de_ms)
    pr = pratt_gust_load(dv, inp, res, U_de_ms)
    sim = gust_response_1cosine(dv, inp, res, U_de_ms)
    return {
        "pratt": pr, "sim": sim,
        "pratt_n": pr["n_total"], "sim_n": sim["n_peak"],
        "agree_ratio": sim["n_peak"] / pr["n_total"] if pr["n_total"] > 0 else 1.0,
        "max_survivable_gust_ms": pr["max_survivable_gust_ms"],
    }
