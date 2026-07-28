"""Payload-range diagram + full-mission performance breakdown.

This is the classic aircraft-performance deliverable — the two charts a program
office expects — SYNTHESIZED from the tool's existing energy/mission model. No new
physics is invented here: every power number is the one `mission.evaluate` already
sized the design against (hover / cruise / transition / climb), and the battery
energy is the one `weights` already stored. This module only re-organizes those
into (1) a segment-by-segment mission profile with a state-of-charge (SOC) trace,
and (2) a payload trade sweep.

References
----------
* Raymer, *Aircraft Design: A Conceptual Approach*, ch. 19 (mission analysis) and
  ch. 3 (the payload-range diagram construction: the "corner" where max payload and
  max fuel coincide, then the fuel-for-payload trade at constant MTOW).
* Electric endurance / range (battery, not fuel — no Breguet log term because mass
  is constant as the battery discharges):
      Endurance   t   = E_batt / P                     [energy / power]
      Range       R   = V * t = E_batt * V / P
                       = E_batt * eta * (L/D) / W       [since P = D*V/eta = W*V/((L/D)*eta)]
  i.e. the electric analogue of the Breguet relations (Traub, "Range and Endurance
  Estimates for Battery-Powered Aircraft," J. Aircraft 48(2), 2011). We use the
  first, direct form t = E/P with P taken from the tool's converged power model.

Honest scope
------------
* Point-performance segments with CONSTANT power per segment (no intra-segment
  integration except where a segment's power already came from a sub-model).
* Still air. No wind, no thermal-throttle coupling. `thermal.py` separately caps
  sustained hover; that cap is NOT applied here.
* Loiter is flown at CRUISE power (a conservative proxy — a true minimum-power
  loiter speed would draw less), because that is the only forward-flight power the
  tool sizes. Assumed segment durations are stated explicitly (see MISSION_SPLIT).
"""
from __future__ import annotations

import numpy as np

from . import aero, propulsion
from .weights import BATTERY_SPECIFIC_ENERGY_WH_KG, BATTERY_USABLE_FRACTION

G = 9.81
OSWALD_E = 0.8   # same Oswald efficiency mission.py / flight.py use to back out CD0

# --- assumed mission time split (stated up front; the honest part of the profile) ---
# The battery was sized for: hover_time_min (takeoff+landing), transition_time_min
# (both tilts), a climb to safe altitude, and target_endurance_min of forward flight.
# We partition each of those budgets across the named mission segments so the profile
# reproduces the sizing energy exactly (flight-power only):
#   * hover budget         -> half to VTOL takeoff, half to VTOL landing
#   * transition budget    -> half to hover->cruise, half to cruise->hover
#   * forward-flight budget -> cruise-out / loiter(ISR) / cruise-back
MISSION_SPLIT = {"cruise_out": 0.30, "loiter": 0.40, "cruise_back": 0.30}


def _reconstruct_polar(dv, res):
    """Back out (qS, CD0, k) from the single converged cruise point in `res`.

    The drag polar is CD = CD0 + k*CL^2 with k = 1/(pi*e*AR). mission.py already
    trims to cruise_CL and reports cruise_LD (which BAKES IN inp.drag_margin), so
    cruise_CD = cruise_CL / cruise_LD is the design drag coefficient WITH the margin.
    Reconstructing CD0 from it keeps the payload sweep self-consistent with the
    design point (at W = MTOW it reproduces res.cruise_power_W exactly).

    Returns qS = q * S_ref (= W_mtow / cruise_CL, so no atmosphere lookup needed),
    CD0 and k.
    """
    cruise_CL = res.cruise_CL
    cruise_CD = cruise_CL / res.cruise_LD if res.cruise_LD > 0 else 0.05
    qS = (res.mtow_kg * G) / cruise_CL                      # q * S_ref
    k = 1.0 / (np.pi * OSWALD_E * dv.aspect_ratio)
    cd0 = max(cruise_CD - k * cruise_CL ** 2, 0.01)         # clamp like mission.py
    return qS, cd0, k


def _cruise_power_at_weight(weight_N, qS, cd0, k, v_ms):
    """Electrical cruise power to hold `weight_N` at cruise speed (fixed geometry).

    CL grows with weight -> CD grows on the polar -> drag grows -> power grows. This
    is the "heavier payload -> more cruise power -> less range" mechanism, evaluated
    on the SAME polar the optimizer converged."""
    CL = weight_N / qS
    CD = cd0 + k * CL ** 2
    drag_N = qS * CD
    return propulsion.cruise_power_W(drag_N, v_ms)          # reuse the tool's relation


def mission_profile(dv, inp, res, isr_payload_W: float = 0.0) -> dict:
    """Segment-by-segment breakdown of a representative military ISR mission.

    Segments (in order):
        1. VTOL takeoff / climb-out hover   (hover power)
        2. transition hover -> cruise       (transition power)
        3. climb to cruise altitude         (climb power)
        4. cruise-out                       (cruise power)
        5. loiter / ISR on station          (cruise power [+ isr_payload_W])
        6. cruise-back                       (cruise power)
        7. transition cruise -> hover        (transition power)
        8. VTOL landing hover               (hover power)

    Every power is taken straight from `res` (the converged design). Durations come
    from the mission budgets split by MISSION_SPLIT (stated assumptions). With
    isr_payload_W = 0 the profile REPRODUCES the sizing energy exactly, so it ends at
    SOC == reserve_fraction (fits with reserve, by construction). Setting
    isr_payload_W = mission_capability.ISR_PAYLOAD_POWER_W (40 W) layers the sensor
    electrical draw on top and shows it biting into the reserve.

    Returns a dict with the per-segment table, totals, the SOC trace, and whether it
    fits the installed battery WITH the reserve held back.
    """
    m = inp.mission

    # Installed usable pack energy (down to the ~15% cell floor). Same convention as
    # mission_capability / battery_power_check.
    usable_Wh = res.battery_kg * BATTERY_SPECIFIC_ENERGY_WH_KG * BATTERY_USABLE_FRACTION
    reserve_Wh = usable_Wh * m.reserve_fraction

    # Segment durations (hours). Mirror mission.py's budget bookkeeping.
    from .mission import MIN_CLIMB_HEIGHT_M
    hover_h = m.hover_time_min / 60.0
    trans_h = m.transition_time_min / 60.0
    climb_height = max(m.altitude_m, MIN_CLIMB_HEIGHT_M)
    climb_h = (climb_height / m.climb_rate_ms) / 3600.0
    fwd_h = m.target_endurance_min / 60.0                   # forward-flight budget

    cP = res.cruise_power_W
    segments = [
        ("VTOL takeoff hover", res.hover_power_W,       0.5 * hover_h),
        ("transition (hover->cruise)", res.transition_power_W, 0.5 * trans_h),
        ("climb", res.climb_power_W,                     climb_h),
        ("cruise-out", cP,                               MISSION_SPLIT["cruise_out"] * fwd_h),
        ("loiter / ISR", cP + isr_payload_W,             MISSION_SPLIT["loiter"] * fwd_h),
        ("cruise-back", cP,                              MISSION_SPLIT["cruise_back"] * fwd_h),
        ("transition (cruise->hover)", res.transition_power_W, 0.5 * trans_h),
        ("VTOL landing hover", res.hover_power_W,        0.5 * hover_h),
    ]

    rows = []
    soc = 1.0                                              # start full
    soc_trace = [soc]
    total_Wh = 0.0
    for name, power_W, dur_h in segments:
        energy_Wh = power_W * dur_h                        # W * h = Wh (constant-power segment)
        soc_start = soc
        soc = soc - (energy_Wh / usable_Wh if usable_Wh > 0 else 0.0)
        soc_trace.append(soc)
        total_Wh += energy_Wh
        rows.append({
            "segment": name,
            "power_W": power_W,
            "duration_min": dur_h * 60.0,
            "energy_Wh": energy_Wh,
            "soc_start": soc_start,
            "soc_end": soc,
        })

    total_time_min = sum(r["duration_min"] for r in rows)
    # "Fits with reserve" = mission energy stays within the usable pack ABOVE the
    # reserve we promised to land with. tol guards the exact-boundary float compare.
    tol = 1e-6 * usable_Wh
    fits_reserve = total_Wh <= usable_Wh * (1.0 - m.reserve_fraction) + tol
    fits_usable = total_Wh <= usable_Wh + tol             # hard cell floor (no reserve)

    return {
        "segments": rows,
        "total_energy_Wh": total_Wh,
        "total_time_min": total_time_min,
        "usable_energy_Wh": usable_Wh,
        "reserve_fraction": m.reserve_fraction,
        "reserve_energy_Wh": reserve_Wh,
        "soc_trace": soc_trace,                            # len == len(segments)+1, monotone down
        "soc_end": soc_trace[-1],
        "fits_battery": bool(fits_reserve),                # fits WITH reserve held back
        "fits_usable": bool(fits_usable),                  # fits to the hard cell floor
        "isr_payload_W": isr_payload_W,
        "assumptions": {
            "mission_split": dict(MISSION_SPLIT),
            "hover_split": "50% takeoff / 50% landing of hover_time_min",
            "transition_split": "50% out / 50% back of transition_time_min",
            "loiter_power": "cruise power (conservative loiter proxy)",
            "still_air": True,
        },
    }


def payload_range(dv, inp, res, payloads_kg=None, n: int = 25) -> dict:
    """Payload trade sweep -> payload-endurance and payload-range curves.

    Two physical regimes, both requested by the deliverable and both evaluated on the
    tool's own power model (classic payload-range construction, Raymer ch. 3):

      Regime I  (payload 0 .. design payload): the INSTALLED battery is fixed
        hardware; adding payload just raises gross weight toward MTOW. Heavier ->
        more cruise power -> less endurance/range, with energy held constant.
      Regime II (design payload .. max): gross weight is capped at MTOW, so more
        payload can only be bought by REMOVING battery 1:1 (payload <-> battery).
        Weight (hence power) is now constant; energy falls -> endurance/range fall.

    The knee between them is the "corner": maximum payload that still carries the full
    battery, i.e. where MTOW and max-battery coincide. Endurance/range decrease
    monotonically with payload across BOTH regimes.

    Endurance/range use the electric relations  t = E_usable / P_cruise,
    R = V * t  (see module docstring). E_usable is the pack's usable energy (to the
    cell floor); the operational reserve is reported separately, not subtracted here,
    matching mission_capability's convention.

    Returns the sweep arrays plus the three named points (max-payload, max-range,
    corner).
    """
    m = inp.mission
    v = m.cruise_speed_ms
    qS, cd0, k = _reconstruct_polar(dv, res)

    MTOW = res.mtow_kg
    batt_design = res.battery_kg
    pay_design = m.payload_kg
    # Empty mass (structure + rotors + avionics + fuselage) is what's left at MTOW
    # once payload and battery are removed; constant across the trade at fixed MTOW.
    empty = MTOW - pay_design - batt_design
    disposable = pay_design + batt_design          # mass budget shared by payload+battery
    p_max = disposable                             # battery -> 0 at the top of the trade

    # Hover download (weight-independent ratio) reused for the hover-power sensitivity.
    rho = aero._atmosphere(m.altitude_m).density()
    download = propulsion.hover_download_factor(dv, inp)

    def battery_and_weight(p):
        """(battery_kg, weight_N) for payload p under the two-regime construction."""
        if p <= pay_design:                        # Regime I: full battery, weight grows
            batt = batt_design
            w_kg = empty + batt_design + p
        else:                                      # Regime II: at MTOW, trade batt for payload
            w_kg = MTOW
            batt = max(MTOW - empty - p, 0.0)
        return batt, w_kg * G

    def point(p):
        batt, weight_N = battery_and_weight(p)
        E_Wh = batt * BATTERY_SPECIFIC_ENERGY_WH_KG * BATTERY_USABLE_FRACTION   # usable energy
        cruise_P = _cruise_power_at_weight(weight_N, qS, cd0, k, v)
        hover_P = propulsion.hover_power_W(
            download * weight_N, dv.rotor_radius_m, inp.n_rotors, rho,
            tip_speed_ms=inp.rotor_tip_speed_ms, solidity=inp.rotor_solidity,
            blade_cd0=inp.blade_cd0)
        endur_h = E_Wh / cruise_P if cruise_P > 0 else 0.0                       # t = E / P
        range_km = endur_h * v * 3.6                                            # R = V t
        return {
            "payload_kg": p, "battery_kg": batt, "weight_kg": weight_N / G,
            "cruise_power_W": cruise_P, "hover_power_W": hover_P,
            "endurance_min": endur_h * 60.0, "range_km": range_km,
        }

    # Payload grid: an even sweep 0..p_max, with the design payload (the corner) and
    # the endpoints guaranteed present so the returned points lie exactly on the curve.
    if payloads_kg is None:
        grid = np.linspace(0.0, p_max, n)
        payloads = sorted(set(np.round(grid, 9)) | {0.0, round(pay_design, 9), round(p_max, 9)})
    else:
        payloads = sorted(float(p) for p in payloads_kg)

    # per-point guard: a degenerate payload (e.g. a borderline design where a single
    # sweep point drives an intermediate quantity out of domain) must not crash the whole
    # sweep — skip it and keep the valid points, so payload_range is robust to any design.
    pts = []
    for p in payloads:
        try:
            pt = point(p)
        except (ValueError, ZeroDivisionError, FloatingPointError):
            continue
        if all(np.isfinite(v) for v in (pt["endurance_min"], pt["range_km"], pt["weight_kg"])):
            pts.append(pt)
    if not pts:                                                  # never return empty
        pts = [point(max(pay_design, 0.0))]

    def col(key):
        return np.array([pt[key] for pt in pts], dtype=float)

    max_payload_point = max(pts, key=lambda d: d["payload_kg"])   # top of y-axis (batt -> 0)
    max_range_point = max(pts, key=lambda d: d["range_km"])       # ferry (min payload)
    try:
        corner_point = point(pay_design)                         # knee: max payload w/ full batt
    except (ValueError, ZeroDivisionError, FloatingPointError):
        corner_point = max_payload_point

    return {
        "payloads_kg": col("payload_kg"),
        "endurance_min": col("endurance_min"),
        "range_km": col("range_km"),
        "battery_kg": col("battery_kg"),
        "weight_kg": col("weight_kg"),
        "cruise_power_W": col("cruise_power_W"),
        "hover_power_W": col("hover_power_W"),
        "max_payload_point": max_payload_point,
        "max_range_point": max_range_point,
        "corner_point": corner_point,
        "corner_payload_kg": pay_design,
        "usable_energy_full_batt_Wh": batt_design * BATTERY_SPECIFIC_ENERGY_WH_KG * BATTERY_USABLE_FRACTION,
        "notes": {
            "regime_I": "payload 0..design: battery fixed, weight (power) grows toward MTOW",
            "regime_II": "payload design..max: MTOW fixed, payload traded for battery 1:1",
            "energy": "usable pack energy (to cell floor); reserve reported, not subtracted",
            "relations": "t = E/P ; R = V*t (electric Breguet, Traub 2011 / Raymer ch.19)",
        },
    }
