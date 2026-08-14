"""Mission-coupled battery electro-thermal model — SOC, voltage sag, and cell
temperature integrated OVER THE WHOLE MISSION, not just the hover point.

Why: `thermal.py` checks the battery at ONE condition (steady hover) and
`performance.mission_profile` tracks SOC with a constant-voltage pack. But an
electric aircraft's real battery constraints are trajectory quantities: the cell
heats through the whole mission (I^2 R integrates), the terminal voltage sags as
SOC falls AND current rises, and the worst point is usually late-mission hover
(low SOC -> low V_oc -> HIGHER current for the same power -> more sag and heat).
This module couples the three existing models — mission segments (performance),
pack electrics (flight.battery_power_check + thermal's R_pack), 0-D thermal
(thermal's constants) — with no new tuned constants.

Physics (all closed-form, no invented coefficients):
  * OCV: linearized LiPo open-circuit voltage V_oc/cell = V_EMPTY + (V_FULL-V_EMPTY)*SOC
    between 4.2 V (full) and 3.3 V (empty knee). A stated LINEARIZATION of the
    standard LiPo discharge curve (improves on the constant-voltage assumption of
    Traub, J. Aircraft 2011); the flat mid-plateau makes this conservative early,
    accurate late — and late-mission is where the check binds.
  * Sag: with pack resistance R (= R_cell*S/P from thermal.py), electrical power P
    fixed by the mission segment:  P = V_term * I,  V_term = V_oc - I R
      =>  I = (V_oc - sqrt(V_oc^2 - 4 R P)) / (2 R)          [the physical root]
    (quadratic; sqrt argument < 0 means the pack CANNOT deliver P at that SOC —
    reported as `power_deliverable=False`, the honest failure mode.)
  * Heat: 0-D transient  m Cp dT/dt = I^2 R - h A (T - T_amb). Per constant-power
    segment this is linear with closed form T(t) = T_ss + (T0 - T_ss) e^(-t/tau),
    T_ss = T_amb + I^2 R/(h A),  tau = m Cp/(h A) — same constants as thermal.py
    (CP_BATTERY, natural-convection h, cube-equivalent area), battery inside the pod
    so natural convection for ALL segments (conservative, consistent with thermal.py).

Hand check (docstring example): S=6, V_oc=4.0*6=24.0 V, R=0.01 ohm, P=900 W:
  I = (24 - sqrt(576 - 36))/(0.02) = (24 - 23.2379)/0.02 = 38.1 A;
  check: V_term = 24 - 0.381 = 23.62 V, P = 23.62*38.1 = 900 W. ✔

References: Traub, "Range and Endurance Estimates for Battery-Powered Aircraft,"
J. Aircraft 48(2), 2011 (electric mission energy); standard LiPo OCV/discharge
data (4.2 full / ~3.3 empty knee / 3.0 cutoff); thermal.py's cited 0-D constants.
"""
from __future__ import annotations

import math

from .config import DesignInputs, DesignVars
from .mission import Result

V_CELL_FULL = 4.2      # LiPo fully-charged open-circuit voltage per cell [V]
V_CELL_EMPTY = 3.3     # empty-knee OCV (linearization anchor, not the hard cutoff) [V]
V_CELL_CUTOFF = 3.0    # under-load terminal cutoff — below this the pack is unsafe [V]
T_AMB_C = 25.0         # ambient (matches thermal.py's conservative ground-level day)


def battery_mission(dv: DesignVars, inp: DesignInputs, res: Result,
                    isr_payload_W: float = 0.0) -> dict:
    """Integrate SOC, terminal voltage, current/C-rate and cell temperature over the
    mission segments; grade against cutoff voltage, C-rating, and thermal limit."""
    from . import thermal as th
    from .flight import battery_power_check
    from .performance import mission_profile

    prof = mission_profile(dv, inp, res, isr_payload_W=isr_payload_W)
    bp = battery_power_check(inp, res)
    S = inp.battery_cells_S
    cap_Ah = float(bp["capacity_Ah"])
    p_par = max(1.0, cap_Ah / th.CELL_CAPACITY_AH)
    R_pack = th.R_CELL_OHM * S / p_par                       # ohm (thermal.py relation)

    m_batt = max(res.battery_kg, 1e-3)
    area = th._surface_area_m2(m_batt, th.BATTERY_DENSITY)   # reuse, single source
    hA = th.H_NATURAL * area                                  # W/K (pod-internal, natural)
    tau_th = m_batt * th.CP_BATTERY / hA                      # s
    usable_Wh = prof["usable_energy_Wh"]

    soc = 1.0
    T = T_AMB_C
    rows = []
    ok_v = ok_c = ok_t = deliverable = True
    peak_T = T
    min_vcell = V_CELL_FULL
    for seg in prof["segments"]:
        P, dur_h = float(seg["power_W"]), float(seg["duration_min"]) / 60.0
        if dur_h <= 0:
            continue
        v_oc = S * (V_CELL_EMPTY + (V_CELL_FULL - V_CELL_EMPTY) * max(soc, 0.0))
        disc = v_oc * v_oc - 4.0 * R_pack * P
        if disc < 0.0:                                        # pack cannot deliver P
            deliverable = False
            I = v_oc / (2.0 * R_pack)                         # best it can do (V_term=Voc/2)
        else:
            I = (v_oc - math.sqrt(disc)) / (2.0 * R_pack)
        v_term = v_oc - I * R_pack
        c_rate = I / cap_Ah
        # 0-D exponential temperature update over the segment (closed form)
        T_ss = T_AMB_C + I * I * R_pack / hA
        T = T_ss + (T - T_ss) * math.exp(-dur_h * 3600.0 / tau_th)
        soc -= (P * dur_h) / usable_Wh
        v_cell = v_term / S
        rows.append({"name": seg["segment"], "power_W": P, "duration_h": dur_h,
                     "current_A": I, "c_rate": c_rate, "v_cell_V": v_cell,
                     "T_batt_C": T, "soc_end": soc})
        peak_T = max(peak_T, T)
        min_vcell = min(min_vcell, v_cell)
        ok_v &= v_cell >= V_CELL_CUTOFF
        ok_c &= c_rate <= inp.battery_c_rating
        ok_t &= T <= th.BATTERY_LIMIT_C

    return {
        "segments": rows,
        "R_pack_ohm": R_pack, "pack_S": S, "parallel": p_par, "capacity_Ah": cap_Ah,
        "peak_T_batt_C": peak_T, "min_v_cell_V": min_vcell,
        "max_c_rate": max((r["c_rate"] for r in rows), default=0.0),
        "soc_end": soc,
        "voltage_ok": ok_v, "c_rate_ok": ok_c, "thermal_ok": ok_t,
        "power_deliverable": deliverable,
        "battery_mission_ok": bool(ok_v and ok_c and ok_t and deliverable and soc > 0.0),
        "binding_segment": (min(rows, key=lambda r: r["v_cell_V"])["name"] if rows else ""),
        "method": ("mission-coupled battery electro-thermal: per-segment quadratic sag "
                   "I=(Voc-sqrt(Voc^2-4RP))/2R with linearized LiPo OCV(SOC), 0-D "
                   "exponential cell-temperature integration (thermal.py constants), "
                   "graded vs 3.0 V/cell cutoff, pack C-rating, 60 C cell limit"),
        "references": ("Traub J.Aircraft 2011; LiPo OCV 4.2/3.3/3.0 V per-cell anchors; "
                       "thermal.py cited 0-D constants (R_cell, Cp, h, limits)"),
    }


if __name__ == "__main__":   # pragma: no cover
    from .mission import evaluate
    dv = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                    twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")
    inp = DesignInputs()
    b = battery_mission(dv, inp, evaluate(dv, inp), isr_payload_W=40.0)
    print(f"ok={b['battery_mission_ok']}  peak T {b['peak_T_batt_C']:.1f} C  "
          f"min {b['min_v_cell_V']:.2f} V/cell  max {b['max_c_rate']:.1f}C  "
          f"SOC end {b['soc_end']:.2f}  binding: {b['binding_segment']}")
    for r in b["segments"]:
        print(f"  {r['name']:28s} {r['power_W']:6.0f} W  {r['current_A']:5.1f} A "
              f"({r['c_rate']:4.1f}C)  {r['v_cell_V']:.2f} V/cell  {r['T_batt_C']:5.1f} C  "
              f"SOC {r['soc_end']:.2f}")
