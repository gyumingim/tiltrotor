"""Handling-qualities (flying-qualities) grading — MIL-STD-1797A / MIL-F-8785C.

SCOPE: this is the FIXED-WING standard and applies only to AIRPLANE-MODE CRUISE.
The HOVER / low-speed (rotor-borne) regime — a tiltrotor's critical phase — is graded
separately by the rotorcraft standard ADS-33E in ``ads33_hover.py`` (bandwidth /
phase-delay). Use both: MIL-STD-1797A for cruise, ADS-33 for hover/conversion.

`flightdynamics.flight_modes()` tells you the aircraft's natural modes (each
mode's frequency and damping). This module GRADES those modes against the
military flying-qualities standard: it computes the Control Anticipation
Parameter (CAP) and classifies every mode Level 1 (satisfactory) / Level 2
(acceptable, higher workload) / Level 3 (controllable but poor). It REUSES the
flight_modes output — it does NOT recompute the modes.

Scope — be honest: these are the classic LONGITUDINAL and LATERAL-DIRECTIONAL
linear airplane-mode boundaries evaluated at ONE flight condition (cruise). They
are a first analytical screen. They do NOT cover the tilt-transition dynamics,
and real handling-qualities clearance needs pilot-in-the-loop / Cooper-Harper
ratings and gust/turbulence workload. The CAP/damping boundaries below are the
Category B (cruise/climb/descent) values; the Level-2/3 numbers and the "flyable"
floors are the commonly-quoted approximations (marked as such).

References:
  MIL-STD-1797A, "Flying Qualities of Piloted Aircraft" (1990), 4.2 / 4.6.
  MIL-F-8785C, "Flying Qualities of Piloted Airplanes" (1980).
  Nelson, "Flight Stability and Automatic Control", 2nd ed., ch. 6 (CAP).
"""
from __future__ import annotations

import math

from .config import DesignInputs, DesignVars
from .mission import Result

G = 9.81

# ---------------------------------------------------------------------------
# Short-period boundaries, MIL-STD-1797A / MIL-F-8785C Category B (cruise).
# CAP has units rad/s^2 per g (== 1/(g*s^2)); zeta is dimensionless.
#   Level 1: 0.085 <= CAP <= 3.6 ,  0.30 <= zeta_sp <= 2.0
#   Level 2: 0.038 <= CAP <= 10.0,  0.20 <= zeta_sp <= 2.0
#   Level 3 floor (approx.): CAP >= 0.01 ,  zeta_sp >= 0.15
# (Cat B from the CAP-vs-damping thumbprint; Level-3 floor is the commonly
#  quoted minimum. Category A/C are tighter — this tool grades cruise only.)
CAP_L1 = (0.085, 3.6)
CAP_L2 = (0.038, 10.0)
CAP_L3_MIN = 0.01
ZSP_L1 = (0.30, 2.0)
ZSP_L2 = (0.20, 2.0)
ZSP_L3_MIN = 0.15


def _level_short_period(cap: float, zeta: float) -> int:
    """Worse (higher) of the CAP-derived and damping-derived level."""
    def cap_lvl(c: float) -> int:
        if CAP_L1[0] <= c <= CAP_L1[1]:
            return 1
        if CAP_L2[0] <= c <= CAP_L2[1]:
            return 2
        return 3
    def zeta_lvl(z: float) -> int:
        if ZSP_L1[0] <= z <= ZSP_L1[1]:
            return 1
        if ZSP_L2[0] <= z <= ZSP_L2[1]:
            return 2
        return 3
    return max(cap_lvl(cap), zeta_lvl(zeta))


def _level_phugoid(zeta: float) -> int:
    # MIL-STD-1797A 4.2.1.1: Level 1 zeta>=0.04, Level 2 zeta>=0, else Level 3.
    if zeta >= 0.04:
        return 1
    if zeta >= 0.0:
        return 2
    return 3


def _level_dutch_roll(omega: float, zeta: float) -> int:
    # MIL-STD-1797A 4.6.1.1, Cat B (min zeta, min zeta*omega [rad/s], min omega):
    #   Level 1: zeta>=0.08, zeta*omega>=0.15, omega>=0.4
    #   Level 2: zeta>=0.02, zeta*omega>=0.05, omega>=0.4
    #   Level 3: zeta>=0.0 , (no omega*zeta floor),  omega>=0.4
    wz = omega * zeta
    if zeta >= 0.08 and wz >= 0.15 and omega >= 0.4:
        return 1
    if zeta >= 0.02 and wz >= 0.05 and omega >= 0.4:
        return 2
    return 3


def _level_spiral(stable: bool, t2_s: float) -> int:
    # MIL-STD-1797A 4.6.3, Cat B minimum time-to-double-amplitude:
    #   Level 1: stable, or T2 >= 20 s ; Level 2: T2 >= 8 s ; Level 3: T2 >= 4 s
    if stable or t2_s >= 20.0:
        return 1
    if t2_s >= 8.0:
        return 2
    return 3


def _mode_result(value: float, level: int, **extra) -> dict:
    d = {"value": float(value), "level": int(level), "pass_level1": bool(level == 1)}
    d.update({k: (float(v) if isinstance(v, (int, float)) else v) for k, v in extra.items()})
    return d


def handling_qualities(dv: DesignVars, inp: DesignInputs, res: Result) -> dict:
    """Grade flight_modes() against MIL-STD-1797A / MIL-F-8785C.

    Returns per-mode {value, level in {1,2,3}, pass_level1} plus an overall
    `level` and `flyable` bool. Returns {"available": False, ...} if the
    underlying stability modes can't be computed (AVL/XFOIL binary missing)."""
    from . import aero, flightdynamics as fd

    modes = fd.flight_modes(dv, inp, res)
    if not modes.get("available"):
        return {"available": False,
                "reason": "flight_modes unavailable (AVL/XFOIL binary missing); "
                          "handling qualities need the stability modes to grade."}

    # --- n/alpha : load factor per radian of angle of attack ----------------
    # n = L/W  ->  dn/dalpha = (dL/dalpha)/W = q S CLalpha / W
    #           = (rho V^2 S CLalpha) / (2 W)          [g's per radian]
    # CLalpha (3-D wing lift slope) from aspect ratio (Helmbold/DATCOM):
    #   CLalpha = 2*pi*AR / (2 + sqrt(4 + AR^2))       [per rad]
    # flight_modes' omega_sp comes from the REAL AVL derivatives; we only need
    # an n/alpha to normalize it and the analytical CLalpha ~ AVL's to a few %.
    m = inp.mission
    rho = aero._atmosphere(m.altitude_m).density()
    V = m.cruise_speed_ms
    S = dv.wing_area_m2
    W = res.mtow_kg * G
    AR = dv.aspect_ratio
    CLa = 2 * math.pi * AR / (2 + math.sqrt(4 + AR * AR))     # per rad
    n_alpha = 0.5 * rho * V * V * S * CLa / W                 # g's / rad

    # --- CAP = omega_sp^2 / (n/alpha)  [MIL-STD-1797A 4.2.1.2; Nelson ch.6] --
    w_sp = float(modes["short_period"]["omega_rad_s"])
    z_sp = float(modes["short_period"]["zeta"])
    cap = (w_sp * w_sp / n_alpha) if n_alpha > 1e-9 else float("inf")
    sp_level = _level_short_period(cap, z_sp)
    short_period = _mode_result(cap, sp_level, zeta=z_sp, omega_rad_s=w_sp,
                                n_per_alpha=n_alpha)

    # --- phugoid ------------------------------------------------------------
    z_ph = float(modes["phugoid"]["zeta"])
    phugoid = _mode_result(z_ph, _level_phugoid(z_ph),
                           omega_rad_s=float(modes["phugoid"]["omega_rad_s"]))

    # --- dutch roll ---------------------------------------------------------
    w_dr = float(modes["dutch_roll"]["omega_rad_s"])
    z_dr = float(modes["dutch_roll"]["zeta"])
    dutch_roll = _mode_result(z_dr, _level_dutch_roll(w_dr, z_dr),
                              omega_rad_s=w_dr, omega_zeta=w_dr * z_dr)

    # --- spiral : eigenvalue -> time to double amplitude (unstable only) -----
    lam = float(modes["spiral"]["eigen_1_s"])
    sp_stable = bool(modes["spiral"]["stable"])
    t2 = (math.log(2.0) / lam) if lam > 1e-9 else float("inf")   # T2 = ln2 / lambda
    spiral = _mode_result(t2, _level_spiral(sp_stable, t2),
                          eigen_1_s=lam, stable=sp_stable)

    # --- overall level + honest "flyable" floor -----------------------------
    # `flyable` = every mode at least meets its Level-3 floor (controllable):
    #   short-period damped & not off the CAP chart; phugoid not divergent;
    #   dutch-roll damped with omega above the floor; spiral not too fast to
    #   double. This is stricter than "overall level == 3" because the reported
    #   level is clamped at 3 even when a boundary is violated outright.
    overall = max(sp_level, phugoid["level"], dutch_roll["level"], spiral["level"])
    sp_ok = (z_sp >= ZSP_L3_MIN) and (cap >= CAP_L3_MIN) and (w_sp > 0)
    ph_ok = (z_ph >= 0.0)
    dr_ok = (z_dr >= 0.0) and (w_dr >= 0.4)
    spiral_ok = sp_stable or (t2 >= 4.0)
    flyable = bool(sp_ok and ph_ok and dr_ok and spiral_ok)

    return {
        "available": True,
        "short_period": short_period,
        "phugoid": phugoid,
        "dutch_roll": dutch_roll,
        "spiral": spiral,
        "CAP": float(cap),
        "n_per_alpha": float(n_alpha),
        "level": int(overall),
        "flyable": flyable,
        "note": "MIL-STD-1797A/8785C Cat-B cruise boundaries; linear single-point "
                "screen — full HQ needs pilot-in-loop / Cooper-Harper.",
    }
