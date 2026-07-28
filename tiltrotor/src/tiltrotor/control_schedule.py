"""Gain-SCHEDULED longitudinal (pitch) SAS across the full speed envelope.

`control_design.design_pitch_sas` designs ONE pitch-rate + pitch-attitude feedback
gain set at the cruise point and proves it recovers MIL-STD-1797A Level 1 there.
But a fixed-gain SAS is a single-flight-condition device: the short-period plant
it feeds back on is a strong function of dynamic pressure, so a gain set that is
perfect at cruise is NOT Level 1 at the stall or dive ends of the envelope. The
standard fix is GAIN SCHEDULING — redesign the feedback gains at a grid of flight
conditions and interpolate (schedule) them on a measured scheduling variable
(here airspeed / dynamic pressure). This is the classic linear-parameter-varying
autopilot design step (Rugh & Shamma 2000; Stevens, Lewis & Johnson ch. 4).

WHY the plant moves with speed (the physics the schedule tracks)
----------------------------------------------------------------
For a fixed airframe the reduced short-period model scales with airspeed V as
(quasi-steady, "frozen-derivative" dynamic-pressure scaling; q_bar = 1/2 rho V^2):

  * omega_sp  ~ V            (omega_sp^2 = -M_theta ~ q_bar ~ V^2)  -> stiffer, faster
  * n/alpha   ~ V^2          (n/alpha = q_bar S CLalpha / W ~ V^2)  -> more g per rad
  * M_delta_e ~ V^2          (elevator moment power ~ q_bar)        -> 4x more control
                                                                       power stall->dive
  * zeta_sp   = const        (frozen-derivative result: 2*zeta*omega = -(M_q +
                             Z_alpha/u0 + M_alphadot); every term scales ~V just as
                             omega_sp ~ V, so the BARE short-period damping ratio is
                             speed-invariant — Nelson 2nd ed. sec. 4.4, Etkin & Reid
                             sec. 6.3. NOT the old ~1/V approximation.)

Because omega_sp ~ V and n/alpha ~ V^2, the bare CAP = omega_sp^2/(n/alpha) is
~constant AND (with zeta_sp const) the bare airframe sits at the SAME MIL level
across the whole box — here uniformly Level 3 ("over-abrupt", CAP >> Level-1 band).
So augmentation is needed everywhere. A SINGLE cruise-tuned gain set still keeps
the reduced closed loop inside the wide Level-1 damping band [0.30, 2.0] across
stall->dive (the honest result: no MIL-level is lost in this reduced model), but
the closed-loop damping ratio DRIFTS off the 0.70 target at the off-design ends
because M_delta_e (~V^2) and the natural damping (~V) scale differently. Gain
SCHEDULING re-centres zeta = 0.70 at every speed: its benefit here is tighter
damping regulation, not a Level rescue. This module computes BOTH effects (level
and damping-error) honestly rather than asserting scheduling is mandatory.

What this module does
---------------------
`gain_schedule` builds the speed-scaled short-period plant at ~5 airspeeds from
V_stall to V_D (from `flight_envelope`), REUSES `control_design`'s pole-placement
design (same Level-1 target zeta=0.70 / CAP=1.0, same Kautsky-Nichols
`scipy.signal.place_poles`, same closed-loop mode + step helpers) and REUSES the
`handling_qualities` MIL-STD-1797A grader (`_level_short_period`, `CAP_L1`) — it
re-defines NO boundary numbers or targets. It records the gain schedule, checks it
is smooth/monotonic with no sign flips, grades bare vs augmented at every point,
and quantifies what scheduling buys by applying the CRUISE gains at the stall and
dive ends and reporting BOTH the MIL-level outcome (`scheduling_improves_level`)
and the closed-loop damping-error vs the 0.70 target (`scheduling_tightens_damping`)
against the scheduled gains — without presupposing that scheduling changes the level.

Honest scope: linear reduced 2-state short-period model, quasi-steady
("frozen-derivative") dynamic-pressure scaling of the derivatives, NO actuator /
sensor lag, no rate/position limits, no structural coupling; longitudinal only;
Category-B (cruise) boundaries. This is the conceptual "does a scheduled SAS hold
Level 1 across the box?" screen at the fidelity of `flight_modes` /
`handling_qualities` / `control_design` — not a flight-cleared, interpolated,
anti-windup autopilot.

References:
  Rugh, W. J. & Shamma, J. S. (2000), "Research on gain scheduling," Automatica
    36(10), 1401-1425 (the canonical gain-scheduling survey).
  Stevens, Lewis & Johnson, "Aircraft Control and Simulation," 3rd ed., ch. 4
    (stability augmentation and scheduled autopilots).
  MIL-STD-1797A, "Flying Qualities of Piloted Aircraft" (1990), 4.2.1.2 (CAP).
  Nelson, "Flight Stability and Automatic Control," 2nd ed., ch. 6 (short period).
  Kautsky, Nichols & Van Dooren (1985), robust pole assignment (place_poles).
"""
from __future__ import annotations

import math

import numpy as np

from .config import DesignInputs, DesignVars
from .mission import Result


def _build_plant(w_sp: float, z_sp: float, M_de: float) -> tuple[np.ndarray, np.ndarray]:
    """Reduced 2-state short-period plant [theta, q], IDENTICAL construction to
    `control_design.design_pitch_sas` (char s^2 - M_q s - M_theta = 0 with
    M_theta = -omega_sp^2, M_q = -2 zeta_sp omega_sp; B drives q through M_delta_e)."""
    M_theta = -w_sp * w_sp
    M_q = -2.0 * z_sp * w_sp
    A = np.array([[0.0, 1.0], [M_theta, M_q]])
    B = np.array([[0.0], [M_de]])
    return A, B


def _level1_target(n_alpha: float):
    """Level-1 target pole pair, REUSING control_design's target constants and the
    handling_qualities CAP_L1 band for the defensive clamp (no numbers re-defined)."""
    from . import control_design as cd, handling_qualities as hq

    z_t = cd.ZETA_TARGET
    w_t = math.sqrt(cd.CAP_TARGET * n_alpha)                 # CAP = omega^2 / (n/alpha)
    w_lo = math.sqrt(hq.CAP_L1[0] * n_alpha) * 1.05          # keep strictly inside L1 band
    w_hi = math.sqrt(hq.CAP_L1[1] * n_alpha) * 0.95
    w_t = min(max(w_t, w_lo), w_hi)
    real = -z_t * w_t
    imag = w_t * math.sqrt(max(0.0, 1.0 - z_t * z_t))
    poles = np.array([complex(real, imag), complex(real, -imag)])
    return z_t, w_t, poles


def _grade_closed_loop(A_cl: np.ndarray, n_alpha: float) -> tuple[float, float, float, int]:
    """Closed-loop omega, zeta, CAP and MIL-STD-1797A level — reusing the
    control_design mode extractor and the handling_qualities short-period grader."""
    from . import control_design as cd, handling_qualities as hq

    w_cl, z_cl = cd._omega_zeta(np.linalg.eigvals(A_cl))
    cap_cl = (w_cl * w_cl / n_alpha) if n_alpha > 1e-9 else float("inf")
    level = hq._level_short_period(cap_cl, z_cl)
    return w_cl, z_cl, cap_cl, int(level)


def _design_point(w_sp: float, z_sp: float, n_alpha: float, M_de: float,
                  with_step: bool = False) -> dict:
    """Design the pitch-SAS gains at ONE flight condition by pole placement onto the
    Level-1 target, then grade the closed loop. Mirrors design_pitch_sas exactly."""
    from scipy.signal import place_poles

    from . import control_design as cd

    A, B = _build_plant(w_sp, z_sp, M_de)
    _z_t, _w_t, poles = _level1_target(n_alpha)
    K = np.asarray(place_poles(A, B, poles).gain_matrix, dtype=float).reshape(1, 2)
    K_theta, K_q = float(K[0, 0]), float(K[0, 1])

    A_cl = A - B @ K
    w_cl, z_cl, cap_cl, level = _grade_closed_loop(A_cl, n_alpha)

    out = {"Ktheta": K_theta, "Kq": K_q,
           "aug_omega_rad_s": w_cl, "aug_zeta": z_cl, "aug_CAP": cap_cl,
           "aug_level": level}
    if with_step:
        B_cmd = np.array([[0.0], [M_de * K_theta]])          # theta_cmd via Ktheta
        out["step"] = cd._step_metrics(A_cl, B_cmd, w_cl, z_cl)
    return out


def _apply_fixed_gains(w_sp: float, z_sp: float, n_alpha: float, M_de: float,
                       K_theta: float, K_q: float) -> dict:
    """Apply a FIXED (off-design) gain set to the speed-scaled plant and grade it."""
    A, B = _build_plant(w_sp, z_sp, M_de)
    K = np.array([[K_theta, K_q]])
    w_cl, z_cl, cap_cl, level = _grade_closed_loop(A - B @ K, n_alpha)
    return {"aug_omega_rad_s": w_cl, "aug_zeta": z_cl, "aug_CAP": cap_cl,
            "aug_level": level}


def _monotonic(seq: list[float], tol: float = 1e-6) -> bool:
    """True if the sequence is non-increasing OR non-decreasing (within tol)."""
    d = np.diff(np.asarray(seq, dtype=float))
    return bool(np.all(d >= -tol) or np.all(d <= tol))


def _same_sign(seq: list[float], tol: float = 1e-9) -> bool:
    """True if no sign flip across the schedule (all >= -tol or all <= tol)."""
    a = np.asarray(seq, dtype=float)
    return bool(np.all(a >= -tol) or np.all(a <= tol))


def _envelope_speeds(dv: DesignVars, inp: DesignInputs, res: Result,
                     n_points: int) -> np.ndarray:
    """Default schedule grid: n_points from V_stall to V_D, taken from
    `flight_envelope` (the certified V-n corner speeds). Falls back to a
    cruise-referenced band if the envelope cannot be built."""
    V0 = float(inp.mission.cruise_speed_ms)
    try:
        from . import flight_envelope as fe
        sp = fe.flight_envelope(dv, inp, res)["speeds"]
        v_lo, v_hi = float(sp["V_stall"]), float(sp["V_D"])
        if not (0.0 < v_lo < v_hi):
            raise ValueError("degenerate envelope speeds")
    except Exception:
        v_lo, v_hi = 0.7 * V0, 1.4 * V0                       # stall..dive fallback band
    return np.linspace(v_lo, v_hi, n_points)


def gain_schedule(dv: DesignVars, inp: DesignInputs, res: Result,
                  speeds=None, n_points: int = 5) -> dict:
    """Design a gain-SCHEDULED pitch SAS across the speed envelope and verify it
    holds MIL-STD-1797A Level 1 at every scheduled airspeed.

    For each airspeed the reduced short-period plant is rebuilt by quasi-steady
    dynamic-pressure scaling of the cruise anchor (from `design_pitch_sas`), the
    pitch-SAS gains are designed by the reused pole placement, and bare vs
    augmented handling levels are graded. Also demonstrates WHY scheduling is
    needed: the cruise gains are applied at the stall & dive ends (fixed-gain) and
    the resulting handling degradation is quantified against the scheduled gains.

    Returns the schedule table, a `schedule_smooth` check, the worst-case
    augmented level (`worst_aug_level`), `all_level1`, and the fixed-vs-scheduled
    comparison. Returns {"available": False, ...} if the bare short-period mode
    can't be computed (AVL/XFOIL binary missing)."""
    from . import control_design as cd, handling_qualities as hq

    # --- cruise ANCHOR: the real single-point design (reused, not re-derived) ---
    anchor = cd.design_pitch_sas(dv, inp, res)
    if not anchor.get("available"):
        return {"available": False,
                "reason": anchor.get("reason", "flight_modes unavailable (AVL/XFOIL "
                          "binary missing); scheduled SAS needs the bare short-period.")}

    V0 = float(inp.mission.cruise_speed_ms)
    w0 = float(anchor["bare"]["omega_rad_s"])       # bare omega_sp at cruise
    z0 = float(anchor["bare"]["zeta"])              # bare zeta_sp at cruise
    na0 = float(anchor["n_per_alpha"])              # n/alpha at cruise (g/rad)
    Mde0 = float(anchor["M_de_per_rad"])            # elevator moment power at cruise
    Ktheta0 = float(anchor["gains"]["Ktheta"])      # CRUISE fixed gains (for the demo)
    Kq0 = float(anchor["gains"]["Kq"])

    # --- schedule grid ------------------------------------------------------
    if speeds is None:
        grid = _envelope_speeds(dv, inp, res, n_points)
    else:
        grid = np.asarray(list(speeds), dtype=float)
    grid = np.sort(grid[grid > 0.0])

    def _scaled(V: float):
        """Quasi-steady dynamic-pressure scaling of the short-period plant to V.

        Frozen-derivative result: every damping contribution scales the same way as
        omega_sp, so the BARE short-period damping ratio is speed-invariant. Both
        halves of 2*zeta*omega = -(M_q + Z_alpha/u0 + M_alphadot) scale ~V (M_q,
        M_alphadot ~ qbar*(cbar/2V) ~ V; Z_alpha/u0 ~ qbar/V ~ V) while omega_sp ~ V,
        so zeta_sp = const (Nelson 2nd ed. sec. 4.4; Etkin & Reid sec. 6.3). The
        plant still MOVES with speed through omega_sp (~V), n/alpha (~V^2) and the
        control power M_delta_e (~V^2) — that is what a fixed gain set must track."""
        s = V / V0
        w_sp = w0 * s                    # omega_sp ~ V
        z_sp = z0                        # zeta_sp = const (frozen-derivative result)
        n_alpha = na0 * s * s            # n/alpha ~ V^2 (dynamic pressure)
        M_de = Mde0 * s * s              # elevator moment power ~ V^2
        return w_sp, z_sp, n_alpha, M_de

    # --- build the schedule -------------------------------------------------
    schedule = []
    n = len(grid)
    for i, V in enumerate(grid):
        w_sp, z_sp, n_alpha, M_de = _scaled(V)
        # bare grade at this speed (reuse the same short-period grader)
        cap_bare = (w_sp * w_sp / n_alpha) if n_alpha > 1e-9 else float("inf")
        bare_level = hq._level_short_period(cap_bare, z_sp)
        # step response only at the two ends + mid-point (a couple of speeds)
        want_step = i in (0, n // 2, n - 1)
        d = _design_point(w_sp, z_sp, n_alpha, M_de, with_step=want_step)
        row = {
            "V_ms": float(V),
            "Kq": d["Kq"], "Ktheta": d["Ktheta"],
            "bare_level": int(bare_level), "aug_level": int(d["aug_level"]),
            "bare_zeta": float(z_sp), "bare_CAP": float(cap_bare),
            "aug_zeta": d["aug_zeta"], "aug_CAP": d["aug_CAP"],
            "aug_omega_rad_s": d["aug_omega_rad_s"],
            "n_per_alpha": float(n_alpha), "M_de_per_rad": float(M_de),
        }
        if "step" in d:
            row["step"] = d["step"]
        schedule.append(row)

    Kqs = [r["Kq"] for r in schedule]
    Kthetas = [r["Ktheta"] for r in schedule]
    smoothness = {
        "Kq_monotonic": _monotonic(Kqs), "Ktheta_monotonic": _monotonic(Kthetas),
        "Kq_sign_consistent": _same_sign(Kqs),
        "Ktheta_sign_consistent": _same_sign(Kthetas),
        "gains_finite": bool(np.all(np.isfinite(Kqs)) and np.all(np.isfinite(Kthetas))),
    }
    schedule_smooth = bool(all(smoothness.values()))

    aug_levels = [r["aug_level"] for r in schedule]
    worst_aug_level = int(max(aug_levels))
    all_level1 = bool(worst_aug_level == 1)

    # --- WHY schedule? apply CRUISE gains at the stall & dive ends -----------
    # Two honest, distinct benefits, both COMPUTED (not asserted): (a) LEVEL — does
    # scheduling rescue a MIL level the fixed gains would lose? (often NO in this
    # wide-band reduced model), and (b) DAMPING REGULATION — does it hold the target
    # zeta tighter at the off-design ends? (the real, always-present benefit).
    z_target = float(cd.ZETA_TARGET)
    fixed_points = []
    for V in (float(grid[0]), float(grid[-1])):        # stall end, dive end
        w_sp, z_sp, n_alpha, M_de = _scaled(V)
        fixed = _apply_fixed_gains(w_sp, z_sp, n_alpha, M_de, Ktheta0, Kq0)
        sched = _design_point(w_sp, z_sp, n_alpha, M_de)   # scheduled gains here
        fixed_points.append({
            "V_ms": V,
            "fixed_level": int(fixed["aug_level"]), "fixed_zeta": fixed["aug_zeta"],
            "fixed_CAP": fixed["aug_CAP"],
            "scheduled_level": int(sched["aug_level"]),
            "scheduled_zeta": sched["aug_zeta"], "scheduled_CAP": sched["aug_CAP"],
            "level_penalty": int(fixed["aug_level"] - sched["aug_level"]),
            "fixed_zeta_err": abs(fixed["aug_zeta"] - z_target),
            "scheduled_zeta_err": abs(sched["aug_zeta"] - z_target),
        })
    worst_fixed_level = int(max(p["fixed_level"] for p in fixed_points))
    worst_sched_at_ends = int(max(p["scheduled_level"] for p in fixed_points))
    max_fixed_zeta_err = float(max(p["fixed_zeta_err"] for p in fixed_points))
    max_sched_zeta_err = float(max(p["scheduled_zeta_err"] for p in fixed_points))
    scheduling_never_worse = bool(
        worst_sched_at_ends <= worst_fixed_level
        and all(p["scheduled_level"] <= p["fixed_level"] for p in fixed_points))
    scheduling_improves_level = bool(worst_sched_at_ends < worst_fixed_level)
    scheduling_tightens_damping = bool(
        all(p["scheduled_zeta_err"] <= p["fixed_zeta_err"] + 1e-9 for p in fixed_points)
        and max_sched_zeta_err < max_fixed_zeta_err - 1e-6)
    scheduling_helps = bool(scheduling_never_worse
                            and (scheduling_improves_level or scheduling_tightens_damping))

    return {
        "available": True,
        "V_cruise_ms": V0,
        "speeds_ms": [float(v) for v in grid],
        "cruise_gains": {"Kq": Kq0, "Ktheta": Ktheta0},
        "schedule": schedule,
        "smoothness": smoothness,
        "schedule_smooth": schedule_smooth,
        "worst_aug_level": worst_aug_level,
        "worst_bare_level": int(max(r["bare_level"] for r in schedule)),
        "all_level1": all_level1,
        "fixed_gain_comparison": {
            "cruise_gains": {"Kq": Kq0, "Ktheta": Ktheta0},
            "points": fixed_points,
            "worst_fixed_level": worst_fixed_level,
            "worst_scheduled_level": worst_sched_at_ends,
            "max_fixed_zeta_err": max_fixed_zeta_err,
            "max_scheduled_zeta_err": max_sched_zeta_err,
            "zeta_target": z_target,
            "scheduling_never_worse": scheduling_never_worse,
            "scheduling_improves_level": scheduling_improves_level,
            "scheduling_tightens_damping": scheduling_tightens_damping,
            "scheduling_helps": scheduling_helps,
        },
        "scaling": ("quasi-steady dynamic-pressure scaling of the cruise anchor: "
                    "omega_sp~V, n/alpha~V^2, M_delta_e~V^2, zeta_sp=const "
                    "(frozen-derivative: bare short-period damping is speed-invariant)"),
        "note": ("Gain-scheduled pitch SAS on a reduced 2-state short-period model; "
                 "reuses control_design pole placement and MIL-STD-1797A grading from "
                 "handling_qualities. Linear, quasi-steady scaling, no actuator/sensor "
                 "lag or rate limits; longitudinal, Category-B cruise boundaries."),
        "references": ("Rugh & Shamma 2000 (gain scheduling); Stevens/Lewis/Johnson "
                       "ch.4; MIL-STD-1797A 4.2.1.2 (CAP); Nelson ch.6."),
    }
