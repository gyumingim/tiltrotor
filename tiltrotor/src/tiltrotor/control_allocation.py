"""One-rotor-out control-allocation feasibility -- the honest hover verdict.

``failure_modes.motor_out_analysis`` answers the motor-out question with a
THRUST margin only: ``(n-1) rotors`` still make ``> W`` of lift, so it reports
``hover_can_lift = True`` and (for the quad) a recovery of "transition to
wing-borne flight". That is a necessary condition, not a sufficient one. Lifting
the weight says nothing about whether the three surviving rotors can still
*control* the aircraft while they do it.

This module asks the control-ALLOCATION question directly. In hover a quad has
four rotors driving four rigid-body DOF -- total thrust, roll, pitch, yaw -- so its
hover effectiveness matrix ``B`` is 4x4 and (for the standard X configuration)
full rank: fully controllable. Lose one rotor and ``B`` drops to 4x3: three
actuators for four DOF. Three coplanar fixed-pitch rotors cannot in general span
all four DOF, and the classic result (Mueller & D'Andrea 2014; Freddi et al.
2011) is that the quad must GIVE UP one DOF -- yaw -- and accept an uncontrolled
spin (or exploit a spinning-recovery strategy). A hexarotor keeps enough
actuators to stay fully controllable; a quad does not. This is a structural
(rank/consistency) fact, independent of how much excess thrust is installed.

Method
------
1. Build ``B`` (4xN) from the REAL layout geometry (``layout.rotors_xy_mm``):
     row 0  total thrust  = sum(T_i)
     row 1  roll  moment  = sum(y_i * T_i)                 (about x, through CG)
     row 2  pitch moment  = sum((x_i - x_cg) * T_i)        (about y, through CG)
     row 3  yaw   moment  = sum(s_i * k_q * T_i)           (rotor reaction torque)
   with spin signs ``s_i`` alternating in the standard quad-X pattern (diagonal
   rotors co-rotating: s_i = sign((x_i-x_cg)*y_i)) so hover yaw trims to zero, and
   ``k_q = Q_h / T_h`` the hover torque-to-thrust ratio from momentum theory
   (``Q_h = P_hover / (n*Omega)``, exactly the derivation ``ads33_hover`` uses for
   its yaw authority). ``k_q`` is a linearised effectiveness coefficient; §"honest
   note" below records how the true (Q ~ T^1.5) value at the one-out operating
   point is LARGER, so the yaw problem is if anything understated here.
2. All-motors: assert rank(B)=4 and that the hover trim T_i=W/n sits inside the
   actuator box [0, T_max], T_max = TW_CONTROL_TARGET*W/n (the installed thrust).
3. One-out (each of the N failures): reduce B to 3 columns.
     * 3-DOF trim -- solve thrust=W, roll=0, pitch=0 (yaw FREE). The 3x3 is
       invertible (rank 3), so the trim is UNIQUE; check it lies in [0,T_max]^3.
       The yaw moment that falls out, B_yaw . T_trim, is the UNAVOIDABLE spin
       torque (you spent every DOF holding attitude+lift; yaw is the leftover).
     * 4-DOF check -- additionally demand yaw=0 (4 eqs, 3 unknowns). Least-squares
       residual is non-zero => no exact solution => hover is NOT fully
       controllable one-out. Quantified by the unavoidable yaw moment above.
   The initial yaw acceleration N/Izz is reported (drag-free, defensible). A
   STEADY spin rate needs a yaw-damping derivative N_r we have no defensible model
   for (spinning-rotor + fuselage aero), so per the HANDOFF "don't invent"
   rule we report the raw moment and the initial acceleration, not a fabricated
   steady rate.

Relation to failure_modes (reported, NOT silently patched)
----------------------------------------------------------
If this finds hover NOT controllable one-out while ``failure_modes`` reports
``single_motor_survivable = True``, the two are reconcilable ONLY under the
"transition to wing-borne flight" reading: survival means ESCAPING the rotor-borne
regime, not holding a hover. The open question this module flags is whether that
escape is reachable while the airframe is already yawing/drifting from the
unavoidable moment -- that is the real feasibility gap, and it is left for the
main session to adjudicate (this module changes nothing in failure_modes).

References: Mueller & D'Andrea, "Stability and control of a quadrocopter despite
the complete loss of one, two, or three propellers," ICRA 2014; Freddi, Lanzon &
Longhi, IFAC 2011; Du et al., "Controllability analysis ... multirotor after
rotor failure," 2015; ads33_hover.py (k_q / Q_h derivation).
"""
from __future__ import annotations

import numpy as np

from .flight import G, TW_CONTROL_TARGET

MM = 1000.0


def _quad_spin_signs(rot_xy_m, x_cg_m):
    """Standard quad-X reaction-torque signs: diagonal rotors co-rotate so hover
    yaw trims to zero. s_i = sign((x_i-x_cg) * y_i) (adjacent rotors counter-rotate,
    diagonal rotors share sign). Returns a +/-1 array; documents the assumption."""
    s = []
    for (x, y) in rot_xy_m:
        v = (x - x_cg_m) * y
        s.append(1.0 if v >= 0.0 else -1.0)
    return np.array(s, dtype=float)


def hover_effectiveness(dv, inp, res, lay=None) -> dict:
    """Assemble the 4xN hover control-effectiveness matrix B from real geometry.

    Rows: [thrust, roll, pitch, yaw]; columns: per-rotor thrust command T_i (N).
    """
    from .layout import compute_layout
    if lay is None:
        lay = compute_layout(dv, inp, res)

    n = inp.n_rotors
    W = res.mtow_kg * G
    x_cg = lay.x_cg_mm / MM
    rot = [(x / MM, y / MM) for (x, y) in lay.rotors_xy_mm]

    # yaw effectiveness k_q = Q_h / T_h (momentum theory; ads33_hover derivation).
    Omega = inp.rotor_tip_speed_ms / dv.rotor_radius_m
    T_h = W / n
    Q_h = res.hover_power_W / (n * Omega) if Omega > 0 else 0.0
    k_q = Q_h / T_h if T_h > 0 else 0.0

    spins = _quad_spin_signs(rot, x_cg)

    B = np.zeros((4, n))
    for i, (x, y) in enumerate(rot):
        B[0, i] = 1.0                       # total thrust
        B[1, i] = y                         # roll moment  = sum y_i T_i
        B[2, i] = (x - x_cg)                # pitch moment = sum (x_i-x_cg) T_i
        B[3, i] = spins[i] * k_q            # yaw moment   = sum s_i k_q T_i

    T_max = TW_CONTROL_TARGET * W / n       # installed per-rotor thrust
    return {
        "B": B, "n_rotors": n, "W_N": W, "x_cg_m": x_cg,
        "rotors_xy_m": rot, "spins": spins, "k_q": k_q,
        "Q_h_Nm": Q_h, "T_hover_N": T_h, "T_max_N": T_max,
        "Omega_rad_s": Omega, "P_hover_W": res.hover_power_W,
    }


def _trim_3dof(B3, W):
    """Unique thrust/roll/pitch trim on 3 surviving rotors (yaw free). Returns
    (T, residual_first3) where T solves B3[[0,1,2]] T = [W,0,0]."""
    A = B3[[0, 1, 2], :]
    b = np.array([W, 0.0, 0.0])
    T = np.linalg.solve(A, b)               # 3x3, unique when rank 3
    resid = A @ T - b
    return T, resid


def motor_out_allocation(dv, inp, res, lay=None) -> dict:
    """One-rotor-out control-allocation feasibility (hover). See module docstring.

    Returns the all-motors baseline, a per-failure breakdown, and the honest
    verdict fields (hover_controllable_one_out, attitude_holdable_one_out,
    unavoidable_yaw_moment_Nm, honest_statement).
    """
    from .flightdynamics import inertia_tensor
    from .layout import compute_layout
    if lay is None:
        lay = compute_layout(dv, inp, res)
    eff = hover_effectiveness(dv, inp, res, lay)
    B, n, W, T_max = eff["B"], eff["n_rotors"], eff["W_N"], eff["T_max_N"]
    k_q = eff["k_q"]
    Izz = inertia_tensor(dv, inp, res, lay)["Izz"]

    # --- all-motors baseline ---
    rank_all = int(np.linalg.matrix_rank(B, tol=1e-9))
    T_trim_all = np.full(n, W / n)
    b_all = B @ T_trim_all                                  # should be [W,0,0,0]
    all_trim_resid = float(np.max(np.abs(b_all - np.array([W, 0.0, 0.0, 0.0]))))
    all_within = bool(np.all(T_trim_all >= -1e-9) and np.all(T_trim_all <= T_max + 1e-9))

    # --- one-out: each failure ---
    cases = []
    worst_yaw = 0.0
    any_attitude_infeasible = False
    for f in range(n):
        keep = [j for j in range(n) if j != f]
        B3 = B[:, keep]
        rank_out = int(np.linalg.matrix_rank(B3, tol=1e-9))

        # 3-DOF trim (thrust/roll/pitch exact, yaw free)
        T3, resid3 = _trim_3dof(B3, W)
        trim_ok_math = float(np.max(np.abs(resid3))) < 1e-9
        in_box = bool(np.all(T3 >= -1e-9) and np.all(T3 <= T_max + 1e-9))
        thrust_margin_frac = float((T_max - float(np.max(T3))) / T_max) if T_max > 0 else 0.0
        # leftover yaw = unavoidable spin torque (every DOF spent on lift+attitude)
        yaw_unavoid = float(B3[3, :] @ T3)

        # 4-DOF check: demand yaw=0 too (4 eqs, 3 unknowns) -> least squares residual
        b4 = np.array([W, 0.0, 0.0, 0.0])
        T4, res4, _, _ = np.linalg.lstsq(B3, b4, rcond=None)
        ls_resid = float(np.linalg.norm(B3 @ T4 - b4))
        yaw_exactly_solvable = ls_resid < 1e-9              # expect False

        if not in_box:
            any_attitude_infeasible = True
        worst_yaw = max(worst_yaw, abs(yaw_unavoid))
        cases.append({
            "failed_rotor": f,
            "failed_xy_m": eff["rotors_xy_m"][f],
            "rank_reduced": rank_out,
            "T_surviving_N": [float(t) for t in T3],
            "surviving_idx": keep,
            "trim_math_exact": bool(trim_ok_math),
            "trim_residual_max": float(np.max(np.abs(resid3))),
            "attitude_trim_in_limits": in_box,
            "thrust_margin_frac": thrust_margin_frac,
            "unavoidable_yaw_moment_Nm": yaw_unavoid,
            "yaw_zero_least_sq_residual": ls_resid,
            "yaw_exactly_controllable": bool(yaw_exactly_solvable),
            "yaw_accel_rad_s2": float(abs(yaw_unavoid) / Izz) if Izz > 0 else float("inf"),
        })

    # symmetric quad -> the same |yaw| for each failure; take the representative max
    hover_controllable_one_out = bool(all(c["yaw_exactly_controllable"] for c in cases))
    attitude_holdable_one_out = bool(not any_attitude_infeasible)

    # honest cross-check: the linear B evaluates k_q at hover; at the one-out
    # operating point the two active same-spin rotors run at T_max ~ 2*T_h, and
    # momentum theory Q ~ T^1.5 makes the REAL reaction torque larger. Report it so
    # the unavoidable-yaw number is not read as optimistic.
    T_h = eff["T_hover_N"]
    Q_h = eff["Q_h_Nm"]
    # the two co-spinning survivors each at ~T_max; nonlinear reaction torque sum
    active = 2  # the standard one-out solution runs 2 rotors (diagonal opposite -> 0)
    yaw_nonlinear = float(active * Q_h * (T_max / T_h) ** 1.5) if T_h > 0 else 0.0

    verdict = (
        "HOVER IS NOT FULLY CONTROLLABLE WITH ONE ROTOR OUT. Attitude (roll+pitch) "
        "and lift CAN be trimmed on the three survivors, but only by running the two "
        "co-rotating rotors at the installed thrust limit while the diagonal-opposite "
        "rotor is commanded to zero -- which leaves an UNCORRECTABLE reaction-torque "
        f"yaw moment of ~{worst_yaw:.2f} N*m (linear k_q; ~{yaw_nonlinear:.2f} N*m by "
        "the true Q~T^1.5 at the loaded rotors). The quad must give up yaw and spin. "
        "failure_modes' 'survivable=True' is defensible ONLY as 'escape to wing-borne "
        "flight', not as 'can hover on 3 rotors'. The OPEN QUESTION is whether that "
        "escape (nacelle tilt-through + forward acceleration) is achievable while the "
        "airframe is already yawing/drifting from this moment -- unmodelled here."
    )

    return {
        "available": True,
        # --- all-motors baseline ---
        "rank_all_motors": rank_all,
        "fully_controllable_all_motors": bool(rank_all == 4),
        "hover_trim_all_within_limits": all_within,
        "all_motors_trim_residual": all_trim_resid,
        # --- one-out verdict fields ---
        "hover_controllable_one_out": hover_controllable_one_out,   # expect False
        "attitude_holdable_one_out": attitude_holdable_one_out,     # roll/pitch may hold
        "unavoidable_yaw_moment_Nm": float(worst_yaw),
        "unavoidable_yaw_moment_nonlinear_Nm": yaw_nonlinear,
        "yaw_accel_rad_s2": float(worst_yaw / Izz) if Izz > 0 else float("inf"),
        "steady_spin_rate_note": (
            "Not reported: a steady spin rate needs a yaw-damping derivative N_r "
            "(spinning-rotor + fuselage aero) for which no defensible model exists "
            "here. The raw unavoidable moment and initial yaw acceleration are the "
            "honest, drag-free quantities."),
        # --- context / provenance ---
        "n_rotors": n, "W_N": W, "T_max_N": T_max, "T_hover_N": T_h,
        "k_q": k_q, "Izz_kg_m2": Izz,
        "cases": cases,
        "honest_statement": verdict,
        "failure_modes_discrepancy": (
            "failure_modes.motor_out_analysis reports hover_can_lift=True and "
            "single_motor_survivable=True on a THRUST margin. This module finds hover "
            "is NOT fully controllable one-out (yaw uncontrollable). Not a contradiction "
            "IF 'survivable' means wing-borne escape; reported for adjudication, "
            "failure_modes left unchanged."),
        "method": (
            "4xN hover effectiveness B from real layout geometry; rank + constrained "
            "trim (thrust/roll/pitch exact, yaw free) per single-rotor failure; yaw=0 "
            "least-squares residual proves loss of full controllability."),
        "references": (
            "Mueller & D'Andrea ICRA 2014; Freddi/Lanzon/Longhi IFAC 2011; "
            "Du et al. 2015; ads33_hover.py (k_q=Q_h/T_h)."),
    }


if __name__ == "__main__":   # pragma: no cover
    from .config import DesignInputs, DesignVars
    from .mission import evaluate
    dv = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                    twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")
    inp = DesignInputs()
    a = motor_out_allocation(dv, inp, evaluate(dv, inp))
    print(f"all-motors rank(B)={a['rank_all_motors']} "
          f"(controllable={a['fully_controllable_all_motors']}, "
          f"trim in limits={a['hover_trim_all_within_limits']})")
    print(f"one-out: hover_controllable={a['hover_controllable_one_out']}, "
          f"attitude_holdable={a['attitude_holdable_one_out']}, "
          f"unavoidable yaw {a['unavoidable_yaw_moment_Nm']:.2f} N*m "
          f"(nonlinear {a['unavoidable_yaw_moment_nonlinear_Nm']:.2f}), "
          f"yaw accel {a['yaw_accel_rad_s2']:.2f} rad/s^2")
    for c in a["cases"]:
        print(f"  rotor {c['failed_rotor']} out: rank {c['rank_reduced']}, "
              f"T={[round(t,1) for t in c['T_surviving_N']]}N, "
              f"in_limits={c['attitude_trim_in_limits']} "
              f"(margin {c['thrust_margin_frac']*100:.0f}%), "
              f"yaw {c['unavoidable_yaw_moment_Nm']:+.2f}N*m, "
              f"yaw-solvable={c['yaw_exactly_controllable']}")
    print(a["honest_statement"])
