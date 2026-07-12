"""Longitudinal stability-augmentation system (SAS) / pitch autopilot design.

`handling_qualities.py` grades the BARE airframe's short-period mode against
MIL-STD-1797A and — for this design — finds it **Level 3**: the damping is fine
but the short-period frequency is far too high, so the Control Anticipation
Parameter CAP = omega_sp^2 / (n/alpha) sits well above the 3.6 Level-1 ceiling
(an "over-abrupt" nose response). A pilot feels the aircraft as twitchy/jerky.

This module CLOSES THE LOOP: it designs a pitch-rate + pitch-attitude feedback
SAS on a reduced short-period model and demonstrates that the AUGMENTED aircraft
lands inside MIL-STD-1797A Level 1. It REUSES the grading logic and boundary
numbers from `handling_qualities` (it does not re-define them) so the before/after
verdicts are apples-to-apples.

Model — canonical 2nd-order pitch plant, states x = [theta, q] (pitch attitude,
pitch rate). This is the standard "spring-mass-damper" short-period reduction
(Nelson, "Flight Stability and Automatic Control", ch. 6; McRuer, Ashkenas &
Graham, "Aircraft Dynamics and Automatic Control"):

    theta_dot = q
    q_dot     = M_theta * theta + M_q * q + M_de * delta_e

whose characteristic equation s^2 - M_q s - M_theta = 0 gives, by construction,
the EXACT bare-airframe short-period:  omega_sp^2 = -M_theta,  2 zeta_sp omega_sp
= -M_q. In this reduced model theta and alpha differ only by the (slowly-varying)
flight-path angle, so on the short-period timescale attitude feedback acts as the
angle-of-attack / static-stiffness feedback. Feeding back

    delta_e = Ktheta*(theta_cmd - theta) - Kq*q

makes Kq add pitch DAMPING and Ktheta add pitch STIFFNESS (frequency) directly:
    omega_cl^2      = omega_sp^2 + M_de*Ktheta
    2 zeta_cl omega_cl = 2 zeta_sp omega_sp + M_de*Kq   (A_cl[1,1] = M_q - M_de*Kq, M_q<0)

Design method — pole placement (`scipy.signal.place_poles`, the Kautsky-Nichols
algorithm) onto a Level-1 target pole pair; an LQR alternative
(`scipy.linalg.solve_continuous_are`) is provided for cross-checking. n/alpha is
an airframe property (wing lift per g) unchanged by a pure elevator-moment SAS,
so the closed-loop CAP uses the SAME n/alpha as the bare grade.

DESIGN TARGET (explicit): zeta_target = 0.70 (solidly inside the Level-1 damping
band 0.30-2.0, ~5% overshoot, crisp but not oscillatory) and CAP_target = 1.0
1/(g*s^2) (mid Level-1 band 0.085-3.6, a recommended Category-B value), which
sets omega_target = sqrt(CAP_target * n/alpha).

Honest scope: linear, single-flight-condition SAS design on a reduced 2-state
short-period model. It is NOT gain-scheduled across the flight envelope and
models NO actuator/sensor lag, rate/position limits, or structural-mode coupling
— those need the full nonlinear EOM and a real actuator model. This is the
conceptual "can a simple SAS recover Level 1?" screen, matching the fidelity of
`flightdynamics.flight_modes` and `handling_qualities`.

References:
  MIL-STD-1797A, "Flying Qualities of Piloted Aircraft" (1990), 4.2.1.2 (CAP).
  Nelson, "Flight Stability and Automatic Control", 2nd ed., ch. 6.
  Kautsky, Nichols & Van Dooren (1985), robust pole assignment (scipy.place_poles).
  Bryson & Ho, "Applied Optimal Control" (LQR / algebraic Riccati equation).
"""
from __future__ import annotations

import math

import numpy as np

from .config import DesignInputs, DesignVars
from .mission import Result

G = 9.81

# --- Level-1 design target (see module docstring) --------------------------
# Kept inside the reused MIL-STD-1797A Level-1 bands (handling_qualities.CAP_L1,
# ZSP_L1); we do NOT hard-code the boundary numbers here — we target their interior.
ZETA_TARGET = 0.70          # dimensionless short-period damping ratio
CAP_TARGET = 1.0            # 1/(g*s^2); mid Level-1, recommended Cat-B value


def _omega_zeta(eigs: np.ndarray) -> tuple[float, float]:
    """Natural frequency and damping ratio of a 2nd-order eigenvalue pair."""
    lam = complex(eigs[0])
    wn = abs(lam)
    zeta = (-lam.real / wn) if wn > 1e-12 else 0.0
    return float(wn), float(zeta)


def _lqr_gain(A: np.ndarray, B: np.ndarray, Q: np.ndarray, R: np.ndarray) -> np.ndarray:
    """LQR feedback gain K (u = -K x) via the continuous algebraic Riccati eqn.
    Provided as an alternative to pole placement (Bryson & Ho)."""
    from scipy.linalg import solve_continuous_are
    P = solve_continuous_are(A, B, Q, R)
    return np.linalg.inv(R) @ B.T @ P


def _step_metrics(A_cl: np.ndarray, B_cmd: np.ndarray, wn: float, zeta: float) -> dict:
    """Closed-loop attitude step response: 2% settling time and % overshoot.

    Steps the DESIGNED closed loop (states [theta, q]) with a pitch-attitude
    command and normalizes by the steady-state value, so the metrics reflect the
    real transient shape (overshoot/settling) regardless of DC gain or sign."""
    from scipy.signal import StateSpace, step

    C = np.array([[1.0, 0.0]])          # output = pitch attitude theta
    D = np.array([[0.0]])
    sys = StateSpace(A_cl, B_cmd, C, D)
    # Horizon a few settling-time constants long so the response is fully settled.
    tau = 1.0 / max(zeta * wn, 1e-3)
    t = np.linspace(0.0, 12.0 * tau, 4000)
    t, y = step(sys, T=t)
    final = float(y[-1])
    if abs(final) < 1e-12:
        return {"settling_time_s": float("inf"), "overshoot_pct": float("inf"),
                "steady_state": final}
    yn = y / final                       # normalize -> unit step regardless of sign
    overshoot = max(0.0, (float(np.max(yn)) - 1.0)) * 100.0
    outside = np.where(np.abs(yn - 1.0) > 0.02)[0]     # 2% settling band
    settle = float(t[outside[-1]]) if outside.size else 0.0
    return {"settling_time_s": settle, "overshoot_pct": float(overshoot),
            "steady_state": final}


def design_pitch_sas(dv: DesignVars, inp: DesignInputs, res: Result,
                     method: str = "place") -> dict:
    """Design a longitudinal (pitch) SAS and prove it recovers MIL-STD-1797A Level 1.

    Builds a reduced 2-state short-period model from the bare-airframe omega_sp,
    zeta_sp (via `flightdynamics.flight_modes`), designs pitch-rate + attitude
    feedback (pole placement, or LQR if method='lqr') onto a Level-1 target, then
    re-grades the closed loop with the SAME `handling_qualities` level logic.

    Returns a dict with bare {omega,zeta,CAP,level}, augmented {omega,zeta,CAP,level},
    the gains {Kq, Ktheta}, step-response metrics, and an `improved` bool. Returns
    {"available": False, ...} if the stability modes can't be computed (no AVL).
    """
    from scipy.signal import place_poles

    from . import flightdynamics as fd, handling_qualities as hq, verify

    modes = fd.flight_modes(dv, inp, res)
    if not modes.get("available"):
        return {"available": False,
                "reason": "flight_modes unavailable (AVL/XFOIL binary missing); "
                          "SAS design needs the bare-airframe short-period mode."}

    # --- BARE grade: reuse handling_qualities (CAP + level classifiers) ------
    bare_hq = hq.handling_qualities(dv, inp, res)
    sp = bare_hq["short_period"]
    w_bare = float(sp["omega_rad_s"])
    z_bare = float(sp["zeta"])
    cap_bare = float(bare_hq["CAP"])
    n_alpha = float(bare_hq["n_per_alpha"])         # g's per rad; airframe property
    level_bare = int(sp["level"])

    # --- Reduced short-period plant, states [theta, q] ----------------------
    # Reconstructed so its eigenvalues ARE the reported bare omega_sp, zeta_sp:
    #   char: s^2 - Mq s - Mtheta = 0  ->  Mtheta = -omega^2,  Mq = -2 zeta omega
    M_theta = -w_bare * w_bare
    M_q = -2.0 * z_bare * w_bare

    # Elevator pitch-moment effectiveness M_de = q_bar S c Cm_de / Iyy [1/s^2 per rad].
    # Cm_de from real AVL (finite-difference elevator deflection), per degree -> per rad.
    Iyy = float(modes["inertia"]["Iyy"])
    from . import aero
    rho = aero._atmosphere(inp.mission.altitude_m).density()
    V = inp.mission.cruise_speed_ms
    q_bar = 0.5 * rho * V * V
    S, c = dv.wing_area_m2, dv.mean_chord_m
    ce = verify.control_effectiveness(dv, inp, res)
    cm_de_per_rad = float(ce.get("Cm_de", 0.0)) * 180.0 / math.pi if ce.get("available") else 0.0
    M_de = q_bar * S * c * cm_de_per_rad / Iyy
    if abs(M_de) < 1e-6:
        # Fallback so the design is still demonstrable if AVL control power is missing:
        # a nominal effectiveness scaled to the plant (does not affect the achievable
        # closed-loop poles, only the reported gain magnitudes).
        M_de = -abs(M_theta) / 2.0

    A = np.array([[0.0, 1.0], [M_theta, M_q]])
    B = np.array([[0.0], [M_de]])

    # --- Level-1 target pole pair -------------------------------------------
    z_t = ZETA_TARGET
    w_t = math.sqrt(CAP_TARGET * n_alpha)           # CAP = omega^2 / (n/alpha)
    # Keep the target strictly inside the reused Level-1 CAP band (defensive).
    w_lo = math.sqrt(hq.CAP_L1[0] * n_alpha) * 1.05
    w_hi = math.sqrt(hq.CAP_L1[1] * n_alpha) * 0.95
    w_t = min(max(w_t, w_lo), w_hi)
    real = -z_t * w_t
    imag = w_t * math.sqrt(max(0.0, 1.0 - z_t * z_t))
    poles = np.array([complex(real, imag), complex(real, -imag)])

    # --- Solve for the feedback gains K = [Ktheta, Kq]  (u = -K x) -----------
    if method == "lqr":
        # Weight theta and q errors so the dominant closed-loop pair ~ target.
        Q = np.diag([w_t * w_t, 1.0])
        R = np.array([[1.0 / (M_de * M_de)]])
        K = _lqr_gain(A, B, Q, R)
    else:
        K = place_poles(A, B, poles).gain_matrix
    K = np.asarray(K, dtype=float).reshape(1, 2)
    K_theta, K_q = float(K[0, 0]), float(K[0, 1])

    # --- CLOSED-LOOP mode + re-grade with the reused level logic -------------
    A_cl = A - B @ K
    w_cl, z_cl = _omega_zeta(np.linalg.eigvals(A_cl))
    cap_cl = (w_cl * w_cl / n_alpha) if n_alpha > 1e-9 else float("inf")
    level_aug = hq._level_short_period(cap_cl, z_cl)     # reuse boundary logic

    # --- Step response of the designed loop (attitude command) --------------
    B_cmd = np.array([[0.0], [M_de * K_theta]])          # theta_cmd drives via Ktheta
    step = _step_metrics(A_cl, B_cmd, w_cl, z_cl)

    improved = bool(
        level_aug <= level_bare and level_aug in (1, 2)
        and (z_cl >= z_bare - 1e-9 or level_aug < level_bare)
    )

    return {
        "available": True,
        "method": "pole_placement" if method != "lqr" else "lqr",
        "bare": {"omega_rad_s": w_bare, "zeta": z_bare, "CAP": cap_bare,
                 "level": level_bare},
        "augmented": {"omega_rad_s": w_cl, "zeta": z_cl, "CAP": cap_cl,
                      "level": int(level_aug)},
        "target": {"zeta": z_t, "CAP": CAP_TARGET, "omega_rad_s": w_t},
        "gains": {"Kq": K_q, "Ktheta": K_theta,
                  "units": "Kq: rad elevator per rad/s pitch rate; "
                           "Ktheta: rad elevator per rad attitude error"},
        "n_per_alpha": n_alpha,
        "M_de_per_rad": M_de,
        "plant": {"M_theta": M_theta, "M_q": M_q, "Iyy": Iyy},
        "step": step,
        "improved": improved,
        "note": "Linear single-point pitch SAS on a reduced 2-state short-period "
                "model; reuses MIL-STD-1797A grading from handling_qualities. Not "
                "gain-scheduled; no actuator/sensor lag or rate limits modeled.",
    }
