"""Aeroelastic clearance — divergence, control reversal, natural modes, flutter.

A military flight envelope MUST be cleared of static aeroelastic instability
(torsional divergence, aileron reversal) and dynamic instability (flutter). None
of these were in the tool. All are computed here from the SAME verified composite
wing stiffnesses (EI, GJ from structures.py) — single source, no re-derivation.

Methods (all analytical, no CFD):
- Torsional divergence (uniform cantilever, Bisplinghoff/Hodges):
    q_div = (pi/2)^2 * GJ / (c * a_sec * e * L^2),  V_div = sqrt(2 q_div/rho)
  where e = distance from aero centre (0.25c) to elastic axis (0.40c).
- Natural frequencies (cantilever): bending w_h = 1.875^2 sqrt(EI/(m' L^4)),
  torsion w_a = (pi/2L) sqrt(GJ/I_theta').
- Flutter: 2-DOF typical-section (plunge/pitch) with quasi-steady Theodorsen aero
  (C(k)=1), solved by the p-method — scan speed, flag when a mode's damping goes
  positive. Sign-verified: CG ahead of the elastic axis (x_alpha<0) raises the
  flutter speed, CG aft lowers it. A conceptual estimate (quasi-steady, typical
  section); a detailed p-k / full-span analysis is the next fidelity step.

CAVEAT: the flutter speed is very sensitive to the wing CG-vs-elastic-axis offset
(x_alpha), which is ESTIMATED here (X_CG_SECTION). The design rule this surfaces:
keep the wing mass centroid FORWARD of the elastic axis (the forward carbon spar
helps) — mass balancing is the primary flutter defence.

Flutter/divergence must clear 1.15*V_dive (FAR 23.629); V_dive ~ 1.4*V_cruise.
Aileron reversal is not yet modelled (needs flap-specific control derivatives).
"""
from __future__ import annotations

import math

import numpy as np

A_SECTION = 2 * math.pi        # 2-D lift-curve slope (per rad), thin-airfoil
X_AC = 0.25                    # aerodynamic centre (fraction chord)
X_EA = 0.40                    # elastic axis (fraction chord) — matches structures.py
X_CG_SECTION = 0.43            # section mass centroid (shell + fwd carbon spar), est.
R_ALPHA2 = 0.25                # section pitch radius of gyration^2 (semichords), est.


def _wing_props(dv, inp, res):
    """Section/beam properties shared by every check (single source of EI, GJ)."""
    import aerosandbox as asb
    from .structures import compute_structures
    from .weights import wing_mass_kg

    st = compute_structures(dv, inp, res)
    EI, GJ = st.bending_EI_Nm2, st.torsional_GJ_Nm2
    c = dv.mean_chord_m
    L = dv.span_m / 2                                   # semi-span
    rho = float(asb.Atmosphere(altitude=inp.mission.altitude_m).density())
    m_wing = wing_mass_kg(dv, inp.material, inp.n_wings)   # structural wing mass (kg)
    m_line = m_wing / dv.span_m                         # mass per unit span (kg/m)
    b = c / 2                                           # semichord
    I_theta = m_line * b * b * R_ALPHA2                 # pitch inertia per span (kg*m)
    return {"EI": EI, "GJ": GJ, "c": c, "L": L, "rho": rho, "b": b,
            "m_line": m_line, "I_theta": I_theta}


def divergence_speed(dv, inp, res) -> dict:
    p = _wing_props(dv, inp, res)
    e = (X_EA - X_AC) * p["c"]                          # AC-to-EA arm (m)
    q_div = (math.pi / 2) ** 2 * p["GJ"] / (p["c"] * A_SECTION * e * p["L"] ** 2)
    v_div = math.sqrt(2 * q_div / p["rho"]) if q_div > 0 else float("inf")
    return {"q_divergence_Pa": q_div, "V_divergence_ms": v_div, "e_m": e}


def natural_frequencies(dv, inp, res) -> dict:
    p = _wing_props(dv, inp, res)
    w_h = 1.875 ** 2 * math.sqrt(p["EI"] / (p["m_line"] * p["L"] ** 4))
    w_a = (math.pi / (2 * p["L"])) * math.sqrt(p["GJ"] / p["I_theta"])
    return {"omega_bending_rad_s": w_h, "omega_torsion_rad_s": w_a,
            "f_bending_Hz": w_h / (2 * math.pi), "f_torsion_Hz": w_a / (2 * math.pi),
            "freq_ratio": w_h / w_a}


def _flutter_state_matrix(V, p, a, x_alpha):
    """4x4 state matrix of the 2-DOF typical section (quasi-steady aero, C=1).
    States [h, alpha, h', alpha']; h positive down, alpha nose-up."""
    rho, b = p["rho"], p["b"]
    m, I_a = p["m_line"], p["I_theta"]
    S_a = m * x_alpha * b                               # static unbalance
    Kh = m * p["_wh"] ** 2
    Ka = I_a * p["_wa"] ** 2
    pr = math.pi * rho
    # aero lift L (up+) = a1 h'' + a2 a'' + a3 h' + a4 a' + a5 a
    a1 = pr * b ** 2
    a2 = -pr * b ** 3 * a
    a3 = 2 * pr * V * b
    a4 = pr * V * b ** 2 + 2 * pr * V * b ** 2 * (0.5 - a)
    a5 = 2 * pr * V ** 2 * b
    # aero moment about EA M (nose-up+) = c1 h'' + c2 a'' + c3 h' + c4 a' + c5 a
    c1 = pr * b ** 3 * a
    c2 = -pr * b ** 4 * (1.0 / 8 + a * a)
    c3 = 2 * pr * V * b ** 2 * (a + 0.5)
    c4 = -pr * V * b ** 3 * (0.5 - a) + 2 * pr * V * b ** 3 * (a + 0.5) * (0.5 - a)
    c5 = 2 * pr * V ** 2 * b ** 2 * (a + 0.5)
    M = np.array([[m + a1, S_a + a2], [S_a - c1, I_a - c2]])
    C = np.array([[a3, a4], [-c3, -c4]])
    K = np.array([[Kh, a5], [0.0, Ka - c5]])
    Minv = np.linalg.inv(M)
    A = np.zeros((4, 4))
    A[:2, 2:] = np.eye(2)
    A[2:, :2] = -Minv @ K
    A[2:, 2:] = -Minv @ C
    return A


def flutter_speed(dv, inp, res, v_max: float = 250.0, dv_step: float = 1.0) -> dict:
    p = _wing_props(dv, inp, res)
    nf = natural_frequencies(dv, inp, res)
    p["_wh"] = nf["omega_bending_rad_s"]
    p["_wa"] = nf["omega_torsion_rad_s"]
    a = (X_EA - 0.5) * 2                                # EA in semichords from midchord
    x_alpha = (X_CG_SECTION - X_EA) * p["c"] / p["b"]   # CG-EA offset in semichords
    v_flutter, f_flutter = float("inf"), 0.0
    prev_stable = True
    for V in np.arange(1.0, v_max, dv_step):
        eig = np.linalg.eigvals(_flutter_state_matrix(V, p, a, x_alpha))
        osc = eig[np.abs(eig.imag) > 1e-6]              # oscillatory modes only
        if osc.size and osc.real.max() > 1e-4:         # a mode's damping went positive
            v_flutter = float(V)
            f_flutter = float(np.abs(osc[osc.real.argmax()].imag)) / (2 * math.pi)
            break
    return {"V_flutter_ms": v_flutter, "f_flutter_Hz": f_flutter,
            "x_alpha_semichords": x_alpha}


def is_aeroelastically_clear(dv, inp, res, v_req: float) -> dict:
    """CHEAP constraint form for the optimizer inner loop: closed-form divergence +
    flutter STABILITY at the single speed v_req (one 4x4 eigenvalue, not the full
    speed scan). Enough to know whether both instabilities are above v_req."""
    p = _wing_props(dv, inp, res)
    e = (X_EA - X_AC) * p["c"]
    q_div = (math.pi / 2) ** 2 * p["GJ"] / (p["c"] * A_SECTION * e * p["L"] ** 2) if e > 0 else 0.0
    v_div = math.sqrt(2 * q_div / p["rho"]) if q_div > 0 else float("inf")
    p["_wh"] = 1.875 ** 2 * math.sqrt(p["EI"] / (p["m_line"] * p["L"] ** 4))
    p["_wa"] = (math.pi / (2 * p["L"])) * math.sqrt(p["GJ"] / p["I_theta"])
    a = (X_EA - 0.5) * 2
    x_alpha = (X_CG_SECTION - X_EA) * p["c"] / p["b"]
    eig = np.linalg.eigvals(_flutter_state_matrix(v_req, p, a, x_alpha))
    flutter_stable = bool(eig.real.max() < 1e-4)          # stable at the clearance speed
    return {"v_divergence_ms": v_div, "divergence_ok": v_div >= v_req,
            "flutter_ok": flutter_stable, "clear": (v_div >= v_req) and flutter_stable}


def aeroelastic_summary(dv, inp, res, dive_factor: float | None = None,
                        flutter_margin: float | None = None) -> dict:
    """All aeroelastic limits + margins vs the required clearance speed.
    Required: divergence & flutter > flutter_margin * V_dive, V_dive = dive_factor*V_cruise."""
    from .config import DIVE_FACTOR, FLUTTER_MARGIN
    dive_factor = DIVE_FACTOR if dive_factor is None else float(dive_factor)
    flutter_margin = FLUTTER_MARGIN if flutter_margin is None else float(flutter_margin)
    v_cruise = inp.mission.cruise_speed_ms
    v_dive = dive_factor * v_cruise
    v_req = flutter_margin * v_dive                     # must clear this (FAR 23.629)
    dv_ = divergence_speed(dv, inp, res)
    nf = natural_frequencies(dv, inp, res)
    fl = flutter_speed(dv, inp, res)
    v_div, v_fl = dv_["V_divergence_ms"], fl["V_flutter_ms"]
    return {
        "V_cruise_ms": v_cruise, "V_dive_ms": v_dive, "V_required_ms": v_req,
        "divergence": dv_, "frequencies": nf, "flutter": fl,
        "divergence_margin": v_div / v_req if v_req > 0 else float("inf"),
        "flutter_margin": v_fl / v_req if v_req > 0 else float("inf"),
        "divergence_ok": v_div >= v_req,
        "flutter_ok": v_fl >= v_req,
        "clear": v_div >= v_req and v_fl >= v_req,
    }
