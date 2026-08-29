"""Phase 3+ — ply-level composite check for the carbon spar cap (CLT + Tsai-Wu).

structures.py / fem.py smear the carbon spar into an equivalent-EI beam and report
one extreme-fibre stress. That homogenised number cannot see what actually fails a
laminate: an individual ply going in its OWN material axes (fibre vs matrix vs
shear). This module adds the missing layer-by-layer check.

Method (Classical Laminate Theory, membrane form):
  1. Reuse the tool's root bending moment (same elliptic-load path as structures.py
     / fem.py — NOT reinvented; see M_root below).
  2. Idealise the wing box as two carbon spar CAPS (top + bottom flange) separated
     by the section height. Bending becomes a force couple: F = M_root / arm, and
     each cap carries the axial force F as an in-plane membrane load
     N_x = F / cap_width  [N/m].  (Assumption stated explicitly in the result.)
  3. Build the laminate ABD matrix from a realistic CFRP spar-cap stackup.
  4. Push N_x through CLT -> midplane strain -> per-ply stress in MATERIAL axes.
  5. Score every ply with the Tsai-Wu quadratic index and a max-stress index,
     find the critical ply, and report the margin of safety.

Material data — standard aerospace CFRP (T300/epoxy class UD prepreg), typical
handbook values (Barbero, "Introduction to Composite Materials Design", 3rd ed.,
Table 1.3 / 2.1; also Daniel & Ishai, "Engineering Mechanics of Composite
Materials", 2nd ed., Table A.4). Values rounded to the task's requested set.

SCOPE / honesty:
  * CLT MEMBRANE approximation: the cap-couple carries pure axial N_x. Real spar
    caps also see interlaminar shear, the web carries transverse shear, and the
    box carries torsion (see structures.py Bredt shear / GJ) — none modelled here.
  * We route the FULL root moment through the carbon caps (conservative worst
    case). The real wing shares some bending with the printed PLA shell
    (structures.py EI split), so true ply stresses are lower than reported.
  * First-ply-failure only; no progressive damage / knockdown after first ply.
"""
from __future__ import annotations

import math

import numpy as np

from .config import CARBON_SPAR_DIAMETER_MM, DesignInputs, DesignVars
from .geometry import _trapezoid_chords
from .mission import Result
from .structures import ELLIPTIC_CENTROID, G, _max_thickness

# --- CFRP UD ply properties (SI). Source cited in the module docstring. -------
PLY = dict(
    E1=130e9,      # fibre-direction modulus (Pa)
    E2=9e9,        # transverse modulus (Pa)
    G12=5e9,       # in-plane shear modulus (Pa)
    nu12=0.30,     # major Poisson ratio
    Xt=1500e6,     # longitudinal tensile strength (Pa)
    Xc=1200e6,     # longitudinal compressive strength (Pa)
    Yt=50e6,       # transverse tensile strength (Pa)
    Yc=200e6,      # transverse compressive strength (Pa)
    S=70e6,        # in-plane shear strength (Pa)
)
# Realistic unidirectional-dominant spar-cap layup: [0/+45/-45/0]s (8 plies).
# 0-plies carry the spanwise bending; the ±45 pair balances the laminate and adds
# shear/robustness. "s" = symmetric about the midplane (=> B ~ 0).
STACKUP_DEG = (0.0, 45.0, -45.0, 0.0, 0.0, -45.0, 45.0, 0.0)
PLY_THICKNESS_MM = 0.15   # standard CFRP prepreg cured ply thickness (~0.125-0.2 mm)


def _Q_material(p: dict) -> np.ndarray:
    """Reduced stiffness Q (plane stress, material axes 1-2)."""
    nu21 = p["nu12"] * p["E2"] / p["E1"]
    denom = 1.0 - p["nu12"] * nu21
    Q11 = p["E1"] / denom
    Q22 = p["E2"] / denom
    Q12 = p["nu12"] * p["E2"] / denom
    Q66 = p["G12"]
    return np.array([[Q11, Q12, 0.0],
                     [Q12, Q22, 0.0],
                     [0.0, 0.0, Q66]])


def _Qbar(Q: np.ndarray, theta_deg: float) -> np.ndarray:
    """Transform Q into laminate (x-y) axes for a ply at angle theta."""
    t = math.radians(theta_deg)
    m, n = math.cos(t), math.sin(t)
    Q11, Q12, Q22, Q66 = Q[0, 0], Q[0, 1], Q[1, 1], Q[2, 2]
    m2, n2 = m * m, n * n
    m4, n4 = m2 * m2, n2 * n2
    Qb = np.zeros((3, 3))
    Qb[0, 0] = Q11 * m4 + 2 * (Q12 + 2 * Q66) * m2 * n2 + Q22 * n4
    Qb[1, 1] = Q11 * n4 + 2 * (Q12 + 2 * Q66) * m2 * n2 + Q22 * m4
    Qb[0, 1] = Qb[1, 0] = (Q11 + Q22 - 4 * Q66) * m2 * n2 + Q12 * (m4 + n4)
    Qb[2, 2] = (Q11 + Q22 - 2 * Q12 - 2 * Q66) * m2 * n2 + Q66 * (m4 + n4)
    Qb[0, 2] = Qb[2, 0] = (Q11 - Q12 - 2 * Q66) * m * m2 * n + (Q12 - Q22 + 2 * Q66) * m * n * n2
    Qb[1, 2] = Qb[2, 1] = (Q11 - Q12 - 2 * Q66) * m * n * n2 + (Q12 - Q22 + 2 * Q66) * m * m2 * n
    return Qb


def build_abd(stackup_deg=STACKUP_DEG, ply_thickness_mm: float = PLY_THICKNESS_MM,
              ply: dict = PLY):
    """Assemble the 6x6 ABD laminate stiffness. Returns (ABD, A, B, D, z, Qbars)."""
    t = ply_thickness_mm / 1000.0
    n = len(stackup_deg)
    h = n * t
    z = np.linspace(-h / 2, h / 2, n + 1)          # ply interface z-coordinates
    Q = _Q_material(ply)
    A = np.zeros((3, 3)); B = np.zeros((3, 3)); D = np.zeros((3, 3))
    Qbars = []
    for k, ang in enumerate(stackup_deg):
        Qb = _Qbar(Q, ang)
        Qbars.append(Qb)
        z0, z1 = z[k], z[k + 1]
        A += Qb * (z1 - z0)
        B += Qb * (z1 ** 2 - z0 ** 2) / 2.0
        D += Qb * (z1 ** 3 - z0 ** 3) / 3.0
    ABD = np.block([[A, B], [B, D]])
    return ABD, A, B, D, z, Qbars


def _strain_to_material(eps_xy: np.ndarray, theta_deg: float) -> np.ndarray:
    """Rotate engineering strain [ex, ey, gxy] from laminate to material axes."""
    t = math.radians(theta_deg)
    m, n = math.cos(t), math.sin(t)
    ex, ey, gxy = eps_xy
    e1 = ex * m * m + ey * n * n + gxy * m * n
    e2 = ex * n * n + ey * m * m - gxy * m * n
    g12 = -2 * ex * m * n + 2 * ey * m * n + gxy * (m * m - n * n)
    return np.array([e1, e2, g12])


def _tsai_wu(s1: float, s2: float, t12: float, p: dict):
    """Tsai-Wu criterion. Returns (quadratic_LHS, strength_ratio_R).

    quadratic_LHS: the criterion evaluated at the applied load (fails at >= 1).
      NOTE: with F1,F2 linear terms this LHS CAN be negative when the ply is in
      favourable tension (a very safe state) — that is why the reported per-ply
      "failure index" below is the always-positive 1/R, not this raw LHS.
    R: strength ratio = load multiplier that reaches failure (solves the quadratic
      a*R^2 + b*R - 1 = 0). margin of safety = R - 1; failure index = 1/R.
    """
    F1 = 1.0 / p["Xt"] - 1.0 / p["Xc"]
    F2 = 1.0 / p["Yt"] - 1.0 / p["Yc"]
    F11 = 1.0 / (p["Xt"] * p["Xc"])
    F22 = 1.0 / (p["Yt"] * p["Yc"])
    F66 = 1.0 / p["S"] ** 2
    F12 = -0.5 * math.sqrt(F11 * F22)              # standard interaction estimate
    a = F11 * s1 ** 2 + F22 * s2 ** 2 + F66 * t12 ** 2 + 2 * F12 * s1 * s2
    b = F1 * s1 + F2 * s2
    lhs = a + b                                    # criterion value at applied load
    # strength ratio R solves a R^2 + b R - 1 = 0
    if a <= 0:
        R = float("inf") if b <= 0 else 1.0 / b
    else:
        R = (-b + math.sqrt(b * b + 4 * a)) / (2 * a)
    return float(lhs), float(R)


def _max_stress(s1: float, s2: float, t12: float, p: dict) -> float:
    """Max-stress failure index (>=1 => failed): worst of the three ratios."""
    r1 = s1 / p["Xt"] if s1 >= 0 else -s1 / p["Xc"]
    r2 = s2 / p["Yt"] if s2 >= 0 else -s2 / p["Yc"]
    r6 = abs(t12) / p["S"]
    return float(max(r1, r2, r6))


def compute_composite(dv: DesignVars, inp: DesignInputs, res: Result,
                      load_factor: float | None = None,
                      ply_thickness_mm: float = PLY_THICKNESS_MM,
                      cap_width_mm: float | None = None, ply: dict = PLY) -> dict:
    """Ply-level CLT + Tsai-Wu check of the carbon spar cap at the wing root.

    load_factor defaults to loadcases.MANOEUVRE_LIMIT_N, the same source
    structures.compute_structures uses, so a layup is never sized to a different
    manoeuvre limit than the beam it replaces.
    """
    from .loadcases import MANOEUVRE_LIMIT_N
    load_factor = MANOEUVRE_LIMIT_N if load_factor is None else float(load_factor)
    b = dv.span_m
    half = b / 2
    # ONE PANEL, not the whole planform: a tandem splits its area between two full-span
    # wings, each carrying half the lift (see geometry.panel_chords).
    from .geometry import panel_chords, panel_half_lift_N
    _n_panels = max(1, int(getattr(inp, "n_wings", 1) or 1))
    c_root = panel_chords(dv, _n_panels)[0]
    tc = _max_thickness(dv.airfoil)
    h_box = tc * c_root                             # section height at root (m)

    # --- root bending moment: SAME load path as structures.py lines 85-86 -------
    # (elliptical spanwise lift, resultant at 4/(3*pi)*half). Reused, not reinvented.
    L_half = panel_half_lift_N(res.mtow_kg, load_factor, _n_panels, G)
    M_root = L_half * ELLIPTIC_CENTROID * half      # root bending moment (N*m)

    # --- bending -> spar-cap membrane load N_x ----------------------------------
    # ASSUMPTION: idealise the box as top+bottom carbon caps taking the whole
    # root moment as a couple. Cap width defaults to the tool's carbon spar
    # diameter (config.CARBON_SPAR_DIAMETER_MM) reinterpreted as a cap width;
    # laminate thickness comes from the stackup. Conservative: ignores the PLA
    # shell's share of bending (structures.py EI split).
    stackup = STACKUP_DEG
    t_lam = len(stackup) * ply_thickness_mm / 1000.0
    w_cap = (cap_width_mm if cap_width_mm is not None else CARBON_SPAR_DIAMETER_MM) / 1000.0
    arm = max(h_box - t_lam, 1e-4)                  # cap centroid separation (m)
    F_cap = M_root / arm                            # axial force in each cap (N)
    N_x = F_cap / w_cap                             # in-plane running load (N/m)

    # --- CLT: membrane strain from ABD, then per-ply material-axis stress -------
    # BOTH caps must be checked: the bending couple puts the top cap in COMPRESSION and
    # the bottom in TENSION. CFRP is weaker in fibre compression (Xc<Xt), so the 0-deg
    # plies typically fail first in the COMPRESSION cap — checking only tension is
    # non-conservative (can call a failing laminate safe). Evaluate +N_x and -N_x, keep
    # the worse (highest failure index / lowest strength ratio).
    ABD, A, B, D, z, Qbars = build_abd(stackup, ply_thickness_mm, ply)
    Q = _Q_material(ply)

    def _eval_cap(nx_signed):
        defo = np.linalg.solve(ABD, np.array([nx_signed, 0.0, 0.0, 0.0, 0.0, 0.0]))
        eps0_c, kappa_c = defo[:3], defo[3:]
        rows, ci, cfi, mR = [], -1, -1.0, float("inf")
        for k, ang in enumerate(stackup):
            eps_m = _strain_to_material(eps0_c + 0.5 * (z[k] + z[k + 1]) * kappa_c, ang)
            sig = Q @ eps_m
            s1, s2, t12 = float(sig[0]), float(sig[1]), float(sig[2])
            tw_lhs, R = _tsai_wu(s1, s2, t12, ply)
            fi = 1.0 / R if R > 0 else float("inf")
            rows.append(dict(ply=k, angle_deg=ang, sigma1_MPa=s1 / 1e6, sigma2_MPa=s2 / 1e6,
                             tau12_MPa=t12 / 1e6, tsai_wu_index=fi, tsai_wu_quadratic=tw_lhs,
                             strength_ratio=R, max_stress_index=_max_stress(s1, s2, t12, ply)))
            if fi > cfi:
                cfi, ci = fi, k
            mR = min(mR, R)
        return dict(eps0=eps0_c, plies=rows, crit_i=ci, crit_fi=cfi, min_R=mR)

    tension, compression = _eval_cap(N_x), _eval_cap(-N_x)
    worst = compression if compression["crit_fi"] >= tension["crit_fi"] else tension
    which_cap = "compression" if worst is compression else "tension"
    eps0 = worst["eps0"]
    plies = worst["plies"]
    crit_i, crit_fi, min_R = worst["crit_i"], worst["crit_fi"], worst["min_R"]

    margin_of_safety = min_R - 1.0                  # governed by the critical ply (worst cap)
    ply_safe = bool(crit_fi < 1.0)

    return dict(
        load_factor=load_factor,
        M_root_Nm=float(M_root),
        cap_width_mm=w_cap * 1000.0,
        box_height_mm=h_box * 1000.0,
        couple_arm_mm=arm * 1000.0,
        laminate_thickness_mm=t_lam * 1000.0,
        cap_force_N=float(F_cap),
        N_x_Npm=float(N_x),
        stackup_deg=list(stackup),
        # ABD summary (full matrix + the key membrane/coupling/bending blocks)
        ABD=ABD,
        A_matrix=A, B_matrix=B, D_matrix=D,
        B_norm=float(np.abs(B).max()),              # ~0 confirms symmetric laminate
        Ex_eff_GPa=float(1.0 / (np.linalg.inv(A)[0, 0] * t_lam) / 1e9),  # effective axial modulus
        midplane_strain=eps0.tolist(),
        ply_failure=plies,
        critical_ply=crit_i,
        critical_ply_angle_deg=stackup[crit_i],
        critical_tsai_wu=float(crit_fi),            # Tsai-Wu failure index at the critical ply
        critical_max_stress=float(plies[crit_i]["max_stress_index"]),
        governing_cap=which_cap,                    # 'tension' or 'compression' (which side governs)
        tension_crit_tsai_wu=float(tension["crit_fi"]),
        compression_crit_tsai_wu=float(compression["crit_fi"]),
        margin_of_safety=float(margin_of_safety),
        ply_safe=ply_safe,
    )
