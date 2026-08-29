"""1-D finite-element cross-check of the analytical beam (structures.py).

structures.py sizes the wing with a single root-EI and closed-form elliptical-load
formulas. This module runs a real Euler-Bernoulli cantilever FEM: N two-node
Hermitian-cubic elements, bending stiffness EI that VARIES along the span as the
chord tapers (the closed form can't capture that), a consistent elliptical
distributed load, and a direct stiffness solve.

Two things it verifies:
  * root bending moment — the cantilever is statically determinate, so M_root must
    equal L_half * y_centroid regardless of stiffness. FEM matching the analytical
    here confirms the LOAD path (the 0.424 elliptical-centroid factor) is right.
  * tip deflection — here the tapered EI matters: the outboard wing is thinner and
    softer, so the FEM deflection is LARGER than the constant-EI closed form. That
    is the honest higher-fidelity correction the analytical model misses.

Same composite section (PLA shell + carbon spar) and SF rule as structures.py, so
the safety factor is directly comparable.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .config import CARBON_SPAR_DIAMETER_MM, DesignInputs, DesignVars
from .geometry import _trapezoid_chords
from .mission import Result
from .structures import (CARBON_E_GPA, CARBON_STRENGTH_MPA, FDM_STRENGTH_KNOCKDOWN,
                         G, STRUCT_BOX_CHORD_FRAC, _max_thickness, compute_structures)


@dataclass
class FEMResult:
    load_factor: float
    root_bending_moment_Nm: float
    tip_deflection_mm: float
    safety_factor: float
    n_elements: int
    analytical_moment_Nm: float
    analytical_tip_mm: float
    analytical_sf: float
    moment_ratio: float      # FEM / analytical root moment (should be ~1: statics check)
    tip_ratio: float         # FEM / analytical tip deflection (>1: taper is softer)


def solve_cantilever_beam(EI_at, q_at, length: float, n_elem: int):
    """Core Hermitian-cubic cantilever solver: (EI(y), q(y), L, n) -> (dof vector, Le).

    Extracted so the SAME assembly/solve path serves both the wing cross-check
    (fem_beam) and the MMS code-verification suite (tests/test_mms_beam.py) — the
    verification then exercises the production code, not a copy. EI and q are
    sampled at element midpoints (element-wise constant), consistent nodal loads;
    dof layout [w0, th0, w1, th1, ...], node 0 clamped."""
    n_node = n_elem + 1
    ndof = 2 * n_node
    Le = length / n_elem
    K = np.zeros((ndof, ndof))
    F = np.zeros(ndof)
    for e in range(n_elem):
        ymid = e * Le + Le / 2
        EI = EI_at(ymid)
        L = Le
        ke = EI / L ** 3 * np.array([
            [12,     6 * L,    -12,     6 * L],
            [6 * L,  4 * L * L, -6 * L, 2 * L * L],
            [-12,   -6 * L,     12,    -6 * L],
            [6 * L,  2 * L * L, -6 * L, 4 * L * L],
        ])
        q = q_at(ymid)
        fe = np.array([q * L / 2, q * L * L / 12, q * L / 2, -q * L * L / 12])
        idx = [2 * e, 2 * e + 1, 2 * e + 2, 2 * e + 3]
        K[np.ix_(idx, idx)] += ke
        F[idx] += fe
    free = list(range(2, ndof))                       # cantilever: node 0 w=theta=0
    d = np.zeros(ndof)
    d[free] = np.linalg.solve(K[np.ix_(free, free)], F[free])
    return d, Le


def fem_beam(dv: DesignVars, inp: DesignInputs, res: Result,
             load_factor: float | None = None, n_elem: int = 24) -> FEMResult:
    from .loadcases import MANOEUVRE_LIMIT_N
    load_factor = MANOEUVRE_LIMIT_N if load_factor is None else float(load_factor)
    mat = inp.material
    half = dv.span_m / 2
    # ONE PANEL, not the whole planform: a tandem splits its area between two full-span
    # wings, each carrying half the lift (see geometry.panel_chords).
    from .geometry import panel_chords, panel_half_lift_N
    _n_panels = max(1, int(getattr(inp, "n_wings", 1) or 1))
    c_root = panel_chords(dv, _n_panels)[0]
    tc = _max_thickness(dv.airfoil)
    E = mat.youngs_modulus_GPa * 1e9
    Ec = CARBON_E_GPA * 1e9
    t_w = mat.n_walls * mat.line_width_mm / 1000.0
    d_spar = CARBON_SPAR_DIAMETER_MM / 1000.0
    I_spar = math.pi * d_spar ** 4 / 64
    L_half = panel_half_lift_N(res.mtow_kg, load_factor, _n_panels, G)

    def chord(y):
        return c_root * (1 - (1 - dv.taper) * (y / half))

    def EI_at(y):
        c = chord(y)
        h, w = tc * c, STRUCT_BOX_CHORD_FRAC * c
        I = w * t_w * h ** 2 / 2 + t_w * h ** 3 / 6
        return E * I + Ec * I_spar

    q0 = 4 * L_half / (math.pi * half)               # elliptical peak load / span

    def q_at(y):
        r = min(1.0, y / half)
        return q0 * math.sqrt(max(0.0, 1 - r * r))

    d, Le = solve_cantilever_beam(EI_at, q_at, half, n_elem)
    n_node = n_elem + 1
    tip_defl = d[2 * (n_node - 1)]                     # w at tip node (m)

    # root bending moment = EI * curvature at the fixed end (element 0, xi=0)
    EI_root = EI_at(Le / 2)
    w1, th1, w2, th2 = d[0], d[1], d[2], d[3]
    curv0 = (-6 / Le ** 2) * w1 + (-4 / Le) * th1 + (6 / Le ** 2) * w2 + (-2 / Le) * th2
    M_root = EI_root * abs(curv0)

    # stress via the SAME composite sharing as structures.py, using the FEM moment
    h_root = tc * c_root
    I_root = STRUCT_BOX_CHORD_FRAC * c_root * t_w * h_root ** 2 / 2 + t_w * h_root ** 3 / 6
    EIc_root = E * I_root + Ec * I_spar
    sigma = M_root * E * (h_root / 2) / EIc_root
    sigma_c = M_root * Ec * (d_spar / 2) / EIc_root
    eps = 1.0
    sf = min((mat.yield_strength_MPa * 1e6 * FDM_STRENGTH_KNOCKDOWN) / max(sigma, eps),
             (CARBON_STRENGTH_MPA * 1e6) / max(sigma_c, eps))

    ana = compute_structures(dv, inp, res, load_factor)
    ana_M = L_half * (4 / (3 * math.pi)) * half        # analytical root moment
    return FEMResult(
        load_factor=load_factor,
        root_bending_moment_Nm=M_root,
        tip_deflection_mm=tip_defl * 1000,
        safety_factor=sf,
        n_elements=n_elem,
        analytical_moment_Nm=ana_M,
        analytical_tip_mm=ana.tip_deflection_mm,
        analytical_sf=ana.safety_factor,
        moment_ratio=M_root / ana_M if ana_M else 1.0,
        tip_ratio=(tip_defl * 1000) / ana.tip_deflection_mm if ana.tip_deflection_mm else 1.0,
    )
