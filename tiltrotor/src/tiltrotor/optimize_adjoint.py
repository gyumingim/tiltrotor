"""Adjoint (gradient-based) wing-shape refinement.

The main optimizer (optimize.py) is gradient-FREE (differential evolution): it
treats each mission evaluation as a black box. That is the right call when the
evaluation is cheap (our VLM) but it needs many evaluations. This module shows
the ADJOINT technique — the same idea that makes CFD shape optimization
tractable — on the cheap aero model: AeroSandbox is built on CasADi, so
`asb.Opti` gets EXACT gradients by automatic differentiation (reverse-mode =
adjoint) and converges in a handful of iterations instead of thousands.

It refines the wing planform (aspect ratio, taper) for minimum cruise drag,
including the real trade-off that gives an interior optimum:
  higher AR  -> lower induced drag  BUT heavier wing -> more weight -> more lift
  -> more induced drag, and more skin friction (smaller chord -> higher Cf).
Taper drives the span-efficiency toward elliptic loading (optimum ~0.35-0.45).

This is a fast, exact-gradient AERODYNAMIC refinement / cross-check of the
mission optimizer, not a replacement for it (it holds the mission and the
non-wing mass fixed). CFD-level adjoint is the same math on SU2/OpenFOAM.
"""
from __future__ import annotations

import aerosandbox as asb
import aerosandbox.numpy as np

from .config import DesignInputs, DesignVars
from .mission import Result


def adjoint_wing_optimize(dv: DesignVars, inp: DesignInputs, res: Result) -> dict:
    """Min-cruise-drag wing planform (AR, taper) by exact-gradient (adjoint) opt.

    Fixes the wing AREA, the mission, and the non-wing mass; varies AR and taper.
    Returns the optimal planform, the drag at baseline vs optimum, and iteration
    count (adjoint converges in a few steps)."""
    from . import weights
    m = inp.mission
    S = dv.wing_area_m2
    atmo = asb.Atmosphere(altitude=m.altitude_m)
    rho, mu = atmo.density(), atmo.dynamic_viscosity()
    V = m.cruise_speed_ms
    q = 0.5 * rho * V * V

    # Calibrate the wing-weight model to the baseline so the AR trade-off is real:
    # W_wing(AR) = W_wing0 * (AR/AR0)^0.6 (bending-driven growth), rest of the mass fixed.
    AR0 = dv.aspect_ratio
    w_wing0 = weights.wing_mass_kg(dv, inp.material, inp.n_wings) * inp.structure_calibration
    w_fixed = max(res.mtow_kg - w_wing0, 0.1)          # everything except the wing

    def drag_of(AR, taper):
        b = (AR * S) ** 0.5
        cbar = S / b
        w_wing = w_wing0 * (AR / AR0) ** 0.6
        W = w_fixed + w_wing
        CL = W * 9.81 / (q * S)
        # span efficiency: taper toward elliptic (min at ~0.35), mild AR penalty
        e = 1.0 / (1.0 + 0.018 + 0.020 * (taper - 0.35) ** 2 + 0.0007 * AR)
        CDi = CL ** 2 / (np.pi * AR * e)
        Re = rho * V * cbar / mu
        Cf = 0.074 / Re ** 0.2                          # turbulent flat plate
        CD0 = 2 * Cf * 1.25                             # wetted-area form factor
        return q * S * (CD0 + CDi), CL, w_wing

    opti = asb.Opti()
    AR = opti.variable(init_guess=AR0, lower_bound=inp.bounds.aspect_ratio[0],
                       upper_bound=inp.bounds.aspect_ratio[1])
    taper = opti.variable(init_guess=dv.taper, lower_bound=0.25, upper_bound=1.0)
    D, _, _ = drag_of(AR, taper)
    opti.minimize(D)
    sol = opti.solve(verbose=False)

    AR_opt, taper_opt = float(sol.value(AR)), float(sol.value(taper))
    D0, CL0, _ = drag_of(AR0, dv.taper)
    D1, CL1, wopt = drag_of(AR_opt, taper_opt)
    D0, D1 = float(D0), float(D1)
    return {
        "AR_opt": AR_opt, "taper_opt": taper_opt,
        "AR_baseline": AR0, "taper_baseline": dv.taper,
        "drag_baseline_N": D0, "drag_opt_N": D1,
        "drag_reduction_pct": 100.0 * (D0 - D1) / D0 if D0 > 0 else 0.0,
        "iterations": int(sol.stats().get("iter_count", 0)),
        "method": "adjoint (CasADi reverse-mode autodiff, exact gradients)",
    }
