"""Multi-objective optimization of the continuous planform + rotor size.

Approach (minimal complexity, robust): scipy `differential_evolution` — a
gradient-free global optimizer — over the 6 continuous design variables, run
once per candidate airfoil (airfoil is categorical, so it's an outer loop).
The best design across all airfoils wins.

Objective: a weighted sum of three normalized metrics the user prioritizes in
the UI (hover power, cruise power, MTOW). Normalization constants set the
trade-off scale; the user's weights set relative priority. Infeasible designs
(stalled cruise, non-convergent weight loop) get a large penalty so the
optimizer walks away from them.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.optimize import differential_evolution

from .config import Bounds, DesignInputs, DesignVars, validate_inputs
from .mission import Result, evaluate

# Normalization scales (small-UAV nominal). Weights are relative, so these only
# set how a 1% change in each metric trades against the others.
HOVER_P_NOM = 500.0    # W
CRUISE_P_NOM = 150.0   # W
MTOW_NOM = 5.0         # kg
INFEASIBLE_PENALTY = 1e3

# Optimization effort presets -> (popsize, maxiter).
BUDGETS = {"fast": (8, 15), "normal": (12, 30), "thorough": (18, 60)}


@dataclass
class OptResult:
    design: DesignVars
    result: Result
    score: float
    history: list  # per-airfoil best (airfoil, score)


def _bounds_vector(b: Bounds) -> list[tuple[float, float]]:
    return [b.span_m, b.aspect_ratio, b.taper, b.sweep_deg, b.twist_deg, b.rotor_radius_m]


def _vector_to_dv(x, airfoil: str) -> DesignVars:
    return DesignVars(
        span_m=x[0], aspect_ratio=x[1], taper=x[2], sweep_deg=x[3],
        twist_deg=x[4], rotor_radius_m=x[5], airfoil=airfoil,
    )


def _score(dv: DesignVars, res: Result, inp: DesignInputs) -> float:
    if not res.feasible:
        return INFEASIBLE_PENALTY
    w = inp.weights
    total_w = w.hover + w.cruise + w.weight
    obj = (
        w.hover * (res.hover_power_W / HOVER_P_NOM)
        + w.cruise * (res.cruise_power_W / CRUISE_P_NOM)
        + w.weight * (res.mtow_kg / MTOW_NOM)
    ) / total_w
    return obj + _constraint_penalty(dv, inp, res)


MIN_SAFETY_FACTOR = 1.5     # wing must survive the maneuver load with margin


def _constraint_penalty(dv: DesignVars, inp: DesignInputs, res: Result) -> float:
    """Hard-ish penalties so the optimizer avoids unsafe / unbalanced designs."""
    from .structures import compute_structures
    from .layout import compute_layout
    pen = 0.0
    sf = compute_structures(dv, inp, res).safety_factor
    if sf < MIN_SAFETY_FACTOR:
        pen += 5.0 * (MIN_SAFETY_FACTOR - sf)          # structural failure margin
    if inp.enforce_balance and not compute_layout(dv, inp, res).balance_ok:
        pen += 2.0                                     # cannot trim CG with battery
    return pen


def optimize(inp: DesignInputs, budget: str = "normal", seed: int = 0,
             progress=None) -> OptResult:
    """Search every candidate airfoil; return the best design overall.

    `progress`, if given, is called as progress(fraction, message) for the UI.
    """
    problems = validate_inputs(inp)
    if problems:
        raise ValueError("입력 오류: " + " / ".join(problems))
    popsize, maxiter = BUDGETS[budget]
    bounds = _bounds_vector(inp.bounds)
    best: OptResult | None = None
    history = []
    n_af = len(inp.airfoils)

    for i, airfoil in enumerate(inp.airfoils):
        def objective(x):
            dv = _vector_to_dv(x, airfoil)
            return _score(dv, evaluate(dv, inp), inp)

        out = differential_evolution(
            objective, bounds, popsize=popsize, maxiter=maxiter,
            seed=seed, tol=1e-3, mutation=(0.5, 1.0), recombination=0.7,
            polish=True, init="sobol",
        )
        dv = _vector_to_dv(out.x, airfoil)
        res = evaluate(dv, inp)
        history.append((airfoil, out.fun))
        if best is None or out.fun < best.score:
            best = OptResult(design=dv, result=res, score=out.fun, history=history)
        if progress:
            progress((i + 1) / n_af, f"airfoil {airfoil}: score={out.fun:.4f}")

    best.history = history
    return best
