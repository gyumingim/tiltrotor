"""Multi-objective optimization of the continuous planform + rotor size.

Pipeline (global -> local -> verify, the standard MDO shape):
  1. GLOBAL: scipy `differential_evolution` (gradient-free, avoids local optima)
     over the 6 continuous variables, once per candidate airfoil (categorical
     outer loop). `polish=True` runs a LOCAL gradient refinement at the end, so
     the search is already global-then-gradient.
  2. Objective = weighted sum of normalized hover power / cruise power / MTOW
     (UI weights set priority), MINUS a penalty for anything that makes the
     design un-buildable or un-flyable — so the winner is optimal AND flyable:
       structure (SF>=1.6 at the worst of maneuver & gust load), CG balance,
       hover control margin, battery current, a feasible hover<->cruise TRANSITION
       corridor, and AEROELASTIC clearance (torsional divergence + flutter above
       the flight envelope). All cheap (no AVL; flutter uses one eigenvalue, not
       the full speed scan).
  3. VERIFY (outside this loop): XFOIL/AVL high-fidelity re-check, 6-DOF flight
     modes, adjoint aero cross-check, full p-method flutter — confirm at higher fidelity.

Because these checks live in the objective, the winning design variables (and
therefore the exported 3D model) are the mission-optimal ones that also actually
fly AND clear flutter/divergence. NB: for a small stiff carbon-spar UAV wing the
aeroelastic/gust constraints are essentially never BINDING (flutter ~80 m/s >>
envelope; gust n < 3.5 g maneuver), so they confirm airworthiness rather than
reshape the planform — verified by an A/B run (constraint on vs off -> identical
design). They actively carve only if the design moves into flutter-prone territory
(much larger / thinner / heavier wing).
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


MIN_SAFETY_FACTOR = 1.6     # wing survives maneuver with POSITIVE ultimate margin
# (1.5 = bare ultimate factor -> zero margin; 1.6 gives ~+7% for a military airframe)


DIVE_FACTOR = 1.4              # V_dive ~ 1.4 * V_cruise
FLUTTER_MARGIN = 1.15         # must clear 1.15 * V_dive (FAR 23.629)
# Local 3-D RANS (OpenFOAM, cfd/CFD_RESULTS.md sec.5) found the wing SEPARATES above
# CL ~0.8 (L/D collapses 13->9). The low-fi polar can't see that stall, so we cap the
# cruise CL below separation with margin -> the optimizer sizes the wing to cruise
# attached. This is a CFD-derived constraint that actively carves the planform.
CRUISE_CL_SEPARATION_LIMIT = 0.75


def _constraint_penalty(dv: DesignVars, inp: DesignInputs, res: Result) -> float:
    """Fold the CHEAP flight-worthiness + AEROELASTIC set (no AVL) into the objective
    so the optimum is not just aero/weight-optimal but actually buildable AND flyable
    AND flutter/divergence-clear: structure (at the worst of maneuver & gust load),
    CG balance, hover control margin, hover/takeoff current, hover<->cruise transition
    corridor, and torsional divergence + flutter clearance. These actively CARVE the
    planform — a design that can't clear flutter is pushed to a stiffer wing.
    (Only the single-speed flutter eigenvalue is used here, not the full scan; the
    detailed p-method + XFOIL/AVL stay as a final high-fidelity verify.)"""
    from .structures import compute_structures
    from .layout import compute_layout
    from .flight import (battery_power_check, hover_thrust_check,
                         transition_corridor)
    from .gust import pratt_gust_load
    from .aeroelasticity import is_aeroelastically_clear
    pen = 0.0
    # structure sized to the WORST of the +3.5g maneuver and the design gust load
    gust_n = pratt_gust_load(dv, inp, res)["n_total"]
    worst_n = max(3.5, gust_n)
    sf = compute_structures(dv, inp, res, load_factor=worst_n).safety_factor
    if sf < MIN_SAFETY_FACTOR:
        pen += 5.0 * (MIN_SAFETY_FACTOR - sf)          # structural failure margin
    if inp.enforce_balance and not compute_layout(dv, inp, res).balance_ok:
        pen += 2.0                                     # cannot trim CG with battery
    if not hover_thrust_check(dv, inp, res)["ok"]:
        pen += 2.0                                     # disk loading impractical
    if not battery_power_check(inp, res)["ok"]:
        pen += 1.0                                     # pack cannot deliver the current
    if not transition_corridor(dv, inp, res)["corridor_exists"]:
        pen += 3.0                                     # cannot transition hover<->cruise
    # aeroelastic clearance: divergence + flutter must exceed 1.15 * V_dive
    v_req = FLUTTER_MARGIN * DIVE_FACTOR * inp.mission.cruise_speed_ms
    ae = is_aeroelastically_clear(dv, inp, res, v_req)
    if not ae["divergence_ok"]:
        pen += 3.0                                     # torsional divergence too low
    if not ae["flutter_ok"]:
        pen += 3.0                                     # flutter inside the flight envelope
    if res.cruise_CL > CRUISE_CL_SEPARATION_LIMIT:
        pen += 4.0 * (res.cruise_CL - CRUISE_CL_SEPARATION_LIMIT)   # 3-D CFD: cruise stalls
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
