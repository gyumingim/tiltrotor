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

import math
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


def _score(dv: DesignVars, res: Result, inp: DesignInputs,
           robust: bool = False) -> float:
    if not res.feasible:
        return INFEASIBLE_PENALTY
    w = inp.weights
    total_w = w.hover + w.cruise + w.weight
    obj = (
        w.hover * (res.hover_power_W / HOVER_P_NOM)
        + w.cruise * (res.cruise_power_W / CRUISE_P_NOM)
        + w.weight * (res.mtow_kg / MTOW_NOM)
    ) / total_w
    return obj + _constraint_penalty(dv, inp, res, robust=robust)


MIN_SAFETY_FACTOR = 1.6     # wing survives maneuver with POSITIVE ultimate margin
# (1.5 = bare ultimate factor -> zero margin; 1.6 gives ~+7% for a military airframe)


DIVE_FACTOR = 1.4              # V_dive ~ 1.4 * V_cruise
FLUTTER_MARGIN = 1.15         # must clear 1.15 * V_dive (FAR 23.629)
# Local 3-D RANS (OpenFOAM, cfd/CFD_RESULTS.md sec.5) found the wing SEPARATES above
# CL ~0.8 (L/D collapses 13->9). The low-fi polar can't see that stall, so we cap the
# cruise CL below separation with margin -> the optimizer sizes the wing to cruise
# attached. This is a CFD-derived constraint that actively carves the planform.
CRUISE_CL_SEPARATION_LIMIT = 0.75


# --- ROBUST (RBDO-lite) DESIGN BUFFERS ----------------------------------------------
# Applied ONLY when optimize(..., robust=True). Closing the loop from the two new
# analyses: reliability.py showed the deterministic optimum is only ~7-20% reliable,
# GOVERNED (least-reliable constraint) by the HOVER THERMAL limit, then the structural
# SAFETY FACTOR, then the GUST LOAD — every one sitting right on its deterministic
# gate, so any input perturbation tips it. whirl_flutter.py adds the proprotor
# instability the deterministic loop never checked. The buffers below raise the margin
# the optimizer must meet on exactly those governing constraints (RBDO-lite: buy
# probabilistic reliability with deterministic headroom) and add a whirl-flutter
# clearance floor. They push toward a stiffer/beefier wing and a cooler (bigger) rotor
# — a genuinely more reliable, whirl-safe design at some MTOW cost. The default
# (robust=False) path is byte-for-byte unchanged.
ROBUST_SF_BUFFER = 0.20            # require SF >= MIN_SAFETY_FACTOR + this (1.6 -> 1.8)
ROBUST_GUST_DESIGN_MS = 11.0       # size the wing to an 11 m/s design gust (vs 9 m/s deterministic)
ROBUST_GUST_HEADROOM = 0.15        # require max_survivable_gust >= (1+this) * 9 m/s design gust
ROBUST_THERMAL_HOVER_FACTOR = 1.5  # stay hover-thermally safe for 1.5x the hover-time budget
WHIRL_MARGIN_TARGET = 1.25         # robust: V_whirl_flutter >= this * V_required (FAR-23.629 x buffer)
WHIRL_PENALTY_WEIGHT = 6.0         # penalty weight on the whirl-margin shortfall


def _robust_penalty(dv: DesignVars, inp: DesignInputs, res: Result, gust: dict) -> float:
    """RBDO-lite headroom on the reliability-GOVERNING constraints (gust load, hover
    thermal) plus the proprotor WHIRL-FLUTTER clearance the deterministic loop omits.

    Each term mirrors the corresponding limit-state in reliability.py / whirl_flutter.py
    (single source, no re-derivation) but demands an extra buffer, so the probabilistic
    system reliability rises. ``gust`` is the pratt_gust_load dict already computed by
    the caller (max_survivable_gust is independent of the design-gust speed used)."""
    from .thermal import thermal_analysis
    from .whirl_flutter import whirl_flutter
    pen = 0.0
    # (1) GUST-LOAD headroom: the largest survivable gust must clear the 9 m/s design
    #     gust by a buffer (mirrors reliability.gust_load's g = u_surv/9 - 1, +margin).
    gust_margin = gust["max_survivable_gust_ms"] / 9.0 - 1.0
    if gust_margin < ROBUST_GUST_HEADROOM:
        pen += 4.0 * (ROBUST_GUST_HEADROOM - gust_margin)
    # (2) HOVER-THERMAL headroom (the least-reliable / governing constraint): stay
    #     thermally safe for a BUFFERED hover time (mirrors reliability.thermal_ok).
    th = thermal_analysis(dv, inp, res)
    req_min = ROBUST_THERMAL_HOVER_FACTOR * inp.mission.hover_time_min
    limit_min = th["hover_thermal_limit_min"]      # +inf if steady-state safe
    if math.isfinite(limit_min) and limit_min < req_min:
        pen += 2.0 * (req_min - limit_min) / req_min          # graded shortfall (0..2)
    # (3) PROPROTOR WHIRL FLUTTER: V_whirl must clear WHIRL_MARGIN_TARGET * V_required.
    #     Houbolt-Reed screen is analytic (~few ms) => safe per-eval; pushes to a
    #     stiffer wing / smaller-overhang pylon (higher GJ/EI, smaller rotor).
    wf = whirl_flutter(dv, inp, res)
    m = wf["margin_vs_required"]
    if math.isfinite(m) and m < WHIRL_MARGIN_TARGET:
        pen += WHIRL_PENALTY_WEIGHT * (WHIRL_MARGIN_TARGET - m)
    return pen


def _constraint_penalty(dv: DesignVars, inp: DesignInputs, res: Result,
                        robust: bool = False) -> float:
    """Fold the CHEAP flight-worthiness + AEROELASTIC set (no AVL) into the objective
    so the optimum is not just aero/weight-optimal but actually buildable AND flyable
    AND flutter/divergence-clear: structure (at the worst of maneuver & gust load),
    CG balance, hover control margin, hover/takeoff current, hover<->cruise transition
    corridor, and torsional divergence + flutter clearance. These actively CARVE the
    planform — a design that can't clear flutter is pushed to a stiffer wing.
    (Only the single-speed flutter eigenvalue is used here, not the full scan; the
    detailed p-method + XFOIL/AVL stay as a final high-fidelity verify.)

    When ``robust=True`` (RBDO-lite) the reliability-GOVERNING constraints are met with
    an extra buffer (structural SF and design-gust here, hover-thermal + gust-headroom +
    whirl-flutter in ``_robust_penalty``) so the deterministic optimum becomes
    probabilistically reliable AND whirl-safe. ``robust=False`` is the original path."""
    from .structures import compute_structures
    from .layout import compute_layout
    from .flight import (battery_power_check, hover_thrust_check,
                         transition_corridor)
    from .gust import pratt_gust_load
    from .aeroelasticity import is_aeroelastically_clear
    pen = 0.0
    # structure sized to the WORST of the +3.5g maneuver and the design gust load.
    # robust: size to a STRONGER design gust so the wing carries gust headroom.
    design_gust_ms = ROBUST_GUST_DESIGN_MS if robust else 9.0
    gust = pratt_gust_load(dv, inp, res, U_de_ms=design_gust_ms)
    worst_n = max(3.5, gust["n_total"])
    sf = compute_structures(dv, inp, res, load_factor=worst_n).safety_factor
    sf_target = MIN_SAFETY_FACTOR + (ROBUST_SF_BUFFER if robust else 0.0)
    if sf < sf_target:
        pen += 5.0 * (sf_target - sf)                  # structural failure margin (buffered if robust)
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
    if robust:
        pen += _robust_penalty(dv, inp, res, gust)     # RBDO buffers + whirl-flutter
    return pen


def optimize(inp: DesignInputs, budget: str = "normal", seed: int = 0,
             progress=None, robust: bool = False) -> OptResult:
    """Search every candidate airfoil; return the best design overall.

    `progress`, if given, is called as progress(fraction, message) for the UI.

    `robust=True` turns on the RBDO-lite buffers (see ``_robust_penalty`` and the
    ROBUST_* constants): the reliability-governing constraints (hover thermal,
    structural SF, gust load) must be met with extra margin and the proprotor
    whirl-flutter clearance is enforced, so the winner is probabilistically reliable
    and whirl-safe rather than merely deterministically feasible. Default False keeps
    the original behaviour for existing callers/tests.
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
        def objective(x, airfoil=airfoil):
            dv = _vector_to_dv(x, airfoil)
            return _score(dv, evaluate(dv, inp), inp, robust=robust)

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


def compare_designs(inp: DesignInputs, budget: str = "fast", n_rel: int = 256,
                    seed: int = 0, verbose: bool = True) -> dict:
    """CLOSE-THE-LOOP before/after: baseline ``optimize(inp)`` vs robust
    ``optimize(inp, robust=True)``. For EACH design it runs the proprotor whirl-flutter
    screen and the Monte-Carlo reliability analysis, and (verbose) prints a comparison
    table — MTOW, L/D, whirl margin, system reliability, governing constraint — so the
    reliability/whirl-flutter feedback into the optimizer is quantified. Returns the raw
    numbers as a dict {"baseline": {...}, "robust": {...}}."""
    from .whirl_flutter import whirl_flutter
    from .reliability import reliability_analysis

    def _assess(tag: str, robust: bool) -> dict:
        opt = optimize(inp, budget=budget, seed=seed, robust=robust)
        dv, r = opt.design, opt.result
        wf = whirl_flutter(dv, inp, r)
        rel = reliability_analysis(dv, inp, n=n_rel, seed=seed)
        return {
            "tag": tag, "design": dv, "result": r,
            "mtow_kg": r.mtow_kg, "cruise_LD": r.cruise_LD,
            "rotor_radius_m": dv.rotor_radius_m, "span_m": dv.span_m,
            "aspect_ratio": dv.aspect_ratio, "airfoil": dv.airfoil,
            "whirl_V_ms": wf["V_whirl_flutter_ms"],
            "whirl_margin": wf["margin_vs_required"], "whirl_clear": wf["clear"],
            "system_reliability": rel["system_reliability"],
            "system_beta": rel["system_beta"],
            "governing": rel["governing_constraint"],
            "governing_P": rel["governing_P"],
        }

    base = _assess("baseline", False)
    rob = _assess("robust", True)

    if verbose:
        print("\n  RBDO BEFORE/AFTER  (budget=%s, reliability n=%d)" % (budget, n_rel))
        print("  %-24s %13s %13s" % ("metric", "baseline", "robust"))
        print("  " + "-" * 52)
        for label, fmt, key in [
            ("MTOW (kg)",            "%.3f", "mtow_kg"),
            ("cruise L/D",           "%.2f", "cruise_LD"),
            ("rotor radius (m)",     "%.3f", "rotor_radius_m"),
            ("whirl V_flutter (m/s)", "%.1f", "whirl_V_ms"),
            ("whirl margin",         "%.3f", "whirl_margin"),
            ("system reliability",   "%.3f", "system_reliability"),
            ("system beta",          "%.2f", "system_beta"),
        ]:
            print("  %-24s %13s %13s" % (label, fmt % base[key], fmt % rob[key]))
        print("  %-24s %13s %13s" % ("governing constraint", base["governing"],
                                     rob["governing"]))
    return {"baseline": base, "robust": rob}
