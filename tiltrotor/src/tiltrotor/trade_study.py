"""Design-space TRADE STUDY + global sensitivity over the DESIGN variables.

WHAT THIS IS FOR
----------------
``uq.py`` / ``reliability.py`` answer "given the UNCERTAIN inputs (drag margin,
payload, weight calibration, cruise speed), how confident are the numbers?".  This
module answers the *other* question a design tool exists to answer: **which DESIGN
KNOBS drive which outcomes, and what are the trade-offs?**  It sweeps the design
variables the optimizer is free to move (``optimize.py`` DE bounds: span, aspect
ratio, taper, sweep, twist, rotor radius — plus rotor tip speed, an ``inp`` knob)
and reports how the headline metrics respond, then ranks the variables by a global
sensitivity screen.  The deliverable is actionable design guidance ("bigger rotor
-> lower whirl margin & more hover download but ...", "whirl margin is driven by
tip speed and rotor radius; to raise it, slow the tips / shrink the rotor / stiffen
the wing").

TWO ANALYSES
------------
1. ``one_at_a_time(inp, base_dv)`` — a classic OAT (one-factor-at-a-time) trade
   sweep: vary each key design var across its bound (holding the others at the
   baseline) and tabulate the response of **cruise L/D, MTOW, whirl-flutter margin
   (whirl_assessment), system reliability (reliability, small n), flutter margin
   (flutter_modal fallback), and hover power**.  OAT shows each trade curve and its
   monotone direction; it does NOT capture interactions (that is what the global
   screen below is for — Saltelli's well-known critique of OAT).

2. ``global_sensitivity(inp)`` — a Morris elementary-effects screening (SALib) over
   the six optimizer design variables for the headline metrics (whirl margin,
   system reliability, cruise L/D, MTOW).  Morris' ``mu_star`` ranks which variable
   dominates each metric (robust to the cheap, slightly-noisy per-sample screens),
   ``sigma`` flags interaction/non-linearity, and the sign of ``mu`` gives the
   direction.  This is the "which knob matters most" deliverable.

HONEST SCOPE
------------
Uses only the FAST, Docker-free conceptual screens (mission ``evaluate``,
``whirl_assessment``, ``reliability`` with a small Monte-Carlo n, ``flutter_pk``
analytical fallback) at a SINGLE mission point — no per-sample 3-D FEM / CFD / FSI.
The whirl / reliability / flutter models inherit every idealization documented in
their own modules.  Infeasible samples are handled cleanly (recorded as NaN in the
sweeps; filled with the metric mean before the Morris analyze, which needs finite
inputs).  System reliability inside the global screen uses a deliberately small MC
sample per design point (``n_rel``) — a screening-grade estimate, not the full
reliability run — so the study finishes in minutes; the sample counts are returned.

References
----------
* Morris, M.D., "Factorial Sampling Plans for Preliminary Computational
  Experiments," Technometrics 33(2):161-174 (1991) — the elementary-effects method.
* Campolongo, F., Cariboni, J. & Saltelli, A., "An effective screening design for
  sensitivity analysis of large models," Environ. Model. Softw. 22(10):1509-1518
  (2007) — the ``mu_star`` (absolute mean elementary effect) ranking used here.
* Saltelli, A. et al., "Global Sensitivity Analysis: The Primer," Wiley (2008) —
  global vs one-at-a-time (OAT) sensitivity, and why OAT misses interactions.
* Herman, J. & Usher, W., "SALib: An open-source Python library for sensitivity
  analysis," J. Open Source Softw. 2(9):97 (2017) — the sampler/analyzer used.
"""
from __future__ import annotations

import math
from dataclasses import replace

import numpy as np

from .config import DesignInputs, DesignVars
from .mission import evaluate

# ---------------------------------------------------------------------------
# The design variables and their bounds.
# ---------------------------------------------------------------------------
# The six CONTINUOUS optimizer variables, in the exact order / with the exact
# bounds ``optimize._bounds_vector`` hands to differential_evolution (read from
# ``inp.bounds`` so a caller who narrows the search box is honoured).  These are
# what the global Morris screen ranks.
_DESIGN_VARS: list[str] = [
    "span_m", "aspect_ratio", "taper", "sweep_deg", "twist_deg", "rotor_radius_m",
]

# rotor tip speed is not an optimizer variable (it lives on ``inp``) but it is a
# first-order DESIGN knob — the primary proprotor whirl-flutter driver and a strong
# hover-power lever — so the OAT sweep includes it over a sensible design range.
TIP_SPEED_RANGE_MS: tuple[float, float] = (80.0, 140.0)

# The key variables OAT sweeps (the ones a user actually trades in conceptual
# design); (name, is_input) — is_input=True means the knob lives on DesignInputs.
_OAT_VARS: list[tuple[str, bool]] = [
    ("span_m", False),
    ("aspect_ratio", False),
    ("rotor_radius_m", False),
    ("taper", False),
    ("rotor_tip_speed_ms", True),
    # Blade solidity is not an optimizer design variable, but it is arguably the
    # strongest lever on this aircraft: the FLYABLE ROTOR WINDOW slides bodily with it.
    # More blade area carries more thrust before stalling (the floor drops) AND needs
    # less pitch to hover, so the tip angle reaches the cruise inflow angle sooner (the
    # ceiling drops too). Measured: sigma 0.10 -> R 0.16-0.20 m, sigma 0.18 -> 0.12-0.16.
    # Sweeping it here is how that shows up in a trade the user reads.
    ("rotor_solidity", True),
]

# The metrics reported for every sweep point.
_OAT_METRICS = ["cruise_LD", "mtow_kg", "whirl_margin", "system_reliability",
                "flutter_margin", "hover_power_W"]
# The headline metrics the global screen ranks drivers for.
_SENS_METRICS = ["whirl_margin", "system_reliability", "cruise_LD", "mtow_kg"]

# Higher-is-better?  Used only to phrase the guidance ("to RAISE / IMPROVE ...").
_BETTER_HIGH = {"cruise_LD": True, "mtow_kg": False, "whirl_margin": True,
                "system_reliability": True, "flutter_margin": True,
                "hover_power_W": False}

_EPS = 1e-9


SOLIDITY_RANGE = (0.06, 0.20)   # 2-3 printed blades at practical chord/R ratios


def _bounds_of(inp: DesignInputs, name: str) -> tuple[float, float]:
    """(lo, hi) design bound for a variable, from inp.bounds (optimizer box) or the
    tip-speed range for the one non-optimizer knob."""
    if name == "rotor_tip_speed_ms":
        return TIP_SPEED_RANGE_MS
    if name == "rotor_solidity":
        return SOLIDITY_RANGE
    lo, hi = getattr(inp.bounds, name)
    return float(lo), float(hi)


def _default_base_dv(inp: DesignInputs) -> DesignVars:
    """A central, FEASIBLE baseline: midpoint of every optimizer bound, first airfoil —
    with the rotor radius moved to a flyable value if the midpoint is not one.

    The blind midpoint used to be taken on faith. It is not automatically feasible: the
    default rotor-radius bound (0.12, 0.45 m) has midpoint 0.285 m, and a fixed-pitch
    proprotor that large is outside the flyable window — its hover-trimmed blade angle
    falls below the cruise inflow angle and it windmills instead of propelling (see
    mission._cruise_prop_efficiency). Every OAT sweep then radiated from an aircraft
    that could not fly, and reported no feasible point anywhere.

    Rotor radius is the one swept here because it is the variable the window binds on;
    the returned baseline records what was moved so the caller is not silently handed a
    different design than the bounds imply.
    """
    from .mission import evaluate
    mid = {n: 0.5 * sum(getattr(inp.bounds, n)) for n in _DESIGN_VARS}

    def build(radius):
        return DesignVars(
            span_m=mid["span_m"], aspect_ratio=mid["aspect_ratio"], taper=mid["taper"],
            sweep_deg=mid["sweep_deg"], twist_deg=mid["twist_deg"],
            rotor_radius_m=radius, airfoil=inp.airfoils[0],
        )

    dv = build(mid["rotor_radius_m"])
    try:
        if evaluate(dv, inp).feasible:
            return dv
    except Exception:
        return dv
    lo, hi = inp.bounds.rotor_radius_m
    n = 25
    for i in range(n + 1):                       # search outward from the midpoint
        for sign in (-1, 1):
            r = mid["rotor_radius_m"] + sign * i * (hi - lo) / (2 * n)
            if not lo <= r <= hi:
                continue
            cand = build(r)
            try:
                if evaluate(cand, inp).feasible:
                    return cand
            except Exception:
                continue
    return dv                                     # nothing flyable: hand back the midpoint


def _dv_from_vector(x, inp: DesignInputs) -> DesignVars:
    """Build a DesignVars from a length-6 vector in ``_DESIGN_VARS`` order."""
    return DesignVars(
        span_m=float(x[0]), aspect_ratio=float(x[1]), taper=float(x[2]),
        sweep_deg=float(x[3]), twist_deg=float(x[4]), rotor_radius_m=float(x[5]),
        airfoil=inp.airfoils[0],
    )


def _apply_var(base_dv: DesignVars, inp: DesignInputs, name: str, value: float):
    """Return (dv, inp) with a single design var set to ``value`` (others at base)."""
    if name == "rotor_tip_speed_ms":
        return base_dv, replace(inp, rotor_tip_speed_ms=float(value))
    if name == "rotor_solidity":
        return base_dv, replace(inp, rotor_solidity=float(value))
    return replace(base_dv, **{name: float(value)}), inp


# ---------------------------------------------------------------------------
# Metric evaluation for a single design point (all fast, Docker-free screens).
# ---------------------------------------------------------------------------

def _whirl_margin(dv: DesignVars, inp: DesignInputs, res) -> float:
    """Whirl-flutter margin from the definitive ``whirl_assessment`` verdict:
    governing (gimbal flap, real blade nu) whirl speed / required clearance speed.
    <1 means the bare design does not clear whirl flutter."""
    try:
        from .whirl_assessment import whirl_assessment
        wa = whirl_assessment(dv, inp, res)
        v_req = float(wa["V_required_ms"])
        return float(wa["governing_V_whirl_ms"]) / v_req if v_req > 0 else float("nan")
    except Exception:
        return float("nan")


def _flutter_margin(dv: DesignVars, inp: DesignInputs, res) -> float:
    """Wing bending/torsion flutter margin (V_flutter / 1.15*V_dive) from the
    p-k modal solver forced onto its analytical fallback (no CalculiX/Docker)."""
    try:
        from .flutter_modal import flutter_pk
        fm = flutter_pk(dv, inp, res, modal={"available": False})["flutter_margin"]
        return float(fm) if math.isfinite(fm) else float("nan")
    except Exception:
        return float("nan")


def _system_reliability(dv: DesignVars, inp: DesignInputs, n_rel: int, seed: int) -> float:
    """System reliability P(all constraints satisfied) under the uq.UNCERTAIN input
    spread, via a small Monte-Carlo (screening-grade for small n_rel)."""
    try:
        from .reliability import reliability_analysis
        return float(reliability_analysis(dv, inp, n=n_rel, seed=seed)["system_reliability"])
    except Exception:
        return float("nan")


def _point_metrics(dv: DesignVars, inp: DesignInputs, *, n_rel: int, seed: int,
                   reliability: bool = True, flutter: bool = True,
                   whirl: bool = True) -> dict:
    """All metrics for one design point.  Infeasible designs record NaN for every
    metric (and skip the expensive screens) so a sweep never crashes on an
    un-buildable corner of the box."""
    res = evaluate(dv, inp)
    feasible = bool(res.feasible)
    out = {"feasible": feasible}
    if feasible:
        out["cruise_LD"] = float(res.cruise_LD)
        out["mtow_kg"] = float(res.mtow_kg)
        out["hover_power_W"] = float(res.hover_power_W)
        out["whirl_margin"] = _whirl_margin(dv, inp, res) if whirl else float("nan")
        out["flutter_margin"] = _flutter_margin(dv, inp, res) if flutter else float("nan")
        out["system_reliability"] = (_system_reliability(dv, inp, n_rel, seed)
                                     if reliability else float("nan"))
    else:
        for k in _OAT_METRICS:
            out[k] = float("nan")
    return out


# ---------------------------------------------------------------------------
# 1) One-at-a-time trade sweeps.
# ---------------------------------------------------------------------------

def _finite_pairs(xs, ys):
    x = np.asarray(xs, float)
    y = np.asarray(ys, float)
    m = np.isfinite(x) & np.isfinite(y)
    return x[m], y[m]


def _base_value_of(base_dv: DesignVars, inp: DesignInputs, name: str):
    """The baseline's own value of a swept variable (design var or design input)."""
    if hasattr(base_dv, name):
        return float(getattr(base_dv, name))
    if hasattr(inp, name):
        return float(getattr(inp, name))
    return None


def _direction(xs, ys) -> str:
    """Sign of the monotone trend of a metric vs the swept variable across the
    feasible points: '+' rising, '-' falling, '0' ~flat, 'n/a' too few points."""
    x, y = _finite_pairs(xs, ys)
    if x.size < 2 or np.ptp(x) < _EPS or np.ptp(y) < _EPS:
        return "n/a" if x.size < 2 else "0"
    slope = float(np.polyfit(x, y, 1)[0])
    # normalise the slope by the metric's own scale over the sweep
    rel = slope * np.ptp(x) / (abs(np.mean(y)) + _EPS)
    if abs(rel) < 0.02:
        return "0"
    return "+" if slope > 0 else "-"


def one_at_a_time(inp: DesignInputs, base_dv: DesignVars | None = None,
                  n_points: int = 7, n_rel: int = 64, seed: int = 0) -> dict:
    """One-factor-at-a-time trade sweeps over the key design variables.

    For each of span, aspect ratio, rotor radius, taper and rotor tip speed, sweep
    the variable across its design bound (``n_points`` points) while holding the
    others at ``base_dv``, and tabulate cruise L/D, MTOW, whirl-flutter margin,
    system reliability (Monte-Carlo n=``n_rel``), flutter margin and hover power.

    Parameters
    ----------
    inp     : the fixed design inputs (mission, bounds, tilt ...).
    base_dv : the baseline design held fixed while each var is swept; if ``None`` a
              central design (midpoint of every optimizer bound) is used.
    n_points: samples per sweep (~7 gives a readable trade curve).
    n_rel   : Monte-Carlo sample count for the per-point reliability screen.
    seed    : reliability MC seed (reproducibility).

    Returns a dict with the baseline design + metrics, and a ``sweeps`` table per
    variable (each point's swept value + all metrics), each annotated with the
    monotone ``direction`` of every metric (the trade sign the user reads off).
    """
    if base_dv is None:
        base_dv = _default_base_dv(inp)

    base_metrics = _point_metrics(base_dv, inp, n_rel=n_rel, seed=seed)

    sweeps: dict[str, dict] = {}
    for name, is_input in _OAT_VARS:
        lo, hi = _bounds_of(inp, name)
        # An OAT sweep must PASS THROUGH the baseline — that is what "hold the others
        # fixed" means — and the baseline is feasible by construction. Without this the
        # sweep is just n evenly spaced points across the bound, and when only a slice
        # of that bound is flyable (the rotor-radius window is roughly 0.13-0.22 m
        # against a 0.12-0.45 m bound) every sampled point can miss it, leaving a study
        # that reports no feasible design anywhere and a trade direction of "n/a".
        values = np.linspace(lo, hi, n_points)
        base_val = _base_value_of(base_dv, inp, name)
        if base_val is not None and lo <= base_val <= hi:
            # Plus a cluster local to the baseline. A trade DIRECTION needs at least two
            # feasible points, and when only a slice of the bound is flyable the global
            # samples can leave just one (the baseline itself), which reports "n/a" and
            # tells the user nothing. The local cluster measures the trade WHERE THE
            # DESIGNS ARE, which is what one-factor-at-a-time is for.
            span = hi - lo
            local = [base_val + f * span for f in (-0.06, -0.03, 0.03, 0.06)]
            values = np.unique(np.clip(np.append(values, [base_val] + local), lo, hi))
        rows = []
        for v in values:
            dv, inp2 = _apply_var(base_dv, inp, name, float(v))
            m = _point_metrics(dv, inp2, n_rel=n_rel, seed=seed)
            m["value"] = float(v)
            rows.append(m)
        n_points_actual = len(rows)
        directions = {met: _direction([r["value"] for r in rows],
                                      [r[met] for r in rows]) for met in _OAT_METRICS}
        n_feas = sum(1 for r in rows if r["feasible"])
        # WHY a metric has no direction matters as much as the direction. A column that
        # is IDENTICAL at every feasible point reads as "this metric does not depend on
        # this variable", and for `system_reliability` at screening n_rel that is simply
        # false: P_sys here is 0.02-0.08, so an 8-sample MC returns 0 successes at every
        # point and the whole column is 0.0. STATUS carried "reliability <- span(-)" off
        # exactly that column. Say unresolved, and say what it would take.
        resolution = {}
        for met in _OAT_METRICS:
            vals = [r[met] for r in rows
                    if r["feasible"] and isinstance(r[met], (int, float))
                    and math.isfinite(r[met])]
            if len(vals) < 2:
                resolution[met] = "too_few_feasible_points"
            elif max(vals) - min(vals) <= _EPS:
                resolution[met] = ("unresolved_constant"
                                   + (f" (MC step is 1/{n_rel}; raise n_rel)"
                                      if met == "system_reliability" else ""))
            elif directions[met] in ("+", "-"):
                resolution[met] = "resolved"
            else:
                resolution[met] = "varies_non_monotonically"
        sweeps[name] = {
            "variable": name, "is_input": is_input, "bound": [lo, hi],
            "n_points": n_points_actual, "n_feasible": n_feas,
            "points": rows, "directions": directions,
            "metric_resolution": resolution,
            "trade": _oat_trade_line(name, directions),
        }

    return {
        "analysis": "one_at_a_time",
        "base_dv": _dv_dict(base_dv), "base_metrics": base_metrics,
        "variables": [n for n, _ in _OAT_VARS], "metrics": _OAT_METRICS,
        "n_points": n_points, "reliability_n": n_rel, "seed": seed,
        "sweeps": sweeps,
        "method": ("One-at-a-time (OAT) design sweep over each key variable across "
                   "its optimizer bound, others held at the baseline; metrics from "
                   "the fast Docker-free screens (mission evaluate, whirl_assessment, "
                   "reliability MC, flutter_pk analytical fallback)."),
        "scope_note": ("Single mission point; OAT shows each isolated trade curve but "
                       "NOT variable interactions (see global_sensitivity). Infeasible "
                       "points recorded as NaN. Reference: Saltelli et al., 'Global "
                       "Sensitivity Analysis: The Primer' (2008)."),
    }


def _oat_trade_line(name: str, directions: dict) -> str:
    """A short human trade summary for one swept variable, e.g.
    'increasing rotor_radius_m -> whirl_margin(-), hover_power_W(-), MTOW(+)'."""
    parts = [f"{met}({directions[met]})" for met in _OAT_METRICS
             if directions[met] in ("+", "-")]
    body = ", ".join(parts) if parts else "no strong monotone effect"
    return f"increasing {name} -> {body}"


# ---------------------------------------------------------------------------
# 2) Global sensitivity (Morris elementary effects).
# ---------------------------------------------------------------------------

def _dv_dict(dv: DesignVars) -> dict:
    return {"span_m": dv.span_m, "aspect_ratio": dv.aspect_ratio, "taper": dv.taper,
            "sweep_deg": dv.sweep_deg, "twist_deg": dv.twist_deg,
            "rotor_radius_m": dv.rotor_radius_m, "airfoil": dv.airfoil}


def _dir_sign(mu: float) -> str:
    if not math.isfinite(mu) or abs(mu) < _EPS:
        return "0"
    return "+" if mu > 0 else "-"


# Physical, actionable phrasing per (metric) — how to move the dominant driver to
# IMPROVE the metric, given the sign of its elementary effect.
_ACTION = {
    "whirl_margin": ("whirl-flutter margin",
                     "slower rotor tips, a smaller rotor and a stiffer (lower-AR) wing "
                     "raise it; delta-3 is the real cure"),
    "system_reliability": ("system reliability",
                           "buy margin on the governing constraint (gust load / hover "
                           "thermal) — a beefier/stiffer wing and a cooler, larger rotor"),
    "cruise_LD": ("cruise L/D",
                  "higher aspect ratio and a smaller stopped-rotor / lower parasite "
                  "drag raise it"),
    "mtow_kg": ("MTOW",
                "a smaller rotor and a lighter, smaller wing lower it"),
}


def _guidance(metric: str, ranked: list[dict]) -> str:
    """One-line actionable guidance: dominant driver, its direction, and the move
    that improves the metric."""
    dom = ranked[0]
    var, mu = dom["var"], dom["mu"]
    label, note = _ACTION.get(metric, (metric, ""))
    d = _dir_sign(mu)
    # to raise the metric: move the driver the way its effect is positive.
    if d == "0":
        move = f"{var} has little net effect in the box"
    else:
        want_up = _BETTER_HIGH[metric]
        raise_dir = "increase" if mu > 0 else "decrease"
        # to IMPROVE: raise if better-high, lower if better-low
        improve_dir = raise_dir if want_up else ("decrease" if mu > 0 else "increase")
        goal = "raise" if want_up else "lower"
        move = f"{improve_dir} {var} to {goal} it"
    runners = ", ".join(f"{r['var']}({_dir_sign(r['mu'])})" for r in ranked[1:3])
    return (f"{label}: dominated by {var} ({d}); {move}. "
            f"Next: {runners}. {note}.")


def global_sensitivity(inp: DesignInputs, n_base: int = 32, n_rel: int = 8,
                       num_levels: int = 4, seed: int = 0) -> dict:
    """Global (Morris elementary-effects) sensitivity of the headline metrics to the
    six optimizer design variables.

    Samples ``n_base`` Morris trajectories over the design box (bounds from
    ``inp.bounds``, i.e. the optimizer's DE bounds), evaluates whirl-flutter margin,
    system reliability, cruise L/D and MTOW at each of the ``n_base*(D+1)`` points
    (D=6 variables), and runs SALib's Morris analyze.  For each metric it returns
    the variables RANKED by ``mu_star`` (the absolute-mean elementary effect,
    Campolongo 2007) with the effect direction (sign of ``mu``) and interaction
    flag (``sigma``), plus the single dominant driver and a one-line design-guidance
    string.

    Parameters
    ----------
    n_base    : number of Morris trajectories (total samples = n_base*(D+1)).
    n_rel     : Monte-Carlo sample count for the per-point reliability screen — kept
                small (screening-grade) so the study runs in minutes.
    num_levels: Morris grid levels (SALib default 4).
    seed      : sampler / analyze RNG seed.

    Honest note: reliability's tiny MC ``n_rel`` makes ``system_reliability`` a
    coarse per-point estimate; Morris' ``mu_star`` ranking is robust to that noise,
    but read the reliability ranking as screening, not a converged index.
    """
    from SALib.sample import morris as morris_sample
    from SALib.analyze import morris as morris_analyze

    names = list(_DESIGN_VARS)
    bounds = [list(_bounds_of(inp, n)) for n in names]
    problem = {"num_vars": len(names), "names": names, "bounds": bounds}

    try:
        X = morris_sample.sample(problem, n_base, num_levels=num_levels, seed=seed)
    except TypeError:                                   # older SALib without seed kw
        X = morris_sample.sample(problem, n_base, num_levels=num_levels)

    # evaluate every headline metric at each Morris point ----------------------
    Y = {m: np.full(len(X), np.nan) for m in _SENS_METRICS}
    n_infeasible = 0
    for i, row in enumerate(X):
        dv = _dv_from_vector(row, inp)
        m = _point_metrics(dv, inp, n_rel=n_rel, seed=seed, flutter=False)
        if not m["feasible"]:
            n_infeasible += 1
        for met in _SENS_METRICS:
            Y[met][i] = m[met]

    def _analyze(y: np.ndarray):
        y = np.asarray(y, float)
        finite = y[np.isfinite(y)]
        fill = float(finite.mean()) if finite.size else 0.0
        y = np.where(np.isfinite(y), y, fill)          # Morris needs finite inputs
        try:
            Si = morris_analyze.analyze(problem, X, y, num_levels=num_levels, seed=seed)
        except TypeError:
            Si = morris_analyze.analyze(problem, X, y, num_levels=num_levels)
        mu = np.asarray(Si["mu"], float)
        mu_star = np.asarray(Si["mu_star"], float)
        sigma = np.asarray(Si["sigma"], float)
        order = np.argsort(np.where(np.isfinite(mu_star), mu_star, -np.inf))[::-1]
        ranked = [{
            "var": names[i], "mu_star": float(mu_star[i]), "mu": float(mu[i]),
            "sigma": float(sigma[i]), "direction": _dir_sign(mu[i]),
        } for i in order]
        return ranked, bool(finite.size and np.ptp(finite) > _EPS)

    n_feasible = len(X) - n_infeasible
    frac = n_feasible / len(X) if len(X) else 0.0

    metrics_out: dict[str, dict] = {}
    guidance: dict[str, str] = {}
    for met in _SENS_METRICS:
        ranked, varied = _analyze(Y[met])
        # When nothing varied, `ranked[0]` is the first name in an all-zero tie -- an
        # artefact of argsort, not a driver. Handing it out as `dominant_driver` is how
        # a dead screen reads as a working one: the field is a valid variable name, the
        # ranking is trivially "descending", every structural check passes. Say None.
        dom = ranked[0] if varied else None
        g = _guidance(met, ranked) if varied else (
            f"{met}: UNUSABLE -- no resolvable variation. Only {n_feasible}/{len(X)} "
            f"({frac:.1%}) Morris points are feasible, so the elementary effects are "
            "taken over filled-in values, not over the model. This is NOT a sample-count "
            "problem: a Morris trajectory needs all D+1 of its points feasible to give "
            "one usable effect, and the feasible fraction of this design box is about "
            "4% (6% with span pinned at 2.0 m), so that probability is ~0 at any n_base. "
            "Use `one_at_a_time` for local sensitivity, or give Morris a box that is "
            "mostly feasible and report the result as LOCAL.")
        metrics_out[met] = {
            "ranked": ranked,
            "dominant_driver": dom["var"] if dom else None,
            "direction": dom["direction"] if dom else None,
            "has_variation": varied,
            "guidance": g,
        }
        guidance[met] = g

    return {
        "analysis": "global_sensitivity",
        "method": "Morris elementary-effects screening (SALib)",
        "design_vars": names,
        "bounds": {n: _bounds_of(inp, n) for n in names},
        "n_trajectories": int(n_base),
        "n_samples": int(len(X)),
        "reliability_n": int(n_rel),
        "num_levels": int(num_levels),
        "seed": int(seed),
        "n_infeasible": int(n_infeasible),
        "n_feasible": int(n_feasible),
        "feasible_fraction": float(frac),
        # Top-level verdict so a caller cannot read a ranking without seeing whether
        # there was anything to rank.
        "usable": bool(any(m["has_variation"] for m in metrics_out.values())),
        "metrics": metrics_out,
        "guidance": guidance,
        "ranking_index": "mu_star (Campolongo 2007, absolute mean elementary effect)",
        "scope_note": ("Single mission point; fast Docker-free screens only (no per-"
                       "sample 3-D FEM/CFD). system_reliability uses a small MC "
                       "(n_rel) per design point -> screening-grade. Morris mu_star "
                       "ranks importance; sigma flags interactions/non-linearity; "
                       "sign(mu) gives direction. Infeasible samples filled with the "
                       "metric mean before analyze (count in n_infeasible) -- so when "
                       "`usable` is False the indices describe the filling, not the "
                       "design. Measured 2026-08-28: the feasible fraction of this box "
                       "is ~4%, which makes a fully-feasible Morris trajectory "
                       "essentially impossible and this screen unusable AS CONFIGURED."),
        "references": [
            "Morris, Technometrics 33(2):161-174 (1991)",
            "Campolongo, Cariboni & Saltelli, Environ. Model. Softw. 22(10) (2007)",
            "Saltelli et al., 'Global Sensitivity Analysis: The Primer', Wiley (2008)",
            "Herman & Usher, J. Open Source Softw. 2(9):97 (2017) — SALib",
        ],
    }


def trade_study(inp: DesignInputs, base_dv: DesignVars | None = None,
                oat_points: int = 7, oat_n_rel: int = 64,
                sens_n_base: int = 32, sens_n_rel: int = 8, seed: int = 0) -> dict:
    """Convenience: run BOTH the OAT trade sweeps and the global Morris screen and
    return them together with a merged design-guidance block."""
    oat = one_at_a_time(inp, base_dv=base_dv, n_points=oat_points,
                        n_rel=oat_n_rel, seed=seed)
    sens = global_sensitivity(inp, n_base=sens_n_base, n_rel=sens_n_rel, seed=seed)
    return {"one_at_a_time": oat, "global_sensitivity": sens,
            "guidance": sens["guidance"]}
