"""Uncertainty quantification (UQ) — propagate input uncertainty to the outputs and
rank which inputs dominate (global Sobol sensitivity).

A single deterministic run hides that every input is uncertain: the drag margin is a
guess, the payload varies, the weight model is calibrated, the mission speed drifts.
This samples those uncertainties (Saltelli/Latin-hypercube via SALib), pushes each
sample through the verified `evaluate`, and reports (1) the OUTPUT distributions
(mean, std, P5-P95 band) for MTOW / cruise L/D / hover power and (2) the first-order
+ total Sobol indices — the fraction of each output's variance each input explains.
That turns "MTOW = 4.08 kg" into "4.08 +/- 0.2 kg, 70% driven by the drag margin".

This is the V&V / credibility step (NASA-STD-7009 sense): quantify the confidence in
the numbers, not just the numbers. Pure Python (SALib), wraps the existing model.
"""
from __future__ import annotations

from dataclasses import replace

import numpy as np

from .config import DesignInputs, Mission
from .mission import evaluate

# uncertain inputs: (name, low, high) — realistic conceptual-design spreads
UNCERTAIN = [
    ("drag_margin", 1.20, 1.50),        # VLM under-prediction factor (biggest aero unknown)
    ("payload_kg", 1.8, 2.2),           # mission payload tolerance
    ("structure_calibration", 0.9, 1.2),  # printed-wing weight model calibration
    ("cruise_speed_ms", 18.0, 22.0),    # mission speed spread
]


def _perturbed_inputs(base: DesignInputs, sample) -> DesignInputs:
    d = dict(zip([u[0] for u in UNCERTAIN], sample))
    m = replace(base.mission, payload_kg=d["payload_kg"], cruise_speed_ms=d["cruise_speed_ms"])
    return replace(base, mission=m, drag_margin=d["drag_margin"],
                   structure_calibration=d["structure_calibration"])


def _sample(problem, n, calc_second_order: bool = True):
    # NOTE on cost: the SALib Saltelli/Sobol design costs N*(D+2) rows for
    # first+total order but N*(2D+2) with calc_second_order=True — for D=4 that is
    # 6N -> 10N, i.e. the second-order matrix ~doubles the number of `evaluate`
    # calls (which dominate runtime). SALib's sampler already defaults to
    # calc_second_order=True, so the base analysis was ALREADY paying this cost;
    # interaction_analysis just extracts the S2 block the base run discarded.
    try:                                    # SALib >= 1.4
        from SALib.sample import sobol as sob
        return sob.sample(problem, n, calc_second_order=calc_second_order)
    except Exception:                       # older SALib
        from SALib.sample import saltelli
        return saltelli.sample(problem, n, calc_second_order=calc_second_order)


def _problem():
    return {"num_vars": len(UNCERTAIN),
            "names": [u[0] for u in UNCERTAIN],
            "bounds": [[u[1], u[2]] for u in UNCERTAIN]}


def _stats(y):
    a = np.array(y, dtype=float)
    a = a[np.isfinite(a)]
    return {"mean": float(a.mean()), "std": float(a.std()),
            "p5": float(np.percentile(a, 5)), "p95": float(np.percentile(a, 95)),
            "cov_pct": float(a.std() / a.mean() * 100) if a.mean() else 0.0}


def _analyze(problem, y, calc_second_order: bool):
    from SALib.analyze import sobol
    a = np.array(y, dtype=float)
    if not np.all(np.isfinite(a)):          # Sobol needs finite; fill NaN with mean
        a = np.where(np.isfinite(a), a, np.nanmean(a))
    return sobol.analyze(problem, a, calc_second_order=calc_second_order,
                         print_to_console=False)


def _interactions(Si, names) -> dict:
    """Extract the second-order (pairwise) Sobol block from a SALib result, being
    HONEST about noise: S2 estimates are high-variance at small N, so we carry the
    bootstrap confidence half-width S2_conf and flag a pair as ``resolved`` only when
    ``S2 > S2_conf`` — the estimate must be larger than its own uncertainty AND
    significantly positive. (A true second-order index is a variance fraction, so it
    is >= 0; at small N the estimator readily returns large *negative* S2 whose
    magnitude can exceed S2_conf, so a bare ``|S2| > conf`` test would rank sign
    noise. Requiring S2 > conf rejects both the ``|S2| < conf`` unresolved case and
    that negative-noise case.) Unresolved pairs are excluded from the ranking.

    Additivity diagnostic: for a purely additive model sum(S1) == sum(ST) == 1 and
    all S2 vanish. ``total_interaction = sum(ST) - sum(S1)`` is the total variance
    fraction tied up in interactions (each pairwise effect counted once per member,
    so it double-counts pairs); ``S1_plus_S2`` should approach ``sum(ST)`` when
    third+-order effects are negligible.
    """
    D = len(names)
    S2, S2c = Si["S2"], Si["S2_conf"]
    pairs = []
    for i in range(D):
        for j in range(i + 1, D):
            s2, conf = float(S2[i, j]), float(S2c[i, j])
            resolved = (np.isfinite(s2) and np.isfinite(conf) and s2 > conf)
            pairs.append({"pair": (names[i], names[j]), "i": i, "j": j,
                          "S2": s2, "S2_conf": conf, "resolved": bool(resolved)})
    ranked = sorted((p for p in pairs if p["resolved"]),
                    key=lambda p: abs(p["S2"]), reverse=True)
    sum_S1 = float(np.nansum(Si["S1"]))
    sum_ST = float(np.nansum(Si["ST"]))
    sum_S2 = float(np.nansum([p["S2"] for p in pairs]))   # upper triangle, once each
    return {
        "S2_matrix": np.asarray(S2, dtype=float).tolist(),
        "pairs": pairs, "ranked_pairs": ranked,
        "additivity": {"sum_S1": sum_S1, "sum_S2": sum_S2, "sum_ST": sum_ST,
                       "S1_plus_S2": sum_S1 + sum_S2,
                       "total_interaction": sum_ST - sum_S1},
    }


def uncertainty_analysis(dv, inp: DesignInputs, n_base: int = 64,
                         second_order: bool = False) -> dict:
    """Propagate the UNCERTAIN inputs through ``evaluate`` and report output
    distributions + Sobol total-order indices for MTOW / cruise L/D / hover power.

    ``second_order=True`` additionally returns, per output, the pairwise S2
    interaction block (matrix, confidence, ranked RESOLVED pairs, additivity
    diagnostics) under the ``*_interactions`` keys — needed for NASA-STD-7009B
    Robustness Table 18 Level 4 ("sensitivities including combinations"). This does
    not change the sample count: SALib's Sobol design already includes the
    second-order rows (see ``_sample``), so the only extra work is the S2 analysis.
    """
    problem = _problem()
    X = _sample(problem, n_base, calc_second_order=True)
    mtow, ld, hover = [], [], []
    for row in X:
        r = evaluate(dv, _perturbed_inputs(inp, row))
        mtow.append(r.mtow_kg if r.feasible else np.nan)
        ld.append(r.cruise_LD if r.feasible else np.nan)
        hover.append(r.hover_power_W if r.feasible else np.nan)

    names = problem["names"]
    out = {"n_samples": len(X), "inputs": names, "second_order": bool(second_order)}
    for key, y in (("MTOW", mtow), ("LD", ld), ("hover", hover)):
        Si = _analyze(problem, y, calc_second_order=True)
        total = {names[i]: float(Si["ST"][i]) for i in range(len(names))}
        if key == "MTOW":
            out["MTOW_kg"] = _stats(y); out["MTOW_sobol_total"] = total
        elif key == "LD":
            out["cruise_LD"] = _stats(y); out["LD_sobol_total"] = total
        else:
            out["hover_W"] = _stats(y); out["hover_sobol_total"] = total
        if second_order:
            out[f"{key}_interactions"] = _interactions(Si, names)
    return out


def interaction_analysis(dv, inp: DesignInputs, n_base: int = 64) -> dict:
    """Convenience wrapper = ``uncertainty_analysis(..., second_order=True)``.

    Returns the full UQ dict PLUS the ``MTOW_interactions`` / ``LD_interactions`` /
    ``hover_interactions`` second-order blocks. See ``_interactions`` for the noise
    (``resolved``) policy and additivity diagnostics.
    """
    return uncertainty_analysis(dv, inp, n_base=n_base, second_order=True)
