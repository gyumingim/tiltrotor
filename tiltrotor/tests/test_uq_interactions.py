"""Second-order (interaction) Sobol tests — run:
    .venv/Scripts/python.exe tests/test_uq_interactions.py

Plain asserts, no pytest (mirrors test_pbox.py). Skips cleanly if numpy / SALib
are unavailable. Covers NASA-STD-7009B Robustness Table 18 Level 4 ("sensitivities
including combinations of variables"): the S2 pairwise-interaction extension of
``uq.uncertainty_analysis``.

Tests:
  (a) ANALYTIC ground truth — a synthetic bilinear function with a KNOWN S2 fed
      through SALib directly (not through ``evaluate``): the top pair is (x1,x2)
      and the estimated S2 matches the derived value within tolerance.
  (b) VEHICLE run — finite indices, symmetric-consistent S2 matrix, ranked pairs
      contain only RESOLVED pairs (S2 > S2_conf, hence positive).
  (c) additivity diagnostics present and self-consistent.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

try:
    import numpy as np
    from SALib.sample import sobol as _sob
    from SALib.analyze import sobol as _sobol_analyze
    from tiltrotor.config import DesignInputs, DesignVars
    from tiltrotor.uq import interaction_analysis, uncertainty_analysis, _interactions
except Exception as e:                        # missing dependency -> skip whole file
    print(f"SKIP test_uq_interactions (missing dependency: {type(e).__name__}: {e})")
    sys.exit(0)

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")

# Analytic Sobol S2 for  f = x1 + x2 + 3*x1*x2,  x1,x2 ~ U(0,1) independent.
# Center a=x1-1/2, b=x2-1/2 (Var=1/12). Then the interaction component of the ANOVA
# decomposition is f12 = 3ab, so V12 = 9*E[a^2]E[b^2] = 9/144 = 1/16. The main-effect
# components are fi = 2.5*xi - 5/4, so V1 = V2 = (2.5^2)/12 = 6.25/12. Total variance
# V = 6.25/12 + 6.25/12 + 1/16 = 12.5/12 + 1/16 = 53/48. Hence
#   S2_12 = (1/16)/(53/48) = 3/53 ~= 0.056604   and   S1 = 25/53 ~= 0.471698.
ANALYTIC_S2 = 3.0 / 53.0
ANALYTIC_S1 = 25.0 / 53.0


def test_analytic_interaction_matches_derivation():
    """f = x1 + x2 + 3*x1*x2 on U(0,1)^2 has S2_12 = 3/53 (derived above). Fed
    through SALib directly (a local wrapper, NOT the vehicle evaluate), the sole
    pair (x1,x2) is the top resolved interaction and its S2 matches 3/53."""
    # N=16384: enough that the bootstrap S2_conf (~0.026) drops well below the true
    # S2 (~0.057), so the pair resolves (S2 > S2_conf) rather than sitting in noise.
    problem = {"num_vars": 2, "names": ["x1", "x2"], "bounds": [[0, 1], [0, 1]]}
    X = _sob.sample(problem, 16384, calc_second_order=True, seed=12345)
    Y = X[:, 0] + X[:, 1] + 3.0 * X[:, 0] * X[:, 1]
    Si = _sobol_analyze.analyze(problem, Y, calc_second_order=True,
                                print_to_console=False, seed=12345)
    info = _interactions(Si, problem["names"])
    # First-order sanity (25/53) and the analytic S2 (3/53).
    assert abs(Si["S1"][0] - ANALYTIC_S1) < 5e-3
    assert abs(Si["S2"][0, 1] - ANALYTIC_S2) < 5e-3
    # The one pair is resolved and is the top of the ranking.
    assert len(info["ranked_pairs"]) == 1
    top = info["ranked_pairs"][0]
    assert top["pair"] == ("x1", "x2")
    assert abs(top["S2"] - ANALYTIC_S2) < 5e-3
    assert top["resolved"] is True
    # Additivity closure: for this exact 2-input model sum(S1)+sum(S2) == 1 (all the
    # variance is captured). sum(ST) == 1 + S2, because ST_i = (V_i+V_12)/V counts the
    # single interaction once for EACH member -> sum(ST) = 1 + V_12/V = 1 + S2.
    add = info["additivity"]
    assert abs(add["S1_plus_S2"] - 1.0) < 5e-3
    assert abs(add["sum_ST"] - (1.0 + ANALYTIC_S2)) < 5e-3
    # Interaction involvement (ST-S1) is positive and ~ 2*S2 (each member counts it).
    assert add["total_interaction"] > 0
    assert abs(add["total_interaction"] - 2.0 * ANALYTIC_S2) < 1e-2


def test_additive_function_has_no_resolved_interactions():
    """A purely ADDITIVE function f = 2*x1 + 5*x2 (no cross term) has S2 = 0
    analytically; the estimator returns only sign-noise below its confidence, so
    NO pair is resolved and total_interaction ~ 0."""
    problem = {"num_vars": 2, "names": ["x1", "x2"], "bounds": [[0, 1], [0, 1]]}
    X = _sob.sample(problem, 4096, calc_second_order=True, seed=7)
    Y = 2.0 * X[:, 0] + 5.0 * X[:, 1]
    Si = _sobol_analyze.analyze(problem, Y, calc_second_order=True,
                                print_to_console=False, seed=7)
    info = _interactions(Si, problem["names"])
    assert info["ranked_pairs"] == []                       # no resolved noise
    assert abs(info["additivity"]["total_interaction"]) < 5e-2


def test_vehicle_second_order_finite_and_consistent():
    """Vehicle run: every S2 entry is finite (or NaN only in the lower triangle),
    the reported S2 matrix is upper-triangular by SALib convention, ranked pairs are
    a subset of resolved pairs, and each ranked pair really is significantly positive
    (S2 > S2_conf)."""
    inp = DesignInputs()
    u = interaction_analysis(DV, inp, n_base=32)
    assert u["second_order"] is True
    for key in ("MTOW", "LD", "hover"):
        ia = u[f"{key}_interactions"]
        M = np.array(ia["S2_matrix"], dtype=float)
        D = len(u["inputs"])
        assert M.shape == (D, D)
        # SALib stores S2 only in the strict upper triangle; the rest is NaN.
        for i in range(D):
            for j in range(i + 1):
                assert not np.isfinite(M[i, j])            # diagonal + lower = NaN
        for i in range(D):
            for j in range(i + 1, D):
                assert np.isfinite(M[i, j])                # upper = finite estimate
        # Ranked pairs are resolved, positive, and exceed their own confidence.
        resolved_set = {tuple(p["pair"]) for p in ia["pairs"] if p["resolved"]}
        for p in ia["ranked_pairs"]:
            assert p["resolved"] is True
            assert tuple(p["pair"]) in resolved_set
            assert p["S2"] > p["S2_conf"]                  # significantly positive
        # Ranking is by descending |S2|.
        s2s = [abs(p["S2"]) for p in ia["ranked_pairs"]]
        assert s2s == sorted(s2s, reverse=True)
        # No UNresolved pair leaks into the ranking.
        for p in ia["pairs"]:
            if not p["resolved"]:
                assert p not in ia["ranked_pairs"]


def test_vehicle_additivity_diagnostics_present():
    """Vehicle run: additivity block is present for every output and internally
    consistent (S1_plus_S2 == sum_S1 + sum_S2, total_interaction == sum_ST - sum_S1),
    and all Sobol totals are finite."""
    inp = DesignInputs()
    u = interaction_analysis(DV, inp, n_base=32)
    for key in ("MTOW", "LD", "hover"):
        add = u[f"{key}_interactions"]["additivity"]
        for k in ("sum_S1", "sum_S2", "sum_ST", "S1_plus_S2", "total_interaction"):
            assert k in add and np.isfinite(add[k])
        assert abs(add["S1_plus_S2"] - (add["sum_S1"] + add["sum_S2"])) < 1e-9
        assert abs(add["total_interaction"] - (add["sum_ST"] - add["sum_S1"])) < 1e-9
    # Total-order indices still reported and finite (backward-compat keys intact).
    assert all(np.isfinite(v) for v in u["MTOW_sobol_total"].values())
    assert len(u["MTOW_sobol_total"]) == len(u["inputs"])


def test_backward_compatible_default_off():
    """Default second_order=False keeps the original dict shape (no *_interactions
    keys) so existing callers (dossier.py, smoke test) are unaffected."""
    inp = DesignInputs()
    u = uncertainty_analysis(DV, inp, n_base=8)
    assert "MTOW_interactions" not in u
    assert u["second_order"] is False
    assert u["MTOW_kg"]["std"] > 0
    assert len(u["MTOW_sobol_total"]) == len(u["inputs"])


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
