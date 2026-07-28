"""Multi-Fidelity Monte Carlo (MFMC) UQ tests
    run: .venv/Scripts/python.exe tests/test_mfmc.py

No pytest dependency; plain asserts (mirrors test_smoke.py). The XFOIL-backed tests
skip cleanly when bin/xfoil.exe is missing (like test_schedule.py), but the SYNTHETIC
test — which de-risks the estimator against exact hand math — always runs.

These tests verify the two properties that MAKE MFMC correct:
  (1) UNBIASEDNESS   - the MFMC mean agrees with a direct high-fidelity MC mean.
  (2) VARIANCE REDUCTION - MFMC estimator variance < equal-cost single-fidelity MC.
plus a pure-analytic sanity test where alpha, the allocation, and the variance-
reduction formula are checked against closed-form hand calculations, and the
predicted estimator variance is confirmed against the EMPIRICAL variance over many
repeated (differently-seeded) estimator evaluations.
"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor import mfmc_uq as mf


# ---------------------------------------------------------------------------
# (A) SYNTHETIC: two analytic Gaussian models of EXACTLY known correlation.
#
#   inputs x = (a, b), a,b ~ iid N(0,1)
#   f_hi(x) = a                         (sigma_1 = 1,  E[f_hi] = 0)
#   f_lo(x) = rho*a + sqrt(1-rho^2)*b   (sigma_2 = 1,  corr(f_hi,f_lo) = rho exactly)
#
# Everything (alpha, ratios, variance, reduction) has a closed form we check by hand.
# ---------------------------------------------------------------------------
RHO = 0.9
W = [1.0, 0.05]                       # cost ratio 20x (cheap surrogate)


def _synthetic_models():
    def f_hi(x):
        return float(x[0])

    def f_lo(x):
        return float(RHO * x[0] + math.sqrt(1.0 - RHO ** 2) * x[1])

    return [(f_hi, W[0]), (f_lo, W[1])]


def _synthetic_sampler(n, rng):
    return rng.standard_normal((n, 2))


def test_synthetic_alpha_and_ratios_match_hand_math():
    """alpha_2, r_2, and the variance-reduction ratio match the closed forms exactly."""
    sig = np.array([1.0, 1.0])
    rho = np.array([1.0, RHO])

    # alpha_2* = rho * sigma_1/sigma_2 = rho
    alphas = mf.optimal_control_variate_coeffs(sig, rho)
    assert abs(alphas[0] - 1.0) < 1e-12
    assert abs(alphas[1] - RHO) < 1e-12

    # r_2* = sqrt( w1 * rho^2 / (w2 * (1 - rho^2)) )
    r_hand = math.sqrt(W[0] * RHO ** 2 / (W[1] * (1.0 - RHO ** 2)))
    r = mf.optimal_sample_ratios(W, rho)
    assert abs(r[0] - 1.0) < 1e-12
    assert abs(r[1] - r_hand) < 1e-9

    # ratio* = (sqrt(1-rho^2) + sqrt(w2/w1)*rho)^2
    ratio_hand = (math.sqrt(1 - RHO ** 2) + math.sqrt(W[1] / W[0]) * RHO) ** 2
    ratio = mf.variance_reduction_ratio(W, rho)
    assert abs(ratio - ratio_hand) < 1e-12
    assert 0.0 < ratio < 1.0                                  # MFMC beats MC here
    assert mf.selection_condition_ok(W, rho)                  # surrogate worth including


def test_synthetic_variance_formula_matches_empirical():
    """Predicted Var[s_hat] (eq. 3.4) matches the empirical variance over many runs,
    and the estimator is empirically unbiased for E[f_hi] = 0."""
    models = _synthetic_models()
    sig = np.array([1.0, 1.0])
    rho = np.array([1.0, RHO])
    stats = {"sigmas": sig, "correlations": rho}
    budget = 30.0

    # Fixed, known allocation (independent of the per-run data) -> clean variance check.
    alloc = mf.optimal_allocation(W, rho, budget)
    m = alloc["m"]
    predicted_var = mf.estimator_variance(sig, rho, m)        # optimal alphas

    n_rep = 600
    estimates = np.empty(n_rep)
    for i in range(n_rep):
        # Different seed per repetition via an INDEX (never time) -> reproducible.
        r = mf.mfmc_estimate(models, _synthetic_sampler, budget=budget,
                             seed=1000 + i, stats=stats)
        estimates[i] = r["mean"]
        assert np.array_equal(r["m"], m)                      # allocation is fixed
        assert abs(r["variance"] - predicted_var) < 1e-12     # returned var == formula

    emp_mean = estimates.mean()
    emp_var = estimates.var(ddof=1)

    # Unbiased: sample mean within ~4 std-errors of the true 0.
    se = math.sqrt(predicted_var / n_rep)
    assert abs(emp_mean - 0.0) < 4.0 * se

    # Variance formula: empirical variance matches prediction (MC error on a variance
    # estimate from 600 samples is ~sqrt(2/599) ~ 5.8%, so 25% is a safe band).
    assert abs(emp_var / predicted_var - 1.0) < 0.25

    # And the reduction is real at the realised allocation.
    mc_var = mf.mc_variance_equal_cost(sig[0], W[0], alloc["realized_cost"])
    assert predicted_var < mc_var
    print(f"  [synthetic] predicted Var={predicted_var:.4e}  empirical Var={emp_var:.4e}  "
          f"mean={emp_mean:+.4f}  reduction={mc_var/predicted_var:.1f}x")


def test_synthetic_degrades_to_mc_when_uncorrelated():
    """Sanity: a useless (rho=0) surrogate makes MFMC collapse to plain MC on f_hi
    (variance-reduction ratio -> 1), never worse."""
    rho0 = np.array([1.0, 0.0])
    ratio = mf.variance_reduction_ratio(W, rho0)
    assert abs(ratio - 1.0) < 1e-12


# ---------------------------------------------------------------------------
# (B) REAL FIDELITY PAIR: airfoil cruise cd, XFOIL (hi) vs NeuralFoil (lo).
#     Skips cleanly when the XFOIL binary is unavailable.
# ---------------------------------------------------------------------------
def _airfoil_setup():
    from tiltrotor import verify
    if not verify.binaries_available():
        print("SKIP test_mfmc airfoil (no bin/xfoil.exe)")
        return None
    # Fixed documented cost ratio so the allocation is deterministic & machine-independent.
    models = mf.make_airfoil_models(cost_ratio=mf.DEFAULT_COST_RATIO_XFOIL_OVER_NEURALFOIL)
    if models is None:
        print("SKIP test_mfmc airfoil (models unavailable)")
        return None
    sampler = mf.make_airfoil_sampler()
    return models, sampler


def test_airfoil_mfmc_unbiased_and_reduces_variance():
    """The whole point, on the real XFOIL/NeuralFoil pair:
      * MFMC mean agrees with a direct XFOIL-only MC mean (unbiasedness), and
      * MFMC estimator variance < equal-cost single-fidelity MC variance,
    with sane correlations / coefficients / allocation.
    """
    setup = _airfoil_setup()
    if setup is None:
        return
    models, sampler = setup

    res = mf.mfmc_estimate(models, sampler, budget=20.0, n_pilot=16, seed=mf.SEED)

    # --- structural sanity -------------------------------------------------
    rho = res["correlations"]
    assert -1.0 <= rho[0] <= 1.0 and -1.0 <= rho[1] <= 1.0     # correlations in [-1,1]
    assert abs(rho[0] - 1.0) < 1e-12                           # hi-fi self-correlation = 1
    assert rho[1] > 0.8                                        # NeuralFoil tracks XFOIL well
    assert np.all(np.isfinite(res["alphas"]))                 # finite cv coefficients
    assert np.all(res["m"] >= 1) and res["m"][0] <= res["m"][1]  # m_1 <= m_2
    assert np.all(res["costs"] > 0.0)                          # positive costs
    assert res["realized_cost"] > 0.0
    assert res["variance"] > 0.0

    # --- variance reduction (ratio < 1) ------------------------------------
    assert res["var_reduction_ratio_realized"] < 1.0
    assert res["variance"] < res["mc_variance_equal_cost"]
    assert res["var_reduction_factor_realized"] > 1.0

    # --- unbiasedness vs a direct high-fidelity MC -------------------------
    # Independent reference (different seed): plain XFOIL-only Monte Carlo mean.
    ref = mf.hifi_reference_mc(models[0][0], sampler, n=48, seed=mf.SEED + 777)
    diff = abs(res["mean"] - ref["mean"])
    # Both are UNBIASED estimates of E[f_hi]; their difference has variance
    # Var_mfmc + Var_ref. Test with a 3-sigma combined bound (robust, deterministic
    # under the fixed seeds). Also report the tighter "within MFMC 95% CI" view.
    combined_sigma = math.sqrt(res["variance"] + ref["variance_of_mean"])
    assert diff < 3.0 * combined_sigma
    in_ci95 = res["ci95"][0] <= ref["mean"] <= res["ci95"][1]

    print(f"  [airfoil] rho={rho[1]:.4f}  alpha2={res['alphas'][1]:.3f}  "
          f"m=(hi {res['m'][0]}, lo {res['m'][1]})")
    print(f"  [airfoil] MFMC mean cd={res['mean']:.5f} +/-{res['ci95_halfwidth']:.5f}  "
          f"XFOIL-MC ref={ref['mean']:.5f} (n={ref['n_used']})  |diff|={diff:.5f}  "
          f"3sigma={3*combined_sigma:.5f}  in_CI95={in_ci95}")
    print(f"  [airfoil] variance reduction {res['var_reduction_factor_realized']:.1f}x "
          f"(ratio {res['var_reduction_ratio_realized']:.4f}); cost to match hi-fi-only "
          f"MC accuracy = {res['cost_to_match_accuracy_hifi_only']:.1f} XFOIL evals vs "
          f"{res['realized_cost']:.1f}")


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
