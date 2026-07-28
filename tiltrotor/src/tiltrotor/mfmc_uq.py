"""Multi-Fidelity Monte Carlo (MFMC) uncertainty quantification.

`uq.py` propagates input uncertainty with a SINGLE fidelity (SALib/Saltelli on the
one `evaluate` model). But the tool has a genuine fidelity HIERARCHY — cheap
NeuralFoil vs expensive XFOIL for the section aero, VLM vs RANS, 1-D beam vs 3-D
FEM. MFMC exploits that hierarchy: it combines a cheap, high-throughput model with
a few runs of the expensive, trusted model through a CONTROL-VARIATE correction to
estimate the mean of a scalar quantity of interest (QoI) at a fraction of the cost
of an all-high-fidelity Monte-Carlo (MC) estimate — while remaining UNBIASED for
the high-fidelity mean (the cheap model's bias is cancelled, only its *correlation*
is exploited). This is the NASA-STD-7009 credibility upgrade over `uq.py`: a
variance-reduced, provably unbiased mean estimate with a rigorous error bar.

Reference
---------
B. Peherstorfer, K. Willcox, M. Gunzburger, "Optimal model management for
multifidelity Monte Carlo estimation," SIAM J. Sci. Comput. 38(5), A3163-A3194
(2016).  All equation numbers below refer to that paper.

Setup
-----
L models f_1, ..., f_k for one scalar QoI, ordered by DECREASING Pearson
correlation with the trusted high-fidelity model f_1:

    rho_1 = 1 >= |rho_2| >= ... >= |rho_k|,   rho_{k+1} := 0   (convention),

with evaluation costs w_1 > 0, ..., w_k > 0 (typically w_1 >> w_2 >> ...) and
output standard deviations sigma_i. f_1 is the model whose mean we actually want;
the others are cheaper surrogates used only as control variates.

Estimator (eq. 3.3).  With per-model sample counts m_1 <= m_2 <= ... <= m_k drawn
so that the first m_{i-1} of model i's m_i inputs are SHARED with the level above
(NESTED sampling — this is what cancels the surrogate bias and makes the estimator
unbiased),

    s_hat = ybar_1^{(m_1)} + sum_{i=2}^{k} alpha_i ( ybar_i^{(m_i)} - ybar_i^{(m_{i-1})} )

where ybar_i^{(m)} is the sample mean of the first m evaluations of model i.
E[s_hat] = E[f_1] for ANY alpha_i (each control term has zero mean because the two
sub-means estimate the same E[f_i]), so the estimator is unbiased regardless of how
good the surrogate is; a poor surrogate only fails to REDUCE variance.

Optimal management (Theorem 3.4).  The variance-minimising choices are

    alpha_i* = rho_i sigma_1 / sigma_i                                     (coeffs)
    r_i*     = sqrt( w_1 (rho_i^2 - rho_{i+1}^2) / ( w_i (1 - rho_2^2) ) )  (ratios)
    m_1      = p / (sum_i w_i r_i),   m_i = r_i m_1                    (budget p)

The estimator variance (eq. 3.4), for GENERAL coefficients, is

    Var[s_hat] = sigma_1^2/m_1
               + sum_{i=2}^{k} (1/m_{i-1} - 1/m_i)( alpha_i^2 sigma_i^2
                                                    - 2 alpha_i rho_i sigma_1 sigma_i ).

Model i is worth including only if the ratios stay increasing (Lemma 3.5):
    w_{i-1}/w_i > (rho_{i-1}^2 - rho_i^2) / (rho_i^2 - rho_{i+1}^2).

--------------------------------------------------------------------------------
Two-fidelity derivation (hand-checked; this is the case the airfoil driver uses)
--------------------------------------------------------------------------------
k = 2: trusted f_1, surrogate f_2, rho := rho_2 = corr(f_1, f_2), rho_3 = 0.

  * Coefficient:  alpha_2* = rho sigma_1 / sigma_2.
  * Ratio:        r_2* = sqrt( w_1 rho^2 / ( w_2 (1 - rho^2) ) )
                       = sqrt( (w_1/w_2) * rho^2/(1 - rho^2) ).
  * Allocation:   p = w_1 m_1 + w_2 m_2 = m_1 (w_1 + w_2 r_2)
                  => m_1 = p/(w_1 + w_2 r_2),   m_2 = r_2 m_1.
  * Variance:     substitute alpha_2* into eq. 3.4; the control bracket collapses to
                  alpha_2^2 sigma_2^2 - 2 alpha_2 rho sigma_1 sigma_2 = -rho^2 sigma_1^2, so
                  Var[s_hat] = sigma_1^2 [ (1 - rho^2)/m_1 + rho^2/m_2 ].
                  (rho -> 1, m_2 -> inf  =>  Var -> 0; rho -> 0  =>  Var -> sigma_1^2/m_1,
                  i.e. it degrades gracefully to plain MC on f_1.)
  * Benchmark:    an all-high-fidelity MC with the SAME budget p affords m = p/w_1
                  samples, Var_MC = sigma_1^2 w_1 / p.
  * Reduction:    dividing and inserting r_2* gives the closed form
                  Var[s_hat]/Var_MC = ( sqrt(1 - rho^2) + sqrt(w_2/w_1) * rho )^2   (*)
                  which is < 1 whenever rho > 2c/(1+c^2) with c = sqrt(w_2/w_1);
                  for a cheap (w_2 << w_1), well-correlated (rho -> 1) surrogate it is
                  tiny — e.g. rho = 0.998, w_2/w_1 = 1/300 gives ratio ~ 0.014, an ~70x
                  variance reduction (equivalently ~70x cheaper to reach a given
                  accuracy than hi-fi-only MC).  Eq. (*) is `variance_reduction_ratio`
                  and equals the general Theorem-3.4 optimum specialised to k = 2.

The general (any-k) forms are implemented below; the airfoil driver instantiates
k = 2 with f_1 = XFOIL (real 2-D viscous) and f_2 = NeuralFoil (differentiable
surrogate of XFOIL), the tool's existing airfoil fidelity pair.

Pure NumPy for the estimator maths; AeroSandbox / XFOIL are imported lazily only by
the concrete airfoil driver, so the estimator + its synthetic test run with no
binaries. Deterministic throughout: every random draw goes through an explicit
`np.random.default_rng(seed)` — never time-seeded.
"""
from __future__ import annotations

from typing import Callable, Sequence

import numpy as np

# ----------------------------------------------------------------------------
# Core MFMC maths (model-agnostic; all equation refs are Peherstorfer et al. 2016)
# ----------------------------------------------------------------------------

def optimal_control_variate_coeffs(sigmas: Sequence[float],
                                   correlations: Sequence[float]) -> np.ndarray:
    """Optimal control-variate coefficients alpha_i* = rho_i sigma_1/sigma_i (Thm 3.4).

    alpha_1 is set to 1 (the high-fidelity term carries no coefficient); alpha_i for
    i >= 2 scales each surrogate's control term to minimise the estimator variance.
    """
    sig = np.asarray(sigmas, dtype=float)
    rho = np.asarray(correlations, dtype=float)
    alpha = np.ones_like(sig)
    for i in range(1, len(sig)):
        alpha[i] = rho[i] * sig[0] / sig[i]
    return alpha


def optimal_sample_ratios(costs: Sequence[float],
                          correlations: Sequence[float]) -> np.ndarray:
    """Optimal per-model sample ratios r_i* = m_i/m_1 (Theorem 3.4, eq. 3.x).

        r_1 = 1,
        r_i = sqrt( w_1 (rho_i^2 - rho_{i+1}^2) / ( w_i (1 - rho_2^2) ) ),  i >= 2,

    with the convention rho_{k+1} = 0. Requires the models to be ordered by
    non-increasing |rho| (so every rho_i^2 - rho_{i+1}^2 >= 0).
    """
    w = np.asarray(costs, dtype=float)
    rho = np.asarray(correlations, dtype=float)
    k = len(w)
    if k < 2:
        return np.ones(k)
    denom = w * (1.0 - rho[1] ** 2)
    r = np.ones(k)
    for i in range(1, k):
        rho_next_sq = rho[i + 1] ** 2 if i + 1 < k else 0.0
        r[i] = np.sqrt(w[0] * (rho[i] ** 2 - rho_next_sq) / denom[i])
    return r


def selection_condition_ok(costs: Sequence[float],
                           correlations: Sequence[float]) -> bool:
    """Lemma 3.5 test: are the surrogates ordered/priced so MFMC keeps m_i increasing?

        w_{i-1}/w_i > (rho_{i-1}^2 - rho_i^2)/(rho_i^2 - rho_{i+1}^2)   for all i >= 2.

    If this holds the optimal r_i are strictly increasing (m_1 <= m_2 <= ...), which
    is required for the closed-form allocation to be the true optimum.
    """
    w = np.asarray(costs, dtype=float)
    rho = np.asarray(correlations, dtype=float)
    k = len(w)
    for i in range(1, k):
        num = rho[i - 1] ** 2 - rho[i] ** 2
        rho_next_sq = rho[i + 1] ** 2 if i + 1 < k else 0.0
        den = rho[i] ** 2 - rho_next_sq
        if den <= 0:
            return False
        if not (w[i - 1] / w[i] > num / den):
            return False
    return True


def optimal_allocation(costs: Sequence[float], correlations: Sequence[float],
                       budget: float, m1_floor: int = 2) -> dict:
    """Closed-form MFMC sample allocation for a total cost `budget` (eq. 3.x).

    m_1 = budget / (sum_i w_i r_i), m_i = round(r_i m_1), enforcing m_1 >= m1_floor and
    a non-decreasing sequence m_1 <= m_2 <= ... (integer rounding can otherwise flip a
    near-tie). Returns the ratios, integer counts, and the realised cost sum_i w_i m_i
    (which differs slightly from `budget` after rounding).
    """
    w = np.asarray(costs, dtype=float)
    r = optimal_sample_ratios(costs, correlations)
    m1 = budget / float(w @ r)
    m1 = max(float(m1_floor), m1)
    m = np.maximum(m1_floor, np.round(r * m1)).astype(int)
    m[0] = max(m[0], m1_floor)
    for i in range(1, len(m)):                     # enforce nested/monotone counts
        m[i] = max(m[i], m[i - 1])
    return {"ratios": r, "m": m, "realized_cost": float(w @ m)}


def estimator_variance(sigmas: Sequence[float], correlations: Sequence[float],
                       m: Sequence[int], alphas: Sequence[float] | None = None) -> float:
    """Variance of the MFMC estimator for counts `m` and coefficients `alphas` (eq. 3.4).

        Var = sigma_1^2/m_1
            + sum_{i>=2} (1/m_{i-1} - 1/m_i)(alpha_i^2 sigma_i^2 - 2 alpha_i rho_i sigma_1 sigma_i).

    With the optimal alphas this reduces (k=2) to sigma_1^2[(1-rho^2)/m_1 + rho^2/m_2].
    Since the estimator is unbiased, this variance IS its mean-squared error.
    """
    sig = np.asarray(sigmas, dtype=float)
    rho = np.asarray(correlations, dtype=float)
    mm = np.asarray(m, dtype=float)
    a = optimal_control_variate_coeffs(sig, rho) if alphas is None else np.asarray(alphas, float)
    var = sig[0] ** 2 / mm[0]
    for i in range(1, len(sig)):
        var += (1.0 / mm[i - 1] - 1.0 / mm[i]) * (
            a[i] ** 2 * sig[i] ** 2 - 2.0 * a[i] * rho[i] * sig[0] * sig[i]
        )
    return float(var)


def mc_variance_equal_cost(sigma1: float, w1: float, cost: float) -> float:
    """Variance of a plain high-fidelity MC estimator that spends the same `cost`.

    It affords m = cost/w1 samples of f_1, so Var_MC = sigma1^2 / m = sigma1^2 w1 / cost.
    This is the honest, equal-budget benchmark MFMC is judged against.
    """
    return float(sigma1 ** 2 * w1 / cost)


def variance_reduction_ratio(costs: Sequence[float],
                             correlations: Sequence[float]) -> float:
    """Theoretical optimal MFMC/MC variance ratio at equal budget (Cor. 3.5 / eq. 3.9):

        ratio = ( sum_{i=1}^{k} sqrt( (w_i/w_1)(rho_i^2 - rho_{i+1}^2) ) )^2 ,

    with rho_1 = 1, rho_{k+1} = 0. For k = 2 this is (sqrt(1-rho^2) + sqrt(w_2/w_1) rho)^2,
    matching the hand derivation in the module docstring. < 1 means MFMC wins; 1/ratio
    is both the variance-reduction factor and the cost saving to reach a given accuracy.
    """
    w = np.asarray(costs, dtype=float)
    rho = np.asarray(correlations, dtype=float)
    k = len(w)
    s = 0.0
    for i in range(k):
        rho_next_sq = rho[i + 1] ** 2 if i + 1 < k else 0.0
        s += np.sqrt((w[i] / w[0]) * (rho[i] ** 2 - rho_next_sq))
    return float(s ** 2)


# ----------------------------------------------------------------------------
# General estimator driver (any list of (model, cost) levels + an input sampler)
# ----------------------------------------------------------------------------
# A "model" is a callable f(x) -> float mapping ONE input sample x (whatever the
# sampler yields per row) to the scalar QoI. A "sampler" is sampler(n, rng) -> array
# of n input samples (rows). Models must be listed high-fidelity FIRST.

def estimate_statistics(models: Sequence[tuple[Callable, float]],
                        sampler: Callable, n_pilot: int, rng) -> dict:
    """Pilot stage: evaluate ALL models on shared inputs to estimate sigma_i and rho_i.

    Columns where any model returned non-finite (e.g. an unconverged hi-fi point) are
    dropped so the correlation/variance estimates stay clean. Correlations are Pearson
    against the high-fidelity model (rho_1 = 1 by construction).
    """
    X = sampler(n_pilot, rng)
    Y = np.array([[float(f(x)) for x in X] for (f, _w) in models])   # (k, n_pilot)
    ok_cols = np.all(np.isfinite(Y), axis=0)
    Yf = Y[:, ok_cols]
    k = len(models)
    sig = Yf.std(axis=1, ddof=1)
    rho = np.ones(k)
    for i in range(1, k):
        rho[i] = float(np.corrcoef(Yf[0], Yf[i])[0, 1])
    return {"sigmas": sig, "correlations": rho, "pilot_values": Yf,
            "n_used": int(ok_cols.sum())}


def _nested_mean(values: np.ndarray, m: int) -> float:
    """Mean of the first m entries, skipping any non-finite (robust to rare NaN)."""
    v = np.asarray(values[:m], dtype=float)
    v = v[np.isfinite(v)]
    return float(v.mean()) if v.size else float("nan")


def mfmc_estimate(models: Sequence[tuple[Callable, float]], sampler: Callable,
                  budget: float, n_pilot: int = 16, seed: int = 0,
                  m1_floor: int = 2, stats: dict | None = None) -> dict:
    """Run the full MFMC estimator and return mean, variance, CI, and diagnostics.

    Models are (callable, cost) pairs, HIGH-FIDELITY FIRST. `budget` is a total cost in
    the SAME units as the costs (normalise costs so w_1 = 1 and `budget` is then a count
    of hi-fi-equivalent evaluations). If `stats` (dict with 'sigmas','correlations') is
    given the pilot stage is skipped and those known statistics are used — used by the
    synthetic test to check the variance formula against a fixed, known allocation.

    Unbiasedness is preserved by drawing the estimator's samples INDEPENDENTLY of the
    pilot samples (different rng stream), so the coefficients/allocation are independent
    of the data they are applied to.
    """
    k = len(models)
    w = np.array([c for (_f, c) in models], dtype=float)

    if stats is None:
        rng_pilot = np.random.default_rng(seed)
        st = estimate_statistics(models, sampler, n_pilot, rng_pilot)
        sig, rho = st["sigmas"], st["correlations"]
        n_pilot_used = st["n_used"]
    else:
        sig = np.asarray(stats["sigmas"], dtype=float)
        rho = np.asarray(stats["correlations"], dtype=float)
        n_pilot_used = None

    alloc = optimal_allocation(w, rho, budget, m1_floor)
    m = alloc["m"]
    alphas = optimal_control_variate_coeffs(sig, rho)

    # Estimator samples: independent stream from the pilot (unbiasedness).
    rng_est = np.random.default_rng(seed + 10_000_019)
    X = sampler(int(m[-1]), rng_est)

    mean_full = np.zeros(k)
    mean_prev = np.zeros(k)
    for i, (f, _c) in enumerate(models):
        yi = np.array([float(f(x)) for x in X[: int(m[i])]], dtype=float)
        mean_full[i] = _nested_mean(yi, int(m[i]))
        if i > 0:
            mean_prev[i] = _nested_mean(yi, int(m[i - 1]))

    s_hat = mean_full[0]
    for i in range(1, k):
        s_hat += alphas[i] * (mean_full[i] - mean_prev[i])

    var = estimator_variance(sig, rho, m, alphas)
    realized_cost = alloc["realized_cost"]
    mc_var = mc_variance_equal_cost(sig[0], w[0], realized_cost)
    half_ci = 1.96 * np.sqrt(var)
    ratio = var / mc_var if mc_var > 0 else float("nan")

    return {
        "mean": float(s_hat),
        "variance": float(var),
        "std_error": float(np.sqrt(var)),
        "ci95": (float(s_hat - half_ci), float(s_hat + half_ci)),
        "ci95_halfwidth": float(half_ci),
        "sigmas": sig, "correlations": rho, "alphas": alphas,
        "ratios": alloc["ratios"], "m": m, "costs": w,
        "realized_cost": realized_cost,
        "mc_variance_equal_cost": mc_var,
        "var_reduction_ratio_realized": float(ratio),
        "var_reduction_factor_realized": float(1.0 / ratio) if ratio > 0 else float("inf"),
        "var_reduction_ratio_optimal": variance_reduction_ratio(w, rho),
        "cost_to_match_accuracy_hifi_only": mc_variance_equal_cost(sig[0], w[0], var) if var > 0 else float("inf"),
        "selection_ok": selection_condition_ok(w, rho),
        "n_pilot_used": n_pilot_used,
    }


def hifi_reference_mc(hi_model: Callable, sampler: Callable, n: int, seed: int) -> dict:
    """Plain high-fidelity Monte-Carlo mean of the QoI (the ground-truth benchmark).

    Independent unbiased estimate of E[f_1] using n samples of the trusted model only;
    used by the test to check MFMC unbiasedness. Returns the mean and the variance OF
    THE MEAN (s^2/n_used) so the two estimators can be compared with proper error bars.
    """
    rng = np.random.default_rng(seed)
    X = sampler(n, rng)
    y = np.array([float(hi_model(x)) for x in X], dtype=float)
    y = y[np.isfinite(y)]
    mean = float(y.mean())
    var_of_mean = float(y.var(ddof=1) / len(y))
    return {"mean": mean, "variance_of_mean": var_of_mean, "n_used": int(len(y)),
            "std": float(y.std(ddof=1))}


# ----------------------------------------------------------------------------
# Concrete driver: airfoil drag coefficient cd at the cruise operating point
# ----------------------------------------------------------------------------
# QoI  : section drag coefficient cd of the design airfoil at a cruise operating
#        point, as a function of two aleatory inputs.
# LOW  : NeuralFoil (differentiable neural surrogate of XFOIL; ~2 ms/call, pure Py).
# HIGH : XFOIL (MIT real 2-D viscous panel code; external binary, ~0.5 s/call).
# Both are the tool's OWN airfoil analyses (aero.py/optimize_airfoil.py use NeuralFoil;
# verify.py/optimize_airfoil.py use XFOIL) — re-used here, not re-implemented.

CRUISE_AIRFOIL = "naca4412"      # tool's default cambered UAV section (config default DV)
CRUISE_ALPHA_DEG = 3.0           # nominal cruise angle of attack (~ design cl ~ 0.8 at this Re)
CRUISE_SPEED_MS = 20.0           # Mission.cruise_speed_ms default (config.py)
CRUISE_CHORD_M = 0.24            # representative mean chord (span 2.0 m, AR ~9 -> MAC ~0.22-0.24)
CRUISE_ALT_M = 0.0               # ISA sea level (Mission.altitude_m default)

# Uncertain (aleatory) inputs — labelled ranges with a one-line basis, mirroring
# uq.py's UNCERTAIN list. Sampled UNIFORMLY over each range (as in uq.py).
#   alpha : cruise trim angle drifts with weight/CG/gust  -> nominal +/- 1.5 deg
#   Re    : speed / altitude / chord spread (rho, V, c)   -> nominal +/- 15 %
UNCERTAIN = [
    ("alpha_deg", CRUISE_ALPHA_DEG - 1.5, CRUISE_ALPHA_DEG + 1.5),   # AoA +/- 1.5 deg
    ("Re_frac", 0.85, 1.15),                                        # Reynolds +/- 15 %
]

# Documented default relative cost (XFOIL call / NeuralFoil call). Measured on this
# machine at ~317 (0.57 s vs 1.8 ms); `measure_airfoil_costs` re-times on demand, but
# tests use this fixed value so the allocation is deterministic and machine-independent.
DEFAULT_COST_RATIO_XFOIL_OVER_NEURALFOIL = 300.0

SEED = 20260710                  # fixed session seed (never time-based)


def _reynolds_nominal() -> float:
    import aerosandbox as asb
    atmo = asb.Atmosphere(altitude=CRUISE_ALT_M)
    rho = float(atmo.density())
    mu = float(atmo.dynamic_viscosity())
    return rho * CRUISE_SPEED_MS * CRUISE_CHORD_M / mu


def _mach_nominal() -> float:
    import aerosandbox as asb
    atmo = asb.Atmosphere(altitude=CRUISE_ALT_M)
    return CRUISE_SPEED_MS / float(atmo.speed_of_sound())


def make_airfoil_sampler(airfoil: str = CRUISE_AIRFOIL):
    """Return sampler(n, rng) -> (n, 2) array of [alpha_deg, Re] aleatory input samples.

    Re is drawn as a fraction of the nominal cruise Reynolds number so the +/-15% range
    is airfoil/altitude independent. Uniform draws (matching uq.py); rng is caller-owned
    so the pilot and estimator streams stay independent and seeded.
    """
    Re_nom = _reynolds_nominal()

    def sampler(n: int, rng) -> np.ndarray:
        alpha = rng.uniform(UNCERTAIN[0][1], UNCERTAIN[0][2], size=n)
        re = Re_nom * rng.uniform(UNCERTAIN[1][1], UNCERTAIN[1][2], size=n)
        return np.column_stack([alpha, re])

    return sampler


def make_airfoil_models(airfoil: str = CRUISE_AIRFOIL,
                        cost_ratio: float = DEFAULT_COST_RATIO_XFOIL_OVER_NEURALFOIL,
                        xfoil_timeout: float = 60.0):
    """Build the (high-fi XFOIL, low-fi NeuralFoil) model pair for the cd QoI.

    Returns [(xfoil_cd, w_hi), (neuralfoil_cd, w_lo)] with costs NORMALISED so the
    high-fidelity cost is 1.0 (budget is then in hi-fi-equivalent evaluations) and
    w_lo = 1/cost_ratio. Both callables take one input row [alpha_deg, Re] and return cd.
    Returns None if XFOIL is unavailable so callers can skip cleanly.
    """
    import aerosandbox as asb
    from .airfoils import resolve
    from .verify import XFOIL_CMD, binaries_available

    if not binaries_available():
        return None

    af = resolve(airfoil)
    mach = _mach_nominal()

    def neuralfoil_cd(x) -> float:
        alpha, Re = float(x[0]), float(x[1])
        aero = af.get_aero_from_neuralfoil(alpha=alpha, Re=Re, mach=mach)
        return float(np.array(aero["CD"]).squeeze())

    def xfoil_cd(x) -> float:
        # Real 2-D viscous cd at (alpha, Re): run a short local alpha bracket in ONE
        # XFOIL subprocess and interpolate cd at the sampled alpha (robust to the odd
        # non-converged point; mirrors verify.py's sweep-and-interpolate approach).
        alpha, Re = float(x[0]), float(x[1])
        xf = asb.XFoil(airfoil=af, Re=Re, mach=mach,
                       xfoil_command=str(XFOIL_CMD), timeout=xfoil_timeout)
        for bracket in (np.array([-1.0, -0.5, 0.0, 0.5, 1.0]),      # tight, then wider
                        np.array([-2.0, -1.0, 0.0, 1.0, 2.0])):
            r = xf.alpha(alpha + bracket)
            a = np.asarray(r["alpha"], float)
            cd = np.asarray(r["CD"], float)
            ok = np.isfinite(a) & np.isfinite(cd)
            if ok.sum() >= 2:
                order = np.argsort(a[ok])
                return float(np.interp(alpha, a[ok][order], cd[ok][order]))
        return float("nan")

    return [(xfoil_cd, 1.0), (neuralfoil_cd, 1.0 / cost_ratio)]


def measure_airfoil_costs(airfoil: str = CRUISE_AIRFOIL, n_time: int = 4) -> dict:
    """Time one representative call of each model to set a data-driven cost ratio.

    Returns per-call medians (s) and the XFOIL/NeuralFoil ratio. Timing is noisy; the
    driver clamps the ratio to a sane band and falls back to the documented default,
    while tests pass the fixed default so their allocation is reproducible.
    """
    import time
    import aerosandbox as asb
    from .airfoils import resolve
    from .verify import XFOIL_CMD, binaries_available

    if not binaries_available():
        return {"available": False}
    af = resolve(airfoil)
    mach = _mach_nominal()
    Re = _reynolds_nominal()

    def nf():
        af.get_aero_from_neuralfoil(alpha=3.0, Re=Re, mach=mach)

    def xf():
        x = asb.XFoil(airfoil=af, Re=Re, mach=mach, xfoil_command=str(XFOIL_CMD), timeout=60)
        x.alpha(3.0 + np.array([-1.0, -0.5, 0.0, 0.5, 1.0]))

    nf(); xf()                                       # warmup (weight load / subprocess)
    tn = []
    for _ in range(n_time):
        t0 = time.perf_counter(); nf(); tn.append(time.perf_counter() - t0)
    tx = []
    for _ in range(n_time):
        t0 = time.perf_counter(); xf(); tx.append(time.perf_counter() - t0)
    w_nf, w_xf = float(np.median(tn)), float(np.median(tx))
    ratio = w_xf / w_nf if w_nf > 0 else DEFAULT_COST_RATIO_XFOIL_OVER_NEURALFOIL
    return {"available": True, "w_neuralfoil_s": w_nf, "w_xfoil_s": w_xf, "ratio": ratio}


def airfoil_cd_mfmc(budget_hifi_equiv: float = 20.0, n_pilot: int = 16,
                    airfoil: str = CRUISE_AIRFOIL, seed: int = SEED,
                    cost_ratio: float | None = None) -> dict | None:
    """Concrete MFMC UQ of the cruise section-cd QoI (XFOIL high-fi, NeuralFoil low-fi).

    `budget_hifi_equiv` is the total budget expressed in high-fidelity-equivalent
    evaluations (costs are normalised so w_hi = 1). If `cost_ratio` is None a live
    timing sets it (clamped to [50, 3000], else the documented default). Returns None if
    XFOIL is unavailable. This is the report `generate.py` can drop in directly.
    """
    if cost_ratio is None:
        t = measure_airfoil_costs(airfoil)
        cost_ratio = (min(3000.0, max(50.0, t["ratio"])) if t.get("available")
                      else DEFAULT_COST_RATIO_XFOIL_OVER_NEURALFOIL)
    models = make_airfoil_models(airfoil, cost_ratio=cost_ratio)
    if models is None:
        return None
    sampler = make_airfoil_sampler(airfoil)
    res = mfmc_estimate(models, sampler, budget=budget_hifi_equiv,
                        n_pilot=n_pilot, seed=seed)
    res["cost_ratio"] = cost_ratio
    res["airfoil"] = airfoil
    res["Re_nominal"] = _reynolds_nominal()
    return res


def _format_report(res: dict) -> str:
    """Human-readable one-screen report of an airfoil-cd MFMC result."""
    rho = res["correlations"][1]
    m = res["m"]
    lo, hi = res["ci95"]
    lines = [
        "MFMC UQ - airfoil cruise drag coefficient cd  (XFOIL hi-fi | NeuralFoil lo-fi)",
        f"  airfoil            : {res['airfoil']}   Re_nominal = {res['Re_nominal']:.3e}   "
        f"alpha ~ {UNCERTAIN[0][1]:.1f}..{UNCERTAIN[0][2]:.1f} deg,  Re +/- 15%",
        f"  correlation rho    : {rho:.4f}   (NeuralFoil vs XFOIL cd)",
        f"  sigma hi / lo      : {res['sigmas'][0]:.2e} / {res['sigmas'][1]:.2e}",
        f"  cost ratio (hi/lo) : {res.get('cost_ratio', float('nan')):.0f}   "
        f"(w_hi=1, w_lo={res['costs'][1]:.2e})",
        f"  cv coeff alpha_2   : {res['alphas'][1]:.4f}   (= rho sigma_hi/sigma_lo)",
        f"  allocation m       : hi={m[0]}  lo={m[1]}   (ratio r_2={res['ratios'][1]:.1f})",
        f"  realized cost      : {res['realized_cost']:.2f} hi-fi-equiv evals",
        f"  MFMC mean cd       : {res['mean']:.5f}  +/- {res['ci95_halfwidth']:.5f} (95%)",
        f"  95% CI             : [{lo:.5f}, {hi:.5f}]",
        f"  MFMC est. variance : {res['variance']:.3e}",
        f"  equal-cost MC var  : {res['mc_variance_equal_cost']:.3e}",
        f"  variance reduction : {res['var_reduction_factor_realized']:.1f}x  "
        f"(ratio {res['var_reduction_ratio_realized']:.4f}; "
        f"theory-optimal {res['var_reduction_ratio_optimal']:.4f})",
        f"  => same accuracy hi-fi-only MC would cost "
        f"{res['cost_to_match_accuracy_hifi_only']:.1f} XFOIL evals vs "
        f"{res['realized_cost']:.1f} here "
        f"({res['cost_to_match_accuracy_hifi_only']/res['realized_cost']:.1f}x cheaper)",
        f"  Lemma-3.5 selection OK: {res['selection_ok']}",
    ]
    return "\n".join(lines)


if __name__ == "__main__":  # pragma: no cover
    import sys
    from .verify import binaries_available

    print("=" * 78)
    if not binaries_available():
        print("XFOIL binary not found (bin/xfoil.exe) - airfoil MFMC driver skipped.")
        print("The estimator maths + synthetic test still run; see tests/test_mfmc.py.")
        sys.exit(0)

    res = airfoil_cd_mfmc(budget_hifi_equiv=20.0, n_pilot=16)
    print(_format_report(res))
    print("=" * 78)
