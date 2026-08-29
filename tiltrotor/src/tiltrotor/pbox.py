"""Probability boxes (p-boxes) — honest EPISTEMIC-uncertainty propagation.

WHY THIS MODULE EXISTS
----------------------
``reliability.py`` Monte-Carlos the design and reports a single *point* failure
probability, e.g. ``P_fail = 3e-8``. To do that it must assign a PRECISE
probability distribution to every input — including inputs we are merely
*ignorant* about, not truly random. The as-printed PLA tensile strength is the
textbook example: different labs, print orientations and rasters report anywhere
from ~30 to ~58.5 MPa (Ezeh & Susmel 2018's re-analysis of the FDM-PLA
literature). We do NOT know a distribution for it; we know a RANGE. Forcing that
epistemic ignorance into (say) a uniform pdf and turning the MC crank fabricates
knowledge we do not have — and prints a failure probability with a decimal point
it has not earned.

The honest treatment (Ferson, Kreinovich, Ginzburg, Myers & Sentz, "Constructing
Probability Boxes and Dempster-Shafer Structures", Sandia SAND2002-4015, 2003)
keeps aleatory (random) and epistemic (ignorance) uncertainty separate. A p-box
bounds the true-but-unknown CDF between two envelopes ``[F_lower, F_upper]``.
Every query then returns an INTERVAL: ``P[failure]`` becomes ``[p_lo, p_hi]`` and
the WIDTH of that interval *is* the epistemic ignorance — not a false point value.

SCOPE (deliberately narrow — the mathematically-exact core)
-----------------------------------------------------------
* p-boxes stored as two QUANTILE arrays on a shared probability grid;
* constructors: degenerate (a known distribution), pure interval, and a normal
  with interval-valued parameters (``parametric_normal``);
* propagation through MONOTONE unary functions (exact), and slice-wise interval
  arithmetic for binary ops (exact for comonotone / interval-times-distribution
  chains — see the caveat on ``binary_op``);
* queries: ``prob_below``, ``quantile``, ``mean_bounds``.
We do NOT implement full Frechet dependency bounds or general Dempster-Shafer
structures — those are out of scope (say so). This is the exact monotone core.

CONVENTION (defined once, used everywhere — read this before the code)
---------------------------------------------------------------------
A p-box is stored as its QUANTILE FUNCTION on a fixed probability grid
``p_grid`` (199 interior levels ``i/200``, ``i = 1..199``). Two arrays:

    ``q_lo[i]``  — quantiles of the UPPER CDF envelope  F_upper(x)
    ``q_hi[i]``  — quantiles of the LOWER CDF envelope  F_lower(x)

The defining p-box fact is ``F_lower(x) <= F_upper(x)`` for all x: the upper CDF
lies to the LEFT, so it reaches any probability level ``p`` at a SMALLER x. Hence
at every ``p`` the upper-CDF quantile is the *lower* number:

    q_lo[i] <= q_hi[i]      (envelope-ordering invariant, tested everywhere)

Mnemonic: "upper CDF = leftmost = reaches p sooner = LOWER quantiles = q_lo".
A larger ``F`` at a threshold means MORE probability mass below it, so for a
failure query ``prob_below(t)`` the upper CDF gives the HIGHER (worse) failure
probability. ``prob_below`` therefore returns ``(p_lower, p_upper)`` with
``p_lower = F_lower(t)`` (from ``q_hi``) and ``p_upper = F_upper(t)`` (from
``q_lo``), and always ``p_lower <= p_upper``.

Worked example (hand-checkable):
    >>> pb = PBox.from_interval(2.0, 5.0)       # pure epistemic [2, 5]
    >>> pb.prob_below(1.0)                       # below the whole box
    (0.0, 0.0)
    >>> pb.prob_below(3.0)                       # inside the box: could be 0 or 1
    (0.0, 1.0)
    >>> pb.prob_below(5.0)                       # at/above the box
    (1.0, 1.0)
    >>> pb.mean_bounds()                         # the mean lies in [2, 5]
    (2.0, 5.0)

References
----------
Ferson et al., "Constructing Probability Boxes and Dempster-Shafer Structures",
Sandia National Laboratories SAND2002-4015 (2003) — p-box definition, the
CDF-envelope bounds, and monotone/arithmetic propagation. Williamson & Downs,
"Probabilistic arithmetic I", Int. J. Approx. Reasoning 4 (1990) 89 — quantile
(slice-wise) arithmetic on cumulative distributions.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.stats import norm, truncnorm

# --- Shared probability grid: 199 interior levels i/200, i = 1..199 ------------
# Interior (never exactly 0 or 1) so quantiles of unbounded distributions stay
# finite. SYMMETRIC about 0.5 (p_grid + p_grid[::-1] == 1), which is what lets a
# decreasing map be applied by reversing the arrays (see apply_monotone).
N_PROB_LEVELS = 199
_P_GRID = np.arange(1, N_PROB_LEVELS + 1, dtype=float) / (N_PROB_LEVELS + 1)


def _cdf_value(p_grid: np.ndarray, q: np.ndarray, t: float) -> float:
    """CDF value F(t) implied by a non-decreasing quantile array ``q`` on ``p_grid``.

    ``q`` is the quantile function sampled at ``p_grid``. Below the smallest stored
    quantile the mass is ~0 (at most 1/(N+1)); at/above the largest it is ~1. In
    between we linearly interpolate the probability level. This handles a CONSTANT
    ``q`` (a step CDF / pure interval) exactly via the two clamp branches:
    ``t < a -> 0``, ``t >= a -> 1``.
    """
    if t < q[0]:
        return 0.0
    if t >= q[-1]:
        return 1.0
    return float(np.interp(t, q, p_grid))


def _interval_binop(a_lo, a_hi, b_lo, b_hi, op: str):
    """Elementwise interval arithmetic: [a_lo,a_hi] (op) [b_lo,b_hi] -> (lo, hi).

    Standard interval arithmetic (Moore): the result endpoints are the min/max
    over the corner combinations. Division requires the denominator interval to
    exclude zero (checked by the caller for the physical chains here).
    """
    a_lo, a_hi = np.asarray(a_lo, float), np.asarray(a_hi, float)
    b_lo, b_hi = np.asarray(b_lo, float), np.asarray(b_hi, float)
    if op == "add":
        return a_lo + b_lo, a_hi + b_hi
    if op == "sub":
        return a_lo - b_hi, a_hi - b_lo
    if op in ("mul", "div"):
        if op == "div":
            b_lo, b_hi = 1.0 / b_hi, 1.0 / b_lo     # reciprocal interval (b excludes 0)
        c1, c2, c3, c4 = a_lo * b_lo, a_lo * b_hi, a_hi * b_lo, a_hi * b_hi
        lo = np.minimum(np.minimum(c1, c2), np.minimum(c3, c4))
        hi = np.maximum(np.maximum(c1, c2), np.maximum(c3, c4))
        return lo, hi
    raise ValueError(f"unknown op {op!r}")


@dataclass
class PBox:
    """A probability box: two CDF envelopes stored as quantile arrays.

    Attributes
    ----------
    q_lo : np.ndarray
        Quantiles of the UPPER CDF envelope F_upper (the *lower* numbers).
    q_hi : np.ndarray
        Quantiles of the LOWER CDF envelope F_lower (the *higher* numbers).
    p_grid : np.ndarray
        The shared probability grid the quantiles are sampled on.

    Invariant: ``q_lo <= q_hi`` elementwise (envelope ordering) and both arrays
    are non-decreasing (valid quantile functions). See the module docstring for
    the full convention.
    """
    q_lo: np.ndarray
    q_hi: np.ndarray
    p_grid: np.ndarray = None    # type: ignore[assignment]

    def __post_init__(self):
        if self.p_grid is None:
            self.p_grid = _P_GRID
        self.q_lo = np.asarray(self.q_lo, dtype=float)
        self.q_hi = np.asarray(self.q_hi, dtype=float)
        if self.q_lo.shape != self.q_hi.shape or self.q_lo.shape != self.p_grid.shape:
            raise ValueError("q_lo, q_hi, p_grid must share one shape")
        # Envelope-ordering invariant (tiny tolerance for round-off).
        if np.any(self.q_lo - self.q_hi > 1e-12):
            raise ValueError("p-box invariant violated: q_lo must be <= q_hi")

    # ------------------------------------------------------------------ builders
    @classmethod
    def from_distribution(cls, dist_or_ppf, p_grid: np.ndarray = None) -> "PBox":
        """DEGENERATE p-box (zero epistemic width) from a KNOWN distribution.

        ``dist_or_ppf`` is either a frozen scipy distribution (anything with a
        ``.ppf`` method, e.g. ``scipy.stats.norm(loc, scale)``) or a plain
        callable ``p -> quantile``. Both envelopes equal that quantile function,
        so every query collapses to a point — this is a pure-aleatory input.
        """
        pg = _P_GRID if p_grid is None else np.asarray(p_grid, float)
        ppf = dist_or_ppf.ppf if hasattr(dist_or_ppf, "ppf") else dist_or_ppf
        q = np.asarray(ppf(pg), dtype=float)
        return cls(q.copy(), q.copy(), pg)

    @classmethod
    def from_interval(cls, a: float, b: float, p_grid: np.ndarray = None) -> "PBox":
        """PURE EPISTEMIC p-box for an unknown-but-bounded value in ``[a, b]``.

        The set of ALL distributions supported on ``[a, b]`` has CDF envelopes
        that are step functions: ``F_upper`` steps 0->1 at ``a`` (mass could be as
        far left as ``a``), ``F_lower`` steps at ``b``. As quantiles that is the
        constant arrays ``q_lo = a`` (upper CDF) and ``q_hi = b`` (lower CDF).
        """
        if a > b:
            raise ValueError(f"from_interval needs a <= b, got [{a}, {b}]")
        pg = _P_GRID if p_grid is None else np.asarray(p_grid, float)
        return cls(np.full_like(pg, float(a)), np.full_like(pg, float(b)), pg)

    @classmethod
    def parametric_normal(cls, mean_interval, std_interval,
                          p_grid: np.ndarray = None) -> "PBox":
        """Normal with INTERVAL-valued parameters ``mu in [mu_lo,mu_hi]``,
        ``sigma in [s_lo,s_hi]`` — the p-box is the envelope over that parameter box.

        For a fixed probability ``p`` the normal quantile is
            ``Q(p; mu, sigma) = mu + z_p * sigma``,  ``z_p = Phi^-1(p)``,
        which is LINEAR — hence monotone — in ``mu`` (slope +1) and in ``sigma``
        (slope ``z_p``). A function monotone in each parameter separately attains
        its min/max over a box at the box CORNERS, so the envelope over the whole
        4-corner parameter box equals the min/max over just the four corners:

            * in ``mu``: increasing (slope +1) -> min uses ``mu_lo``, max ``mu_hi``;
            * in ``sigma``: slope is ``z_p``, so the SIGN of ``z_p`` decides:
                - ``z_p >= 0`` (p >= 0.5): increasing -> min ``s_lo``, max ``s_hi``;
                - ``z_p <  0`` (p <  0.5): DECREASING -> min ``s_hi``, max ``s_lo``.

        Therefore
            q_lo(p) = mu_lo + z_p * (s_hi if z_p < 0 else s_lo)
            q_hi(p) = mu_hi + z_p * (s_lo if z_p < 0 else s_hi)
        (proved against a brute-force parameter sweep in test_pbox).
        """
        mu_lo, mu_hi = float(mean_interval[0]), float(mean_interval[1])
        s_lo, s_hi = float(std_interval[0]), float(std_interval[1])
        if mu_lo > mu_hi or s_lo > s_hi or s_lo < 0:
            raise ValueError("need mu_lo<=mu_hi, 0<=s_lo<=s_hi")
        pg = _P_GRID if p_grid is None else np.asarray(p_grid, float)
        z = norm.ppf(pg)
        sig_for_lo = np.where(z < 0, s_hi, s_lo)     # minimise mu + z*sigma
        sig_for_hi = np.where(z < 0, s_lo, s_hi)     # maximise mu + z*sigma
        q_lo = mu_lo + z * sig_for_lo
        q_hi = mu_hi + z * sig_for_hi
        return cls(q_lo, q_hi, pg)

    # --------------------------------------------------------------- propagation
    def apply_monotone(self, f, increasing: bool = True) -> "PBox":
        """Push the p-box through a MONOTONE scalar function ``f`` (EXACT).

        For ``f`` increasing the CDF envelopes transform slice-wise: the new
        quantiles are just ``f`` of the old quantiles (order preserved). For ``f``
        DECREASING the map reverses order, so ``Y = f(X)`` has ``Q_Y(p) =
        f(Q_X(1-p))``: the envelopes SWAP *and* the probability index reflects.
        On the symmetric grid ``1-p`` is the reversed index, so we reverse the
        arrays. Either way the ``q_lo <= q_hi`` invariant is preserved.
        """
        fl = np.asarray(f(self.q_lo), dtype=float)
        fh = np.asarray(f(self.q_hi), dtype=float)
        if increasing:
            return PBox(fl, fh, self.p_grid)
        # decreasing: Q_Y(p) = f(Q_X(1-p)); swap lo/hi and reflect the grid.
        new_lo = np.asarray(f(self.q_hi[::-1]), dtype=float)
        new_hi = np.asarray(f(self.q_lo[::-1]), dtype=float)
        return PBox(new_lo, new_hi, self.p_grid)

    def binary_op(self, other: "PBox", op: str) -> "PBox":
        """Combine two p-boxes with a binary op via SLICE-WISE interval arithmetic.

        At each probability level ``p`` we take the interval ``[q_lo,q_hi]`` of
        each operand and apply interval arithmetic, giving the new envelope
        quantiles. ``op`` in {"add","sub","mul","div"}.

        DEPENDENCE CAVEAT (important, honest scope): the slice-wise (quantile-
        aligned) combination is the COMONOTONE result — it is EXACT when the two
        inputs are perfectly rank-correlated, and it is exact for the special case
        used here of a PURE INTERVAL times/over a distribution (an interval scales
        a distribution's quantiles slice-for-slice). For two genuinely independent
        NON-degenerate distributions it is an APPROXIMATION, not a rigorous bound;
        the rigorous independent/Frechet dependency bounds (Williamson & Downs
        1990; Ferson et al. 2003) are DELIBERATELY OUT OF SCOPE here. The chains
        this module actually builds (interval x scaled aleatory, interval x
        interval) fall in the exact category.
        """
        if not np.array_equal(self.p_grid, other.p_grid):
            raise ValueError("binary_op needs a shared probability grid")
        if op == "div" and np.any(other.q_lo <= 0):
            raise ValueError("div requires a strictly-positive denominator p-box")
        lo, hi = _interval_binop(self.q_lo, self.q_hi, other.q_lo, other.q_hi, op)
        return PBox(lo, hi, self.p_grid)

    # -------------------------------------------------------------------- queries
    def prob_below(self, threshold: float) -> tuple[float, float]:
        """Bounds on ``P[X <= threshold]`` -> ``(p_lower, p_upper)``.

        ``p_upper = F_upper(t)`` (from the lower quantiles ``q_lo``) is the largest
        the probability could be; ``p_lower = F_lower(t)`` (from ``q_hi``) the
        smallest. Always ``p_lower <= p_upper``; the width is the epistemic
        ignorance about that probability.
        """
        p_upper = _cdf_value(self.p_grid, self.q_lo, threshold)
        p_lower = _cdf_value(self.p_grid, self.q_hi, threshold)
        return (p_lower, p_upper)

    def quantile(self, p: float) -> tuple[float, float]:
        """Bounds on the ``p``-quantile -> ``(lo, hi)``.

        Interpolates each envelope's quantile array at ``p`` (clamped to the grid
        range). For a degenerate p-box ``lo == hi`` and, at a grid level, equals
        the stored quantile exactly (used by the analytic degenerate test).
        """
        lo = float(np.interp(p, self.p_grid, self.q_lo))
        hi = float(np.interp(p, self.p_grid, self.q_hi))
        return (lo, hi)

    def mean_bounds(self) -> tuple[float, float]:
        """Bounds on the mean, ``E[X] in [mean_lo, mean_hi]``.

        The mean equals the integral of the quantile function over ``p in [0,1]``.
        We integrate each envelope by the trapezoid rule, extending the grid to
        the ``[0,1]`` endpoints with the edge quantiles (rectangular tails). For a
        pure interval ``[a,b]`` this returns exactly ``(a, b)``.
        """
        grid = np.concatenate(([0.0], self.p_grid, [1.0]))

        def _mean(q):
            vals = np.concatenate(([q[0]], q, [q[-1]]))
            return float(np.trapezoid(vals, grid))

        return (_mean(self.q_lo), _mean(self.q_hi))

    def envelope_ok(self) -> bool:
        """True iff the ``q_lo <= q_hi`` envelope-ordering invariant holds."""
        return bool(np.all(self.q_lo - self.q_hi <= 1e-12))


# ==============================================================================
# CONCRETE APPLICATION — wing safety-factor p-box under epistemic strength +
# aleatory gust load, the honest counterpart to reliability.py's point P_fail.
# ==============================================================================
#
# EPISTEMIC inputs (each an interval, each cited):
#   * printed-PLA coupon tensile strength, [30, 58.5] MPa. Upper 58.5 MPa is the
#     UTS used by Ezeh & Susmel's own datasets (Letcher 2014), cited in
#     fatigue.py. The tool's own conservative config value is 40 MPa
#     (config.MaterialSpec.yield_strength_MPa) and sits INSIDE the interval;
#     ~30 MPa is the low end of the pooled FDM-PLA studies re-analysed by Ezeh &
#     Susmel, "On the fatigue strength of 3D-printed polylactide (PLA)",
#     Additive Manufacturing 22 (2018) 528 (poor-orientation / weak-raster prints).
#   * FDM interlayer/orientation knockdown, [0.45, 0.70], centred on
#     structures.FDM_STRENGTH_KNOCKDOWN = 0.55. The +/-0.10-0.15 spread is the
#     raster/build-orientation scatter of interlayer strength retention reported
#     in the same FDM-PLA literature (Ezeh & Susmel 2018).
#   (Treating strength and knockdown as INDEPENDENT intervals gives the widest
#    envelope; if they are positively correlated in reality the true failure
#    interval is narrower, so this is the conservative direction.)
#
# ALEATORY input:
#   * gust load factor n ~ N(1, sigma_n), sigma_n the moderate-turbulence RMS
#     load factor from turbulence.continuous_turbulence_loads (Dryden PSD), the
#     SAME quantity fatigue.py uses. Truncated to n >= 0 (a load-factor magnitude
#     cannot be negative for this tension-side bending mode); truncnorm
#     renormalisation slightly inflates the upper tail (conservative).
#
# CHAIN (stress is LINEAR in load factor, so we call structures ONCE at n=3.5 and
# scale — no duplicated stress relation):
#   allowable   = strength * knockdown                         (interval x interval)
#   stress(n)   = sigma_per_g * n,  sigma_per_g = sigma(3.5)/3.5   (scaled aleatory)
#   SF          = allowable / stress                           (interval / aleatory)
# Both non-strength factors are positive, so SF is built as
#   allowable * reciprocal(stress); the reciprocal is a DECREASING monotone map
#   (handled by apply_monotone, which reflects the grid), keeping SF's quantile
#   function non-decreasing.

from .loadcases import MANOEUVRE_LIMIT_N as _LOAD_LIMIT_REF   # structures.py's reference n
_PLA_STRENGTH_INTERVAL_MPA = (30.0, 58.5)   # Ezeh & Susmel 2018 pooled FDM-PLA UTS spread
_FDM_KNOCKDOWN_INTERVAL = (0.45, 0.70)      # around structures.FDM_STRENGTH_KNOCKDOWN=0.55


def wing_sf_pbox(dv, inp, res, strength_interval_MPa=_PLA_STRENGTH_INTERVAL_MPA,
                 knockdown_interval=_FDM_KNOCKDOWN_INTERVAL, severity: str = "moderate",
                 sf_threshold: float = 1.0) -> dict:
    """Wing-root safety-factor p-box and the honest ``P[SF < 1]`` INTERVAL.

    Builds SF = (PLA strength [epistemic interval] * FDM knockdown [epistemic
    interval]) / (stress-per-g [from structures.py] * gust load factor n
    [aleatory N(1, sigma_n)]). Returns the SF p-box plus the failure-probability
    interval and the point-value comparison that motivates the whole module.

    Parameters
    ----------
    dv, inp, res : the design, its inputs and the evaluated Result.
    strength_interval_MPa, knockdown_interval : the epistemic input intervals
        (exposed so a caller/test can WIDEN them and watch the ignorance grow).
    severity : turbulence band passed to continuous_turbulence_loads.
    sf_threshold : failure defined as SF < this (default 1.0).

    Returns a dict with the SF p-box, ``p_fail_interval = (p_lo, p_hi)``, the
    collapsed ``p_fail_point`` (epistemic intervals -> their midpoints, same
    aleatory model — self-contained, does NOT call reliability.py), the
    ``comparison`` line, and a references/scope block.
    """
    from . import structures, turbulence

    # --- stress-per-g from the beam model (ONE call at n=3.5, then linear scale)
    sig_3p5 = structures.compute_structures(
        dv, inp, res, load_factor=_LOAD_LIMIT_REF).root_bending_stress_MPa
    sigma_per_g = sig_3p5 / _LOAD_LIMIT_REF                      # MPa per unit load factor

    # --- aleatory gust load factor n ~ N(1, sigma_n) truncated to n >= 0
    loads = turbulence.continuous_turbulence_loads(dv, inp, res, severity=severity)
    sigma_n = loads["sigma_n"]
    a_trunc = (0.0 - 1.0) / sigma_n                              # truncnorm lower bound at n=0
    b_trunc = 50.0                                              # effectively unbounded above
    n_dist = truncnorm(a_trunc, b_trunc, loc=1.0, scale=sigma_n)

    def _sf_pbox_for(strength_iv, knock_iv) -> PBox:
        strength = PBox.from_interval(strength_iv[0], strength_iv[1])
        knock = PBox.from_interval(knock_iv[0], knock_iv[1])
        allowable = strength.binary_op(knock, "mul")            # interval [lo, hi] MPa
        n_box = PBox.from_distribution(n_dist)                  # degenerate aleatory
        stress = n_box.apply_monotone(lambda x: sigma_per_g * x, increasing=True)
        inv_stress = stress.apply_monotone(lambda x: 1.0 / x, increasing=False)
        return allowable.binary_op(inv_stress, "mul")           # SF = allowable / stress

    sf = _sf_pbox_for(strength_interval_MPa, knockdown_interval)  # SF p-box (for queries)

    # --- Failure interval P[SF < sf_threshold], computed ANALYTICALLY from the same
    #     collapsed truncnorm so it is NOT floored by the p-box grid resolution
    #     (~1/N ~ 0.005): deep-tail failure probabilities below that would otherwise
    #     underflow to 0. For a fixed allowable A, SF < c  <=>  n > A/(c*sigma_per_g),
    #     so P_fail(A) = n_dist.sf(A/(c*sigma_per_g)) -- MONOTONE DECREASING in A.
    allow_lo = strength_interval_MPa[0] * knockdown_interval[0]
    allow_hi = strength_interval_MPa[1] * knockdown_interval[1]

    def _p_fail(allowable_MPa: float) -> float:
        n_crit = allowable_MPa / (sf_threshold * sigma_per_g)
        return float(n_dist.sf(n_crit))

    p_hi = _p_fail(allow_lo)                                    # weakest allowable -> most failure
    p_lo = _p_fail(allow_hi)                                    # strongest allowable -> least

    # --- point value: collapse the epistemic intervals to their MIDPOINTS and run
    #     the SAME aleatory model (what an MC pretending to KNOW the strength would
    #     report). Self-contained; no reliability.py MC.
    s_mid = 0.5 * (strength_interval_MPa[0] + strength_interval_MPa[1])
    k_mid = 0.5 * (knockdown_interval[0] + knockdown_interval[1])
    p_point = _p_fail(s_mid * k_mid)
    return {
        "sf_pbox": sf,
        "p_fail_interval": (p_lo, p_hi),
        "p_fail_interval_gridded": sf.prob_below(sf_threshold),   # p-box query (grid-floored)
        "p_fail_point": p_point,
        "epistemic_width": p_hi - p_lo,
        "sf_quantile_median_interval": sf.quantile(0.5),
        "sf_mean_bounds": sf.mean_bounds(),
        "allowable_MPa_interval": (allow_lo, allow_hi),
        "sigma_per_g_MPa": sigma_per_g,
        "sigma_n": sigma_n,
        "strength_interval_MPa": tuple(strength_interval_MPa),
        "knockdown_interval": tuple(knockdown_interval),
        "sf_threshold": sf_threshold,
        "comparison": (
            f"point-value MC (midpoint epistemic) says P_fail = {p_point:.3e}; "
            f"honest epistemic interval is [{p_lo:.3e}, {p_hi:.3e}] "
            f"(width {p_hi - p_lo:.3e} = the epistemic ignorance)."),
        "method": ("p-box: strength[interval] x knockdown[interval] / "
                   "(stress_per_g x n~N(1,sigma_n) truncated>=0). Epistemic inputs "
                   "kept as intervals (Ferson SAND2002-4015); aleatory gust as a "
                   "distribution. Stress from structures.py (linear in load factor, "
                   "called once at n=3.5); sigma_n from turbulence.py (Dryden PSD). "
                   "p_fail_interval is the ANALYTIC truncnorm tail at the interval "
                   "endpoints (resolution-independent); p_fail_interval_gridded is "
                   "the p-box prob_below (agrees where the ~1/N grid resolves it)."),
        "references": ("Ferson, Kreinovich, Ginzburg, Myers & Sentz, SAND2002-4015 "
                       "(2003); Ezeh & Susmel, Additive Manufacturing 22 (2018) 528 "
                       "(FDM-PLA UTS spread ~30-58.5 MPa; knockdown scatter); "
                       "structures.FDM_STRENGTH_KNOCKDOWN=0.55; turbulence.py Dryden "
                       "PSD (MIL-HDBK-1797)."),
        "scope_note": ("Epistemic strength & knockdown treated as INDEPENDENT "
                       "intervals (widest envelope; positive correlation would "
                       "narrow it). Comonotone slice-wise arithmetic is EXACT here "
                       "because allowable is a pure interval scaling an aleatory "
                       "distribution; full Frechet dependency bounds are out of scope."),
    }
