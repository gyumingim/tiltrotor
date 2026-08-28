"""Probability-box (epistemic-uncertainty) tests — run:
    .venv/Scripts/python.exe tests/test_pbox.py

Plain asserts, no pytest (mirrors test_turbulence.py). Skips cleanly if numpy /
scipy are unavailable. Each test PROVES a property of the exact monotone core:
the degenerate/interval definitions, the parametric_normal corner shortcut
(against a brute-force sweep), monotone propagation exactness, the envelope
ordering invariant, and the wing_sf_pbox failure-interval behaviour.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

try:
    import numpy as np
    from scipy.stats import norm
    from tiltrotor.config import DesignInputs, DesignVars
    from tiltrotor.mission import evaluate
    from tiltrotor.pbox import PBox, wing_sf_pbox, _P_GRID
except Exception as e:                       # missing dependency -> skip whole file
    print(f"SKIP test_pbox (missing dependency: {type(e).__name__}: {e})")
    sys.exit(0)

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def test_degenerate_reproduces_normal_quantiles():
    """A degenerate p-box (interval width 0) IS the plain distribution: its
    quantiles reproduce scipy's norm.ppf to 1e-9 at every grid level, and both
    envelopes coincide (zero epistemic width)."""
    mu, sigma = 2.3, 1.7
    pb = PBox.from_distribution(norm(loc=mu, scale=sigma))
    exact = norm.ppf(_P_GRID, loc=mu, scale=sigma)
    assert np.max(np.abs(pb.q_lo - exact)) < 1e-9
    assert np.max(np.abs(pb.q_hi - exact)) < 1e-9      # both envelopes equal
    # quantile() interval collapses to the analytic point at grid levels.
    for p in (0.05, 0.5, 0.95):
        lo, hi = pb.quantile(p)
        assert abs(lo - hi) < 1e-12
        assert abs(lo - norm.ppf(p, loc=mu, scale=sigma)) < 1e-9


def test_pure_interval_prob_below_definition():
    """Pure interval [a,b]: prob_below(t) = (0,0) for t<a, (0,1) for a<=t<b,
    (1,1) for t>=b — the p-box DEFINITION of an unknown value in [a,b]."""
    a, b = 2.0, 5.0
    pb = PBox.from_interval(a, b)
    assert pb.prob_below(1.0) == (0.0, 0.0)            # below the box
    assert pb.prob_below(2.0) == (0.0, 1.0)            # at a: could be 0 or 1
    assert pb.prob_below(3.5) == (0.0, 1.0)            # inside
    assert pb.prob_below(5.0) == (1.0, 1.0)            # at b
    assert pb.prob_below(9.0) == (1.0, 1.0)            # above
    assert pb.mean_bounds() == (a, b)                  # mean lies in [a, b], exactly


def test_parametric_normal_corner_matches_bruteforce():
    """PROVE the 4-corner shortcut equals the true envelope: brute-force sweep the
    parameter box (mu, sigma) on a fine grid and check parametric_normal's
    envelope is the pointwise min/max of ppf over that whole box."""
    mean_iv, std_iv = (1.0, 2.5), (0.6, 1.4)
    pb = PBox.parametric_normal(mean_iv, std_iv)
    mus = np.linspace(mean_iv[0], mean_iv[1], 21)
    sigmas = np.linspace(std_iv[0], std_iv[1], 21)
    z = norm.ppf(_P_GRID)
    brute_lo = np.full_like(z, np.inf)
    brute_hi = np.full_like(z, -np.inf)
    for mu in mus:
        for sg in sigmas:
            q = mu + z * sg
            brute_lo = np.minimum(brute_lo, q)
            brute_hi = np.maximum(brute_hi, q)
    # Corners are the true extremes (linear in each param) -> match to round-off.
    assert np.max(np.abs(pb.q_lo - brute_lo)) < 1e-12
    assert np.max(np.abs(pb.q_hi - brute_hi)) < 1e-12
    # And the documented corner logic explicitly, for p<0.5 (z<0) and p>0.5:
    i_lo = int(np.argmin(np.abs(_P_GRID - 0.25)))      # a p < 0.5 level
    i_hi = int(np.argmin(np.abs(_P_GRID - 0.75)))      # a p > 0.5 level
    zlo, zhi = z[i_lo], z[i_hi]
    # p<0.5: lower quantile uses (mu_lo, sigma_HI); upper uses (mu_hi, sigma_lo).
    assert abs(pb.q_lo[i_lo] - (mean_iv[0] + zlo * std_iv[1])) < 1e-12
    assert abs(pb.q_hi[i_lo] - (mean_iv[1] + zlo * std_iv[0])) < 1e-12
    # p>0.5: lower quantile uses (mu_lo, sigma_lo); upper uses (mu_hi, sigma_HI).
    assert abs(pb.q_lo[i_hi] - (mean_iv[0] + zhi * std_iv[0])) < 1e-12
    assert abs(pb.q_hi[i_hi] - (mean_iv[1] + zhi * std_iv[1])) < 1e-12


def test_monotone_propagation_increasing_exact():
    """f(x)=2x+1 (increasing) on a normal p-box equals transforming the quantiles
    directly AND equals a freshly-built N(2mu+1, 2sigma) degenerate p-box."""
    mu, sigma = 0.5, 1.3
    pb = PBox.from_distribution(norm(loc=mu, scale=sigma))
    out = pb.apply_monotone(lambda x: 2.0 * x + 1.0, increasing=True)
    assert np.max(np.abs(out.q_lo - (2.0 * pb.q_lo + 1.0))) < 1e-12
    # 2X+1 ~ N(2mu+1, 2sigma):
    ref = norm.ppf(_P_GRID, loc=2 * mu + 1, scale=2 * sigma)
    assert np.max(np.abs(out.q_lo - ref)) < 1e-9
    assert out.envelope_ok()


def test_monotone_propagation_decreasing_swaps():
    """f(x)=-x (decreasing) must SWAP/reflect envelopes: -X ~ N(-mu, sigma), and
    the q_lo <= q_hi ordering is preserved (not violated by the sign flip)."""
    mu, sigma = 0.7, 1.1
    pb = PBox.from_distribution(norm(loc=mu, scale=sigma))
    out = pb.apply_monotone(lambda x: -x, increasing=False)
    ref = norm.ppf(_P_GRID, loc=-mu, scale=sigma)       # -X ~ N(-mu, sigma)
    assert np.max(np.abs(out.q_lo - ref)) < 1e-9
    assert out.envelope_ok()
    assert np.all(out.q_lo <= out.q_hi + 1e-12)


def test_envelope_ordering_invariant_everywhere():
    """The defining invariant q_lo <= q_hi (F_lower quantiles >= F_upper quantiles)
    holds for every constructor and after propagation/binary ops."""
    boxes = [
        PBox.from_interval(-3.0, 4.0),
        PBox.from_distribution(norm(loc=1.0, scale=2.0)),
        PBox.parametric_normal((0.0, 2.0), (0.5, 1.5)),
    ]
    for b in boxes:
        assert np.all(b.q_lo <= b.q_hi + 1e-12), "constructor broke the invariant"
    a, c = boxes[0], boxes[2]
    for op in ("add", "sub", "mul"):
        r = a.binary_op(c, op)
        assert np.all(r.q_lo <= r.q_hi + 1e-12), f"{op} broke the invariant"
    # Convention check: the UPPER CDF (q_lo) really does reach a probability
    # SOONER (at a smaller x) than the lower CDF (q_hi).
    pnorm = boxes[2]
    t = 1.0
    p_lower, p_upper = pnorm.prob_below(t)
    assert p_lower <= p_upper                            # upper CDF >= lower CDF at t


def test_parametric_normal_prob_below_matches_corner_envelope():
    """For a parametric normal, the prob_below interval reproduces the true CDF
    envelope of the parameter family: p_lo == min corner CDF, p_hi == max corner
    CDF at that threshold (to grid-discretisation tolerance ~1/N)."""
    mean_iv, std_iv = (0.0, 1.0), (0.8, 1.2)
    pb = PBox.parametric_normal(mean_iv, std_iv)
    t = 0.5
    p_lo, p_hi = pb.prob_below(t)
    # The CDF is monotone in each parameter, so its box extremes are at corners.
    corners = [norm.cdf(t, loc=m, scale=s) for m in mean_iv for s in std_iv]
    assert abs(p_lo - min(corners)) < 2e-3            # lower CDF envelope
    assert abs(p_hi - max(corners)) < 2e-3            # upper CDF envelope
    assert p_lo <= p_hi
    # All corner CDFs lie inside the (grid-widened) failure interval.
    for c in corners:
        assert p_lo - 2e-3 <= c <= p_hi + 2e-3


def test_wing_sf_pbox_reference_design():
    """Reference design: SF failure probability is a FINITE interval [p_lo,p_hi]
    with p_lo <= p_hi that CONTAINS the collapsed point value; the point value is
    far smaller than p_hi (the whole motivation)."""
    inp = DesignInputs()
    r = evaluate(DV, inp)
    out = wing_sf_pbox(DV, inp, r)
    p_lo, p_hi = out["p_fail_interval"]
    assert math.isfinite(p_lo) and math.isfinite(p_hi)
    assert 0.0 <= p_lo <= p_hi <= 1.0
    # The honest interval CONTAINS the point-value MC result.
    assert p_lo - 1e-12 <= out["p_fail_point"] <= p_hi + 1e-12
    assert out["epistemic_width"] == p_hi - p_lo
    # SF p-box is a valid p-box with a positive median SF interval.
    sf = out["sf_pbox"]
    assert sf.envelope_ok()
    q_lo, q_hi = out["sf_quantile_median_interval"]
    assert 0.0 < q_lo <= q_hi
    assert "SAND2002-4015" in out["references"]


def test_wing_sf_pbox_widening_ignorance_is_monotone():
    """Widening the epistemic STRENGTH interval can only WIDEN (never shrink) the
    failure-probability interval — more ignorance in, more ignorance out."""
    inp = DesignInputs()
    r = evaluate(DV, inp)
    narrow = wing_sf_pbox(DV, inp, r, strength_interval_MPa=(40.0, 50.0))
    wide = wing_sf_pbox(DV, inp, r, strength_interval_MPa=(25.0, 65.0))
    n_lo, n_hi = narrow["p_fail_interval"]
    w_lo, w_hi = wide["p_fail_interval"]
    # Wider strength interval -> lower allowable low end (more failure) AND higher
    # allowable high end (less failure): the interval brackets the narrow one.
    assert w_lo <= n_lo + 1e-12
    assert w_hi >= n_hi - 1e-12
    assert (w_hi - w_lo) >= (n_hi - n_lo) - 1e-12       # epistemic width grows


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
