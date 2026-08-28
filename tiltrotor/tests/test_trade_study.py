"""Design-space trade-study + global-sensitivity tests — run:
    .venv/Scripts/python.exe tests/test_trade_study.py

No pytest dependency; plain asserts so it runs anywhere (mirrors test_smoke.py /
test_reliability.py). Small sample counts for speed (still a couple of minutes:
each design point runs the reliability Monte-Carlo + whirl_assessment screens).
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs
from tiltrotor.trade_study import (
    _DESIGN_VARS, _OAT_METRICS, _OAT_VARS, _SENS_METRICS,
    global_sensitivity, one_at_a_time,
)

INP = DesignInputs()
_OAT_CACHE = None
_SENS_CACHE = None


def _oat():
    """OAT sweeps computed once (small n) and reused across tests."""
    global _OAT_CACHE
    if _OAT_CACHE is None:
        _OAT_CACHE = one_at_a_time(INP, n_points=5, n_rel=8, seed=0)
    return _OAT_CACHE


def _sens():
    """Morris screen computed once (small n) and reused across tests."""
    global _SENS_CACHE
    if _SENS_CACHE is None:
        _SENS_CACHE = global_sensitivity(INP, n_base=6, n_rel=8, seed=0)
    return _SENS_CACHE


# --- one_at_a_time -----------------------------------------------------------

def test_oat_returns_nonempty_sweep_for_each_variable():
    oat = _oat()
    assert oat["analysis"] == "one_at_a_time"
    swept = {n for n, _ in _OAT_VARS}
    assert set(oat["sweeps"].keys()) == swept
    for name, sw in oat["sweeps"].items():
        # >= because each sweep also carries a cluster local to the baseline: when only
        # a slice of a bound is flyable, evenly spaced global samples can all miss it,
        # and a trade with no feasible point tells the user nothing.
        assert len(sw["points"]) >= oat["n_points"] >= 1, f"{name} empty sweep"
        assert sw["n_feasible"] >= 1, f"{name} has no feasible point"
        lo, hi = sw["bound"]
        assert lo < hi
        # the swept values span the whole bound
        vals = [p["value"] for p in sw["points"]]
        assert abs(vals[0] - lo) < 1e-6 and abs(vals[-1] - hi) < 1e-6


def test_oat_metrics_present_and_finite_on_feasible_points():
    oat = _oat()
    # baseline is a central, feasible design -> every metric must be finite.
    bm = oat["base_metrics"]
    assert bm["feasible"] is True
    for met in _OAT_METRICS:
        assert met in bm and math.isfinite(bm[met]), f"baseline {met} not finite"
    # every sweep point carries all metric keys; feasible points are finite.
    for name, sw in oat["sweeps"].items():
        for p in sw["points"]:
            for met in _OAT_METRICS:
                assert met in p, f"{name} point missing {met}"
            if p["feasible"]:
                assert math.isfinite(p["cruise_LD"]) and math.isfinite(p["mtow_kg"])
                assert math.isfinite(p["hover_power_W"])


def test_oat_directions_and_trade_present():
    oat = _oat()
    allowed = {"+", "-", "0", "n/a"}
    for name, sw in oat["sweeps"].items():
        assert set(sw["directions"].keys()) == set(_OAT_METRICS)
        assert all(d in allowed for d in sw["directions"].values())
        assert isinstance(sw["trade"], str) and sw["trade"]


def test_oat_bigger_rotor_lowers_whirl_margin():
    """The headline trade: a larger rotor reduces the whirl-flutter margin
    (and raises hover power / MTOW).

    Asserted on the VALUES, not on the reported label. The label carries a 2% relative
    dead-band, and the flyable rotor-radius window turned out to be narrow (about
    0.17-0.20 m for this baseline, against a 0.12-0.45 m bound), so the sweep has
    little lever arm: the margin does fall monotonically, by ~1.2%, which the dead-band
    rounds to "0". The physics claim is the monotone fall, so that is what is checked.
    """
    oat = _oat()
    rr = oat["sweeps"]["rotor_radius_m"]
    pts = sorted((p["value"], p["whirl_margin"]) for p in rr["points"]
                 if p["feasible"] and math.isfinite(p["whirl_margin"]))
    assert len(pts) >= 2, "need two flyable rotor sizes to see a trend at all"
    assert pts[-1][1] < pts[0][1], f"whirl margin did not fall with rotor radius: {pts}"
    assert rr["directions"]["whirl_margin"] in ("-", "0")
    assert rr["directions"]["mtow_kg"] == "+"


# --- global_sensitivity ------------------------------------------------------

def test_sens_returns_dominant_driver_per_metric():
    s = _sens()
    assert s["analysis"] == "global_sensitivity"
    assert s["design_vars"] == _DESIGN_VARS
    assert s["n_samples"] == s["n_trajectories"] * (len(_DESIGN_VARS) + 1)
    assert set(s["metrics"].keys()) == set(_SENS_METRICS)
    for met, d in s["metrics"].items():
        assert d["dominant_driver"] in _DESIGN_VARS, f"{met} bad dominant driver"
        assert d["direction"] in {"+", "-", "0"}
        assert isinstance(d["guidance"], str) and d["guidance"], f"{met} no guidance"


def test_sens_indices_finite_and_ranked():
    s = _sens()
    for met, d in s["metrics"].items():
        ranked = d["ranked"]
        assert len(ranked) == len(_DESIGN_VARS)
        assert {r["var"] for r in ranked} == set(_DESIGN_VARS)
        mu_stars = [r["mu_star"] for r in ranked]
        for r in ranked:
            assert math.isfinite(r["mu_star"]) and r["mu_star"] >= -1e-12
            assert math.isfinite(r["mu"]) and math.isfinite(r["sigma"])
            assert r["direction"] in {"+", "-", "0"}
        # mu_star ranking is descending, and the dominant driver is rank 0.
        assert mu_stars == sorted(mu_stars, reverse=True), f"{met} not ranked"
        assert ranked[0]["var"] == d["dominant_driver"]


def test_sens_guidance_block_and_counts():
    s = _sens()
    assert set(s["guidance"].keys()) == set(_SENS_METRICS)
    for g in s["guidance"].values():
        assert isinstance(g, str) and len(g) > 0
    assert 0 <= s["n_infeasible"] <= s["n_samples"]
    assert s["reliability_n"] == 8
    assert s["references"]


def test_sens_reproducible():
    a = global_sensitivity(INP, n_base=4, n_rel=8, seed=1)
    b = global_sensitivity(INP, n_base=4, n_rel=8, seed=1)
    for met in _SENS_METRICS:
        assert a["metrics"][met]["dominant_driver"] == b["metrics"][met]["dominant_driver"]
        assert (a["metrics"][met]["ranked"][0]["mu_star"]
                == b["metrics"][met]["ranked"][0]["mu_star"])


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")

    # Human-readable design-guidance dump (the deliverable).
    oat = _oat()
    print("\n=== ONE-AT-A-TIME TRADES (baseline held, each var swept) ===")
    for name, sw in oat["sweeps"].items():
        print(f"  {sw['trade']}")
    s = _sens()
    print(f"\n=== GLOBAL SENSITIVITY (Morris, {s['n_samples']} samples, "
          f"n_infeasible={s['n_infeasible']}) ===")
    for met in _SENS_METRICS:
        d = s["metrics"][met]
        top = ", ".join(f"{r['var']}({r['direction']},{r['mu_star']:.3f})"
                        for r in d["ranked"][:3])
        print(f"  {met:18s} dominant={d['dominant_driver']} ({d['direction']})  "
              f"top3: {top}")
    print("\n=== DESIGN GUIDANCE ===")
    for met in _SENS_METRICS:
        print(f"  {s['guidance'][met]}")
    print(f"\n{len(fns)} tests passed.")
