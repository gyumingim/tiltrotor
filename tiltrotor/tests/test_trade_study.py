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


def test_oat_rotor_size_whirl_trend_is_asserted_on_the_model_that_has_it():
    """A larger rotor lowers the whirl-flutter margin — in the RIGID model. The
    governing (gimbal-flap, real blade nu) model is nearly insensitive to it, and this
    test used to assert the fall on THAT one.

    Measured across the flyable window (R 0.155-0.170 on the OAT baseline):

        rigid  V_whirl   87.9 -> 75.6 m/s   (-14%, the classic Houbolt-Reed trend)
        flap   V_whirl   35.00 -> 35.20 m/s (+0.6%, flat)

    The rigid model has the rotor's gyroscopic/inertial terms driving it, so its speed
    falls with rotor size as the textbook says. In the flap model the blade's own
    flapping degree of freedom dominates and the rotor-size effect very nearly cancels
    — and the flap model is the GOVERNING one (it gives 35 m/s against the rigid
    model's 76-88, i.e. it is the binding screen by a factor of two).

    So the old assertion was reading a physics claim off a metric that does not carry
    it, and only passed while the window happened to give it a favourable pair of
    points. Both facts are now locked separately: the trend where it exists, and the
    insensitivity where it is the real result.
    """
    import dataclasses as dc
    from tiltrotor.mission import evaluate
    from tiltrotor.whirl_assessment import whirl_assessment
    from tiltrotor.trade_study import _default_base_dv

    oat = _oat()
    rr = oat["sweeps"]["rotor_radius_m"]
    pts = sorted((p["value"], p["whirl_margin"]) for p in rr["points"]
                 if p["feasible"] and math.isfinite(p["whirl_margin"]))
    assert len(pts) >= 2, "need two flyable rotor sizes to see a trend at all"

    # MTOW on the VALUES, not the label. The label carries a 2% relative dead-band and
    # the flyable window is now narrow enough (0.155-0.170 on this baseline) that the
    # sweep's two points differ by ~1.2% — inside the dead-band, so the label reads "0".
    # That is the same lever-arm problem this file already documents for whirl margin.
    mt = sorted((p["value"], p["mtow_kg"]) for p in rr["points"]
                if p["feasible"] and math.isfinite(p["mtow_kg"]))
    assert mt[-1][1] > mt[0][1], f"a bigger rotor must still cost mass: {mt}"
    assert rr["directions"]["mtow_kg"] in ("+", "0")

    # the governing (flap) margin is FLAT in rotor size — that is the finding
    rel = abs(pts[-1][1] / pts[0][1] - 1.0)
    assert rel < 0.05, (
        f"the governing whirl margin moved {rel:.1%} across the rotor sweep; it has "
        "been insensitive (<1%), so either the flap model or the window has changed")

    # and the rigid baseline DOES fall, which is where the physics claim lives
    inp = INP
    base = _default_base_dv(inp)
    rigid = []
    for R in (pts[0][0], pts[-1][0]):
        dv = dc.replace(base, rotor_radius_m=round(float(R), 4))
        res = evaluate(dv, inp)
        assert res.feasible, f"OAT reported R={R} flyable but evaluate disagrees"
        rigid.append(whirl_assessment(dv, inp, res)["cases"]["rigid"]["V_whirl_ms"])
    assert rigid[-1] < rigid[0], (
        f"the RIGID whirl speed must fall with rotor radius: {rigid}")


def test_the_delta3_sizing_is_reported_as_bound_driven():
    """`best_delta3_deg` comes back at -45.0 — the exact edge of its own search range
    (-45, 0) — for every design in the window. By the rule this repo applies elsewhere
    (`proportions.bound_driven`, `cruise_rpm_schedule.bound_driven`) an optimum sitting
    on its bound means nothing designed it: the sweep would take more pitch-flap
    coupling if it were offered.

    This does not corrupt the current verdict, because the governing case is
    `flap_real_nu` and not a delta-3 case. It is recorded so the delta-3 NUMBER is
    never quoted as a designed value.
    """
    import dataclasses as dc
    from tiltrotor.mission import evaluate
    from tiltrotor.whirl_assessment import whirl_assessment
    from tiltrotor.trade_study import _default_base_dv

    inp = INP
    base = _default_base_dv(inp)
    res = evaluate(base, inp)
    assert res.feasible
    wa = whirl_assessment(base, inp, res)
    lo, hi = -45.0, 0.0
    assert lo <= wa["best_delta3_deg"] <= hi
    if abs(wa["best_delta3_deg"] - lo) < 1e-9:
        assert wa["governing_case"] != "flap_real_nu_delta3_best", (
            "the verdict is governed by a delta-3 case whose delta-3 is pinned at the "
            "edge of its search range — that number is bound-driven, not designed")


# --- global_sensitivity ------------------------------------------------------

def test_sens_reports_a_driver_only_when_it_has_one():
    """The Morris screen is DEAD on this design box, and this test used to certify it.

    It asserted `dominant_driver in _DESIGN_VARS`, `direction in {+,-,0}` and that
    `guidance` was a non-empty string. Measured 2026-08-28, every single Morris index is
    exactly zero -- because every one of the 42 sample points is INFEASIBLE, so
    `_analyze` fills the whole vector with a constant and SALib dutifully reports no
    effect. All three assertions still passed: the tie-broken first name is a valid
    variable, "0" is a valid direction, and the "no resolvable variation" message is a
    non-empty string. The companion ranking test passed too -- an all-equal list is
    trivially sorted descending.

    It is not a sample-count problem. A Morris trajectory needs all D+1 of its points
    feasible to yield one usable elementary effect, and the feasible fraction of this
    box is ~4% (~6% with span pinned at 2.0 m), so that probability is ~0 at any n_base.
    `one_at_a_time` is the local screen that does work here.

    So the contract is now conditional: report a driver when there IS one, and report
    None plus the reason when there is not.
    """
    s = _sens()
    assert s["analysis"] == "global_sensitivity"
    assert s["design_vars"] == _DESIGN_VARS
    assert s["n_samples"] == s["n_trajectories"] * (len(_DESIGN_VARS) + 1)
    assert set(s["metrics"].keys()) == set(_SENS_METRICS)

    assert s["n_feasible"] + s["n_infeasible"] == s["n_samples"]
    assert s["usable"] is any(d["has_variation"] for d in s["metrics"].values())

    for met, d in s["metrics"].items():
        assert isinstance(d["guidance"], str) and d["guidance"], f"{met} no guidance"
        if d["has_variation"]:
            assert d["dominant_driver"] in _DESIGN_VARS, f"{met} bad dominant driver"
            assert d["direction"] in {"+", "-"}, (
                f"{met} claims variation but a zero direction")
            mu = [r["mu_star"] for r in d["ranked"]]
            assert mu[0] > 0.0, f"{met} claims variation with a zero top index"
        else:
            assert d["dominant_driver"] is None, (
                f"{met} has no resolvable variation but still names "
                f"{d['dominant_driver']!r} as the driver -- that is the argsort tie "
                "being read as physics, which is exactly what this test exists to stop")
            assert d["direction"] is None
            assert "UNUSABLE" in d["guidance"]

    if not s["usable"]:
        assert s["n_feasible"] == 0 or s["feasible_fraction"] < 0.5, (
            f"the screen reports itself unusable with {s['feasible_fraction']:.0%} of "
            "points feasible; at that rate something else is wrong, look at the metrics "
            "rather than the sampler")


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
        # An all-equal list is "sorted descending" too, so that alone certifies a dead
        # screen. Where the screen claims variation, the ranking must actually separate.
        if d["has_variation"]:
            assert mu_stars[0] > mu_stars[-1], (
                f"{met} claims variation but its top and bottom indices are equal, so "
                "the ranking carries no information")
        # rank 0 IS the dominant driver -- but only when one is claimed at all
        assert d["dominant_driver"] == (ranked[0]["var"] if d["has_variation"] else None)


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


def test_oat_says_why_a_metric_has_no_direction():
    """"No trend" and "could not measure" are different answers, and the docs confused them.

    The OAT reports a monotone `direction` per metric and omits "0" from the trade line.
    That is honest as far as it goes, but silence reads as "this metric does not depend
    on this variable". For `system_reliability` at screening resolution that is simply
    false: P_sys on this design is 0.02-0.08 and the screen runs `n_rel=8`, so every
    point returns 0 successes and the entire column is 0.0 -- for EVERY variable.

    STATUS carried "신뢰성은 span(−, 돌풍)" as actionable guidance off exactly that
    column, alongside two more claims the live sweep contradicts. So each metric now
    reports WHY it has no direction, and the reliability case names the fix (raise
    n_rel) instead of leaving a reader to infer independence.
    """
    s = _oat()
    for var, sw in s["sweeps"].items():
        res = sw["metric_resolution"]
        assert set(res) == set(s["metrics"]), f"{var} missing a metric resolution"
        for met, r in res.items():
            assert r.startswith(("resolved", "varies_non_monotonically",
                                 "unresolved_constant", "too_few_feasible_points")), r
            # a claimed direction must come with a claimed resolution and vice versa
            if sw["directions"][met] in ("+", "-"):
                assert r == "resolved", (
                    f"{var}/{met} reports direction {sw['directions'][met]} but "
                    f"resolution {r!r}")

    rel = {v: sw["metric_resolution"]["system_reliability"]
           for v, sw in s["sweeps"].items()}
    assert all(r.startswith("unresolved_constant") for r in rel.values()), (
        f"the reliability column now resolves at n_rel={s['reliability_n']}: {rel}. "
        "That is good news -- go and give STATUS the dominant reliability driver it has "
        "been missing since the old claim was withdrawn")
    assert all("raise n_rel" in r for r in rel.values()), (
        "the unresolved reliability column must name its own fix")
