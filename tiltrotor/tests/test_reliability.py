"""Reliability-based margin assessment tests — run:
    .venv/Scripts/python.exe tests/test_reliability.py

No pytest dependency; plain asserts so it runs anywhere (mirrors test_smoke.py).
Small n for speed.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.reliability import reliability_analysis, BETA_CLAMP

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")

# The constraint set is pinned ON PURPOSE, and this is the test that earned it.
#
# `vn_envelope` and `cruise_cl_separation` were both enforced by `optimize` and both
# absent here, so the reported system reliability was computed with two of its binding
# constraints missing -- the V-n envelope turned out to be the GOVERNING one (satisfied
# in 32% of perturbed samples) and cruise separation the third worst (41%). They were
# found by listing every gate `optimize._constraint_penalty` applies and checking it
# against this set, one at a time. Four others (CG balance, battery current, transition
# corridor, torsional divergence) were checked the same way and never fail, so they are
# deliberately NOT carried.
#
# So: changing this set is a real decision about what "reliable" means, and it should
# fail here first rather than silently move a headline number.
_EXPECTED_CONSTRAINTS = {"structural_sf", "gust_load", "flutter", "thermal",
                         "hover_thrust", "vn_envelope", "cruise_cl_separation"}


def _run(n=64):
    return reliability_analysis(DV, DesignInputs(), n=n)


def test_return_dict_has_expected_keys():
    r = _run()
    for k in ("n_samples", "n_infeasible", "constraints", "governing_constraint",
              "governing_beta", "system_reliability", "system_beta", "method",
              "reference", "scope_note"):
        assert k in r, f"missing key {k}"
    assert set(r["constraints"].keys()) == _EXPECTED_CONSTRAINTS
    assert r["n_samples"] == 64
    for c in r["constraints"].values():
        for k in ("name", "g_definition", "kind", "P", "beta", "beta_is_bound",
                  "mean_g", "std_g", "n_fail"):
            assert k in c, f"constraint missing field {k}"


def test_probabilities_in_unit_interval():
    r = _run()
    for name, c in r["constraints"].items():
        assert 0.0 <= c["P"] <= 1.0, f"{name} P out of [0,1]: {c['P']}"
        assert 0 <= c["n_fail"] <= r["n_samples"]


def test_beta_is_finite_and_consistent_with_P():
    r = _run()
    for name, c in r["constraints"].items():
        assert math.isfinite(c["beta"]), f"{name} beta not finite"
        assert abs(c["beta"]) <= BETA_CLAMP + 1e-9
        # beta = Phi^-1(P) is monotone: higher P must give higher (or equal) beta.
    ordered = sorted(r["constraints"].values(), key=lambda c: c["P"])
    betas = [c["beta"] for c in ordered]
    assert betas == sorted(betas), "beta must increase with P"


def test_governing_is_least_reliable():
    r = _run()
    gov = r["governing_constraint"]
    assert gov in _EXPECTED_CONSTRAINTS
    P_gov = r["constraints"][gov]["P"]
    assert all(P_gov <= c["P"] + 1e-12 for c in r["constraints"].values())
    assert r["governing_beta"] == r["constraints"][gov]["beta"]


def test_system_reliability_bounded_and_le_marginals():
    r = _run()
    sys_R = r["system_reliability"]
    assert 0.0 <= sys_R <= 1.0
    # Joint <= marginal: P(all pass) <= P(any single constraint passes).
    for name, c in r["constraints"].items():
        assert sys_R <= c["P"] + 1e-12, f"system {sys_R} > marginal {name} {c['P']}"
    assert math.isfinite(r["system_beta"])


def test_infeasible_counted_and_bounded():
    r = _run()
    assert 0 <= r["n_infeasible"] <= r["n_samples"]
    # Reproducible: same seed -> identical result.
    a = reliability_analysis(DV, DesignInputs(), n=48)
    b = reliability_analysis(DV, DesignInputs(), n=48)
    assert a["system_reliability"] == b["system_reliability"]
    assert a["governing_constraint"] == b["governing_constraint"]


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    # A quick human-readable dump of the baseline design's reliability.
    rr = reliability_analysis(DV, DesignInputs(), n=128)
    print(f"\nn={rr['n_samples']}  infeasible={rr['n_infeasible']}")
    for name, c in rr["constraints"].items():
        bnd = " (bound)" if c["beta_is_bound"] else ""
        print(f"  {name:14s} P={c['P']:.3f}  beta={c['beta']:+.3f}{bnd}  "
              f"mean_g={c['mean_g']:+.3f}  std_g={c['std_g']:.3f}")
    print(f"  governing: {rr['governing_constraint']}  (beta={rr['governing_beta']:+.3f})")
    print(f"  system reliability: {rr['system_reliability']:.3f}  "
          f"(beta={rr['system_beta']:+.3f})")
    print(f"\n{len(fns)} tests passed.")
