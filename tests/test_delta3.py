"""Delta-3 (pitch-flap coupling) whirl-flutter tests.

Run: .venv/Scripts/python.exe tests/test_delta3.py

No pytest dependency; plain asserts so it runs anywhere (mirrors test_smoke.py).
Covers tiltrotor.whirl_delta3: does delta-3 pitch-flap coupling stabilise the
gimballed-proprotor whirl flutter, and how much delta-3 does THIS design need?
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor import whirl_delta3 as w3

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")


def _setup():
    inp = DesignInputs()
    return inp, evaluate(DV, inp)


def test_delta3_returns_finite_positive_speed():
    """whirl_flutter_delta3 returns a finite, positive whirl-flutter speed and a
    self-consistent no-delta-3 baseline for comparison."""
    inp, res = _setup()
    r = w3.whirl_flutter_delta3(DV, inp, res, delta3_deg=-15.0)
    V = r["V_whirl_flutter_delta3_ms"]
    assert math.isfinite(V) and V > 0, f"non-physical V_whirl {V}"
    assert r["V_required_ms"] > 0
    base = r["V_whirl_baseline_no_delta3_ms"]
    assert math.isfinite(base) and base > 0
    assert isinstance(r["clear"], bool)
    assert r["whirl_direction"] in ("forward", "backward", "indeterminate", "n/a")


def test_delta3_zero_reproduces_flap_baseline():
    """At delta3 = 0 every delta-3 term vanishes, so the model must reduce EXACTLY
    to the whirl_flutter_flap baseline (built-in consistency check)."""
    inp, res = _setup()
    r0 = w3.whirl_flutter_delta3(DV, inp, res, delta3_deg=0.0)
    assert abs(r0["V_whirl_flutter_delta3_ms"]
               - r0["V_whirl_baseline_no_delta3_ms"]) < 1e-6
    assert abs(r0["delta3_flap_stiffness_increment_Nm_rad"]) < 1e-12


def test_negative_delta3_stabilises():
    """The core physics: negative delta-3 stiffens the flap, so V_whirl must be
    >= the delta3 = 0 value (stabilising); positive delta-3 must not help."""
    inp, res = _setup()
    v0 = w3.whirl_flutter_delta3(DV, inp, res, delta3_deg=0.0)["V_whirl_flutter_delta3_ms"]
    for d in (-15.0, -30.0, -45.0):
        vd = w3.whirl_flutter_delta3(DV, inp, res, delta3_deg=d)["V_whirl_flutter_delta3_ms"]
        assert vd >= v0 - 1e-6, f"negative delta3={d} not stabilising: {vd} < {v0}"
    vp = w3.whirl_flutter_delta3(DV, inp, res, delta3_deg=15.0)["V_whirl_flutter_delta3_ms"]
    assert vp <= v0 + 1e-6, f"positive delta3 unexpectedly stabilising: {vp} > {v0}"


def test_sweep_all_finite_and_monotonic():
    """delta3_sweep returns a finite, positive V_whirl for every delta-3, and
    V_whirl increases monotonically as delta-3 becomes more negative."""
    inp, res = _setup()
    s = w3.delta3_sweep(DV, inp, res, deltas_deg=(-45, -30, -15, 0, 15))
    assert len(s["points"]) == 5
    for p in s["points"]:
        assert math.isfinite(p["V_whirl_ms"]) and p["V_whirl_ms"] > 0
    # sort by delta-3 ascending; V_whirl must be monotonically DECREASING with delta-3
    by_d = sorted(s["points"], key=lambda p: p["delta3_deg"])
    vs = [p["V_whirl_ms"] for p in by_d]
    for a, b in zip(vs, vs[1:]):
        assert a >= b - 1e-6, f"V_whirl not monotonic in delta-3: {vs}"


def test_best_delta3_identified():
    """The sweep identifies the delta-3 that maximises V_whirl (the most negative,
    since more-negative delta-3 is monotonically more stabilising)."""
    inp, res = _setup()
    s = w3.delta3_sweep(DV, inp, res, deltas_deg=(-45, -30, -15, 0, 15))
    assert s["best_delta3_deg"] == -45.0
    best_V = s["best_V_whirl_ms"]
    assert all(best_V >= p["V_whirl_ms"] - 1e-6 for p in s["points"])
    assert math.isfinite(best_V) and best_V > s["V_whirl_delta3_0_ms"]


def test_min_delta3_that_clears():
    """THE deliverable: report whether ANY delta-3 in -45..0 clears the required
    speed and the minimum |delta-3| that does. For this design a clearing delta-3
    exists but is aggressive (well beyond the realistic ~15 deg), so delta-3 alone
    only partially saves it — assert the answer is self-consistent either way."""
    inp, res = _setup()
    s = w3.delta3_sweep(DV, inp, res)
    v_req = s["V_required_ms"]
    if s["any_delta3_clears"]:
        d_clear = s["min_clear_delta3_deg"]
        assert -45.0 - 1e-6 <= d_clear <= 0.0 + 1e-6
        assert s["min_abs_delta3_that_clears_deg"] == abs(d_clear)
        # at the threshold the whirl speed must sit right at (>=) the requirement
        assert s["min_clear_V_whirl_ms"] >= v_req - 0.5
        # best must also clear if any clears
        assert s["best_clears"]
    else:
        # honest negative result: even the most-negative delta-3 falls short
        assert s["best_V_whirl_ms"] < v_req
        assert s["min_abs_delta3_that_clears_deg"] is None


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
