"""Whirl-flutter assessment tests — run: .venv/Scripts/python.exe tests/test_whirl_assessment.py

The definitive whirl-flutter verdict: the blade's COMPUTED flap nu drives the gimbal
whirl model, composed with the rigid baseline and a delta-3 sweep into one honest
go/no-go. No pytest dependency; plain asserts so it runs anywhere.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor.whirl_assessment import whirl_assessment

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")


def test_real_nu_beats_assumed_nu():
    """The stiffer, REAL computed blade nu must raise (never lower) the flap whirl
    speed vs the hand-picked nu=1.1 — the whole point of the coupling."""
    inp = DesignInputs()
    a = whirl_assessment(DV, inp, evaluate(DV, inp))
    assert a["blade_flap_nu_computed"] > a["gimbal_freq_ratio_assumed"]   # blade is stiffer
    assert a["V_whirl_flap_real_nu_ms"] >= a["V_whirl_flap_assumed_nu_ms"]  # stiffer helps
    assert a["nu_speed_shift_ms"] >= 0.0                                  # shift is a gain


def test_five_cases_finite_and_positive():
    """All five V_whirl are finite & > 0, and each carries a clear bool."""
    inp = DesignInputs()
    a = whirl_assessment(DV, inp, evaluate(DV, inp))
    keys = ["rigid", "flap_assumed_nu", "flap_real_nu",
            "flap_real_nu_delta3_realistic", "flap_real_nu_delta3_best"]
    assert set(a["cases"].keys()) == set(keys)
    for k in keys:
        c = a["cases"][k]
        assert math.isfinite(c["V_whirl_ms"]) and c["V_whirl_ms"] > 0, k
        assert isinstance(c["clear"], bool), k


def test_governing_case_and_verdict():
    """A governing case is named (and is one of the five), and the verdict is honest."""
    inp = DesignInputs()
    a = whirl_assessment(DV, inp, evaluate(DV, inp))
    assert a["governing_case"] in a["cases"]
    assert a["governing_case"] == "flap_real_nu"          # bare-design, best-fidelity screen
    assert isinstance(a["design_clears_whirl_flutter"], bool)
    assert isinstance(a["clears_bare_design"], bool)
    assert isinstance(a["clears_with_realistic_delta3"], bool)
    assert isinstance(a["verdict"], str) and a["verdict"].strip()          # nonempty


def test_delta3_helps_monotonically():
    """Adding delta-3 (realistic then best) never lowers the whirl speed below the
    bare real-nu case — delta-3 is a cure, not a penalty."""
    inp = DesignInputs()
    a = whirl_assessment(DV, inp, evaluate(DV, inp))
    assert a["V_whirl_flap_real_nu_delta3_realistic_ms"] >= a["V_whirl_flap_real_nu_ms"] - 1e-6
    assert a["V_whirl_flap_real_nu_delta3_best_ms"] >= a["V_whirl_flap_real_nu_delta3_realistic_ms"] - 1e-6
    # if the bare design fails, a minimum clearing delta-3 must be identified
    if not a["clears_bare_design"]:
        assert a["delta3_required_to_clear"]
        assert a["min_abs_delta3_that_clears_deg"] is not None
    # the verdict TEXT must be consistent with the clears-with-realistic-delta3 BOOLEAN
    # (regression guard for the fixed bug where it hard-claimed "-15 suffices" even when
    # the minimum clearing delta-3 exceeded 15 deg)
    if not a["clears_bare_design"] and a["min_abs_delta3_that_clears_deg"] is not None:
        if a["clears_with_realistic_delta3"]:
            assert "suffices" in a["verdict"]
        else:
            assert "short" in a["verdict"]


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
