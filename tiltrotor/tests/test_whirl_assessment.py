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
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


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


def test_the_gimbal_ratio_question_is_open_and_the_constraint_stays_conservative():
    """Two numbers for one quantity, for two different hubs. Neither may win by default.

    `whirl_assessment` reports `governing_case = flap_real_nu` and says the blade's
    COMPUTED nu supersedes the assumed one -- and the difference decides whether this
    design clears whirl flutter at all: on the searched optimum the flap-whirl speed is
    17.98 m/s at the assumed 1.05 (unclearable) and 54.55 m/s at the computed 1.294
    (clears with 49% margin).

    But `blade_structure` computes nu from `CANTILEVER_B1L2`, the first cantilever
    bending mode of a blade rigidly attached at the root -- a HINGELESS rotor's flap
    frequency. A GIMBALLED proprotor's nu is set by its gimbal spring and sits near
    1.0-1.1 by construction, which is where the assumed value comes from. The tool calls
    this rotor gimballed and computes nu as though it were not.

    So the optimiser keeps the CONSERVATIVE (assumed) ratio until the hub type is a
    recorded build decision. This test exists so that stays deliberate: it fails if the
    optimiser starts enforcing the computed value, and it fails if the two numbers
    quietly converge without anyone deciding.
    """
    import dataclasses
    import inspect
    from tiltrotor import mission, optimize
    from tiltrotor.blade_structure import blade_dynamics
    from tiltrotor.config import (DesignInputs, DesignVars, GIMBAL_FREQ_RATIO_ASSUMED,
                                  TiltConfig)
    from tiltrotor.whirl_flutter_flap import whirl_flutter_flap

    dv = DesignVars(span_m=2.0, aspect_ratio=10.0, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.150, airfoil="naca4412")
    inp = dataclasses.replace(DesignInputs(tilt=TiltConfig.FRONT2, n_wings=1),
                              rotor_solidity=0.11)
    res = mission.evaluate(dv, inp)
    assert res.feasible, res.reason

    nu_computed = blade_dynamics(dv, inp, res)["gimbal_freq_ratio_computed"]
    assert nu_computed > GIMBAL_FREQ_RATIO_ASSUMED + 0.10, (
        f"the computed nu ({nu_computed:.4f}) and the assumed one "
        f"({GIMBAL_FREQ_RATIO_ASSUMED}) have converged. If the blade model now returns a "
        "gimballed rotor's flap frequency the question is settled and this test should "
        "be replaced by whichever answer won -- but that has to be a decision, not a "
        "drift")

    # the two hubs give materially different whirl clearance, which is why it matters
    v_assumed = whirl_flutter_flap(dv, inp, res)["V_whirl_flutter_flap_ms"]
    v_computed = whirl_flutter_flap(
        dv, inp, res, gimbal_freq_ratio=nu_computed)["V_whirl_flutter_flap_ms"]
    assert v_computed > 2.0 * v_assumed, (
        f"whirl speed {v_assumed:.1f} m/s assumed vs {v_computed:.1f} computed -- if "
        "these have converged the constraint no longer depends on the hub type")

    # and the OPTIMISER must still be enforcing the conservative one
    src = inspect.getsource(optimize._robust_penalty)
    assert "gimbal_freq_ratio=" not in src, (
        "the robust whirl penalty now passes a gimbal ratio. If that is the computed "
        "one, a destructive-failure constraint has been relaxed on the strength of a "
        "hub this design may not have; record the hub decision first")
    u = optimize.robust_shortfall(dv, inp, res)["unmet"]
    assert "whirl_flap_margin" in u, (
        "the flap-whirl shortfall stopped being reported while the penalty still "
        "charges it -- report and enforcement have to name the same constraint")
