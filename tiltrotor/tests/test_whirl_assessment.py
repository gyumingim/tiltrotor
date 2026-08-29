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


def test_the_rotor_hub_is_a_stated_choice_and_the_parts_list_agrees_with_it():
    """Two flap frequency ratios, for two different hubs, and nobody had said which.

    `whirl_flutter_flap` takes a flap frequency ratio nu. `blade_structure` computes the
    blade's own first CANTILEVER flap mode (1.294 on this blade -- a hingeless rotor's
    frequency), while the models defaulted to an assumed 1.05 (what a GIMBAL spring
    sets). The difference decides whether this aircraft clears whirl flutter at all:
    54.55 m/s against 17.98 m/s, a 69% margin against an unclearable constraint.

    The repository settles it. The BOM lists "Motor+prop assy" with a commercial
    "prop 12x8in" and nothing else -- no gimbal, no teeter hub, no flap hinge -- and
    `bom`, `solid` and `propulsion` contain no such part. A printed 7 kg quad-tiltrotor
    with bolted-on props is hingeless, so `config.rotor_hub` defaults to "rigid" and the
    computed ratio is the one used.

    This test holds the two halves together: the DEFAULT must be the hub the parts list
    builds, and the parts list must not quietly grow a gimbal while the default says
    rigid (or lose one while the default says gimballed).
    """
    import dataclasses
    import io as _io
    import pathlib
    from tiltrotor import bom, mission
    from tiltrotor.config import (DesignInputs, DesignVars, GIMBAL_FREQ_RATIO_ASSUMED,
                                  TiltConfig)
    from tiltrotor.whirl_flutter_flap import hub_flap_frequency_ratio, whirl_flutter_flap

    dv = DesignVars(span_m=2.0, aspect_ratio=10.0, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.150, airfoil="naca4412")
    base = dataclasses.replace(DesignInputs(tilt=TiltConfig.FRONT2, n_wings=1),
                               rotor_solidity=0.11)
    assert base.rotor_hub == "rigid", (
        "the hub default moved. It is 'rigid' because the parts list has no gimbal in "
        "it; if a gimbal has been designed in, say so here and in config.rotor_hub")

    res = mission.evaluate(dv, base)
    assert res.feasible, res.reason

    # 1) the parts list really has no gimbal hardware
    items = " ".join(r.item + " " + r.spec for r in bom.compute_bom(dv, base, res)).lower()
    for word in ("gimbal", "teeter", "flap hinge", "hub bearing"):
        assert word not in items, (
            f"the BOM now contains {word!r}. If the rotor gained a gimbal, "
            "`config.rotor_hub` should default to 'gimballed' and the whirl-flutter "
            "constraint tightens sharply -- re-derive before shipping the parts list")

    # 2) the hub choice actually drives the ratio, both ways
    nu_rigid = hub_flap_frequency_ratio(dv, base, res)
    gim = dataclasses.replace(base, rotor_hub="gimballed")
    nu_gim = hub_flap_frequency_ratio(dv, gim, mission.evaluate(dv, gim))
    assert abs(nu_gim - GIMBAL_FREQ_RATIO_ASSUMED) < 1e-9
    assert nu_rigid > nu_gim + 0.10, (
        f"rigid nu {nu_rigid:.4f} and gimballed {nu_gim:.4f} have converged; the hub "
        "choice has stopped mattering and this test no longer guards anything")

    # 3) and it changes the verdict, which is why it had to be stated
    w_rigid = whirl_flutter_flap(dv, base, res)
    w_gim = whirl_flutter_flap(dv, gim, mission.evaluate(dv, gim))
    assert w_rigid["clear"] and not w_gim["clear"], (
        f"rigid clear={w_rigid['clear']}, gimballed clear={w_gim['clear']} -- the two "
        "hubs used to give opposite answers on whirl flutter, and that is the whole "
        "reason the choice is explicit")
    assert w_rigid["V_whirl_flutter_flap_ms"] > 2.0 * w_gim["V_whirl_flutter_flap_ms"]
