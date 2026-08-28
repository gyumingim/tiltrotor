"""CG / loading-envelope tests — run: .venv/Scripts/python.exe tests/test_cg_envelope.py

Verifies the loading-state sweep is consistent with the layout's single-source weight
balance, shifts the CG in the physically-correct direction per case, and honestly
reports the (real) marginal payload-drop finding. Plain asserts, no pytest.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor.layout import compute_layout
from tiltrotor.cg_envelope import cg_envelope, SM_MIN, SM_MAX

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def _env():
    inp = DesignInputs()
    res = evaluate(DV, inp)
    return cg_envelope(DV, inp, res), compute_layout(DV, inp, res)


def test_nominal_matches_layout_single_source():
    """The nominal case must reproduce the layout's own achieved CG and SM exactly —
    proof the envelope reuses the same weight model rather than a duplicate."""
    e, lay = _env()
    nom = e["cases"]["nominal"]
    assert abs(nom["cg_mm"] - lay.cg_actual_mm) < 1e-6
    assert abs(nom["static_margin"] - lay.static_margin_actual) < 1e-9


def test_case_directions_physical():
    """Each loading perturbation must move the CG in the physically-correct direction:
    payload packed fwd/aft -> CG fwd/aft; battery fwd/aft -> CG fwd/aft."""
    e, _ = _env()
    c = e["cases"]
    assert c["payload_fwd"]["cg_mm"] < c["nominal"]["cg_mm"]
    assert c["payload_aft"]["cg_mm"] > c["nominal"]["cg_mm"]
    assert c["battery_fwd"]["cg_mm"] < c["nominal"]["cg_mm"]
    assert c["battery_aft"]["cg_mm"] > c["nominal"]["cg_mm"]


def test_limits_and_travel_consistent():
    """CG limits follow from the SM band; travel is the span of the case CGs; the
    binding case is the one with the smallest margin."""
    e, _ = _env()
    x_fwd, x_aft = e["cg_limits_mm"]
    assert x_fwd < x_aft                                          # fwd limit ahead of aft
    lo, hi = e["cg_range_mm"]
    assert abs((hi - lo) - e["cg_travel_mm"]) < 1e-9
    b = e["binding_case"]
    assert e["cases"][b]["static_margin"] == min(c["static_margin"]
                                                 for c in e["cases"].values())
    for c in e["cases"].values():
        assert math.isfinite(c["cg_mm"]) and math.isfinite(c["static_margin"])


def test_payload_drop_no_longer_destabilizes():
    """REGRESSION GUARD for the fixed defect: with the old forward payload station
    (-0.08*fus_len) the optimized design went statically UNSTABLE after payload drop
    (SM -0.13). The root fix places droppable payload AT the CG (standard stores
    practice), so dropping it must now barely move the CG and stay inside the band."""
    e, _ = _env()
    nom = e["cases"]["nominal"]["static_margin"]
    absent = e["cases"]["payload_absent"]["static_margin"]
    assert abs(absent - nom) < 0.03            # drop shifts SM only marginally
    assert absent >= SM_MIN - 1e-9             # never below the stability floor
    assert e["envelope_ok"]                    # the whole envelope now clears


def test_sm_band_sane():
    assert 0.0 < SM_MIN < SM_MAX < 0.5


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")


def test_the_cg_envelope_uses_this_configuration_s_neutral_point():
    """Sixth instance of one root cause: `lay.tail is None` read as "monoplane defaults".

    `_weight_balance` had `np_mac = tail.np_mac if tail else X_AC_WING`, which was the
    whole story while only a monoplane could reach it. A tandem has no tail -- the rear
    wing is the stabiliser -- and its neutral point sits near 0.96 MAC. The fallback gave
    0.25, so the swept static margins came out at -0.62 to -0.49 and `envelope_ok` came
    back False: a stable aircraft reported as violently unstable, because this module had
    no way to know what configuration it was in.

    The neutral point now rides on the `Layout`, computed once by whoever knows the
    configuration. Measured after: tandem np 0.957, SM 0.150, swept range 0.086-0.214,
    envelope closes -- and the monoplane is untouched at np 0.400, SM 0.150, 0.089-0.211.
    """
    from tiltrotor import cg_envelope as cge, layout, mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")

    got = {}
    for n_wings in (1, 2):
        inp = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=n_wings)
        res = mission.evaluate(dv, inp)
        lay = layout.compute_layout(dv, inp, res)
        got[n_wings] = (lay, cge.cg_envelope(dv, inp, res, lay))

    mono_lay, mono_env = got[1]
    tand_lay, tand_env = got[2]

    assert tand_lay.tail is None and mono_lay.tail is not None
    assert tand_lay.np_mac > 0.6, (
        f"the tandem neutral point is back at {tand_lay.np_mac:.3f} MAC. Anything near "
        "0.25 is the single-wing default leaking through `tail is None` again, and every "
        "static margin computed from it is meaningless")
    assert abs(mono_lay.np_mac - mono_lay.tail.np_mac) < 1e-12, (
        "the monoplane must still take its neutral point from its sized tail")

    for n_wings, (lay, env) in got.items():
        assert env["np_mac"] == lay.np_mac, (
            f"n_wings={n_wings}: cg_envelope is using {env['np_mac']:.3f} while the "
            f"layout says {lay.np_mac:.3f}; one of them is re-deriving it")
        lo, hi = env["sm_range"]
        assert lo > 0.0, (
            f"n_wings={n_wings}: the aft-most loading state gives a NEGATIVE static "
            f"margin ({lo:.3f}); that is an unstable aeroplane, not a reporting quirk")
        assert env["envelope_ok"], f"n_wings={n_wings}: CG envelope does not close"
