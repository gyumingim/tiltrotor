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
                twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")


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
    dropping a FORWARD payload -> CG aft; payload packed fwd/aft -> CG fwd/aft;
    battery fwd/aft -> CG fwd/aft."""
    e, _ = _env()
    c = e["cases"]
    assert c["payload_absent"]["cg_mm"] > c["nominal"]["cg_mm"]   # fwd mass removed -> aft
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


def test_payload_drop_is_the_binding_case():
    """REAL FINDING (do not paper over): dropping the 2 kg forward payload moves the
    CG ~22 mm aft to the stability floor — payload_absent is the binding loading
    state for this design, sitting at/just-under SM_MIN. The envelope must flag it
    as binding and grade it honestly (marginal, not comfortably ok)."""
    e, _ = _env()
    assert e["binding_case"] == "payload_absent"
    sm = e["cases"]["payload_absent"]["static_margin"]
    assert sm < SM_MIN + 0.01          # at or hairline-below the floor (marginal)
    assert e["cg_travel_mm"] > 15.0    # the drop is a large, real excursion


def test_sm_band_sane():
    assert 0.0 < SM_MIN < SM_MAX < 0.5


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
