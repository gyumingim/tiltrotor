"""Model-form (epistemic) uncertainty tests — run:
    .venv/Scripts/python.exe tests/test_model_form.py
Plain asserts, no pytest.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor.model_form import model_form_uncertainty, MODEL_FORM_FLOOR, _rel

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def test_rel_discrepancy_definition():
    assert abs(_rel(1.0, 1.0)) < 1e-12
    assert abs(_rel(1.0, 3.0) - 1.0) < 1e-12          # |1-3|/mean(1,3)=2/2=1
    assert _rel(0.0, 0.0) == 0.0                       # degenerate safe


def test_bands_have_floor_and_evidence():
    m = model_form_uncertainty(DV, DesignInputs(), evaluate(DV, DesignInputs()))
    assert m["n_evidence"] >= 3                        # structures pair + anchors at least
    for d, b in m["bands"].items():
        assert b >= MODEL_FORM_FLOOR - 1e-12
        assert math.isfinite(b)
    assert m["worst_band"] == max(m["bands"].values())


def test_structures_pair_present_and_consistent():
    """The always-available analytic-vs-FEM structures pair must be in the evidence,
    with the discrepancy matching the raw values."""
    m = model_form_uncertainty(DV, DesignInputs(), evaluate(DV, DesignInputs()))
    rows = [r for r in m["pairs"] if r["discipline"] == "structures"
            and r["quantity"] == "tip_deflection"]
    assert rows
    r = rows[0]
    assert abs(r["rel_discrepancy"] - _rel(r["value_a"], r["value_b"])) < 1e-12


def test_flutter_model_form_finding_is_reported():
    """REAL FINDING guard: typical-section vs modal p-k flutter disagree by tens of
    percent — the aeroelastic band must reflect a large (>20%) model-form spread
    when both methods are available (do not paper over it)."""
    m = model_form_uncertainty(DV, DesignInputs(), evaluate(DV, DesignInputs()))
    if "aeroelastic" in m["bands"]:                    # only when modal p-k available
        assert m["bands"]["aeroelastic"] > 0.20


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
