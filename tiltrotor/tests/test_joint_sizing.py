"""Wing-joint load-derived sizing tests — run:
    .venv/Scripts/python.exe tests/test_joint_sizing.py

Verifies that the plug-in wing joint dimensions come from the wing-root loads (not
picked) and that every element clears its allowable with the required safety factor.
Plain asserts, no pytest.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor import structures as st
from tiltrotor.joint_sizing import wing_joint_sizing

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def _sz():
    inp = DesignInputs()
    return wing_joint_sizing(DV, inp, evaluate(DV, inp)), inp


def test_root_loads_match_structures_relations():
    """M_root / T_root reproduce structures.compute_structures' own formulas exactly
    (same load path, so the joint is sized to the same loads the wing is)."""
    s, inp = _sz()
    r = evaluate(DV, inp)
    half = DV.span_m / 2
    from tiltrotor.geometry import _trapezoid_chords
    c_root = _trapezoid_chords(DV.wing_area_m2, DV.span_m, DV.taper)[0]
    L_half = s["load_factor"] * r.mtow_kg * 9.81 / 2
    M_ref = L_half * st.ELLIPTIC_CENTROID * half
    T_ref = abs(L_half * (st.ELASTIC_AXIS_FRAC - st.AERO_CENTER_FRAC) * c_root)
    assert abs(s["M_root_Nm"] - M_ref) < 1e-6
    assert abs(s["T_root_Nm"] - T_ref) < 1e-6


def test_every_dimension_is_finite_and_positive():
    s, _ = _sz()
    for k in ("spar_engage_chosen_mm", "pin_diameter_chosen_mm", "pin_engage_chosen_mm",
              "spar_bearing_SF", "pin_shear_SF", "bolt_tension_SF"):
        v = s[k]
        assert math.isfinite(v) and v > 0, f"{k}={v}"


def test_spar_engagement_meets_bending_with_SF():
    """The chosen spar socket length must satisfy the bearing-couple requirement at the
    requested safety factor: p = 6 M /(D L^2) <= sigma_allow  =>  SF >= extra_sf."""
    s, _ = _sz()
    assert s["spar_engage_chosen_mm"] >= s["spar_engage_required_mm"] - 1e-9
    assert s["spar_bearing_SF"] >= s["extra_sf"] - 1e-6           # >= 1.5
    assert s["spar_governed_by"] in ("bending load", "handling minimum")


def test_pin_and_bolt_have_positive_margin_and_named_driver():
    """Pin shear and bolt tension clear their allowables; each dimension names what
    governs it (load vs handling vs locating) — no silent picks."""
    s, _ = _sz()
    assert s["pin_shear_SF"] >= s["extra_sf"]                     # torsion shear margin
    assert s["bolt_tension_SF"] >= s["extra_sf"]                  # retention margin
    assert s["pin_governed_by"] in ("torsion load", "handling minimum")
    assert s["pin_engage_governed_by"] in ("locating precision", "bearing load", "handling minimum")
    # locating-precision length must actually enforce <= the stated max play
    play_deg = math.degrees(math.atan(0.20 / s["pin_engage_chosen_mm"]))
    assert play_deg <= 0.5 + 1e-6


def test_heavier_design_needs_more_spar_engagement():
    """Sizing responds to load: a bigger/heavier wing raises M_root and the required
    spar engagement (monotone) — proof the number is derived, not constant."""
    inp = DesignInputs()
    light = wing_joint_sizing(DV, inp, evaluate(DV, inp))
    big = DesignVars(span_m=2.6, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                     twist_deg=-2.0, rotor_radius_m=0.30, airfoil="naca4412")
    heavy = wing_joint_sizing(big, inp, evaluate(big, inp))
    assert heavy["M_root_Nm"] > light["M_root_Nm"]
    assert heavy["spar_engage_required_mm"] >= light["spar_engage_required_mm"] - 1e-9


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
