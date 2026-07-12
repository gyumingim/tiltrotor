"""Proprotor blade structural-dynamics tests — run:
    .venv/Scripts/python.exe tests/test_blade.py

No pytest dependency; plain asserts so it runs anywhere (mirrors test_smoke.py).
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")


def test_flap_frequency_per_rev_sane():
    """Rotating flap frequency ratio nu = omega_flap/Omega is positive, finite and in
    the physical band for a stiff-ish proprotor blade (~1.0-1.5/rev)."""
    from tiltrotor.blade_structure import blade_dynamics
    inp = DesignInputs()
    b = blade_dynamics(DV, inp, evaluate(DV, inp))
    nu = b["flap_freq_per_rev"]
    assert math.isfinite(nu) and nu > 0
    assert 0.8 < nu < 3.0                         # stiff-ish proprotor flap band
    # this is the number that can replace whirl_flutter_flap's assumed 1.1
    assert b["gimbal_freq_ratio_computed"] == nu


def test_southwell_stiffening():
    """Centrifugal (Southwell) stiffening: rotating flap freq > non-rotating."""
    from tiltrotor.blade_structure import blade_dynamics
    inp = DesignInputs()
    b = blade_dynamics(DV, inp, evaluate(DV, inp))
    assert b["flap_freq_rotating_rad_s"] > b["flap_freq_nonrot_rad_s"]
    assert b["flap_freq_per_rev"] > b["flap_freq_nonrot_per_rev"]
    assert b["southwell_stiffened"] is True


def test_lag_and_torsion_present():
    """First lag and torsion per-rev frequencies are positive & finite, and the
    stiff edgewise / torsion modes sit above the flap mode."""
    from tiltrotor.blade_structure import blade_dynamics
    inp = DesignInputs()
    b = blade_dynamics(DV, inp, evaluate(DV, inp))
    for k in ("lag_freq_per_rev", "torsion_freq_per_rev"):
        assert math.isfinite(b[k]) and b[k] > 0
    assert b["lag_freq_per_rev"] > b["flap_freq_per_rev"]      # edgewise is stiffer
    assert b["torsion_freq_per_rev"] > b["flap_freq_per_rev"]


def test_centrifugal_tension_large():
    """Root centrifugal tension is positive and dominates — tens of kgf on a
    blade weighing tens of grams."""
    from tiltrotor.blade_structure import blade_dynamics
    inp = DesignInputs()
    b = blade_dynamics(DV, inp, evaluate(DV, inp))
    assert b["root_tension_N"] > 0
    assert b["root_tension_N"] > 100.0                         # large (dominant load)
    # CF tension >> the blade's own weight
    assert b["root_tension_N"] > 10.0 * b["blade_mass_kg"] * 9.81


def test_blade_stress_and_safety():
    """Root stresses are positive; blade_safe is a bool and margin is consistent."""
    from tiltrotor.blade_structure import blade_dynamics
    inp = DesignInputs()
    b = blade_dynamics(DV, inp, evaluate(DV, inp))
    assert b["root_cf_stress_MPa"] > 0
    assert b["flap_bending_stress_MPa"] > 0
    assert b["combined_root_stress_MPa"] >= b["root_cf_stress_MPa"]
    assert isinstance(b["blade_safe"], bool)
    # margin-of-safety sign must agree with the safe flag
    assert (b["margin_of_safety"] >= 0.0) == b["blade_safe"]


def test_tip_deflection_reduced_by_rotation():
    """Blade tip deflects under thrust, and centrifugal stiffening reduces it."""
    from tiltrotor.blade_structure import blade_dynamics
    inp = DesignInputs()
    b = blade_dynamics(DV, inp, evaluate(DV, inp))
    assert b["tip_deflection_mm"] > 0
    assert b["tip_deflection_mm"] < b["tip_deflection_nonrot_mm"]   # CF stiffening
    assert 0.0 < b["cf_stiffening_factor"] < 1.0


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
