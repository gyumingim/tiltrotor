"""Fast smoke tests — run: .venv/Scripts/python.exe tests/test_smoke.py

No pytest dependency; plain asserts so it runs anywhere.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
from tiltrotor.geometry import build_airplane
from tiltrotor.mission import evaluate

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")


def test_geometry_area_matches():
    ap = build_airplane(DV, n_wings=1)
    assert abs(ap.s_ref - DV.wing_area_m2) < 1e-6


def test_both_tilt_configs_feasible():
    for tilt in (TiltConfig.ALL4, TiltConfig.FRONT2):
        r = evaluate(DV, DesignInputs(tilt=tilt))
        assert r.feasible, f"{tilt} infeasible: {r.reason}"
        assert 2 < r.mtow_kg < 20
        assert r.cruise_LD > 3


def test_front2_costs_more_than_all4():
    """Stopping the rear rotors must raise cruise power (extra drag)."""
    a = evaluate(DV, DesignInputs(tilt=TiltConfig.ALL4))
    f = evaluate(DV, DesignInputs(tilt=TiltConfig.FRONT2))
    assert f.cruise_power_W > a.cruise_power_W
    assert f.cruise_LD < a.cruise_LD


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
