"""Pitch-SAS / stability-augmentation tests — run:
    .venv/Scripts/python.exe tests/test_control.py

No pytest dependency; plain asserts so it runs anywhere. The SAS design needs the
bare-airframe short-period mode (flightdynamics.flight_modes), which needs the AVL
binary; tests skip cleanly with a message when it is missing.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def _design():
    """Run the SAS design; return None (and print SKIP) if AVL is unavailable."""
    from tiltrotor import control_design as cd
    inp = DesignInputs()
    d = cd.design_pitch_sas(DV, inp, evaluate(DV, inp))
    if not d.get("available"):
        print("SKIP test_control (no avl.exe; flight_modes unavailable)")
        return None
    return d


def test_sas_improves_short_period():
    """The augmented aircraft must be no worse: more damped OR a better HQ level,
    and it must reach MIL-STD-1797A Level 1 (the whole point of the SAS)."""
    d = _design()
    if d is None:
        return
    bare, aug = d["bare"], d["augmented"]
    # more damped OR a better (lower) handling-qualities level
    assert aug["zeta"] >= bare["zeta"] - 1e-9 or aug["level"] <= bare["level"]
    assert aug["level"] == 1                      # SAS recovers Level 1
    assert aug["level"] <= bare["level"]          # never a regression
    assert d["improved"] is True


def test_gains_finite():
    """Reported feedback gains must be finite real numbers."""
    d = _design()
    if d is None:
        return
    Kq, Ktheta = d["gains"]["Kq"], d["gains"]["Ktheta"]
    assert math.isfinite(Kq) and math.isfinite(Ktheta)


def test_step_response_well_damped():
    """Closed-loop attitude step must settle in finite time with bounded overshoot."""
    d = _design()
    if d is None:
        return
    step = d["step"]
    assert math.isfinite(step["settling_time_s"]) and step["settling_time_s"] > 0
    assert 0.0 <= step["overshoot_pct"] < 100.0    # well-damped, not a wild ring
    assert step["settling_time_s"] < 60.0          # actually settles in a sane time


def test_improved_is_bool():
    """`improved` must be a plain bool (contract for downstream code)."""
    d = _design()
    if d is None:
        return
    assert isinstance(d["improved"], bool)


def test_augmented_cap_in_level1_band():
    """Closed-loop CAP and damping must sit inside the reused Level-1 bands."""
    d = _design()
    if d is None:
        return
    from tiltrotor import handling_qualities as hq
    aug = d["augmented"]
    assert hq.CAP_L1[0] <= aug["CAP"] <= hq.CAP_L1[1]
    assert hq.ZSP_L1[0] <= aug["zeta"] <= hq.ZSP_L1[1]
    assert hq._level_short_period(aug["CAP"], aug["zeta"]) == 1


def test_lqr_alternative_also_level1():
    """The LQR design path is a valid alternative that also reaches Level 1."""
    d = _design()
    if d is None:
        return
    from tiltrotor import control_design as cd
    inp = DesignInputs()
    dl = cd.design_pitch_sas(DV, inp, evaluate(DV, inp), method="lqr")
    assert dl["available"]
    assert dl["augmented"]["level"] == 1
    assert math.isfinite(dl["gains"]["Kq"]) and math.isfinite(dl["gains"]["Ktheta"])


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")


def test_the_modes_are_for_the_condition_the_aircraft_cruises_at():
    """The 6-DOF derivatives came from AVL at a hard-coded alpha = 3 deg.

    Both configurations cruise near 4.18 deg (CL 0.72 per panel), so 3.0 was a nearby but
    different flight condition. Measured on the monoplane: Cma -0.8357 -> -0.8292,
    CLa 5.640 -> 5.615, Cnb +0.0606 -> +0.0615, about 1%. Small -- and free to remove,
    because everything downstream (the modes, the MIL-STD handling grades,
    `control_design`'s gains) is then for the condition the aircraft is actually in
    rather than one near it.

    The polar is linear over this range, so one Newton step off the seed solve lands the
    trim: measured, alpha 4.182 deg gives CL 0.7163 against a 0.7166 target.
    """
    from tiltrotor import flightdynamics as fd, mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    for n_wings in (1, 2):
        inp = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=n_wings)
        res = mission.evaluate(dv, inp)
        m = fd.flight_modes(dv, inp, res)
        if not m.get("available"):
            import pytest
            pytest.skip("AVL unavailable")
        assert abs(m["CL_at_alpha"] - m["cruise_CL_target"]) < 0.01, (
            f"n_wings={n_wings}: derivatives taken where CL is {m['CL_at_alpha']:.4f}, "
            f"but the aircraft cruises at {m['cruise_CL_target']:.4f} -- the modes "
            "describe a flight condition this aeroplane is not in")
        assert abs(m["alpha_deg"] - 3.0) > 0.1, (
            f"n_wings={n_wings}: alpha stayed at the 3 deg seed, so the trim step is "
            "not running")
        assert 0.0 < m["alpha_deg"] < 12.0, m["alpha_deg"]
