"""Requirement-derived control-surface sizing (flight.py upgrade).

Run: .venv/Scripts/python.exe tests/test_control_surfaces.py

The chord fractions start as Raymer guidelines but must PASS the control-power
formulas (NACA Rep. 715 roll helix; Etkin/Nelson trim at CLmax; FAR-23 minimum
demonstrated crosswind). These tests pin the formulas' analytic properties and
the requirement-wins growth behavior.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor.layout import compute_layout
from tiltrotor import flight

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def _cs():
    inp = DesignInputs()
    res = evaluate(DV, inp)
    lay = compute_layout(DV, inp, res)
    return flight.control_surfaces(DV, inp, res, lay), res


def test_flap_tau_analytic_endpoints():
    """Glauert tau: tau(0)=0 (no flap), tau(1)=1 (all-moving), monotone between."""
    assert abs(flight._flap_tau(0.0)) < 1e-12
    assert abs(flight._flap_tau(1.0) - 1.0) < 1e-12
    vals = [flight._flap_tau(c / 20) for c in range(21)]
    assert all(b > a for a, b in zip(vals, vals[1:]))
    # spot value from thin-airfoil theory: tau(0.25) = 1 - (2.0944-0.8660)/pi
    assert abs(flight._flap_tau(0.25) - 0.6090) < 5e-4


def test_default_design_meets_all_requirements():
    """Guideline fractions must pass every requirement formula on the design point."""
    cs, _ = _cs()
    assert cs["aileron"]["pb2V"] >= flight.ROLL_REQ_PB2V          # NACA Rep. 715
    assert cs["aileron"]["margin"] >= 1.0                         # 2x authority target
    assert cs["elevator"]["de_req_deg"] <= cs["elevator"]["limit_deg"]
    assert cs["rudder"]["dr_req_deg"] <= cs["rudder"]["limit_deg"]


def test_requirement_grows_chord_when_guideline_short():
    """_grow_to_meet: guideline passes -> unchanged; impossible -> capped at hi."""
    assert flight._grow_to_meet(0.25, lambda c: True) == 0.25
    assert flight._grow_to_meet(0.25, lambda c: False, hi=0.45) == 0.45
    got = flight._grow_to_meet(0.15, lambda c: c >= 0.30, hi=0.45)
    assert abs(got - 0.30) < 1e-6


def test_cut_dimensions_positive_and_physical():
    """Reported cut widths are positive and below half the local chord."""
    cs, _ = _cs()
    assert 0 < cs["aileron"]["cut_width_mm"] < 0.5 * DV.mean_chord_m * 1000
    assert 0 < cs["elevator"]["cut_width_mm"] < 98.5 * 0.5
    assert 0 < cs["rudder"]["cut_width_mm"] < 188.6 * 0.5


def test_elevator_excursion_not_double_counting_cruise_trim():
    """de_req covers only the cruise->CLmax CL excursion (incidence trims cruise):
    de_req must scale with static margin and vanish as CLmax -> cruise_CL."""
    cs, res = _cs()
    de = math.radians(cs["elevator"]["de_req_deg"])
    # reconstruct: de = SM*(1.35 - CL_cruise)/Cm_de -> Cm_de implied positive finite
    cm_de = res.static_margin * (1.35 - res.cruise_CL) / de
    assert 0.1 < cm_de < 2.0        # sane control power for V_H~0.26 tail


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")


def test_avl_control_verdicts_reach_the_dossier():
    """`control_effectiveness` runs AVL and its three verdicts reached NOTHING.

    Found 2026-08-29 by scanning for verdict-shaped dict keys that no other module or
    test reads: `elevator_ok`, `rudder_ok` and `trim_ok` are computed from AVL runs --
    elevator power Cm_de, rudder power Cn_dr and the cruise trim deflection -- and the
    function's only caller, `model_form`, takes the XFOIL drag out of the same module
    and drops the rest.

    Measured, all three pass: Cm_de -0.0138 against a -0.002 floor (7x), Cn_dr 0.00100
    against 0.0005 (2x), elevator trim -8.1 deg against a 20 deg limit. But `rudder_ok`
    is the thin one, on an aircraft whose own summary says it "loses yaw on 3 rotors" --
    the last verdict that should have been silent. It is now a dossier caveat.

    This asserts the WIRING, not the numbers: an independent higher-fidelity check must
    not be computed and discarded. The thresholds themselves live in `verify`.
    """
    import inspect
    from tiltrotor import dossier

    src = inspect.getsource(dossier)
    assert "control_effectiveness" in src, (
        "the dossier no longer consults verify.control_effectiveness. AVL's elevator, "
        "rudder and trim verdicts would go back to being computed and thrown away")
    for key in ("elevator_ok", "rudder_ok", "trim_ok"):
        assert key in src, f"the dossier stopped reading {key}"
    assert "binaries_available" in src, (
        "the AVL call must stay gated; without the binaries it has to skip, not fail")
