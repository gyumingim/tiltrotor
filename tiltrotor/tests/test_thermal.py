"""Thermal-model tests — run: .venv/Scripts/python.exe tests/test_thermal.py

No pytest dependency; plain asserts so it runs anywhere (mirrors test_smoke.py).
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor.thermal import thermal_analysis

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")

_COMPONENTS = ("motor", "esc", "battery")


def _analyze():
    inp = DesignInputs()
    return thermal_analysis(DV, inp, evaluate(DV, inp)), inp


def test_temperatures_are_physical():
    """Every component's steady-state temperature is above ambient and below a
    hard sanity ceiling (nothing melting / no negative-Kelvin nonsense)."""
    t, _ = _analyze()
    amb = t["ambient_C"]
    for name in _COMPONENTS:
        c = t["components"][name]
        assert amb < c["T_steady_C"] < 300.0, f"{name} T unphysical: {c['T_steady_C']}"
        assert c["dT_C"] > 0.0                       # heat raises temperature
        assert c["P_loss_W"] > 0.0                   # every part dissipates some heat
        assert c["area_m2"] > 0.0 and c["h_W_m2K"] > 0.0


def test_limiting_component_identified():
    """A limiting component is named and is one of the modelled parts."""
    t, _ = _analyze()
    assert t["limiting_component"] in _COMPONENTS
    # its reported limiting temperature matches that component's steady-state temp
    assert math.isclose(t["limiting_T_steady_C"],
                        t["components"][t["limiting_component"]]["T_steady_C"])


def test_motor_hotter_than_esc():
    """The motor dumps far more heat than its ESC, so in hover it runs hotter —
    a basic physical ordering the model must respect."""
    t, _ = _analyze()
    assert t["components"]["motor"]["P_loss_W"] > t["components"]["esc"]["P_loss_W"]
    assert t["components"]["motor"]["T_steady_C"] > t["components"]["esc"]["T_steady_C"]


def test_thermal_ok_is_bool():
    """thermal_ok / steady_state_safe are plain bools; margins are consistent
    with the exceeds-limit flags."""
    t, _ = _analyze()
    assert isinstance(t["thermal_ok"], bool)
    assert isinstance(t["steady_state_safe"], bool)
    for name in _COMPONENTS:
        c = t["components"][name]
        assert c["exceeds_limit"] == (c["margin_C"] < 0.0)


def test_hover_thermal_limit_reported():
    """hover_thermal_limit_min is a positive time (or +inf if steady-state safe),
    and is finite exactly when the design is NOT steady-state safe."""
    t, _ = _analyze()
    lim = t["hover_thermal_limit_min"]
    assert lim > 0.0
    assert math.isinf(lim) == t["steady_state_safe"]
    if not t["steady_state_safe"]:
        # the transient limit belongs to the identified limiting component
        assert math.isclose(
            lim, t["components"][t["limiting_component"]]["time_to_limit_min"])


def test_prop_wash_cools_motor():
    """Forced (prop-wash) convection on the motor must beat still-air natural
    convection — otherwise the hover motor would cook."""
    t, _ = _analyze()
    h_motor = t["components"]["motor"]["h_W_m2K"]
    h_natural = t["assumptions"]["h_natural_W_m2K"]
    assert h_motor > h_natural


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
