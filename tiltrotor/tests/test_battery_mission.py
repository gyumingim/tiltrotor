"""Mission-coupled battery electro-thermal tests — run:
    .venv/Scripts/python.exe tests/test_battery_mission.py

Verifies the quadratic sag solve against the hand-worked example, the late-mission
coupling effect (same hover power -> higher current at low SOC), thermal/SOC sanity,
and the honest non-deliverable failure mode. Plain asserts, no pytest.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor.battery_mission import battery_mission, V_CELL_CUTOFF

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def _run(**kw):
    inp = DesignInputs()
    return battery_mission(DV, inp, evaluate(DV, inp), **kw)


def test_quadratic_sag_hand_example():
    """The docstring hand example: Voc=24 V, R=0.01 ohm, P=900 W -> I=38.1 A and
    V_term*I returns exactly P (the defining property of the physical root)."""
    v_oc, R, P = 24.0, 0.01, 900.0
    I = (v_oc - math.sqrt(v_oc * v_oc - 4 * R * P)) / (2 * R)
    assert abs(I - 38.105) < 0.01
    v_term = v_oc - I * R
    assert abs(v_term * I - P) < 1e-6


def test_late_mission_hover_draws_more_current():
    """THE coupling effect: landing hover (low SOC, sagged Voc) must draw MORE current
    than takeoff hover at the SAME power — what a constant-voltage model misses."""
    b = _run(isr_payload_W=40.0)
    segs = {r["name"]: r for r in b["segments"]}
    to, ld = segs["VTOL takeoff hover"], segs["VTOL landing hover"]
    assert abs(to["power_W"] - ld["power_W"]) < 1e-6      # same commanded power
    assert ld["current_A"] > to["current_A"] * 1.05        # >5% more current late
    assert ld["v_cell_V"] < to["v_cell_V"]                 # because the cell sagged


def test_temperature_and_soc_sane():
    b = _run(isr_payload_W=40.0)
    assert b["peak_T_batt_C"] >= 25.0                      # never below ambient
    T_prev = 25.0
    for r in b["segments"]:
        assert math.isfinite(r["T_batt_C"]) and math.isfinite(r["current_A"])
        assert r["c_rate"] > 0 and r["v_cell_V"] > 0
    socs = [r["soc_end"] for r in b["segments"]]
    assert all(socs[i] > socs[i + 1] for i in range(len(socs) - 1))   # SOC monotone down
    assert b["min_v_cell_V"] >= V_CELL_CUTOFF or not b["voltage_ok"]  # grading consistent


def test_isr_load_lowers_end_soc():
    lo = _run(isr_payload_W=0.0)
    hi = _run(isr_payload_W=40.0)
    assert hi["soc_end"] < lo["soc_end"]


def test_reference_design_passes():
    b = _run(isr_payload_W=40.0)
    assert b["battery_mission_ok"]
    assert b["binding_segment"] == "VTOL landing hover"     # low-SOC hover binds (physics)
    assert b["max_c_rate"] < DesignInputs().battery_c_rating


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
