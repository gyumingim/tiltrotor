"""Fast tests for performance.py — run: .venv/Scripts/python.exe tests/test_performance.py

No pytest dependency; plain asserts so it runs anywhere. Mirrors test_smoke.py.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor.performance import mission_profile, payload_range

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")


def _finite(x):
    return isinstance(x, (int, float)) and math.isfinite(x)


def test_mission_profile_energy_and_soc():
    """Full-mission profile: positive energy, monotone-decreasing SOC, bool fit."""
    inp = DesignInputs()
    prof = mission_profile(DV, inp, evaluate(DV, inp))
    assert prof["total_energy_Wh"] > 0
    assert prof["total_time_min"] > 0
    assert len(prof["segments"]) == 8                       # the 8 mission phases
    soc = prof["soc_trace"]
    assert len(soc) == len(prof["segments"]) + 1
    assert abs(soc[0] - 1.0) < 1e-9                          # starts full
    for a, b in zip(soc, soc[1:]):
        assert b < a                                        # strictly decreasing (energy burned)
    assert isinstance(prof["fits_battery"], bool)
    assert all(_finite(r["energy_Wh"]) and r["energy_Wh"] > 0 for r in prof["segments"])


def test_mission_profile_fits_with_reserve_when_flight_only():
    """Flight-power-only profile reproduces the sizing energy -> fits with reserve,
    and ends right at the reserve line."""
    inp = DesignInputs()
    prof = mission_profile(DV, inp, evaluate(DV, inp), isr_payload_W=0.0)
    assert prof["fits_battery"]                             # sized design must fit its own mission
    assert abs(prof["soc_end"] - inp.mission.reserve_fraction) < 1e-3


def test_mission_profile_isr_eats_reserve():
    """Layering the ISR sensor draw increases energy and lowers the final SOC."""
    inp = DesignInputs()
    res = evaluate(DV, inp)
    base = mission_profile(DV, inp, res, isr_payload_W=0.0)
    isr = mission_profile(DV, inp, res, isr_payload_W=40.0)
    assert isr["total_energy_Wh"] > base["total_energy_Wh"]
    assert isr["soc_end"] < base["soc_end"]


def test_payload_range_curves_monotone():
    """Payload sweep: nonempty finite curves; endurance & range fall as payload rises."""
    inp = DesignInputs()
    pr = payload_range(DV, inp, evaluate(DV, inp))
    payloads = pr["payloads_kg"]
    endur = pr["endurance_min"]
    rng = pr["range_km"]
    assert len(payloads) > 3
    assert len(endur) == len(payloads) == len(rng)
    assert all(_finite(x) for x in payloads)
    assert all(_finite(x) for x in endur)
    assert all(_finite(x) for x in rng)
    # payloads returned sorted ascending; endurance/range must be non-increasing
    for i in range(1, len(payloads)):
        assert payloads[i] > payloads[i - 1]
        assert endur[i] <= endur[i - 1] + 1e-9              # heavier payload -> less endurance
        assert rng[i] <= rng[i - 1] + 1e-9                  # ... and less range


def test_payload_range_named_points():
    """Max-payload, max-range and corner points are returned, finite and consistent."""
    inp = DesignInputs()
    pr = payload_range(DV, inp, evaluate(DV, inp))
    mp = pr["max_payload_point"]
    mr = pr["max_range_point"]
    cn = pr["corner_point"]
    for pt in (mp, mr, cn):
        assert _finite(pt["payload_kg"]) and _finite(pt["range_km"])
        assert _finite(pt["endurance_min"]) and _finite(pt["battery_kg"])
    # max-payload carries the most; max-range carries the least (ferry) and flies furthest
    assert mp["payload_kg"] >= cn["payload_kg"] >= mr["payload_kg"]
    assert mr["range_km"] >= cn["range_km"] >= mp["range_km"]
    # the corner is the design payload with the full installed battery
    assert abs(cn["payload_kg"] - inp.mission.payload_kg) < 1e-6
    assert abs(cn["battery_kg"] - evaluate(DV, inp).battery_kg) < 1e-6


def test_payload_range_custom_payloads():
    """Caller-supplied payload list is honored and evaluated on the same physics."""
    inp = DesignInputs()
    pr = payload_range(DV, inp, evaluate(DV, inp), payloads_kg=[0.0, 1.0, 2.0])
    assert len(pr["payloads_kg"]) == 3
    assert all(_finite(x) and x >= 0 for x in pr["range_km"])


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
