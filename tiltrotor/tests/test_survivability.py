"""Power-loss survivability tests — run:
    .venv/Scripts/python.exe tests/test_survivability.py

Total-power-loss (all-motor / all-battery) survivability: the airplane-mode
glide footprint and the helicopter-mode height-velocity (HV) avoid region.
Plain asserts, no pytest dependency (mirrors test_smoke.py).
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor.survivability import power_loss_survivability

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")


def _finite(x) -> bool:
    return isinstance(x, (int, float)) and math.isfinite(x)


def test_power_loss_survivability():
    inp = DesignInputs()
    res = evaluate(DV, inp)
    s = power_loss_survivability(DV, inp, res)

    # airplane-mode glide: ratio positive and ~ cruise L/D
    assert s["glide_ratio"] > 0
    assert abs(s["glide_ratio"] - res.cruise_LD) < 1e-6      # glide ratio = cruise L/D

    # glide range monotone: more altitude -> reaches farther
    assert s["glide_range_from_300m_m"] > s["glide_range_from_100m_m"] > 0
    # footprint is the altitude x (L/D) reachable radius
    assert abs(s["glide_range_from_100m_m"] - 100.0 * s["glide_ratio"]) < 1e-6

    # best-glide (min-drag) speed and a positive sink rate
    assert s["best_glide_speed_ms"] > 0
    assert s["best_glide_sink_rate_ms"] > 0

    # HV avoid-region knee: a non-negative height, at hover (zero forward speed)
    assert s["hv_knee_height_m"] >= 0
    assert s["hv_knee_speed_ms"] == 0
    # recovery height must sit above the low-speed knee (there is an avoid band)
    assert s["recovery_height_m"] >= s["hv_knee_height_m"]

    # fixed-pitch honesty + energy basis present
    assert s["fixed_pitch_no_autorotation"] is True
    assert s["autorotation_index"] >= 0
    assert s["rotor_ke_total_J"] > 0

    # the airplane-mode glide-landing option is reported as a bool
    assert isinstance(s["airplane_glide_landing_viable"], bool)

    # redundancy tie-in to failure_modes (total loss is the N-1 complement)
    assert isinstance(s["single_motor_survivable"], bool)

    # everything scalar is finite
    for k in ("glide_ratio", "glide_range_from_100m_m", "glide_range_from_300m_m",
              "best_glide_speed_ms", "best_glide_sink_rate_ms", "best_glide_LD",
              "glide_angle_deg", "v_stall_ms", "hv_knee_height_m", "hv_knee_speed_ms",
              "recovery_height_m", "avoid_speed_max_ms", "rotor_ke_total_J",
              "rotor_rpm", "autorotation_index", "disk_loading_Nm2"):
        assert _finite(s[k]), f"{k} not finite: {s[k]}"

    assert isinstance(s["survivability_summary"], str) and s["survivability_summary"]


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
