"""Conversion-corridor tests — run: .venv/Scripts/python.exe tests/test_corridor.py

No pytest dependency; plain asserts so it runs anywhere (mirrors test_smoke.py).
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.conversion_corridor import conversion_corridor
from tiltrotor.mission import evaluate

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")


def test_corridor_arrays_and_edges():
    """The corridor returns nonempty, aligned arrays with positive, ordered edges."""
    inp = DesignInputs()
    c = conversion_corridor(DV, inp, evaluate(DV, inp))

    tilts = c["tilts_deg"]
    assert len(tilts) > 0                                   # nonempty
    for key in ("V_low_ms", "V_high_ms", "width_ms", "high_edge_limit",
                "V_whirl_ms", "V_struct_ms", "V_power_ms"):
        assert len(c[key]) == len(tilts)                    # aligned per-tilt arrays

    # sweep goes helicopter (90 deg) -> airplane (0 deg)
    assert tilts[0] > tilts[-1]
    assert 80 < tilts[0] <= 90 and 0 <= tilts[-1] < 10

    for i in range(len(tilts)):
        assert c["V_low_ms"][i] > 0                         # positive low edge at each tilt
        assert c["V_high_ms"][i] > 0                        # positive high edge at each tilt
        # high edge is the min of the three safety limits
        assert c["high_edge_limit"][i] in ("whirl", "structural", "power")
        assert abs(c["V_high_ms"][i]
                   - min(c["V_whirl_ms"][i], c["V_struct_ms"][i], c["V_power_ms"][i])) < 1e-6
        assert abs(c["width_ms"][i] - (c["V_high_ms"][i] - c["V_low_ms"][i])) < 1e-6


def test_corridor_low_edge_rises_toward_airplane():
    """Wing must carry more weight as the nacelle tilts to airplane mode: the
    low-speed (stall/handover) edge rises from ~hover to the airplane stall speed."""
    inp = DesignInputs()
    c = conversion_corridor(DV, inp, evaluate(DV, inp))
    # 90 deg (helicopter) low edge is the smallest; 0 deg (airplane) the largest
    assert c["V_low_ms"][0] < c["V_low_ms"][-1]
    # the airplane-mode low edge is the wing stall speed (0 deg carries all of W)
    assert abs(c["V_low_ms"][-1] - c["V_stall_airplane_ms"]) < 0.5
    assert 0 < c["V_stall_airplane_ms"] < c["V_cruise_ms"]   # stall below cruise


def test_corridor_exists_and_narrowest_reported():
    """corridor_exists is a bool, and the narrowest point + its binding limit come back."""
    inp = DesignInputs()
    c = conversion_corridor(DV, inp, evaluate(DV, inp))

    assert isinstance(c["corridor_exists"], bool)
    assert c["corridor_exists"]                             # this design can convert

    n = c["narrowest"]
    assert 0 <= n["tilt_deg"] <= 90
    assert n["width_ms"] > 0                                # a real (open) narrowest band
    assert n["V_low_ms"] > 0 and n["V_high_ms"] > 0
    assert n["V_high_ms"] > n["V_low_ms"]
    assert n["binding_limit"] in ("whirl", "structural", "power")
    # the narrowest width is indeed the minimum over the sweep
    assert abs(n["width_ms"] - min(c["width_ms"])) < 1e-9

    # reference limits are exposed and physical
    assert c["V_dive_ms"] > c["V_cruise_ms"]
    assert c["V_whirl_flutter_ms"] > 0
    assert c["T_max_N"] > c["weight_N"]                     # installed thrust > weight


def test_corridor_custom_tilts():
    """Caller-supplied nacelle angles are honored."""
    inp = DesignInputs()
    tilts = [90, 60, 30, 0]
    c = conversion_corridor(DV, inp, evaluate(DV, inp), tilts_deg=tilts)
    assert [round(t) for t in c["tilts_deg"]] == tilts
    assert len(c["V_low_ms"]) == 4


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
