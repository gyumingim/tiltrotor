"""Ground / air (Coleman-Feingold) resonance screen tests.

Run: .venv/Scripts/python.exe tests/test_ground_resonance.py
No pytest dependency; plain asserts (mirrors test_smoke.py).
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.ground_resonance import ground_resonance
from tiltrotor.mission import evaluate

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def _finite_pos(x):
    return isinstance(x, float) and math.isfinite(x) and x > 0.0


def test_ground_resonance_basic():
    """Lag freq, inplane class, whirl & support freqs, and safety flag are sane."""
    inp = DesignInputs()
    g = ground_resonance(DV, inp, evaluate(DV, inp))

    # lag frequency reused from blade_structure must be a positive per-rev value
    assert _finite_pos(g["lag_freq_per_rev"])

    # inplane classification is exactly 'stiff' or 'soft'
    assert g["inplane_class"] in ("stiff", "soft")
    # ... and self-consistent with nu_lag ><1
    assert (g["inplane_class"] == "stiff") == (g["lag_freq_per_rev"] > 1.0)

    # regressing-lag & support frequencies finite and positive (Hz)
    assert _finite_pos(g["regressing_lag_freq_Hz"])
    assert _finite_pos(g["progressing_lag_freq_Hz"])
    assert _finite_pos(g["support_freq_Hz"])

    # safety flag is a bool; verdict string present
    assert isinstance(g["ground_resonance_safe"], bool)
    assert isinstance(g["coalescence_in_range"], bool)
    assert isinstance(g["verdict"], str) and len(g["verdict"]) > 0


def test_stiff_inplane_is_immune():
    """This proprotor is STIFF-inplane -> inherently free of ground/air resonance."""
    inp = DesignInputs()
    g = ground_resonance(DV, inp, evaluate(DV, inp))

    assert g["lag_freq_per_rev"] > 1.0            # stiff-inplane by design
    assert g["inplane_class"] == "stiff"
    assert g["is_stiff_inplane"] is True
    assert g["ground_resonance_safe"] is True     # the expected, confirmed result
    assert not g["coalescence_in_range"]          # modes never coalesce in the RPM range

    # regressing-lag mode sits far ABOVE the support (no coalescence)
    assert g["regressing_lag_freq_Hz"] > g["support_freq_Hz"]
    assert g["separation_ratio_operating"] > 2.0


def test_coalescence_diagram_shape():
    """The frequency-coalescence diagram has matching, physical branches."""
    inp = DesignInputs()
    g = ground_resonance(DV, inp, evaluate(DV, inp))
    d = g["diagram"]
    n = len(d["rpm"])
    assert n > 5
    assert len(d["regressing_lag_Hz"]) == n
    assert len(d["progressing_lag_Hz"]) == n
    assert len(d["support_Hz"]) == n

    # RPM sweep starts at 0 and ends at the operating RPM
    assert d["rpm"][0] == 0.0
    assert abs(d["rpm"][-1] - g["rpm"]) < 1e-6

    # progressing branch is always above the regressing branch; both positive
    for reg, prog, sup in zip(d["regressing_lag_Hz"], d["progressing_lag_Hz"],
                              d["support_Hz"]):
        assert prog >= reg > 0.0
        assert sup > 0.0

    # support frequency is RPM-independent (structural)
    assert max(d["support_Hz"]) - min(d["support_Hz"]) < 1e-9

    # stiff-inplane: the regressing branch never dips to the support (no crossing)
    assert min(d["regressing_lag_Hz"]) > max(d["support_Hz"])


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
