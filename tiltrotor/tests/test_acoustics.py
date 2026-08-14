"""Rotor-noise / acoustic-signature tests — run:
    .venv/Scripts/python.exe tests/test_acoustics.py

No pytest dependency; plain asserts so it runs anywhere (mirrors test_smoke.py).
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs
from tiltrotor.mission import evaluate
from tiltrotor.optimize import DesignVars

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")


def test_acoustic_signature_physical():
    """Tip Mach subsonic, SPLs physical, dBA <= dB, detection range finite > 0."""
    from tiltrotor.acoustics import acoustic_signature
    inp = DesignInputs()
    a = acoustic_signature(DV, inp, evaluate(DV, inp))

    assert 0.0 < a["tip_Mach"] < 1.0                       # subsonic tips
    assert a["bpf_hz"] > 0                                  # real blade-passing tone
    assert len(a["harmonics_hz"]) >= 3
    assert math.isclose(a["harmonics_hz"][0], a["bpf_hz"])  # 1st harmonic == BPF

    for d in a["reference_distances_m"]:
        db, dba = a["SPL_dB"][d], a["SPL_dBA"][d]
        assert 30.0 <= db <= 140.0                          # physically plausible SPL
        assert dba <= db + 1e-6                              # A-weighting never adds (here)

    # far field: quieter with distance (spherical spreading)
    assert a["SPL_dB"][100.0] < a["SPL_dB"][10.0]

    dr = a["detection_range_m"]
    assert dr > 0 and math.isfinite(dr)


def test_a_weighting_penalizes_low_frequency():
    """A-weighting should strongly attenuate low freq and be ~flat near 1-2 kHz."""
    import numpy as np
    from tiltrotor.acoustics import a_weighting_db
    assert a_weighting_db(np.array([125.0]))[0] < -10.0     # low tone heavily de-weighted
    assert abs(a_weighting_db(np.array([1000.0]))[0]) < 1.0  # 1 kHz reference ~ 0 dB


def test_higher_tip_speed_is_louder():
    """Tip Mach drives rotor noise: raising tip speed raises SPL and detectability."""
    from tiltrotor.acoustics import acoustic_signature
    inp = DesignInputs()
    r = evaluate(DV, inp)
    base = acoustic_signature(DV, inp, r)

    class _Fast:  # stand-in exposing only what the model reads, faster tips
        n_rotors = inp.n_rotors
        rotor_blades = inp.rotor_blades
        rotor_tip_speed_ms = inp.rotor_tip_speed_ms * 1.4
        rotor_solidity = inp.rotor_solidity
        mission = inp.mission
    fast = acoustic_signature(DV, _Fast(), r)
    assert fast["tip_Mach"] > base["tip_Mach"]
    assert fast["SPL_dB"][10.0] > base["SPL_dB"][10.0]        # faster tips = louder
    assert fast["detection_range_m"] > base["detection_range_m"]  # heard from farther


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
