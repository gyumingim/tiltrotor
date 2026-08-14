"""ADS-33E hover handling-qualities tests — run:
    .venv/Scripts/python.exe tests/test_ads33.py

Verifies the bandwidth/phase-delay COMPUTATION (against known transfer functions) and
that the vehicle assessment is sane, category-ordered, and Froude-aware. Plain asserts.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import numpy as np

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor import ads33_hover as A

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")


def test_phase_delay_tracks_transport_delay():
    """tau_p must increase monotonically with a known added transport delay — the
    defining property of the phase-delay metric (guards the computation)."""
    omega = np.logspace(-1, 2.5, 1500)
    jw = 1j * omega
    taus = []
    for td in (0.05, 0.10, 0.20):
        T = np.exp(-td * jw) / ((jw / 3.0) ** 2 + 2 * 0.5 * (jw / 3.0) + 1.0)
        g = 20 * np.log10(np.abs(T) + 1e-30)
        ph = np.degrees(np.unwrap(np.angle(T)))
        m = A.bandwidth_phase_delay(omega, g, ph)
        assert m["tau_p"] is not None and m["tau_p"] > 0
        taus.append(m["tau_p"])
    assert taus[0] < taus[1] < taus[2]                 # monotone in the delay
    assert taus[2] > 0.10                               # 0.20 s delay -> tau_p well above 0.1


def test_bandwidth_definitions_on_known_system():
    """omega_BWphase is where phase=-135, omega_180 where phase=-180, ordered."""
    omega = np.logspace(-1, 2.5, 1500)
    jw = 1j * omega
    T = np.exp(-0.08 * jw) / ((jw / 3.0) ** 2 + 2 * 0.6 * (jw / 3.0) + 1.0)
    g = 20 * np.log10(np.abs(T) + 1e-30)
    ph = np.degrees(np.unwrap(np.angle(T)))
    m = A.bandwidth_phase_delay(omega, g, ph)
    assert m["omega_BWphase"] is not None and m["omega_180"] is not None
    assert m["omega_BWphase"] < m["omega_180"]         # -135 reached before -180
    assert 0.5 < m["omega_BWphase"] < 20


def test_vehicle_result_sane():
    """The vehicle assessment lands in the physically expected band (research sanity:
    healthy small multirotor omega_BW ~2-5 rad/s, tau_p ~0.05-0.15 s)."""
    r = evaluate(DV, DesignInputs())
    a = A.ads33_hover_handling(DV, DesignInputs(), r, category="general")
    assert a["available"]
    for ax, d in a["axes"].items():
        assert d["omega_BW_rad_s"] is not None and 0.5 < d["omega_BW_rad_s"] < 10.0, ax
        assert d["tau_p_s"] is not None and 0.0 < d["tau_p_s"] < 0.30, ax
        assert d["level"] in (1, 2, 3)
        assert math.isfinite(d["alpha_max_rad_s2"]) and d["alpha_max_rad_s2"] > 0
        assert isinstance(d["gain_limited_PIO"], bool)


def test_tracking_is_stricter_than_general():
    """Target-acquisition/tracking boundaries are >= general, so the worst level under
    tracking is never better than under general."""
    r = evaluate(DV, DesignInputs())
    gen = A.ads33_hover_handling(DV, DesignInputs(), r, category="general")
    trk = A.ads33_hover_handling(DV, DesignInputs(), r, category="tracking")
    assert trk["worst_level"] >= gen["worst_level"]


def test_yaw_authority_below_pitch():
    """A multirotor's yaw control authority (reaction torque) is much lower than pitch
    (differential thrust x arm) — a real, load-bearing property of the config."""
    r = evaluate(DV, DesignInputs())
    a = A.ads33_hover_handling(DV, DesignInputs(), r, category="general")
    assert a["axes"]["yaw"]["alpha_max_rad_s2"] < a["axes"]["pitch"]["alpha_max_rad_s2"]


def test_froude_scaling_raises_boundaries():
    """Froude-scaling to a full-scale reference length raises the bandwidth boundaries
    (small UAV held to a higher bar), so the grade can only get worse, never better."""
    r = evaluate(DV, DesignInputs())
    raw = A.ads33_hover_handling(DV, DesignInputs(), r, category="general")
    fro = A.ads33_hover_handling(DV, DesignInputs(), r, category="general",
                                 froude_ref_length_m=10.0)
    assert fro["froude_factor"] > 1.0
    assert fro["worst_level"] >= raw["worst_level"]


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
