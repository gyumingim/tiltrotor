"""Continuous-turbulence (Dryden PSD) gust-load tests — run:
    .venv/Scripts/python.exe tests/test_turbulence.py

Complements test_smoke.py's discrete-gust test. Plain asserts, no pytest.
Skips cleanly if aerosandbox / scipy are unavailable.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

try:
    import numpy as np
    from scipy import integrate
    from tiltrotor.config import DesignInputs, DesignVars, Mission
    from tiltrotor.mission import evaluate
    from tiltrotor import turbulence as T
except Exception as e:                       # missing dependency -> skip whole file
    print(f"SKIP test_turbulence (missing dependency: {type(e).__name__}: {e})")
    sys.exit(0)

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def _design():
    """A design that actually flies, found by scanning rather than pinned — the flyable
    rotor window moves whenever anything changes MTOW."""
    from tiltrotor.mission import evaluate as _ev
    inp = DesignInputs()
    radius = 0.12
    while radius <= 0.30 + 1e-9:
        dv = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                        twist_deg=-2.0, rotor_radius_m=round(radius, 4),
                        airfoil="naca4412")
        res = _ev(dv, inp)
        if res.feasible:
            return dv, inp, res
        radius += 0.005
    raise AssertionError("no flyable design to test turbulence on")


def test_psd_integrates_to_variance():
    """KEY correctness check: the vertical Dryden PSD integrates to sigma_w^2 over
    Omega in [0, inf). This verifies the model FORM and normalization."""
    for sigma_w, L_w in [(2.0, 30.0), (3.5, 150.0), (1.0, 5.0)]:
        var, err = integrate.quad(lambda W_: T.dryden_psd_wg(W_, sigma_w, L_w),
                                  0.0, np.inf, limit=400)
        assert abs(var - sigma_w ** 2) / sigma_w ** 2 < 0.02, \
            f"integral {var:.4f} != sigma_w^2 {sigma_w**2:.4f}"


def test_psd_variance_trapezoid_converges():
    """Same identity via a plain trapezoid sum on a finite grid — confirms the
    integration is converged (enough resolution and range), not just quad magic."""
    sigma_w, L_w = 3.0, 50.0
    # Range/resolution set by the turbulence scale: content lives near Omega ~ 1/L_w.
    Omega = np.linspace(0.0, 4000.0 / L_w, 400_000)
    var = np.trapezoid(T.dryden_psd_wg(Omega, sigma_w, L_w), Omega)
    assert abs(var - sigma_w ** 2) / sigma_w ** 2 < 0.02


def test_sigma_n_scales_linearly_with_sigma_w():
    """Double the turbulence intensity -> double the RMS load factor."""
    inp = DesignInputs()
    r = evaluate(DV, inp)
    lo = T.continuous_turbulence_loads(DV, inp, r, sigma_w_ms=1.5)
    hi = T.continuous_turbulence_loads(DV, inp, r, sigma_w_ms=3.0)
    assert abs(hi["sigma_n"] / lo["sigma_n"] - 2.0) < 1e-6
    assert abs(hi["sigma_n_dynamic"] / lo["sigma_n_dynamic"] - 2.0) < 1e-6


def test_closed_form_matches_numerical_integration():
    """Quasi-steady sigma_n from the closed form must equal the numerically
    integrated one (integrator converged)."""
    inp = DesignInputs()
    r = evaluate(DV, inp)
    o = T.continuous_turbulence_loads(DV, inp, r, severity="moderate")
    assert abs(o["sigma_n"] - o["sigma_n_closed_form"]) / o["sigma_n"] < 1e-4


def test_sigma_n_increases_with_airspeed():
    """Higher cruise speed -> higher gust load (gain grows ~ linearly with V)."""
    slow = DesignInputs(mission=Mission(cruise_speed_ms=15.0))
    fast = DesignInputs(mission=Mission(cruise_speed_ms=30.0))
    s = T.continuous_turbulence_loads(DV, slow, evaluate(DV, slow), severity="moderate")
    f = T.continuous_turbulence_loads(DV, fast, evaluate(DV, fast), severity="moderate")
    assert f["sigma_n"] > s["sigma_n"]
    assert f["sigma_n_dynamic"] > s["sigma_n_dynamic"]


def test_wing_loading_sensitivity_direction():
    """Sensitivity check: for fixed weight, a larger wing (more area, lower wing
    loading W/S) is MORE gust-sensitive -> higher sigma_n (gain ~ S/W)."""
    inp = DesignInputs()
    r = evaluate(DV, inp)
    big = DesignVars(span_m=2.4, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                     twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")
    small = DesignVars(span_m=1.6, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                       twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")
    # Hold W fixed (use r.mtow_kg from the reference) to isolate the S/W dependence.
    o_big = T.continuous_turbulence_loads(big, inp, r, severity="moderate")
    o_small = T.continuous_turbulence_loads(small, inp, r, severity="moderate")
    assert big.wing_area_m2 > small.wing_area_m2
    assert o_big["sigma_n"] > o_small["sigma_n"]     # larger area -> more gust load


def test_dynamic_alleviation_reduces_load():
    """Plunge dynamics relieves low-frequency gusts: dynamic sigma_n <= quasi-steady."""
    inp = DesignInputs()
    r = evaluate(DV, inp)
    o = T.continuous_turbulence_loads(DV, inp, r, severity="moderate")
    assert o["sigma_n_dynamic"] <= o["sigma_n"]
    assert 0.0 < o["alleviation_ratio"] <= 1.0


def test_severity_bands_ordered():
    """light < moderate < severe in both intensity and resulting load."""
    inp = DesignInputs()
    r = evaluate(DV, inp)
    outs = [T.continuous_turbulence_loads(DV, inp, r, severity=s)
            for s in ("light", "moderate", "severe")]
    sw = [o["sigma_w_ms"] for o in outs]
    sn = [o["sigma_n"] for o in outs]
    assert sw[0] < sw[1] < sw[2]
    assert sn[0] < sn[1] < sn[2]


def test_all_outputs_finite_and_positive():
    """Reference design: every reported quantity is finite and positive/sane."""
    inp = DesignInputs()
    r = evaluate(DV, inp)
    o = T.continuous_turbulence_loads(DV, inp, r, severity="moderate")
    for key in ("sigma_w_ms", "scale_length_Lw_m", "lift_slope_per_rad",
                "gust_to_load_gain_per_ms", "sigma_n", "sigma_n_dynamic",
                "n_design", "delta_n_design"):
        v = o[key]
        assert math.isfinite(v) and v > 0.0, f"{key}={v} not finite/positive"
    assert o["n_design"] > 1.0                       # turbulence adds load
    assert 0.0 < o["exceedance_probability"] < 0.01  # 3-sigma one-sided tail ~0.13%
    assert isinstance(o["within_limit"], bool)
    assert "MIL-HDBK-1797" in o["references"]


def test_the_alleviation_band_is_a_control_law_choice_not_model_uncertainty():
    """The two branches are the two LIMITS of one model, and the parameter between them
    is the altitude-hold bandwidth.

    Quasi-steady = the aircraft held rigidly at altitude (no heave). "Plunge-alleviated"
    = the aircraft left completely free to be pushed by the gust. Being pushed is what
    relieves the load, so an altitude-hold loop fights the relief and buys the load back.
    Reporting a 2x "band" without saying that leaves the reader thinking it is modelling
    uncertainty, when it is a design decision with a number attached.
    """
    from tiltrotor.turbulence import _sigma_n_with_hold, continuous_turbulence_loads
    dv, inp, res = _design()
    base = continuous_turbulence_loads(dv, inp, res, severity="moderate")
    free, rigid = base["sigma_n_dynamic"], base["sigma_n"]
    assert free < rigid, "free heave must relieve load relative to a held altitude"

    at_zero = _sigma_n_with_hold(dv, inp, res, 0.0, base, 0.7)
    assert abs(at_zero - free) / free < 0.02, (
        "zero altitude-hold gain must reproduce the free-heave branch")
    at_stiff = _sigma_n_with_hold(dv, inp, res, 60.0, base, 0.7)
    assert at_stiff > 0.9 * rigid, (
        "a very stiff altitude hold must approach the quasi-steady branch")

    # and it must be monotone in between: tighter hold, more load
    prev = at_zero
    for wz in (1.0, 2.0, 4.0, 8.0):
        cur = _sigma_n_with_hold(dv, inp, res, wz, base, 0.7)
        assert cur >= prev - 1e-9, f"load fell as the altitude hold tightened at {wz}"
        prev = cur


def test_turbulence_capability_is_reported_as_a_control_requirement():
    """The useful output is not a band but a requirement the autopilot must meet."""
    from tiltrotor.turbulence import altitude_hold_limit
    dv, inp, res = _design()
    lim = altitude_hold_limit(dv, inp, res)
    by = {L["severity"]: L for L in lim["limits"]}
    assert by["light"]["unlimited"], "light turbulence should not constrain the autopilot"
    mod = by["moderate"]
    assert mod["max_omega_z_rad_s"] is not None and 0.5 < mod["max_omega_z_rad_s"] < 10.0, (
        f"moderate turbulence should give a usable bandwidth ceiling, got {mod}")
    assert by["severe"]["max_omega_z_rad_s"] is None, (
        "severe turbulence must be reported as unflyable rather than as a gain setting")


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
