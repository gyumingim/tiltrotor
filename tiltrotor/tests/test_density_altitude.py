"""Hot-day / density-altitude hover-performance tests — run:
    .venv/Scripts/python.exe tests/test_density_altitude.py

Plain asserts, no pytest (mirrors test_pbox.py). Skips cleanly if a dependency
is missing. Each test PROVES a property of the density-altitude module:
consistency with the sizing path at the ISA anchor, the correct physics
DIRECTION (power up, thrust margin down as the air thins), the documented
hand-calc density, the verdict fields, and that the limiting-condition logic
fires when a hard limit is actually crossed.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

try:
    from tiltrotor.config import DesignInputs, DesignVars, Mission
    from tiltrotor.mission import evaluate
    from tiltrotor import density_altitude as da
except Exception as e:                       # missing dependency -> skip whole file
    print(f"SKIP test_density_altitude (missing dependency: {type(e).__name__}: {e})")
    sys.exit(0)

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def test_isa_sl_reproduces_sized_hover_power_exactly():
    """The ISA sea-level grid point (15 C, 0 m) reproduces res.hover_power_W
    EXACTLY — the module is anchored to the sizing path, not a parallel model —
    and the hover thrust margin there equals TW_CONTROL_TARGET to round-off."""
    inp = DesignInputs()                       # default mission: ISA sea level
    r = evaluate(DV, inp)
    out = da.hot_day_performance(DV, inp, r)
    isa = out["isa_sl"]
    assert isa["hover_power_W"] == r.hover_power_W          # bit-exact anchor
    # Installed 2x control target is recovered at the sizing density.
    assert abs(isa["hover_margin"] - da.TW_CONTROL_TARGET) < 1e-6
    assert isa["hover_ok"] and isa["point_ok"]


def test_hover_power_up_margin_down_with_T_and_h():
    """Physics direction: as temperature or altitude rises (density falls), hover
    power required INCREASES and the thrust margin DECREASES — both strictly
    monotone along each axis (the standard density-altitude chart)."""
    inp = DesignInputs()
    r = evaluate(DV, inp)
    temps = (15, 25, 35, 45)
    alts = (0, 500, 1000, 1500)
    out = da.hot_day_performance(DV, inp, r, temps_C=temps, altitudes_m=alts)
    cell = {(g["temp_C"], g["altitude_m"]): g for g in out["grid"]}
    # increasing altitude at fixed T: power up, margin down
    for T in temps:
        P = [cell[(T, h)]["hover_power_W"] for h in alts]
        M = [cell[(T, h)]["hover_margin"] for h in alts]
        assert all(P[i + 1] > P[i] for i in range(len(P) - 1)), f"power not increasing with h at {T}C"
        assert all(M[i + 1] < M[i] for i in range(len(M) - 1)), f"margin not decreasing with h at {T}C"
    # increasing temperature at fixed h: power up, margin down
    for h in alts:
        P = [cell[(T, h)]["hover_power_W"] for T in temps]
        M = [cell[(T, h)]["hover_margin"] for T in temps]
        assert all(P[i + 1] > P[i] for i in range(len(P) - 1)), f"power not increasing with T at {h}m"
        assert all(M[i + 1] < M[i] for i in range(len(M) - 1)), f"margin not decreasing with T at {h}m"
    # density-altitude itself rises with both effects
    assert cell[(45, 1500)]["density_altitude_m"] > cell[(15, 0)]["density_altitude_m"]


def test_density_35C_sea_level_matches_hand_calc():
    """rho(35 C, 0 m) = 1.225 * 288.15/308.15 = 1.1455 kg/m^3 (docstring worked
    example) — the ideal-gas density-altitude correction, to 1e-3."""
    hand = 1.225 * 288.15 / 308.15             # = 1.14549...
    assert abs(da.density_actual(35.0, 0.0) - hand) < 1e-3
    assert abs(hand - 1.1455) < 1e-3           # the documented number itself
    # A hot day at sea level really does thin the air below ISA-SL density.
    assert da.density_actual(35.0, 0.0) < da.density_actual(15.0, 0.0)


def test_verdict_fields_present_and_finite():
    """The design-condition verdict (35 C / 500 m) and summary carry the promised
    fields, all finite, with a self-consistent point verdict and cited method."""
    inp = DesignInputs()
    r = evaluate(DV, inp)
    out = da.hot_day_performance(DV, inp, r)
    assert out["design_temp_C"] == 35.0 and out["design_altitude_m"] == 500.0
    assert isinstance(out["hot_day_ok"], bool)
    d = out["design_condition"]
    for k in ("rho", "hover_power_W", "hover_power_ratio", "hover_margin",
              "req_C_peak", "density_altitude_m"):
        assert math.isfinite(d[k]), f"{k} not finite"
    assert d["hover_power_W"] > 0 and d["rho"] > 0 and d["hover_margin"] > 0
    # hot_day_ok is exactly the design point's two-gate verdict.
    assert out["hot_day_ok"] == (d["hover_ok"] and d["c_rate_ok"])
    assert "ICAO" in out["references"] and "Doc 7488" in out["references"]
    # limiting_condition is either None (envelope clears) or a real failing point.
    lc = out["limiting_condition"]
    assert lc is None or (lc["hover_margin"] < 1.0 or not lc["c_rate_ok"])


def test_limiting_condition_fires_on_c_rate():
    """Give the pack a low C-rating so the hot/high corner exceeds it: the module
    must FLAG a limiting condition, and it must be the mildest (lowest hover
    power) point that violates a hard limit — the envelope boundary."""
    inp = DesignInputs()
    r = evaluate(DV, inp)
    full = da.hot_day_performance(DV, inp, r)
    # Pick the C-rating FROM the grid rather than pinning a number: the demanded
    # C-rate moves whenever the airframe changes (the 2026-08-07 fuselage-volume
    # fix shifted it from ~9.3-10.7 to ~9.1-10.4 by growing the pod, the mass and
    # therefore the battery). A hardcoded 10.5C silently stopped straddling the
    # range and the test failed for a reason that had nothing to do with the
    # behaviour under test. Straddle it by construction instead.
    cs = [g["req_C_peak"] for g in full["grid"]]
    c_pick = 0.5 * (min(cs) + max(cs))          # inside the grid by construction
    assert min(cs) < c_pick < max(cs)
    inp_lowC = DesignInputs()
    inp_lowC.battery_c_rating = c_pick
    out = da.hot_day_performance(DV, inp_lowC, r)
    lc = out["limiting_condition"]
    assert lc is not None, f"limiting condition should fire with a {c_pick:.2f}C pack"
    assert not lc["c_rate_ok"]
    failing = [g for g in out["grid"] if (g["hover_margin"] < 1.0 or not g["c_rate_ok"])]
    assert lc["hover_power_W"] == min(g["hover_power_W"] for g in failing)
    # The generous default pack (25C) clears the whole envelope.
    assert full["limiting_condition"] is None


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
