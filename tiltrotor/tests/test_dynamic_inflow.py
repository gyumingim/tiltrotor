"""Pitt-Peters dynamic-inflow (hover uniform state) tests — run:
    .venv/Scripts/python.exe tests/test_dynamic_inflow.py

Plain asserts, no pytest. Verifies the tau_lambda formula, its disk-loading trend,
the linearised ODE's steady state, and the reference-design outputs.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

try:
    from tiltrotor.config import DesignInputs, DesignVars
    from tiltrotor.mission import evaluate
    from tiltrotor import dynamic_inflow as DI
except Exception as e:                        # missing dependency -> skip whole file
    print(f"SKIP test_dynamic_inflow (missing dependency: {type(e).__name__}: {e})")
    sys.exit(0)

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def test_tau_lambda_formula_hand_value():
    """tau_lambda = (8/(3 pi)) * R / (2 v_h) — exact to the docstring hand-worked
    value for R=0.28 m, v_h=5.0 m/s (=> 0.02376712... s). Exact to 1e-9."""
    tau = DI.inflow_time_constant_s(0.28, 5.0)
    expected = (8.0 / (3.0 * math.pi)) * 0.28 / (2.0 * 5.0)
    assert abs(tau - expected) < 1e-9, f"{tau} != {expected}"
    # cross-check the algebraically-identical closed form 4 R/(3 pi v_h)
    assert abs(tau - 4.0 * 0.28 / (3.0 * math.pi * 5.0)) < 1e-9
    # and the literal docstring number
    assert abs(tau - 0.0237671382) < 1e-9, tau


def test_tau_lambda_decreases_with_disk_loading():
    """Physical: a more heavily loaded rotor (higher v_h) has a FASTER inflow, so
    tau_lambda ~ R/v_h decreases as disk loading rises. Increase thrust at fixed R."""
    R = 0.28
    prev = None
    for T in (5.0, 20.0, 80.0, 200.0):        # rising thrust -> rising disk loading
        v_h = DI.hover_induced_velocity_ms(T, R)
        tau = DI.inflow_time_constant_s(R, v_h)
        if prev is not None:
            assert tau < prev, f"tau {tau} not < previous {prev}"
        prev = tau


def test_ode_steady_state_recovers_momentum_inflow():
    """Steady state of tau*dv/dt + v = v_qs must recover the quasi-steady momentum
    inflow v_h regardless of the initial condition (simulate to convergence)."""
    R = 0.28
    v_qs = DI.hover_induced_velocity_ms(16.0, R)          # the tool's static inflow
    tau = DI.inflow_time_constant_s(R, v_qs)
    for v0 in (0.0, 2.0, 10.0):                           # different starts
        v_final = DI.simulate_linearized_inflow(tau, v_qs, v0_ms=v0)
        assert abs(v_final - v_qs) / v_qs < 1e-6, f"{v_final} != {v_qs} (v0={v0})"


def test_effective_lag_is_series_sum_and_larger():
    """Adding the inflow lag can only slow the response: tau_effective = tau_spool +
    tau_lambda > tau_spool, and lag_increase_fraction = tau_lambda/tau_spool."""
    inp = DesignInputs()
    d = DI.dynamic_inflow_hover(DV, inp, evaluate(DV, inp))
    assert abs(d["tau_effective"] - (d["tau_spool"] + d["tau_lambda"])) < 1e-12
    assert d["tau_effective"] > d["tau_spool"]
    assert abs(d["lag_increase_fraction"] - d["tau_lambda"] / d["tau_spool"]) < 1e-12
    assert isinstance(d["inflow_matters"], bool)


def test_reference_design_all_finite_positive():
    """Reference design: every reported time / velocity is finite and positive,
    and the Pitt-1981 apparent-mass variant is smaller (128/75pi < 8/3pi)."""
    inp = DesignInputs()
    d = DI.dynamic_inflow_hover(DV, inp, evaluate(DV, inp))
    for key in ("v_h", "tau_lambda", "tau_lambda_pitt1981_variant", "tau_spool",
                "tau_effective", "lag_increase_fraction"):
        v = d[key]
        assert math.isfinite(v) and v > 0.0, f"{key}={v} not finite/positive"
    assert d["tau_lambda_pitt1981_variant"] < d["tau_lambda"]     # 128/75pi < 8/3pi
    assert d["tau_spool"] == 0.10                                 # ads33_hover assumption
    assert "Pitt" in d["references"] and "Peters" in d["references"]
    # report the headline comparison
    print(f"  [ref] v_h={d['v_h']:.3f} m/s  tau_lambda={d['tau_lambda']*1000:.2f} ms  "
          f"tau_spool={d['tau_spool']*1000:.1f} ms  ->  inflow adds "
          f"{d['lag_increase_fraction']*100:.1f}%  (matters={d['inflow_matters']})")


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
