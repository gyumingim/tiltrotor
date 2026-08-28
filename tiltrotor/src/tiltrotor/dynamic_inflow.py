"""Pitt-Peters DYNAMIC INFLOW — the finite-state rotor inflow lag in hover.

The tool's rotor inflow elsewhere is STATIC momentum theory (``propulsion.py``:
``v_h = sqrt(T/(2 rho A))`` reached instantly). The real induced velocity has
inertia — the air column below the disk must be accelerated — so it responds to a
thrust change with a first-order lag. Pitt & Peters' finite-state model is the
standard flight-dynamics representation of that lag. This module gives the HOVER,
UNIFORM (one-state) reduction: the inflow time constant ``tau_lambda`` and how it
compares with the ESC/motor-prop spool lag ``ads33_hover.ROTOR_SPOOL_TAU_S`` that
the handling-qualities module currently assumes is the only thrust-response lag.

Governing model (Pitt & Peters, Vertica 1981; Peters & HaQuang, JAHS 1988)
--------------------------------------------------------------------------
Finite-state inflow, states lambda = (lambda_0, lambda_s, lambda_c) nondimensional
(induced velocity / (Omega R)), nondimensional time t_bar = Omega t:

    [M] {d lambda / d t_bar} + [V] [L]^-1 {lambda} = {C_T, -C_L, -C_M}

    [M] = (1/pi) diag(128/75, 16/45, 16/45)      (Pitt 1981 actuator-disk apparent mass)
    [L]_11 = 0.5 ,  off-diagonals ~ sqrt((1-sin a)/(1+sin a)) with wake skew a
    [V] = diag(V_T, V, V) ,  V_T = sqrt(mu^2 + lambda^2)   (mass-flow parameters)

(Matrices verified against Pitt & Peters 1981 as reproduced in Kucukdemiral/METU
"Comparison of Rotor Inflow Models for Flight Simulation Fidelity", eqs. 2.10-2.14.)

Hover reduction (verified, this is the headline result)
-------------------------------------------------------
In hover mu = 0, so the wake skew a* = atan(|lambda|/mu) -> 90 deg: sin a* = 1, the
sqrt((1-sin a*)/(1+sin a*)) off-diagonals VANISH, and [L] is diagonal with
L_11 = 0.5  (=> L^-1_11 = 2). The mass-flow parameter V_T = |lambda| = lambda_h
(hover total inflow = induced inflow). The uniform (thrust <-> inflow) equation
decouples to a scalar first-order lag:

    M_11 (d lambda_0 / d t_bar) + 2 lambda_h * lambda_0 = C_T
    <=> tau_bar (d lambda_0/d t_bar) + lambda_0 = C_T/(2 lambda_h),
        tau_bar = M_11 / (2 lambda_h)      (nondimensional, in rotor-rev radians)

Dimensionalise (t = t_bar/Omega, lambda_h = v_h/(Omega R) so lambda_h*Omega = v_h/R):

    tau_lambda = tau_bar / Omega = M_11 * R / (2 v_h)          [s]   (Omega CANCELS)

APPARENT-MASS VALUE — the one number the literature disagrees on (both cited):
  * M_11 = 8/(3 pi) = 0.84883  — the impermeable-disk apparent mass m_a = (8/3) rho R^3
    (Carpenter & Fridovich 1953: m_a = 0.637 x mass-of-air-in-sphere-of-radius-R, and
    (8/3)/((4/3)pi) = 2/pi = 0.637 confirms it), adopted by Peters & HaQuang 1988 and
    most flight-dynamics work. -> tau_lambda = (8/(3 pi)) R/(2 v_h) = 4 R/(3 pi v_h).
  * M_11 = 128/(75 pi) = 0.54325 — the original Pitt 1981 unsteady actuator-disk value
    (METU eq. 2.11). -> tau_lambda = (128/(75 pi)) R/(2 v_h) = 64 R/(75 pi v_h).
We report the 8/(3 pi) result as PRIMARY (most-cited; the prompt's requested basis) and
carry the Pitt-1981 variant alongside so the factor is transparent, not buried.

The linearised gain 2*lambda_h uses the Pitt-Peters FROZEN mass-flow parameter (V_T held
at trim). A fully-differentiated momentum theory (C_T = 2 lambda^2 => dC_T = 4 lambda_h
d lambda) instead gives Leishman's self-consistent unsteady-momentum lag
tau = M_11 R/(4 v_h) = 2 R/(3 pi v_h) (Leishman, Principles of Helicopter Aerodynamics,
sec. 10.11) — exactly half. We keep the ODE's steady state pinned to the tool's own
static momentum inflow (v_h) and use the Pitt-Peters apparent-mass tau_lambda for the RATE.

Thrust response with inflow dynamics (deliverable 2)
----------------------------------------------------
The commanded-thrust -> developed-thrust path has two first-order lags in series:
the ESC/motor+prop spool lag tau_spool (ads33_hover.ROTOR_SPOOL_TAU_S) and the inflow
lag tau_lambda (thrust cannot settle until the induced velocity has built up):

    T(s)/T_cmd(s) = 1/[(tau_spool s + 1)(tau_lambda s + 1)]

The equivalent (integral / low-frequency-phase) time constant of cascaded first-order
lags is the SUM of the individual constants:

    tau_effective = tau_spool + tau_lambda

so inflow dynamics add tau_lambda/tau_spool (fractional) to the effective lag. (Treating
inflow as a pure lag is the conservative delay estimate; the detailed collective response
is a mild lead-lag, but the settling/equivalent constant is well captured by the sum.)

Hand-worked numeric check (see test_dynamic_inflow.py)
------------------------------------------------------
R = 0.28 m, v_h = 5.0 m/s, primary M_11 = 8/(3 pi):
    tau_lambda = (8/(3 pi)) * 0.28 / (2 * 5.0)
               = 0.848826 * 0.28 / 10 = 0.0237671382 s   (= 4*0.28/(3 pi*5) exactly)
Reference design (R=0.28, evaluate() -> v_h ~ 5.18 m/s): tau_lambda ~ 0.023 s, i.e. ~23%
of the 0.10 s spool lag -> inflow lag is real but secondary for a small, heavily-loaded
UAV rotor (unlike full-scale rotors where lambda_h is smaller and tau_lambda ~ 0.1-0.3 s).

References: Pitt & Peters, Vertica 5(1), 1981; Peters & HaQuang, JAHS 33(4), 1988;
Carpenter & Fridovich, NACA TN 3044, 1953; Johnson, "Rotorcraft Aeromechanics", 2013,
ch. on dynamic inflow; Leishman, "Principles of Helicopter Aerodynamics", 2nd ed.,
sec. 10.11; Padfield, "Helicopter Flight Dynamics"; METU thesis eqs. 2.10-2.14.
"""
from __future__ import annotations

import math

from .ads33_hover import ROTOR_SPOOL_TAU_S

G = 9.81

# Pitt-Peters uniform-inflow apparent-mass coefficient M_11 (nondimensional).
APPARENT_MASS_UNIFORM = 8.0 / (3.0 * math.pi)          # 0.84883 — impermeable disk (primary)
APPARENT_MASS_UNIFORM_PITT1981 = 128.0 / (75.0 * math.pi)  # 0.54325 — Pitt 1981 actuator disk
# Hover mass-flow / gain factor: V_T * L^-1_11 = lambda_h * 2 => linearised gain 2*lambda_h.
HOVER_INFLOW_GAIN_FACTOR = 2.0
# Threshold: inflow dynamics "materially" slow the response if tau_lambda exceeds this
# fraction of the spool lag (prompt's criterion).
INFLOW_MATTERS_FRACTION = 0.25


def hover_induced_velocity_ms(thrust_per_rotor_N: float, rotor_radius_m: float,
                              rho: float = 1.225) -> float:
    """Momentum-theory hover induced velocity v_h = sqrt(T/(2 rho A)), A = pi R^2.

    The same relation the tool uses statically (propulsion.hover_power_W's
    P_ideal = T^1.5/sqrt(2 rho A) = T * v_h; identical to thermal.py's prop-wash v_i).
    """
    A = math.pi * rotor_radius_m ** 2
    return math.sqrt(max(thrust_per_rotor_N, 0.0) / (2.0 * rho * A))


def inflow_time_constant_s(rotor_radius_m: float, v_h_ms: float,
                           apparent_mass: float = APPARENT_MASS_UNIFORM) -> float:
    """Pitt-Peters hover uniform-inflow time constant tau_lambda = M_11 * R / (2 v_h) [s].

    With M_11 = 8/(3 pi) this is 4 R/(3 pi v_h). Omega cancels (see module docstring).
    """
    if v_h_ms <= 0.0:
        return float("inf")
    return apparent_mass * rotor_radius_m / (HOVER_INFLOW_GAIN_FACTOR * v_h_ms)


def simulate_linearized_inflow(tau_lambda_s: float, v_quasi_steady_ms: float,
                               v0_ms: float = 0.0, dt_s: float | None = None,
                               t_end_s: float | None = None) -> float:
    """Integrate the linearised inflow ODE to convergence; return the final v_i.

    tau_lambda * dv/dt + v = v_quasi_steady  (v_quasi_steady = the tool's static
    momentum inflow). Explicit Euler; steady state must recover v_quasi_steady for any
    tau. Used by the test to confirm the ODE relaxes to the momentum-theory inflow.
    """
    dt = dt_s if dt_s is not None else tau_lambda_s / 100.0
    t_end = t_end_s if t_end_s is not None else 30.0 * tau_lambda_s
    v = v0_ms
    t = 0.0
    while t < t_end:
        v += dt * (v_quasi_steady_ms - v) / tau_lambda_s
        t += dt
    return v


def dynamic_inflow_hover(dv, inp, res, rho: float | None = None) -> dict:
    """Hover dynamic-inflow summary for the vehicle's rotors.

    Returns v_h, tau_lambda (Pitt-Peters inflow lag), tau_spool (the ESC/motor lag
    ads33_hover assumes), tau_effective (series combination), and whether inflow
    dynamics materially slow the thrust response vs the spool-only assumption.
    """
    if rho is None:
        try:
            from . import aero
            rho = float(aero._atmosphere(inp.mission.altitude_m).density())
        except Exception:
            rho = 1.225

    R = dv.rotor_radius_m
    n = max(inp.n_rotors, 1)
    thrust_per_rotor = res.mtow_kg * G / n
    v_h = hover_induced_velocity_ms(thrust_per_rotor, R, rho)

    tau_lambda = inflow_time_constant_s(R, v_h)
    tau_lambda_pitt1981 = inflow_time_constant_s(R, v_h, APPARENT_MASS_UNIFORM_PITT1981)
    tau_spool = ROTOR_SPOOL_TAU_S

    tau_effective = tau_spool + tau_lambda            # series first-order lags
    lag_increase_frac = tau_lambda / tau_spool if tau_spool > 0 else float("inf")
    inflow_matters = tau_lambda > INFLOW_MATTERS_FRACTION * tau_spool

    return {
        "v_h": v_h,
        "tau_lambda": tau_lambda,
        "tau_lambda_pitt1981_variant": tau_lambda_pitt1981,
        "tau_spool": tau_spool,
        "tau_effective": tau_effective,
        "lag_increase_fraction": lag_increase_frac,   # tau_lambda/tau_spool
        "inflow_matters": inflow_matters,
        "apparent_mass_M11": APPARENT_MASS_UNIFORM,
        "thrust_transfer_function": (
            "T(s)/T_cmd(s) = 1/[(tau_spool s + 1)(tau_lambda s + 1)]; "
            f"tau_spool={tau_spool:.3f}s, tau_lambda={tau_lambda:.4f}s, "
            f"tau_effective=tau_spool+tau_lambda={tau_effective:.4f}s"
        ),
        "method": (
            "Pitt-Peters finite-state inflow, hover uniform (1-state) reduction: "
            "tau_lambda = M_11 * R/(2 v_h) = 4 R/(3 pi v_h) with M_11=8/(3 pi); "
            "thrust response = spool lag and inflow lag as series first-order lags."
        ),
        "references": (
            "Pitt & Peters (Vertica 1981); Peters & HaQuang (JAHS 1988); "
            "Carpenter & Fridovich (NACA TN 3044, 1953); Johnson, Rotorcraft "
            "Aeromechanics (2013); Leishman, Principles of Helicopter Aerodynamics, "
            "sec. 10.11; Padfield, Helicopter Flight Dynamics."
        ),
    }


if __name__ == "__main__":   # pragma: no cover
    from .config import DesignInputs, DesignVars
    from .mission import evaluate
    dv = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                    twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")
    inp = DesignInputs()
    d = dynamic_inflow_hover(dv, inp, evaluate(dv, inp))
    print(f"v_h            = {d['v_h']:.3f} m/s")
    print(f"tau_lambda     = {d['tau_lambda']*1000:.2f} ms  (Pitt-Peters inflow lag, M11=8/3pi)")
    print(f"  Pitt-1981    = {d['tau_lambda_pitt1981_variant']*1000:.2f} ms  (M11=128/75pi variant)")
    print(f"tau_spool      = {d['tau_spool']*1000:.2f} ms  (ads33_hover assumption)")
    print(f"tau_effective  = {d['tau_effective']*1000:.2f} ms  (series combination)")
    print(f"inflow adds     {d['lag_increase_fraction']*100:.1f}% to the lag; "
          f"inflow_matters={d['inflow_matters']}")
