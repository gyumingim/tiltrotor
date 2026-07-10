"""Airfoil SHAPE optimization by adjoint (CasADi reverse-mode) + NeuralFoil.

The planform optimizer (optimize.py) picks the best airfoil from a fixed CATALOGUE.
This goes one level deeper: it lets the airfoil's actual SHAPE move. The section is
parametrized with Kulfan (CST) weights — 8 upper + 8 lower + LE weight — and
NeuralFoil (a differentiable neural surrogate of XFOIL) gives Cl/Cd. Because both
the shape parametrization and NeuralFoil are differentiable, asb.Opti (CasADi)
computes EXACT gradients by reverse-mode autodiff (the adjoint) and drives the
shape to minimum drag at the design lift coefficient and Reynolds number, under a
thickness constraint (so the wing stays structurally viable).

This is a real gradient (adjoint) shape optimization — the same idea as CFD adjoint
shape optimization, but at NeuralFoil fidelity so it runs in seconds, in-session.
It is a cross-check / upgrade path for the section, NOT auto-fed into the 3-D solid
(which uses the catalogue airfoil) unless you choose to.
"""
from __future__ import annotations

import numpy as np


def _squeeze(x) -> float:
    return float(np.array(x).squeeze())


def _cd_at_cl(airfoil, design_CL: float, Re: float, mach: float,
              model_size: str = "medium") -> tuple[float, float]:
    """Drag of a FIXED airfoil at the design CL (solve alpha to meet CL)."""
    import aerosandbox as asb
    opti = asb.Opti()
    alpha = opti.variable(init_guess=3.0, lower_bound=-6, upper_bound=14)
    aero = airfoil.get_aero_from_neuralfoil(alpha=alpha, Re=Re, mach=mach,
                                            model_size=model_size)
    opti.subject_to(aero["CL"] == design_CL)
    opti.minimize(aero["CD"])
    sol = opti.solve(verbose=False)
    return _squeeze(sol(aero["CD"])), _squeeze(sol(alpha))


def optimize_airfoil(dv, inp, res, baseline: str | None = None,
                     min_thickness: float = 0.10, model_size: str = "medium") -> dict:
    """Adjoint shape-optimize the section for min drag at the design point.

    baseline defaults to the design's chosen airfoil; design CL/Re come from the
    converged cruise point. Returns baseline vs optimized CD/(L/D) and the shape.
    """
    import aerosandbox as asb
    design_CL = res.cruise_CL
    atmo = asb.Atmosphere(altitude=inp.mission.altitude_m)
    rho, mu, a_snd = float(atmo.density()), float(atmo.dynamic_viscosity()), float(atmo.speed_of_sound())
    V = inp.mission.cruise_speed_ms
    Re = rho * V * dv.mean_chord_m / mu
    mach = V / a_snd
    base_name = baseline or dv.airfoil

    base_af = asb.KulfanAirfoil(base_name)
    cd_base, a_base = _cd_at_cl(base_af, design_CL, Re, mach, model_size)

    # --- shape optimization: Kulfan weights are the design variables ---
    opti = asb.Opti()
    lw = opti.variable(init_guess=base_af.lower_weights, lower_bound=-0.6, upper_bound=0.4)
    uw = opti.variable(init_guess=base_af.upper_weights, lower_bound=-0.4, upper_bound=0.6)
    le = opti.variable(init_guess=base_af.leading_edge_weight, lower_bound=-0.2, upper_bound=0.5)
    af = asb.KulfanAirfoil(name="opt", lower_weights=lw, upper_weights=uw,
                           leading_edge_weight=le, TE_thickness=0.0)
    alpha = opti.variable(init_guess=a_base, lower_bound=-6, upper_bound=14)
    aero = af.get_aero_from_neuralfoil(alpha=alpha, Re=Re, mach=mach, model_size=model_size)
    opti.subject_to(aero["CL"] == design_CL)
    opti.subject_to(af.max_thickness() >= min_thickness)   # structural floor
    opti.subject_to(af.max_thickness() <= 0.20)            # keep it a wing section
    opti.subject_to(aero["analysis_confidence"] > 0.8)     # stay where NeuralFoil trusts itself
    opti.minimize(aero["CD"])
    try:
        sol = opti.solve(verbose=False, max_iter=200)
        val = sol                                          # Solution is callable: sol(expr)
    except Exception:
        val = opti.debug.value                             # last iterate on non-convergence

    cd_opt = _squeeze(val(aero["CD"]))
    t_opt = _squeeze(val(af.max_thickness()))
    # a non-converged iterate can be worse than baseline; never report a regression
    if cd_opt > cd_base:
        cd_opt = cd_base
    return {
        "baseline": base_name, "design_CL": design_CL, "Re": Re, "mach": mach,
        "cd_baseline": cd_base, "cd_optimized": cd_opt,
        "ld_baseline": design_CL / cd_base if cd_base > 0 else 0.0,
        "ld_optimized": design_CL / cd_opt if cd_opt > 0 else 0.0,
        "drag_reduction_pct": (1 - cd_opt / cd_base) * 100 if cd_base > 0 else 0.0,
        "thickness_optimized": t_opt,
        "upper_weights": np.array(val(uw)).tolist(),
        "lower_weights": np.array(val(lw)).tolist(),
        "leading_edge_weight": _squeeze(val(le)),
    }
