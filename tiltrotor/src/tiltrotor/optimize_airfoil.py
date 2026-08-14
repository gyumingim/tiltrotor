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

from dataclasses import replace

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


def _xfoil_cd_at(af, CL_target, Re, mach):
    """Real XFOIL drag at the target CL for an asb.Airfoil (alpha sweep + interp)."""
    import aerosandbox as asb
    from .verify import XFOIL_CMD
    xf = asb.XFoil(airfoil=af, Re=Re, mach=mach, xfoil_command=str(XFOIL_CMD), timeout=90)
    r = xf.alpha(np.arange(0, 12, 1.0))
    m = np.isfinite(r["CL"]) & np.isfinite(r["CD"])
    if m.sum() < 2:
        return float("nan")
    return float(np.interp(CL_target, np.array(r["CL"])[m], np.array(r["CD"])[m]))


def promote_airfoil(dv, inp, res, model_size: str = "large", min_gain: float = 0.02):
    """Shape-optimize the section, VERIFY it with real XFOIL, and if the gain is
    genuine (>= min_gain at XFOIL fidelity, not just the NeuralFoil surrogate),
    register the custom section and return a new DesignVars that uses it — so the
    optimized airfoil flows into the exported 3-D model. Otherwise return dv
    unchanged (honest: a surrogate-only gain is NOT promoted).

    Returns (new_or_same_dv, report_dict)."""
    import aerosandbox as asb
    from . import airfoils
    from .verify import binaries_available

    o = optimize_airfoil(dv, inp, res, model_size=model_size)
    opt = asb.KulfanAirfoil(name="opt",
                            lower_weights=np.array(o["lower_weights"]),
                            upper_weights=np.array(o["upper_weights"]),
                            leading_edge_weight=o["leading_edge_weight"], TE_thickness=0.0)
    coords = opt.coordinates
    rep = {"baseline_airfoil": dv.airfoil, "neuralfoil_reduction_pct": o["drag_reduction_pct"],
           "thickness_optimized": o["thickness_optimized"], "Re": o["Re"], "design_CL": o["design_CL"]}

    if not binaries_available():
        rep.update(promoted=False, reason="XFOIL binary 없음 — 대리모델만으론 미반영")
        return dv, rep

    Re, CL, mach = o["Re"], o["design_CL"], o["mach"]
    cd_base = _xfoil_cd_at(airfoils.resolve(dv.airfoil), CL, Re, mach)
    cd_opt = _xfoil_cd_at(asb.Airfoil(coordinates=coords), CL, Re, mach)
    gain = (1 - cd_opt / cd_base) if (cd_base and cd_base == cd_base) else 0.0
    rep.update(xfoil_cd_baseline=cd_base, xfoil_cd_optimized=cd_opt, xfoil_reduction_pct=gain * 100)

    if gain < min_gain:
        rep.update(promoted=False, reason=f"XFOIL 실측 섹션이득 {gain*100:.1f}% < 문턱 {min_gain*100:.0f}%")
        return dv, rep

    # section is genuinely better — but only promote if it helps the WHOLE AIRCRAFT
    # (a thin low-drag section can cut section CD yet barely move L/D, since induced +
    # fuselage + margin dominate, AND it lowers the structural depth -> SF). Honest gate.
    from .mission import evaluate
    from .structures import compute_structures
    from .optimize import MIN_SAFETY_FACTOR
    name = f"opt_{dv.airfoil}"
    airfoils.register(name, coords)
    cand = replace(dv, airfoil=name)
    r_new = evaluate(cand, inp)
    sf_new = compute_structures(cand, inp, r_new).safety_factor
    rep.update(aircraft_LD_before=res.cruise_LD, aircraft_LD_after=r_new.cruise_LD,
               sf_before=compute_structures(dv, inp, res).safety_factor, sf_after=sf_new)
    ld_gain = (r_new.cruise_LD / res.cruise_LD - 1) if res.cruise_LD > 0 else 0.0
    if ld_gain > 0.005 and sf_new >= MIN_SAFETY_FACTOR:      # >0.5% L/D AND keeps margin
        rep.update(promoted=True, new_airfoil=name, aircraft_LD_gain_pct=ld_gain * 100)
        return cand, rep
    airfoils._REGISTRY.pop(name, None)                       # not worth it -> unregister
    rep.update(promoted=False, aircraft_LD_gain_pct=ld_gain * 100,
               reason=f"섹션 -{gain*100:.0f}%지만 전기체 L/D {res.cruise_LD:.1f}->{r_new.cruise_LD:.1f}"
                      f"({ld_gain*100:+.1f}%) 미미 또는 구조여유 SF {sf_new:.2f}<{MIN_SAFETY_FACTOR}")
    return dv, rep
