"""3-D nonlinear lifting-line cross-check via MachUpX (USU AeroLab).

The tool's cruise aero comes from AeroSandbox's VLM/AeroBuildup (linear vortex
lattice). MachUpX solves Phillips' NUMERICAL nonlinear lifting-line: it couples
the 3-D induced angle to each section's REAL 2-D viscous polar, so it captures
nonlinear lift, tip effects and stall onset that a linear VLM misses, and it
returns a viscous-corrected span loading. We feed each section the actual airfoil
polar (fitted from NeuralFoil at the flight Re) so the drag it reports is real.

It is a lifting-surface method (wing + tail), so like the VLM it does NOT see the
fuselage/interference — that is the RANS (SU2) job. This is the reliable, seconds-
fast 3-D fidelity step above VLM; the two bracketing methods (VLM low, RANS high)
put MachUpX in between.
"""
from __future__ import annotations

import numpy as np

from .config import DesignInputs, DesignVars
from .mission import Result


def _airfoil_linear_model(airfoil_name: str, Re: float, mach: float) -> dict:
    """Fit a MachUpX 'linear' airfoil (lift slope, zero-lift alpha, CD polynomial in
    CL) from the real 2-D viscous polar (NeuralFoil) at the flight Reynolds number."""
    from .airfoils import resolve
    af = resolve(airfoil_name)
    alphas = np.array([-4.0, -2.0, 0.0, 2.0, 4.0, 6.0, 8.0])
    aero = af.get_aero_from_neuralfoil(alpha=alphas, Re=Re, mach=mach)
    CL = np.array(aero["CL"]).flatten()
    CD = np.array(aero["CD"]).flatten()
    CM = np.array(aero["CM"]).flatten()
    lin = (alphas >= -4) & (alphas <= 6)
    slope, intercept = np.polyfit(np.radians(alphas[lin]), CL[lin], 1)
    aL0 = -intercept / slope                                    # zero-lift alpha (rad)
    cd2, cd1, cd0 = np.polyfit(CL, CD, 2)                        # CD = CD0 + CD1*CL + CD2*CL^2
    return {
        "type": "linear",
        "aL0": float(aL0), "CLa": float(slope),
        "CmL0": float(np.mean(CM)), "Cma": 0.0,
        "CD0": float(max(cd0, 1e-4)), "CD1": float(cd1), "CD2": float(max(cd2, 1e-4)),
    }


def _airplane_dict(dv: DesignVars, af_model: dict, mtow_kg: float,
                   n_wings: int = 1) -> dict:
    """The lifting surfaces this configuration HAS.

    This built one full-area `main_wing` whatever `n_wings` said, so for a tandem the
    higher-fidelity lifting-line cross-check ran on a different aeroplane from the one
    the tool designs -- one wing where there are two, at twice the chord. A cross-check
    of the wrong configuration is worse than none, because it agrees.
    """
    from .config import REAR_WING_X_LE_OVER_ROOT
    from .geometry import panel_chords
    n = max(1, int(n_wings or 1))
    c_root, c_tip = panel_chords(dv, n)

    def _panel(ident, dx=0.0, is_main=True):
        w = {"ID": ident, "side": "both", "is_main": is_main,
             "semispan": dv.span_m / 2,
             "chord": [[0.0, c_root], [1.0, c_tip]],
             "sweep": dv.sweep_deg,
             "twist": [[0.0, 0.0], [1.0, dv.twist_deg]],
             "airfoil": "section",
             "grid": {"N": 60}}
        if dx:
            w["connect_to"] = {"dx": dx}
        return w

    wings = {"main_wing": _panel(1)}
    if n == 2:
        # MachUpX's dx is positive FORWARD, so the rear wing sits at a negative offset.
        wings["rear_wing"] = _panel(2, dx=-REAR_WING_X_LE_OVER_ROOT * c_root,
                                    is_main=False)
    return {
        "weight": mtow_kg * 9.81,
        "airfoils": {"section": af_model},
        "wings": wings,
    }


def machupx_cruise(dv: DesignVars, inp: DesignInputs, res: Result) -> dict:
    """Run MachUpX at the cruise point; return its L/D at the design CL and the
    VLM/AeroBuildup comparison. Sweeps alpha, interpolates CD at the cruise CL."""
    import aerosandbox as asb
    import machupX as mx
    m = inp.mission
    atmo = asb.Atmosphere(altitude=m.altitude_m)
    rho, mu, a_snd = float(atmo.density()), float(atmo.dynamic_viscosity()), float(atmo.speed_of_sound())
    V, MAC = m.cruise_speed_ms, dv.mean_chord_m
    Re = rho * V * MAC / mu
    mach = V / a_snd
    af_model = _airfoil_linear_model(dv.airfoil, Re, mach)
    airplane = _airplane_dict(dv, af_model, res.mtow_kg,
                              int(getattr(inp, "n_wings", 1) or 1))

    alphas = [0.0, 2.0, 4.0, 6.0, 8.0]
    CLs, CDs = [], []
    for a in alphas:
        scene = mx.Scene({
            "solver": {"type": "nonlinear", "convergence": 1e-8},
            "units": "SI",
            "scene": {"atmosphere": {"rho": rho},
                      "aircraft": {"ac": {"file": airplane,
                                          "state": {"type": "aerodynamic",
                                                    "velocity": V, "alpha": a}}}},
        })
        fm = scene.solve_forces(dimensional=False, non_dimensional=True, verbose=False)
        tot = fm["ac"]["total"]
        CLs.append(float(tot["CL"]))
        CDs.append(float(tot["CD"]))
    CLs, CDs = np.array(CLs), np.array(CDs)
    cl_target = res.cruise_CL
    cd_mux = float(np.interp(cl_target, CLs, CDs))              # CL monotonic in alpha
    ld_mux = cl_target / cd_mux if cd_mux > 0 else 0.0

    # apples-to-apples: SAME wing-only geometry through AeroSandbox VLM+AeroBuildup.
    # (Result.cruise_LD is the WHOLE aircraft — fuselage/tail/margin — not comparable.)
    from .geometry import build_airplane
    ap = build_airplane(dv, 1, material=inp.material)
    aa = np.array(alphas)
    ab = asb.AeroBuildup(airplane=ap,
                         op_point=asb.OperatingPoint(atmosphere=atmo, velocity=V, alpha=aa)).run()
    CL_asb = np.array(ab["CL"]).flatten()
    CD_asb = np.array(ab["CD"]).flatten()
    cd_asb = float(np.interp(cl_target, CL_asb, CD_asb))
    ld_asb = cl_target / cd_asb if cd_asb > 0 else 0.0
    return {
        "Re": Re, "mach": mach, "cruise_CL": cl_target,
        "airfoil_model": af_model,
        "CL_sweep": CLs.tolist(), "CD_sweep": CDs.tolist(), "alpha_sweep": alphas,
        "wing_CD_machupx": cd_mux, "wing_LD_machupx": ld_mux,        # nonlinear lifting-line
        "wing_CD_asb": cd_asb, "wing_LD_asb": ld_asb,                # VLM + AeroBuildup
        "wing_LD_ratio": ld_mux / ld_asb if ld_asb > 0 else 1.0,     # method agreement (wing only)
    }
