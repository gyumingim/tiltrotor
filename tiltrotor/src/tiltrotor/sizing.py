"""(1) Constraint diagram (matching chart) — the standard first sizing step.

Plots power-to-weight (P/W, W/N) vs wing loading (W/S, N/m^2). Each requirement
draws a curve; the feasible region is bounded by them and the design point is the
smallest-wing / lowest-power corner that still satisfies everything. For a VTOL
the hover power loading usually dominates.

Curves:
  cruise : (P/W) = Vc / (eta_p * L/D(W/S))
  climb  : cruise + rate-of-climb  (excess power = ROC)
  stall  : vertical limit  W/S = 0.5*rho*Vstall^2*CLmax
  hover  : (P/W) = sqrt(DL/(2*rho)) / (FM*eta_motor)   [disk-loading momentum]

This mirrors the low-fidelity VTOL sizing in Sethi et al. (arXiv 2101.05672).
"""
from __future__ import annotations

from dataclasses import dataclass

import aerosandbox.numpy as np

from . import aero, propulsion
from .config import DesignInputs, DesignVars
from .geometry import build_airplane
from .mission import Result, _cruise_extra_CDA

G = 9.81
from .config import OSWALD_E          # single source in config.py
STALL_MARGIN = 1.2       # approach/stall speed = cruise / this (rough)


@dataclass
class SizingResult:
    ws_axis: list           # wing-loading x-axis (N/m^2)
    pw_cruise: list         # power loading curve (W/N)
    pw_climb: list
    ws_stall: float         # vertical stall limit (N/m^2)
    pw_hover: float         # horizontal hover requirement (W/N)
    ws_design: float        # selected design point
    pw_design: float
    wing_area_m2: float     # implied wing area at the design point
    installed_power_W: float


def compute_constraint_diagram(dv: DesignVars, inp: DesignInputs, res: Result) -> SizingResult:
    m = inp.mission
    atmo = aero._atmosphere(m.altitude_m)
    rho = atmo.density()
    W = res.mtow_kg * G
    AR = dv.aspect_ratio
    Vc = m.cruise_speed_ms

    # CLmax and profile CD0 from a quick polar
    ap = build_airplane(dv, n_wings=inp.n_wings, material=inp.material)
    polar = aero.cruise_polar(ap, Vc, m.altitude_m, _cruise_extra_CDA(dv, inp))
    CLmax = float(np.max(polar["CL"]))
    CD0 = float(np.min(polar["CD"])) * inp.drag_margin
    K = 1.0 / (np.pi * AR * OSWALD_E)

    # hover disk loading + BEMT figure of merit
    R = dv.rotor_radius_m
    DL = W / (inp.n_rotors * np.pi * R ** 2)
    fm = propulsion.figure_of_merit_bemt(W / inp.n_rotors, R, rho,
                                         inp.rotor_tip_speed_ms, inp.rotor_solidity, inp.blade_cd0)
    pw_hover = np.sqrt(DL / (2 * rho)) / (fm * propulsion.ETA_MOTOR)

    ws_stall = 0.5 * rho * (Vc / STALL_MARGIN) ** 2 * CLmax

    ws_axis = list(np.linspace(0.3 * ws_stall, ws_stall, 40))
    pw_cruise, pw_climb = [], []
    for ws in ws_axis:
        CL = ws / (0.5 * rho * Vc ** 2)
        CD = CD0 + K * CL ** 2
        LD = CL / CD
        pwc = Vc / (propulsion.ETA_PROP_CRUISE * LD)
        pw_cruise.append(pwc)
        pw_climb.append(pwc + m.climb_rate_ms)   # excess power for ROC (W/N = m/s)

    # Design point: smallest wing (stall limit) + power = max requirement there.
    ws_design = ws_stall
    pw_design = max(pw_hover, pw_cruise[-1], pw_climb[-1])
    return SizingResult(
        ws_axis=ws_axis, pw_cruise=pw_cruise, pw_climb=pw_climb,
        ws_stall=float(ws_stall), pw_hover=float(pw_hover),
        ws_design=float(ws_design), pw_design=float(pw_design),
        wing_area_m2=float(W / ws_design),
        installed_power_W=float(W * pw_design),
    )
