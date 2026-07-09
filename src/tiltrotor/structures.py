"""Phase 3 — conceptual wing structural check (beam model).

Not a full 3D FEM: the wing is treated as a cantilever spar carrying the
maneuver lift. This is the standard first-pass structural sizing check and
gives real numbers — root bending stress, safety factor, tip deflection —
without a solver.

Model:
  - Maneuver lift  = load_factor * MTOW * g, half per wing.
  - Elliptical spanwise load => resultant acts at 4/(3*pi) * (b/2) ~ 0.424 b/2.
  - Root bending moment M = L_half * y_cg.
  - Structural box = thin-walled rectangle: height = max airfoil thickness at
    root, chordwise width ~ 50% chord, wall = printed shell (n_walls*line_width).
      I  ~ w*t_w*h^2/2 + t_w*h^3/6   (flanges + webs)
      S  = I / (h/2),   sigma = M / S,   SF = yield / sigma
  - Tip deflection (uniformly-distributed cantilever): d = L_half*(b/2)^3/(8 E I).

Verified example (MTOW 5.6 kg, b=1.8, c_root 0.26, t/c 0.12, PLA 2 walls):
  sigma ~ 10.5 MPa, SF ~ 3.8, tip deflection ~ 46 mm at 3.5 g.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache

import aerosandbox as asb

from .config import DesignInputs, DesignVars
from .geometry import _trapezoid_chords
from .mission import Result

G = 9.81
STRUCT_BOX_CHORD_FRAC = 0.5   # structural box spans ~50% of chord
ELLIPTIC_CENTROID = 4 / (3 * math.pi)   # ~0.424


@lru_cache(maxsize=32)
def _max_thickness(airfoil: str) -> float:
    return float(asb.Airfoil(airfoil).max_thickness())
ELASTIC_AXIS_FRAC = 0.40      # torsion axis at ~40% chord; lift acts at 25% -> nose-up torque
AERO_CENTER_FRAC = 0.25
POISSON = 0.35                # PLA, for shear modulus G = E / (2(1+nu))


@dataclass
class StructResult:
    load_factor: float
    root_bending_stress_MPa: float
    safety_factor: float
    tip_deflection_mm: float
    spar_height_mm: float
    spar_width_mm: float
    wall_thickness_mm: float
    torsion_stress_MPa: float = 0.0
    twist_angle_deg: float = 0.0


def compute_structures(dv: DesignVars, inp: DesignInputs, res: Result,
                       load_factor: float = 3.5) -> StructResult:
    mat = inp.material
    b = dv.span_m
    half = b / 2
    c_root = _trapezoid_chords(dv.wing_area_m2, dv.span_m, dv.taper)[0]

    # Section: thin-walled box using the printed shell thickness.
    tc = _max_thickness(dv.airfoil)                        # max thickness ratio (cached)
    h = tc * c_root                       # spar height (m)
    w = STRUCT_BOX_CHORD_FRAC * c_root     # spar box width (m)
    t_w = mat.n_walls * mat.line_width_mm / 1000.0   # shell wall (m)
    I = w * t_w * h ** 2 / 2 + t_w * h ** 3 / 6      # 2nd moment of area (m^4)

    # Loads
    L_half = load_factor * res.mtow_kg * G / 2       # half-wing lift (N)
    M_root = L_half * ELLIPTIC_CENTROID * half       # root bending moment (N*m)
    S = I / (h / 2)                                  # section modulus (m^3)
    sigma = M_root / S                               # bending stress (Pa)

    E = mat.youngs_modulus_GPa * 1e9
    deflection = L_half * half ** 3 / (8 * E * I)    # tip deflection (m)

    # --- Torsion (thin-walled closed box, Bredt's formula) ---
    # Lift acts ahead of the elastic axis -> nose-up torque along the span.
    torque = L_half * (ELASTIC_AXIS_FRAC - AERO_CENTER_FRAC) * c_root  # N*m at root
    A_box = h * w                                    # enclosed area of the box (m^2)
    tau = torque / (2 * A_box * t_w)                 # Bredt shear stress (Pa)
    J_t = 4 * A_box ** 2 * t_w / (2 * (h + w))       # torsion constant, thin closed section
    G_shear = E / (2 * (1 + POISSON))
    twist = torque * half / (G_shear * J_t)          # tip twist (rad)

    return StructResult(
        load_factor=load_factor,
        root_bending_stress_MPa=sigma / 1e6,
        safety_factor=(mat.yield_strength_MPa * 1e6) / sigma,
        tip_deflection_mm=deflection * 1000,
        spar_height_mm=h * 1000,
        spar_width_mm=w * 1000,
        wall_thickness_mm=t_w * 1000,
        torsion_stress_MPa=tau / 1e6,
        twist_angle_deg=math.degrees(twist),
    )
