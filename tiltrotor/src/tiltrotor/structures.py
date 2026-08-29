"""Phase 3 — conceptual wing structural check (beam model).

Not a full 3D FEM: the wing is treated as a cantilever spar carrying the
maneuver lift. This is the standard first-pass structural sizing check and
gives real numbers — root bending stress, safety factor, tip deflection —
without a solver.

Model (COMPOSITE beam = printed PLA airfoil-shell + carbon spar rod):
  - Maneuver lift  = load_factor * MTOW * g, half per wing.
  - Elliptical spanwise load => resultant acts at 4/(3*pi) * (b/2) ~ 0.424 b/2.
  - Root bending moment M = L_half * y_cg.
  - PLA shell box: height = max airfoil thickness, width ~50% chord, wall =
    printed shell (n_walls*line_width);  I_shell = w*t_w*h^2/2 + t_w*h^3/6.
  - Carbon spar rod: I_spar = pi d^4 / 64.
  - The two deflect together, sharing M by their EI: sigma_i = M E_i y_i / EI_total.
    The PLA yield is knocked down for FDM interlayer bonding; SF = min(PLA, carbon).
  - Tip deflection uses the composite EI: d = L_half*(b/2)^3/(8 EI).

Realistic example (MTOW 5.7 kg, b=1.8, PLA 2 walls + 8 mm carbon rod, FDM knockdown):
  PLA sigma ~ 10 MPa, SF ~ 2.2, tip deflection ~ 45 mm at 3.5 g (PLA-shell-limited).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from functools import lru_cache

import aerosandbox as asb

from .config import CARBON_SPAR_DIAMETER_MM, X_AC_MAC_FRAC, DesignInputs, DesignVars
from .geometry import _trapezoid_chords
from .mission import Result

G = 9.81
STRUCT_BOX_CHORD_FRAC = 0.5   # structural box spans ~50% of chord
ELLIPTIC_CENTROID = 4 / (3 * math.pi)   # ~0.424
# Carbon spar (the real primary structure) and printed-PLA realism.
CARBON_E_GPA = 70.0           # pultruded carbon rod modulus (conservative)
CARBON_STRENGTH_MPA = 600.0   # carbon flexural strength (conservative)
CARBON_SPAR_D_MM = CARBON_SPAR_DIAMETER_MM   # single source in config (matches solid)
# Printed PLA is weaker than bulk because layers bond to each other worse than the
# extruded bead bonds to itself. PROVENANCE_AUDIT.md listed this as a PICKED constant
# with no citation; it now has one, and the value survives it.
#
# Measured (FDM PLA, additive-manufacturing literature): in the print plane the material
# reaches roughly 70-90% of injection-moulded strength, while the Z (interlayer)
# direction reaches only 40-75%; raster angle WITHIN the plane matters much less
# (0/45/90 deg give 55.5 / 53.5 / 51.8 MPa, a ~7% spread), and an upright build tests
# about 36% weaker than a flat one. So 0.55 sits inside the measured interlayer band
# rather than being invented, and `pbox.py` already propagates it with a +/-0.10-0.15
# spread, which brackets that same 0.40-0.70 range.
#
# What this single number still hides: the knockdown that applies depends on how each
# PART is oriented on the bed. A spar printed flat, loaded in plane, is nearer 0.8; the
# same spar printed upright, loaded across layers, is nearer 0.5. Using one value for
# the whole airframe is conservative for flat-printed parts and optimistic for upright
# ones — the fix is a per-part print-orientation input, not a different scalar.
FDM_STRENGTH_KNOCKDOWN = 0.55  # interlayer (Z) direction; measured band 0.40-0.75
FDM_KNOCKDOWN_MEASURED_BAND = (0.40, 0.75)   # Z direction, vs injection-moulded
FDM_KNOCKDOWN_IN_PLANE = 0.80                # XY direction, flat-printed parts
ELASTIC_AXIS_FRAC = 0.40      # torsion axis at ~40% chord; lift acts at 25% -> nose-up torque
AERO_CENTER_FRAC = X_AC_MAC_FRAC   # single source in config (= layout.X_AC_WING)
POISSON = 0.35                # PLA, for shear modulus G = E / (2(1+nu))


@lru_cache(maxsize=32)
def _max_thickness(airfoil: str) -> float:
    from .airfoils import resolve
    return float(resolve(airfoil).max_thickness())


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
    bending_EI_Nm2: float = 0.0        # composite bending stiffness (for aeroelasticity)
    torsional_GJ_Nm2: float = 0.0      # torsional stiffness (for divergence/flutter)


# --- SKIN BUCKLING: what the infill is actually carried for --------------------------
# The bending section above is the shell walls plus the carbon spar; the gyroid infill is
# not in it, and measured it does not belong there either -- EI comes out identical for
# infill 0% through 8% while the wing mass runs 812 g to 1431 g. That made 5% infill look
# like 386 g of dead weight, and deleting it took the searched optimum from 7.173 kg to
# 6.735 kg with a HIGHER safety factor. It is not dead weight: it is what stops the
# printed skin BUCKLING, and until this function existed nothing in the tool priced that,
# so the saving was a saving against an unmodelled failure mode.
#
# Classical flat-plate compression buckling (Timoshenko & Gere, *Theory of Elastic
# Stability*, ch.9; Bruhn C5):
#
#     sigma_cr = k_c * pi^2 * E / (12 (1 - nu^2)) * (t / b)^2
#
# with t the printed skin (n_walls * line_width) and b the UNSUPPORTED width. b is what
# the infill buys: without it the skin spans the whole structural box; with a gyroid at
# volume fraction f it spans one cell. A gyroid's specific surface area is ~3.09/L for
# cell period L, so f = t_wall * 3.09 / L gives
#
#     L = GYROID_AREA_CONST * line_width / f
#
# (0.4 mm lines at 5% -> ~25 mm, which is the cell size slicers actually produce.)
#
# Conservative on FOUR counts, all deliberate and all in the same direction:
#
#   1. k_c = 4.0 is the simply-supported value; the real skin is closer to clamped
#      (k_c up to 6.97, a factor 1.74 on sigma_cr). Reported as `margin_clamped`, so the
#      truth is inside the band rather than at either end.
#   2. The unsupported width is taken as the FULL cell period L. A plane through a
#      gyroid is crossed more often than once per period, so the real supported spacing
#      is between L/2 and L -- and sigma_cr goes as (t/b)^2, so that alone is up to a
#      factor of 4. This is the biggest single uncertainty in the model and it is taken
#      at its pessimistic end.
#   3. The plate formula ignores the skin's CURVATURE, which raises sigma_cr further.
#   4. The applied stress is the ROOT bending stress, the highest anywhere on the panel.
#
# So a design that passes here passes; one that fails may still be fine. What would
# settle 2 and 3 -- and with them whether 4% infill is usable, which is 60 g and the
# class ceiling -- is a printed coupon buckling test or a shell FEA with the infill in
# it. Neither needs CFD.
SKIN_BUCKLING_KC = 4.0          # simply-supported long plate in uniform compression
SKIN_BUCKLING_KC_CLAMPED = 6.97  # the same plate with clamped edges -- the other bound
GYROID_AREA_CONST = 3.09        # gyroid specific surface area x cell period
SKIN_BUCKLING_MIN_MARGIN = 1.0  # sigma_cr / sigma_applied at LIMIT load


def gyroid_cell_size_m(mat, infill_fraction: float | None = None) -> float:
    """Gyroid cell period for a printed infill fraction (see the note above)."""
    f = mat.infill_fraction if infill_fraction is None else float(infill_fraction)
    if f <= 1e-6:
        return float("inf")                      # no infill: the skin is unsupported
    return GYROID_AREA_CONST * (mat.line_width_mm / 1000.0) / f


def skin_buckling_margin(dv: DesignVars, inp: DesignInputs, res: Result,
                         load_factor: float | None = None) -> dict:
    """Does the printed skin buckle before the wing yields?

    Returns the critical stress, the applied compressive stress at the root, their ratio
    and the unsupported width that set it. `ok` is the ratio at or above
    `SKIN_BUCKLING_MIN_MARGIN`.
    """
    from .loadcases import MANOEUVRE_LIMIT_N
    load_factor = MANOEUVRE_LIMIT_N if load_factor is None else float(load_factor)
    mat = inp.material
    st = compute_structures(dv, inp, res, load_factor=load_factor)

    n_panels = max(1, int(getattr(inp, "n_wings", 1) or 1))
    from .geometry import panel_chords
    c_root = panel_chords(dv, n_panels)[0]
    box_w = STRUCT_BOX_CHORD_FRAC * c_root                  # skin span with no infill
    cell = gyroid_cell_size_m(mat)
    b = min(box_w, cell)

    t = mat.n_walls * mat.line_width_mm / 1000.0
    E = mat.youngs_modulus_GPa * 1e9
    def _cr(k_c):
        return k_c * math.pi ** 2 * E / (12.0 * (1.0 - POISSON ** 2)) * (t / b) ** 2

    sigma_cr = _cr(SKIN_BUCKLING_KC)
    sigma_cr_clamped = _cr(SKIN_BUCKLING_KC_CLAMPED)
    sigma_applied = st.root_bending_stress_MPa * 1e6
    margin = sigma_cr / sigma_applied if sigma_applied > 0 else float("inf")
    margin_clamped = (sigma_cr_clamped / sigma_applied
                      if sigma_applied > 0 else float("inf"))
    return {
        "sigma_cr_MPa": sigma_cr / 1e6,
        "sigma_cr_clamped_MPa": sigma_cr_clamped / 1e6,
        "sigma_applied_MPa": sigma_applied / 1e6,
        "margin": margin,
        # The real edge fixity is between simply-supported and clamped, so the true
        # margin is between these two. Reported as a BAND rather than a number because
        # which end you are at decides whether a lighter infill is available: measured
        # on the searched optimum, 4% infill has 0.712 simply-supported and 1.24 clamped.
        "margin_clamped": margin_clamped,
        "margin_band": (margin, margin_clamped),
        "ok": bool(margin >= SKIN_BUCKLING_MIN_MARGIN),
        "ok_if_clamped": bool(margin_clamped >= SKIN_BUCKLING_MIN_MARGIN),
        "unsupported_width_mm": b * 1000.0,
        "gyroid_cell_mm": cell * 1000.0 if math.isfinite(cell) else float("inf"),
        "structural_box_width_mm": box_w * 1000.0,
        "skin_thickness_mm": t * 1000.0,
        "infill_fraction": mat.infill_fraction,
        "load_factor": load_factor,
        "method": ("flat-plate compression buckling, k_c=4 simply-supported "
                   "(Timoshenko & Gere ch.9; Bruhn C5), unsupported width = min(box, "
                   "gyroid cell). Conservative: real edges are closer to clamped "
                   "(k_c up to 6.97) and skin curvature raises sigma_cr further."),
    }


def compute_structures(dv: DesignVars, inp: DesignInputs, res: Result,
                       load_factor: float | None = None) -> StructResult:
    """`load_factor` defaults to `loadcases.MANOEUVRE_LIMIT_N`, read at CALL time.

    It was a literal 3.5 -- one of six copies of a number `loadcases` documents as a
    design choice under review (3.5 vs 3.0 prices the whole V-n envelope). The optimiser
    already used the named constant and said in a comment why a copy must not exist;
    the copies existed anyway, in structures, gust, composite, fatigue, analysis_report
    and reliability. Choosing 3.0 would have moved the constraint and left the reported
    safety factor, the fatigue reference stress and the composite layup at 3.5.
    """
    from .loadcases import MANOEUVRE_LIMIT_N
    load_factor = MANOEUVRE_LIMIT_N if load_factor is None else float(load_factor)
    mat = inp.material
    b = dv.span_m
    half = b / 2
    # ONE PANEL of this configuration, not the whole planform. A tandem's area is split
    # between two full-span panels, so each panel's root chord is half the monoplane's
    # (130.4 mm against 260.9) and each carries half the aircraft's lift. This module had
    # no `n_wings` at all, so it sized a tandem as a single full-area wing under half the
    # aircraft weight -- a wing the aeroplane does not have, and non-conservative in every
    # direction. Measured on the reference tandem at sigma 0.12:
    #
    #                          c_root   sigma      SF   tip defl   EI
    #   as coded (one wing)    260.9   14.13   1.557     77.9 mm   197.7
    #   one real panel         130.4   18.86   1.166    207.9 mm    37.0
    #
    # 33% too much safety factor, a third of the true tip deflection, and 5.3x the real
    # bending stiffness -- and that EI is what `aeroelasticity`, `whirl_flutter` and
    # `flutter_modal` build divergence and flutter speeds on. The monoplane is unchanged
    # (n_panels = 1).
    from .geometry import panel_chords, panel_half_lift_N
    n_panels = max(1, int(getattr(inp, "n_wings", 1) or 1))
    c_root = panel_chords(dv, n_panels)[0]

    # Section: printed-PLA airfoil-shell box PLUS the carbon spar rod (composite).
    tc = _max_thickness(dv.airfoil)                        # max thickness ratio (cached)
    h = tc * c_root                       # airfoil height at root (m)
    w = STRUCT_BOX_CHORD_FRAC * c_root     # shell box chordwise width (m)
    t_w = mat.n_walls * mat.line_width_mm / 1000.0   # printed shell wall (m)
    I = w * t_w * h ** 2 / 2 + t_w * h ** 3 / 6      # PLA shell 2nd moment (m^4)
    d_spar = CARBON_SPAR_D_MM / 1000.0
    I_spar = math.pi * d_spar ** 4 / 64              # carbon rod 2nd moment (m^4)

    # Loads
    # half-PANEL lift: the aircraft's lift split evenly between the panels, then halved
    # for one side (`geometry.build_airplane` splits the area evenly, so the tool's own
    # assumption is an even lift split -- stated in the dossier caveats).
    L_half = panel_half_lift_N(res.mtow_kg, load_factor, n_panels, G)
    M_root = L_half * ELLIPTIC_CENTROID * half       # root bending moment (N*m)

    # Composite beam: shell + spar deflect together, so they share M by their EI.
    # sigma_i = M * E_i * y_i / (EI_total). The carbon carries load in proportion to
    # its stiffness; the PLA is derated for FDM interlayer bonding.
    E = mat.youngs_modulus_GPa * 1e9
    EI = E * I + CARBON_E_GPA * 1e9 * I_spar
    sigma = M_root * E * (h / 2) / EI                # PLA extreme-fibre stress (Pa)
    sigma_c = M_root * (CARBON_E_GPA * 1e9) * (d_spar / 2) / EI
    eps = 1.0   # Pa, avoids div-by-zero at zero load (SF -> large, i.e. unloaded)
    sf = min((mat.yield_strength_MPa * 1e6 * FDM_STRENGTH_KNOCKDOWN) / max(sigma, eps),
             (CARBON_STRENGTH_MPA * 1e6) / max(sigma_c, eps))
    deflection = L_half * half ** 3 / (8 * EI)       # tip deflection with composite EI (m)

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
        safety_factor=sf,
        tip_deflection_mm=deflection * 1000,
        spar_height_mm=h * 1000,
        spar_width_mm=w * 1000,
        wall_thickness_mm=t_w * 1000,
        torsion_stress_MPa=tau / 1e6,
        twist_angle_deg=math.degrees(twist),
        bending_EI_Nm2=EI,
        torsional_GJ_Nm2=G_shear * J_t,
    )
