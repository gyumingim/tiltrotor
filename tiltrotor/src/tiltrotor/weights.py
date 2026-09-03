"""Mass estimate (conceptual level).

MTOW = payload + battery + structure + propulsion + avionics.

Battery mass is set by the mission energy (cruise endurance + hover budget),
and both power terms depend on MTOW, so mission.py closes this loop with a
fixed-point iteration. This module only provides the component estimates.

Coefficients are conceptual-design values with sources noted inline; they are
the first thing to tune against a real airframe.
"""
from __future__ import annotations

import math
from functools import lru_cache

import aerosandbox as asb
import numpy as np

from .config import DesignVars, MaterialSpec
from .geometry import _trapezoid_chords

WING_AREAL_DENSITY = 2.5     # kg/m^2 built wing mass (foam-composite small UAV)
TAIL_AREAL_DENSITY = 2.0     # kg/m^2 built tail mass (thin stabiliser surfaces)
FUSELAGE_MASS_FRACTION = 0.12  # LEGACY statistical fuselage fraction (Raymer/Roskam group
#                                weight) — kept only as the fallback when pod dimensions are
#                                unavailable; the physical build-up below supersedes it.
AVIONICS_MASS_KG = 0.30      # FC, GPS, radio, wiring
BATTERY_SPECIFIC_ENERGY_WH_KG = 180.0  # LiPo pack, usable (~150-200 typical)
BATTERY_USABLE_FRACTION = 0.85          # don't drain below ~15%
# Pack density, single source. `layout` divides mass by it to size the bay; `thermal`
# uses it to get the pack's exposed area (6*(m/rho)^(2/3)), where a LOWER density means
# a bigger, better-cooled pack -- so the two must not disagree.
#
# They did: layout carried 1900 and thermal 1800, and the comments disagreed about more
# than density. thermal's was derived from "~250 Wh/kg & ~450 Wh/L", but this tool sizes
# every pack at BATTERY_SPECIFIC_ENERGY_WH_KG = 180. Keeping the value consistent with
# the specific energy the tool actually uses: 180 Wh/kg over ~350 Wh/L gives ~1.9 kg/L.
# (Measured 2026-08-28: the battery is not the governing thermal component on this
# design, so the 3.5% area difference moved no verdict -- it was wrong, not yet harmful.)
BATTERY_PACK_DENSITY_KG_M3 = 1900.0

# --- physical printed-pod / boom build-up (supersedes the MTOW fraction) --------
FUS_VOLUME_FULLNESS = 0.75   # streamlined Haack pod holds ~0.75 of its bounding ellipsoid
BOOM_CARBON_OD_MM = 20.0     # mirrors solid.BOOM_CARBON_OD_MM (carbon motor-boom tube OD)
BOOM_WALL_MM = 2.5           # mirrors solid.BOOM_WALL_MM (printed sleeve wall)
STRUCT_NON_OPTIMUM_FACTOR = 1.4  # real fitted/fastened structure is heavier than the bare
#                                  printed shell: motor mounts, wing/tail attach lugs, servo
#                                  mounts, bulkheads, hatch, fasteners, wiring support, finish.
#                                  1.2-1.5 is the standard airframe non-optimum band (Bruhn;
#                                  Niu, Airframe Structural Design). Picked from that basis, NOT
#                                  fitted to the legacy fraction — and shell*1.4 then cross-checks
#                                  the old 0.12*MTOW group weight to within ~5% (independent agree).


def _ellipsoid_area_m2(a: float, b: float, c: float) -> float:
    """Thomsen approximation of a tri-axial ellipsoid surface area (<~1.1% error)."""
    p = 1.6075
    return 4.0 * math.pi * (((a * b) ** p + (a * c) ** p + (b * c) ** p) / 3.0) ** (1.0 / p)


def printed_fuselage_mass_kg(fus_len_m: float, fus_w_m: float, fus_h_m: float,
                             mat: MaterialSpec) -> float:
    """Physical printed-pod mass = shell (wetted area * wall) + internal bulkheads/
    mounts (enclosed volume * infill), same shell+infill model as the printed wing.

    The pod is a streamlined body of revolution taken as ``FUS_VOLUME_FULLNESS`` of
    its bounding ellipsoid (semi-axes L/2, W/2, H/2) — a Haack-like body is fuller
    than a bare ellipsoid at mid-length but tapers at the ends, so the same factor
    is applied to both the wetted area and the enclosed volume. Replaces the circular
    ``FUSELAGE_MASS_FRACTION * MTOW`` estimate with one that RESPONDS to pod size."""
    a, b, c = fus_len_m / 2.0, fus_w_m / 2.0, fus_h_m / 2.0
    if min(a, b, c) <= 0:
        return 0.0
    S_wet = _ellipsoid_area_m2(a, b, c) * FUS_VOLUME_FULLNESS
    V_encl = (4.0 / 3.0) * math.pi * a * b * c * FUS_VOLUME_FULLNESS
    t_shell = mat.n_walls * mat.line_width_mm / 1000.0
    shell_vol = S_wet * t_shell
    infill_vol = max(V_encl - shell_vol, 0.0) * mat.infill_fraction   # bulkheads/mounts/trays
    return (shell_vol + infill_vol) * mat.density_kg_m3


def printed_boom_mass_kg(boom_len_m: float, n_booms: int, mat: MaterialSpec) -> float:
    """Physical printed boom-SLEEVE mass: a ROUND annular sleeve (outer r = OD/2 + wall)
    around the carbon-tube channel (r = OD/2). The 2.5 mm wall is essentially solid
    printed PLA, so the mass is the annulus cross-section over the boom length."""
    r_out = (BOOM_CARBON_OD_MM / 2.0 + BOOM_WALL_MM) / 1000.0     # m
    r_in = (BOOM_CARBON_OD_MM / 2.0) / 1000.0
    ann_area = math.pi * (r_out ** 2 - r_in ** 2)
    return ann_area * boom_len_m * n_booms * mat.density_kg_m3


# Wing-root fillet, as `solid._wing_root_fairings` actually builds it: the section is
# offset outward by r*g over a spanwise run of 2r on each side. MEASURED on the reference
# airframe (r = 0.06*c_root = 14.51 mm, c_root = 241.9 mm) by differencing the built
# solid against the wing and the pod:
#
#     net volume  379.7 cm3      net surface  0.0675 m2
#
# Both scale as r * (a length) * (a length), so per side they go as r * c_root * (2r) --
# i.e. as r^2 * c_root. The coefficients below are that measurement divided through by
# r^2*c_root, so the model tracks a change of radius or chord instead of freezing one
# aircraft's numbers.
FILLET_VOLUME_COEFF = 379.7e3 / (14.51 ** 2 * 241.9)      # mm3 per mm3 of r^2*c_root
FILLET_AREA_COEFF = 0.0675e6 / (14.51 ** 2 * 241.9)       # mm2 per mm3 of r^2*c_root


def printed_fillet_mass_kg(r_mm: float, c_root_mm: float, mat: MaterialSpec) -> float:
    """Printed mass of BOTH wing-root fillets, shell + infill, non-optimum included.

    This exists because the fillet was added to the CAD on 2026-09-03 and NOT charged
    anywhere -- not in weights, not in the BOM, not in mission. That is the same defect
    the tandem fin cost this project on 2026-08-29 (142 g priced, 166 g built, ~56 g of
    unbudgeted MTOW after growth), and it matters more here: 122 g of fillet becomes
    +288 g of MTOW at the 2.36x growth factor, which takes disk loading from 245.7 to
    258.0 N/m2 against a 250 limit. A part that is drawn and not weighed can bust a
    binding constraint in silence.
    """
    if r_mm <= 0 or c_root_mm <= 0:
        return 0.0
    scale = (r_mm ** 2) * c_root_mm
    V = FILLET_VOLUME_COEFF * scale / 1e9          # m^3
    S = FILLET_AREA_COEFF * scale / 1e6            # m^2
    t_shell = mat.n_walls * mat.line_width_mm / 1000.0
    shell = S * t_shell
    infill = max(V - shell, 0.0) * mat.infill_fraction
    return (shell + infill) * mat.density_kg_m3 * STRUCT_NON_OPTIMUM_FACTOR


def root_fillet_mass_kg(dv: DesignVars, inp) -> float:
    """THE root fillet's mass for this design — 0 when it is not fitted.

    One place, so `mission` and `bom` cannot disagree about whether the aircraft has
    fillets. Reads `inp.wing_root_fillet` as a FIELD, not through a getattr default:
    the dataclass default is what decides, and a fallback here would be a second one.
    """
    if not inp.wing_root_fillet:
        return 0.0
    from .config import WING_FAIRING_FRAC
    from .geometry import _trapezoid_chords
    n_panels = max(1, int(inp.n_wings or 1))
    c_root_mm = _trapezoid_chords(dv.wing_area_m2 / n_panels, dv.span_m,
                                  dv.taper)[0] * 1000.0
    return n_panels * printed_fillet_mass_kg(WING_FAIRING_FRAC * c_root_mm,
                                             c_root_mm, inp.material)


def fuselage_group_mass_kg(fus_len_m: float, fus_w_m: float, fus_h_m: float,
                           boom_len_m: float, n_booms: int, mat: MaterialSpec) -> float:
    """Physical printed fuselage GROUP = pod shell + boom sleeves, times the airframe
    non-optimum factor (mounts / attach lugs / bulkheads / fasteners / finish). This
    supersedes the circular FUSELAGE_MASS_FRACTION * MTOW: it is a FIXED term that
    responds to the actual pod and boom geometry."""
    pod = printed_fuselage_mass_kg(fus_len_m, fus_w_m, fus_h_m, mat)
    boom = printed_boom_mass_kg(boom_len_m, n_booms, mat)
    return (pod + boom) * STRUCT_NON_OPTIMUM_FACTOR


@lru_cache(maxsize=32)
def _airfoil_props(name: str) -> tuple[float, float]:
    """(enclosed area / c^2, perimeter / c) for a unit-chord airfoil."""
    from .airfoils import resolve
    c = resolve(name).coordinates
    x, y = c[:, 0], c[:, 1]
    area = 0.5 * abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1)))  # shoelace
    perim = float(np.sum(np.hypot(np.diff(x), np.diff(y))))
    return float(area), perim


def printed_wing_mass_kg(dv: DesignVars, mat: MaterialSpec, area_m2: float | None = None) -> float:
    """Estimate a 3D-printed wing's mass: shell walls + gyroid infill.

    shell   = wetted surface area * (n_walls * line_width) * density
    interior = airfoil section area integrated over span (trapezoid closed form:
              integral c^2 dy = b*(Cr^2 + Cr*Ct + Ct^2)/3)
    infill  = (interior - shell) * infill_fraction * density
    Verified example (naca4412, S=0.152 m^2, b=1.46, taper 0.58, PLA 2 walls
    0.4 mm, 5% gyroid): shell 0.31 kg + infill 0.07 kg = 0.38 kg total.
    """
    area_m2 = dv.wing_area_m2 if area_m2 is None else area_m2
    af_area, af_perim = _airfoil_props(dv.airfoil)
    c_root, c_tip = _trapezoid_chords(area_m2, dv.span_m, dv.taper)
    b = dv.span_m

    t_shell = mat.n_walls * mat.line_width_mm / 1000.0        # m
    wetted = af_perim * area_m2                                # perim*c integ = perim_unit * S
    shell_vol = wetted * t_shell
    interior_vol = af_area * b * (c_root**2 + c_root * c_tip + c_tip**2) / 3.0
    infill_vol = max(interior_vol - shell_vol, 0.0) * mat.infill_fraction
    return (shell_vol + infill_vol) * mat.density_kg_m3


# 8 mm pultruded carbon rod. The BOM has listed this at 40 g/m since it existed and
# `solid` threads one through every wing -- but `mtow_kg` never charged it, so 80 g per
# wing was drawn, listed and built and never weighed. On a 7 kg aircraft with 136 g of
# ceiling headroom that is most of the margin.
CARBON_SPAR_LINEAR_DENSITY_KG_M = 0.040


def spar_mass_kg(dv: DesignVars, n_wings: int = 1) -> float:
    """Spanwise carbon rod(s): one per wing panel, full span each."""
    return CARBON_SPAR_LINEAR_DENSITY_KG_M * dv.span_m * max(1, int(n_wings or 1))


def wing_mass_kg(dv: DesignVars, mat: MaterialSpec | None = None,
                 n_wings: int = 1) -> float:
    """PRINTED panel mass for the whole wing group (all panels), no spar.

    The comment here used to say the area was "split across wings the same way geometry
    does (tandem = 2 x half-area)". It was not -- the function called
    `printed_wing_mass_kg` once on the FULL area for both configurations. That is not the
    same number: a printed wing is shell plus infill, the shell scales with area but the
    infill scales with the integral of c^2, so halving the chord at the same span cuts it.
    Measured on the reference planform: one full-area wing 1123.8 g, two half-area panels
    931.3 g -- the tandem was being charged 192.5 g it does not have.
    """
    n = max(1, int(n_wings or 1))
    if mat is not None and mat.use_printed:
        if dv.wing_area_m2 <= 0:
            return 0.0
        return n * printed_wing_mass_kg(dv, mat, area_m2=dv.wing_area_m2 / n)
    return WING_AREAL_DENSITY * dv.wing_area_m2


def battery_mass_kg(energy_Wh: float, n_packs: int = 1,
                    pack_penalty_frac: float = 0.0) -> float:
    """Battery mass for this energy, split across `n_packs`.

    Splitting the same energy into two packs does not halve anything -- the cells are
    the cells -- but it does add a second set of connectors, a second current path and
    the capacity that goes unused because two packs never discharge evenly. That is
    `pack_penalty_frac`, charged per EXTRA pack. The redundancy it buys (one pack can
    fail without ending the hover) is what commercial aircraft in this class fit; the
    tool charged for one pack and quietly assumed it never fails.
    """
    base = energy_Wh / (BATTERY_SPECIFIC_ENERGY_WH_KG * BATTERY_USABLE_FRACTION)
    extra = max(0, int(n_packs) - 1)
    return base * (1.0 + extra * float(pack_penalty_frac))


def tail_mass_kg(tail_area_m2: float) -> float:
    return TAIL_AREAL_DENSITY * tail_area_m2


def mtow_kg(dv: DesignVars, payload_kg: float, battery_kg: float,
            rotor_mass_kg: float, mat: MaterialSpec | None = None,
            tail_kg: float = 0.0, calibration: float = 1.0,
            fuselage_kg: float | None = None, n_wings: int = 1,
            parachute_kg: float = 0.0) -> float:
    """Close the weight buildup.

    When ``fuselage_kg`` is given (the physical printed pod+boom group from
    ``fuselage_group_mass_kg``) the fuselage is a FIXED term and no circular closure
    is needed:  MTOW = payload + battery + cal*(wing + tail + fuselage) + prop + avionics.
    Otherwise it falls back to the legacy statistical closure MTOW = fixed/(1 - cal*f),
    where the fuselage scales with MTOW (``FUSELAGE_MASS_FRACTION``).
    `calibration` scales printed structure to match a weighed build (see VALIDATION.md).
    """
    # The carbon spar is part of the airframe: `solid` threads one through every panel
    # and the BOM lists it. It is NOT scaled by `calibration`, which calibrates printed
    # structure against a weighed build; a pultruded rod is bought at its catalogue mass.
    struct = calibration * (wing_mass_kg(dv, mat, n_wings) + tail_kg) + spar_mass_kg(dv, n_wings)
    # A flight-termination system is real mass on the aircraft the day it is fitted.
    # It was not in the buildup at all, so "does a parachute fit in the margin?" had
    # no answer -- the classic uncharged-hardware gap (see the carbon spar, 2026-08-29).
    fixed = (payload_kg + battery_kg + struct + rotor_mass_kg + AVIONICS_MASS_KG
             + max(0.0, float(parachute_kg)))
    if fuselage_kg is not None:
        return fixed + calibration * fuselage_kg          # physical pod+boom, no circularity
    return fixed / (1.0 - calibration * FUSELAGE_MASS_FRACTION)
