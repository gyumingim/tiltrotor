"""Airfoil resolver — lets a design use a CUSTOM (optimized) section, not just a
catalogue name, everywhere in the pipeline (aero, solid, structure, drawings).

Every consumer builds its airfoil through `resolve(name)` instead of
`asb.Airfoil(name)`. For a normal catalogue/NACA name this is exactly
`asb.Airfoil(name)` (fully backward-compatible). A custom shape (e.g. the adjoint-
optimized section, XFOIL-verified) is registered once with `register(name, coords)`
and then resolves by that name — so the SAME optimized geometry flows into the 3-D
loft, the drag polar, the structural thickness and the drawings.

In-process registry (generate.py runs the whole optimize->shape-opt->export flow in
one process); nothing is persisted to disk.
"""
from __future__ import annotations

import math

import aerosandbox as asb
import numpy as np

_REGISTRY: dict = {}          # name -> Nx2 coordinate array (unit chord, Selig order)


# --- PRINTABLE TRAILING EDGE ---------------------------------------------------------
# A catalogue airfoil closes to a near-sharp trailing edge: naca4412 as AeroSandbox
# supplies it carries a gap of ~0.25% of chord. On THIS aircraft that is
#
#     root  chord 241.9 mm  ->  TE 0.60 mm
#     tip   chord 103.5 mm  ->  TE 0.26 mm
#
# against an FDM minimum wall of n_walls * line_width = 2 * 0.4 = 0.80 mm. The tip is
# below even ONE extrusion (0.40 mm), so that region does not print at all -- it comes
# out as a gap or a smear. The wing was unbuildable as drawn and nothing in the tool
# said so, because a missing dimension has no wrong value to assert on.
#
# The fix is to OPEN the trailing edge to a printable thickness. That is a real
# aerodynamic change (a blunt TE carries base drag), so it is applied ONCE here and the
# same opened coordinates go to the CAD, the polar and the structure -- and the base
# drag is charged separately in `blunt_te.py`. Opening it in the CAD alone would draw an
# aeroplane the analysis has never seen, which is this project's most expensive
# recurring defect.
#
# The blend is XFOIL's, not one of ours. `GDES -> TGAP` (src/xgdes.f, SUBROUTINE TGAP)
# displaces each surface along the trailing-edge base vector by
#
#     delta(x) = +/- (DGAP/2) * (x/c) * exp[ -(1 - x/c) * (1/D - 1) ]
#
# equal and opposite on the two surfaces, so it is PURE THICKNESS -- the camber line is
# untouched and the section still trims where the polar says it does.
#
# Why this and not a ramp starting at some station x0: f(x) above is analytic (C-inf) on
# [0,1], so no station has a slope or curvature jump. A "smoothstep from x0=0.7" was
# written first and is wrong for this aircraft -- it puts a curvature discontinuity at
# 70% chord, right in the pressure recovery, and at Re 1.4e5-3.2e5 that is exactly where
# a laminar separation bubble decides the section drag. The C-inf blend has no such
# station to trip.
#
# D (the blend distance XFOIL prompts for) controls how far forward the thickening is
# felt. Fraction of the final half-gap reached, by station:
#
#     D       1%      5%     10%     50%
#    0.10   0.554   0.706   0.773   0.931
#    0.15   0.365   0.570   0.666   0.897
#    0.20   0.223   0.450   0.566   0.863
#    1.00   0.010   0.050   0.100   0.500      <- the degenerate linear wedge from the LE
#
# 0.15 keeps 95% of the change aft of 57% chord while staying analytic. D -> 0 would move
# only the endpoints, i.e. a kink; never use it.
TE_BLEND_DISTANCE = 0.15


def te_thickness_over_chord(coordinates) -> float:
    """Current trailing-edge thickness of a coordinate set, in chords."""
    c = np.asarray(coordinates, dtype=float)
    return float(math.hypot(c[0, 0] - c[-1, 0], c[0, 1] - c[-1, 1]))


def open_trailing_edge(coordinates, h_over_c: float,
                       blend_distance: float = TE_BLEND_DISTANCE):
    """Thicken a section's trailing edge to `h_over_c` (in chords), XFOIL-TGAP style.

    Selig order is assumed (TE -> upper -> LE -> lower -> TE), which is what both
    `asb.Airfoil.coordinates` and every registered custom section use. Returns the input
    unchanged when it is already thick enough -- opening is never a thinning.
    """
    c = np.array(coordinates, dtype=float)
    have = te_thickness_over_chord(c)
    dgap = float(h_over_c) - have
    if dgap <= 1e-9:
        return c
    i_le = int(np.argmin(c[:, 0]))                 # leading edge splits the surfaces
    le, te = c[i_le], 0.5 * (c[0] + c[-1])
    chord_vec = te - le
    chord_sq = float(chord_vec @ chord_vec) or 1.0
    # unit TE base vector: the direction the two surfaces already separate along. For a
    # closed TE XFOIL takes the normal to the TE bisector; every section here arrives
    # with a real gap, so the existing orientation is the honest one to keep.
    base = c[0] - c[-1]
    n = float(np.hypot(*base))
    if n < 0.3 * float(h_over_c):
        # [2026-09-04] the residual gap is too small to carry a direction: on a
        # Hoerner-blended tip section it had rotated to 85.7 deg from vertical and the
        # opening pushed the TE +/-0.58 mm sideways into a self-crossing outline. Use
        # the chord normal instead.
        base = np.array([-chord_vec[1], chord_vec[0]]) / math.sqrt(chord_sq)
        if float(base @ (c[0] - c[-1])) < 0.0:
            base = -base
    else:
        base = base / n

    xoc = ((c - le) @ chord_vec) / chord_sq        # chordwise projection, 0 at LE, 1 at TE
    arg = np.minimum((1.0 - xoc) * (1.0 / max(1e-9, blend_distance) - 1.0), 15.0)
    tfac = xoc * np.exp(-arg)
    sign = np.where(np.arange(len(c)) <= i_le, 1.0, -1.0)   # upper +, lower -
    return c + (0.5 * dgap * sign * tfac)[:, None] * base[None, :]


def hoerner_tip_section(coordinates, blend: float, min_gap_over_c: float = 0.0):
    """Raise the LOWER surface toward the upper one — one station of a Hoerner tip.

    Hoerner's six construction rules for a wing tip, verbatim:

      1. The tip must be as thin as possible but still maintain a round leading edge.
      2. A blending of wing top and bottom surfaces along a straight line.
      3. The edge formed at this blend to be as thin as possible.
      4. Obtain a sharp trailing edge leading to a corner, this corner to be in as
         straight a line as possible with the entire wing trailing edge.
      5. The top of the tip to remain in a level plane with the top of the wing.
      6. The bottom plane to be brought up in a convex curve.

    Rules 5 and 6 are the whole mechanism and they make this ASYMMETRIC: the upper
    surface is untouched and only the lower one sweeps up, so the closing edge lands at
    the TOP of the section. That fixes the separation line at a sharp edge, and the tip
    vortex leaves there instead of climbing onto the upper surface — which is what a
    symmetric round-over lets it do, and why a round tip loses a little effective span
    while this one does not.

    `blend` runs 0 (clean section) to 1 (lower surface merged into the upper). The
    chord is never touched, so the projected planform is exactly the trapezoid the
    analysis uses.

    `min_gap_over_c` keeps the lower surface at least that far (in chords) below the
    upper one -- the PRINTABLE wall. [2026-09-04, adversarial review] Without it the
    blend closed the opened trailing edge and the subsequent `open_trailing_edge` tried
    to re-open it along the section's TE base vector, which by then had rotated towards
    horizontal: the TE points were pushed +/-0.58 mm in X and the gap went NEGATIVE
    (self-crossing outline). Built, the last 8 mm of the Hoerner cap had a 0.20-0.62 mm
    trailing edge against a 1.2 mm wall, and verify() never sampled inside the cap.
    Clamping here means the later open() finds the gap already there and does nothing.
    """
    c = np.array(coordinates, dtype=float)
    b = float(np.clip(blend, 0.0, 1.0))
    if b <= 0.0:
        return c
    i_le = int(np.argmin(c[:, 0]))
    up_x, up_z = c[:i_le + 1, 0][::-1], c[:i_le + 1, 1][::-1]   # LE -> TE, increasing x
    lo_x = c[i_le + 1:, 0]
    z_up_at_lo = np.interp(lo_x, up_x, up_z)
    out = c.copy()
    raised = c[i_le + 1:, 1] + (z_up_at_lo - c[i_le + 1:, 1]) * b
    if min_gap_over_c > 0.0:
        raised = np.minimum(raised, z_up_at_lo - float(min_gap_over_c))
        raised = np.maximum(raised, c[i_le + 1:, 1])           # never below the original
    out[i_le + 1:, 1] = raised
    return out


def printable_te_over_chord(chord_m: float, material) -> float:
    """The TE thickness a chord must carry to be printable, as a fraction of chord.

    `material.n_walls * material.line_width_mm` is two real perimeters -- a trailing
    edge that survives handling. One extrusion (0.40 mm) is the absolute floor below
    which the slicer emits nothing at all; two is the engineering choice, and it is the
    same rule `structures.compute_structures` already uses for the skin.
    """
    min_mm = float(material.n_walls) * float(material.line_width_mm)
    return min_mm / max(1e-6, chord_m * 1000.0)


def with_printable_te(name: str, chord_m: float, material,
                      blend_distance: float = TE_BLEND_DISTANCE) -> asb.Airfoil:
    """`resolve(name)` with its trailing edge opened to what this chord can print.

    The required thickness is a fixed number of MILLIMETRES, so the same wing needs a
    different h/c at every station: 0.33% at the 242 mm root, 0.77% at the 104 mm tip.
    Root and tip are therefore genuinely different sections, and every consumer has to
    ask for the one at ITS chord rather than share a single airfoil object.
    """
    base = resolve(name)
    h = printable_te_over_chord(chord_m, material)
    return asb.Airfoil(name=f"{name}_te{h*1e4:.0f}",
                       coordinates=open_trailing_edge(base.coordinates, h,
                                                      blend_distance))


def register(name: str, coordinates) -> None:
    """Register a custom airfoil's coordinates under `name` for this process."""
    _REGISTRY[name] = coordinates


def is_custom(name: str) -> bool:
    return name in _REGISTRY


def resolve(name: str) -> asb.Airfoil:
    """Return an asb.Airfoil for `name` — the registered custom shape if present,
    otherwise the catalogue/NACA airfoil (identical to asb.Airfoil(name))."""
    if name in _REGISTRY:
        return asb.Airfoil(name=name, coordinates=_REGISTRY[name])
    return asb.Airfoil(name)
