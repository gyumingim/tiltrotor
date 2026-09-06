"""Phase 1 — parametric 3D solid via build123d, exported to STEP / STL.

Builds the outer-mould-line assembly from the optimized DesignVars + Layout:
wing (lofted airfoil sections) with a wing-root fairing, Haack-profile fuselage
pod, side booms, tail surfaces, motor cans, rotors and the carbon spar. Exported
as a multi-body STEP (each part stays a separate body for CAD) and an STL.

Frame (mm, matches layout.py): X = aft, Y = lateral (span), Z = up. Wing-root
leading edge at the origin.

Fillets here are GEOMETRIC defaults (rule-of-thumb radius), not aero-optimized.
"""
from __future__ import annotations

import math
from pathlib import Path

import build123d as bd
import numpy as np
import aerosandbox as asb

from .config import REAR_WING_X_LE_OVER_ROOT, CARBON_SPAR_DIAMETER_MM, DesignInputs, DesignVars
from .geometry import _trapezoid_chords
from .layout import Layout, compute_layout
from .mission import Result

MM = 1000.0
_TAIL_AF = "naca0012"


def _section_face(airfoil: str, chord_mm: float, y_mm: float, x_le_mm: float,
                  mat=None, z_scale: float = 1.0, tip_blend: float = 0.0) -> bd.Face:
    """Planar airfoil section at spanwise station y (X-Z plane), as a face.

    SMOOTH geometry: a B-SPLINE through the airfoil coordinates (not a Polyline) —
    a polyline section makes every loft a band of FLAT ruled facets that end up as
    real faceted geometry in the STEP (the visible "staircase" on curved skins).
    The spline closes the trailing edge with a straight segment.

    `mat` (a MaterialSpec) opens the trailing edge to what THIS chord can actually
    print — see `airfoils.with_printable_te`. Passing None keeps the catalogue section,
    which on this aircraft is 0.26-0.60 mm at the trailing edge against an 0.80 mm
    minimum wall, i.e. not manufacturable. It stays optional only so the tail and the
    fairing can opt in separately; the wing always passes it.

    `z_scale` shrinks the section in thickness only (chord untouched) and is what the
    rounded WINGTIP CAP is built from — scaling thickness alone keeps the projected
    planform, so the built wing's area still equals the b^2/AR the analysis used.
    Thickness is scaled FIRST and the trailing edge opened after, so every cap section
    carries a printable TE too rather than inheriting a scaled-down one.
    """
    from .airfoils import (hoerner_tip_section, open_trailing_edge,
                           printable_te_over_chord, resolve)
    coords = resolve(airfoil).coordinates  # unit-chord (x, z); custom section aware
    if z_scale != 1.0:
        import numpy as _np
        coords = _np.array(coords, dtype=float)
        coords[:, 1] = coords[:, 1] * float(z_scale)
    gap = printable_te_over_chord(chord_mm / MM, mat) if mat is not None else 0.0
    if tip_blend > 0.0:
        # the blend must not close the printable gap -- see hoerner_tip_section
        coords = hoerner_tip_section(coords, tip_blend, min_gap_over_c=gap)
    if mat is not None:
        coords = open_trailing_edge(coords, gap)
    pts = [(float(x * chord_mm + x_le_mm), float(y_mm), float(z * chord_mm))
           for x, z in coords]
    # thin to <=80 spline points (keep ends): 160-pt knot vectors made OCC's
    # tessellator pathological at fine tolerances; cubic through ~80 keeps the
    # section shape to well under a print layer.
    if len(pts) > 80:
        step = max(1, len(pts) // 80)
        pts = pts[::step] + ([pts[-1]] if (len(pts) - 1) % step else [])
    try:
        spline = bd.Spline(*pts)
        edges = [spline]
        if (abs(pts[0][0] - pts[-1][0]) > 1e-9 or abs(pts[0][2] - pts[-1][2]) > 1e-9):
            edges.append(bd.Line(pts[-1], pts[0]))     # sharp TE closure
        return bd.make_face(bd.Wire(edges) if len(edges) > 1 else spline)
    except Exception:
        return bd.make_face(bd.Polyline(*pts, close=True))   # robust fallback


TIP_CAP_SECTIONS = 7          # sections used to sweep the tip up
# Spanwise run of the Hoerner tip, in tip max-thicknesses. The source's own practical
# range is 1-2; the mid of it keeps the upsweep gentle enough to loft cleanly.
TIP_CAP_THICKNESSES = 1.5


def _tip_cap_length_mm(airfoil: str, c_tip_mm: float) -> float:
    """Spanwise length of the tip treatment: 1.5 x the tip's max thickness.

    [2026-09-03] This used to be HALF the max thickness, because the tip was a
    symmetric semicircular roll-over. It is now a HOERNER tip (see `_lofted_surface`),
    whose published construction runs 1-2 thicknesses inboard.

    Choosing it INBOARD is now a decision on merit rather than a constraint. The earlier
    version justified it with "span is fixed at 2.000 m", which was wrong -- the user
    released span as a variable, and the span-free re-optimisation this same day showed
    2.0 m is where the optimiser lands on its own, not a wall. What actually has to hold
    is that the CAD and the analysis describe one wing: the analysis integrates the
    trapezoid `b^2/AR`, and because this tip only moves the LOWER surface the projected
    chord is untouched at every station, so the planform matches whether the treatment
    sits inboard or outboard. Inboard keeps the built span equal to the design span,
    which is the simpler thing to keep true.
    """
    from .airfoils import resolve
    tc = float(resolve(airfoil).max_thickness())
    return TIP_CAP_THICKNESSES * tc * c_tip_mm


def _lofted_surface(airfoil: str, c_root: float, c_tip: float, half_span: float,
                    x_le_root: float, sweep_off: float, mirror: bool = True,
                    mat=None, tip_cap: bool = False):
    """Loft root->tip; optionally mirror to the other side. Returns a solid.

    TIP CAP. The loft used to end ON the tip section — a flat cut, no cap, no rounding.
    That is not a wing tip, it is where the model stopped. The cap here rolls the
    surface over through the last `_tip_cap_length_mm` of semi-span by scaling section
    THICKNESS along a circular arc while leaving the local trapezoid CHORD alone.
    Scaling thickness only matters: the projected planform is still exactly the
    trapezoid, so the built wing's area still equals the `b^2/AR` every other module
    computed from, and no "the CAD is a different aeroplane" gap opens up.

    The roll stops where the section reaches one minimum printable wall rather than
    running to a zero-thickness knife edge, so the extreme tip is a small blunt land
    that a slicer can actually make. Span is preserved to well under a print layer.
    """
    def _sec(c, y, zs=1.0, tb=0.0):
        return _section_face(airfoil, c, y, x_le_root + sweep_off * y / half_span,
                             mat=mat, z_scale=zs, tip_blend=tb)

    if not tip_cap:
        half = bd.loft([_sec(c_root, 0.0), _sec(c_tip, half_span)])
        return half if not mirror else bd.Compound(
            [half, bd.mirror(half, about=bd.Plane.XZ)])

    from .airfoils import resolve
    tc = float(resolve(airfoil).max_thickness())
    cap = _tip_cap_length_mm(airfoil, c_tip)
    y0 = half_span - cap
    c0 = c_root + (c_tip - c_root) * (y0 / half_span)
    min_wall = (mat.n_walls * mat.line_width_mm) if mat is not None else 0.8
    # stop before the section closes to nothing: leave one printable wall of edge
    blend_end = min(0.995, max(0.0, 1.0 - min_wall / max(1e-6, tc * c_tip)))

    # HOERNER TIP, not a symmetric round-over. Rules 5 and 6 of his construction --
    # "the top of the tip to remain in a level plane with the top of the wing" and
    # "the bottom plane to be brought up in a convex curve" -- make the treatment
    # ASYMMETRIC, and that asymmetry is the whole mechanism: the closing edge lands at
    # the TOP of the section, which fixes the separation line there so the tip vortex
    # leaves at the geometric tip instead of climbing onto the upper surface.
    #
    # The previous version rolled BOTH surfaces to the mean line. That is option (A) in
    # the literature -- geometrically tidy, and described there as neutral-to-slightly
    # negative because the vortex sheet leaves a rounded surface and the core migrates
    # inboard over the top. It was chosen for a reason that turned out not to exist
    # ("span is fixed"), so it is replaced on merit.
    #
    # The upsweep is CONVEX in span (rule 6): blend = 1 - cos(pi*u/2). That is zero AND
    # zero-slope where it leaves the clean wing -- no crease at the junction -- and
    # closes hard at the tip, which is the sharp edge the whole tip exists to make.
    # (sin(pi*u/2) was tried first and is exactly backwards: it is CONCAVE, so it leaves
    # the wing at maximum rate and puts the crease at the junction instead.)
    #
    # ONE RULED LOFT, NO BOOLEAN. A single SMOOTH loft through all these sections fails
    # outright in OCC ("Failed to create valid loft"); lofting the run separately and
    # fusing it makes an invalid solid across the thin sliver. Ruled costs nothing here:
    # the main span IS a straight taper, and across an 18 mm tip six ruled steps sit far
    # below a print layer.
    faces = [_sec(c_root, 0.0), _sec(c0, y0)]
    for i in range(1, TIP_CAP_SECTIONS):
        u = i / (TIP_CAP_SECTIONS - 1)
        y = y0 + cap * u
        blend = blend_end * (1.0 - math.cos(0.5 * math.pi * u))   # convex upsweep
        c_loc = c_root + (c_tip - c_root) * (y / half_span)
        faces.append(_sec(c_loc, y, tb=blend))
    try:
        half = bd.loft(faces, ruled=True)
    except Exception as exc:                       # pragma: no cover - kernel-dependent
        # LOUD, not silent. The first version of this swallowed the failure and returned
        # the uncapped wing, so the cap read as "built" while the geometry was identical
        # to the old one. A fallback that hides a missing feature is worse than no
        # fallback: it turns a build error into a silently wrong shape.
        import warnings
        warnings.warn(f"wing tip cap loft failed ({type(exc).__name__}: {exc}); "
                      "falling back to the UNCAPPED tip -- the built wing is not the "
                      "one this module describes", RuntimeWarning, stacklevel=2)
        half = bd.loft([_sec(c_root, 0.0), _sec(c_tip, half_span)])
    if not mirror:
        return half
    other = bd.mirror(half, about=bd.Plane.XZ)
    return bd.Compound([half, other])


SPAR_TUBE_DIAMETER_MM = CARBON_SPAR_DIAMETER_MM   # single source in config
SPAR_TIP_INSET_MM = 25.0      # channel stops this far from each tip (carbon stays hidden)
SPAR_SOCKET_CLEARANCE_MM = 0.25  # FDM clearance around the bought carbon tube


def _wing(dv: DesignVars, area_m2: float, x_le_root_mm: float, spar_channel: bool = True,
          lay: Layout | None = None, js: dict | None = None, mat=None):
    c_root, c_tip = [c * MM for c in _trapezoid_chords(area_m2, dv.span_m, dv.taper)]
    half = dv.span_m / 2 * MM
    sweep_off = half * math.tan(math.radians(dv.sweep_deg))
    # tip_cap is passed EXPLICITLY. It was briefly the default, and the horizontal
    # stabiliser (solid.py `_tail`, which builds through the same loft) silently grew a
    # Hoerner tip it was never given -- and its 0.8 mm swept-up sliver made the
    # bed-splitting boolean in `printing._split_for_bed` return None on the smoke
    # design. A wing decision must not leak into the tail through a default.
    wing = _lofted_surface(dv.airfoil, c_root, c_tip, half, x_le_root_mm, sweep_off,
                           mat=mat, tip_cap=True)
    if not spar_channel:
        return wing                       # solid wing (drill the spar channel yourself)
    return _wing_with_channel(dv, wing, area_m2, x_le_root_mm, lay, js)


def _spar_channel_geom(dv: DesignVars, area_m2: float, x_le_root_mm: float):
    """(x at 30% root chord, blind channel length) for the spanwise carbon spar."""
    c_root = _trapezoid_chords(area_m2, dv.span_m, dv.taper)[0] * MM
    half = dv.span_m / 2 * MM
    x_spar = x_le_root_mm + 0.30 * c_root
    ch_len = max(2 * (half - SPAR_TIP_INSET_MM), 10.0)
    return x_spar, ch_len


def _spar_rod(dv: DesignVars, area_m2: float, x_le_root_mm: float):
    """The carbon spar rod itself, as a SEPARATE body (fits inside the wing channel)."""
    x_spar, ch_len = _spar_channel_geom(dv, area_m2, x_le_root_mm)
    return (bd.Pos(x_spar, 0, 0) * bd.Rot(90, 0, 0)
            * bd.Cylinder(radius=SPAR_TUBE_DIAMETER_MM / 2 - 0.15, height=ch_len))


def _wing_with_channel(dv: DesignVars, wing, area_m2: float, x_le_root_mm: float,
                       lay: Layout | None = None, js: dict | None = None):
    # BLIND spanwise spar channel at 30% root chord: stops SPAR_TIP_INSET_MM short of
    # each tip so the carbon rod is fully buried (nothing shows on the outside).
    x_spar, ch_len = _spar_channel_geom(dv, area_m2, x_le_root_mm)
    spar = (bd.Pos(x_spar, 0, 0) * bd.Rot(90, 0, 0)
            * bd.Cylinder(radius=SPAR_TUBE_DIAMETER_MM / 2 + SPAR_SOCKET_CLEARANCE_MM,
                          height=ch_len))
    try:
        return wing - spar          # only the buried carbon-spar channel; no external joinery
    except Exception:
        return wing


# Fuselage profile from a VERIFIED body-of-revolution formula (not hand-tuned):
# the Haack series r/R = sqrt(theta - sin(2 theta)/2 + C sin^3 theta)/sqrt(pi),
# theta = arccos(1 - 2u).  C = 1/3 (LV-Haack) = minimum drag for a given VOLUME —
# the right objective for a pod that must hold payload+battery. Applied as a
# Haack nose (front FUS_NOSE_FRAC) + cylindrical mid + Haack boat-tail closing to
# FUS_BASE_SCALE at the rear (where the tapered tail cone emerges).
# [2026-08-07] The profile moved to layout.py so that the VOLUME SIZING and the
# BUILT SOLID share one definition. They used to be independent, and the sizing
# solved for a box while the builder made a body of revolution filling 54% of it
# — the pod came out 25% too small to hold its own contents. Importing here keeps
# them from drifting again; test_proportions asserts the two agree.
from .layout import (FUS_NOSE_FRAC, FUS_TAIL_FRAC, FUS_BASE_SCALE,  # noqa: F401
                     haack as _haack, fus_scale as _fus_scale)


# (x/L, width_scale, height_scale) sampled from the Haack formula (body of revolution:
# width and height share the profile; the W/H ellipse ratio is applied in _fuselage).
_FUS_STATIONS = [(round(i / 24, 4), _fus_scale(i / 24), _fus_scale(i / 24))
                 for i in range(25)]


def _ellipse_face(x_mm: float, ry_mm: float, rz_mm: float, n: int = 64,
                  smooth: bool = True) -> bd.Face:
    """Elliptical cross-section as a SMOOTH periodic B-spline (not a 64-gon Polyline —
    the polygon made every fuselage/boom loft genuinely faceted in the STEP).

    The SPLINE is built from at most 24 points regardless of ``n``: a periodic cubic
    through 24 points matches a true ellipse to ~1e-5 relative, while 64 points on a
    tiny section (6 mm rotor spinner!) space the knots at micron level — numerical
    noise the tessellator then chases into millions of triangles (measured: rotors
    alone 574k tris at COARSE 0.05 tol before this cap)."""
    n_spline = min(n, 24) if smooth else n
    th = np.linspace(0, 2 * np.pi, n_spline, endpoint=False)
    pts = [(float(x_mm), float(ry_mm * np.cos(t)), float(rz_mm * np.sin(t))) for t in th]
    if not smooth:
        # rotor blades etc.: ULTRA-eccentric tiny sections (20x2 mm) make the spline
        # overshoot/oscillate -> OCC tessellator hangs (>8 min measured). Tiny display
        # geometry keeps the polyline path; invisible at blade scale.
        return bd.make_face(bd.Polyline(*pts, close=True))
    try:
        return bd.make_face(bd.Spline(*pts, *pts[:1]))       # closed smooth spline
    except Exception:
        return bd.make_face(bd.Polyline(*pts, close=True))   # robust fallback


def _aileron_boxes(dv: DesignVars):
    """Cutting boxes for the ailerons: outboard 40% half-span, aft 25% chord.

    Straight-hinge (constant x) approximation — standard for RC ailerons. Sizing
    matches flight.control_surfaces (formula: 0.55-0.95 half-span, 25% chord).
    """
    b2 = dv.span_m / 2 * MM
    Cr, Ct = [c * MM for c in _trapezoid_chords(dv.wing_area_m2, dv.span_m, dv.taper)]
    sx = b2 * math.tan(math.radians(dv.sweep_deg))
    y_in, y_out = 0.55 * b2, 0.95 * b2
    ym = 0.5 * (y_in + y_out)
    c_m = Cr - (Cr - Ct) * (ym / b2)                 # local chord at aileron mid
    hinge_x = (ym / b2) * sx + 0.75 * c_m            # 75% chord (aft 25% is aileron)
    te_max = sx + Ct + 5.0                            # aftmost trailing edge + margin
    box_len = te_max - hinge_x
    x_c = 0.5 * (hinge_x + te_max)
    boxes = []
    for s in (1, -1):
        boxes.append(bd.Pos(x_c, s * ym, 0) * bd.Box(box_len, y_out - y_in, 400))
    return boxes


def _tail_control_boxes(lay: Layout):
    """Cutting boxes for elevator (aft 35% H-stab) and rudder (aft 40% V-stab)."""
    t = lay.tail
    chr_ = 2 * t.c_h_mm / (1 + TAIL_TAPER)
    cvr = 2 * t.c_v_mm / (1 + TAIL_TAPER)
    x_ac = lay.tail_x_ac_mm
    # elevator: horizontal, aft 35% of H-stab chord, full H-stab span
    e_hinge = (x_ac - 0.25 * chr_) + 0.65 * chr_
    e_box = bd.Pos(e_hinge + 0.5 * chr_, 0, 0) * bd.Box(chr_ + 20, t.b_h_mm + 20, 40)
    # rudder: vertical, aft 40% of V-stab chord, full V-stab height
    r_hinge = (x_ac - 0.25 * cvr) + 0.60 * cvr
    r_box = bd.Pos(r_hinge + 0.5 * cvr, 0, t.b_v_mm / 2) * bd.Box(cvr + 20, 40, t.b_v_mm + 20)
    return e_box, r_box


# Junction fillet RADIUS as a fraction of root chord -- single source in config, because
# `weights` charges the fillet's mass from the same number and importing `solid` from
# `weights` is a cycle. VERIFIED 2026-09-03 against Hoerner p.8-12 by reading the source,
# not the comment that used to cite it: the number survives, the way the code applied it
# did not (it was a chord scale, giving 1.45 mm of offset where 14.5 mm was intended).
from .config import WING_FAIRING_FRAC   # noqa: E402  (0.06 = Hoerner's 4-8% band midpoint)
# How far outboard the fillet dies away, in radii. A fillet is a corner blend: it decays
# over roughly its own radius, not over half a chord.
WING_FAIRING_DECAY_RADII = 2.0


def _wing_root_fairings(dv: DesignVars, lay: Layout):
    """Wing-root fairing: a cosine-blend loft that puts a REAL radius in the corner.

    [2026-09-03 DEFECT FIX] This function carried the right constant and applied it the
    wrong way, twice over:

      * MAGNITUDE. It scaled the section CHORD by (1 + 2*ff*g). Scaling a 242 mm chord
        by 1.12 grows the half-thickness from 14.5 to 16.2 mm -- about 1.5 mm of surface
        offset at the pod wall, where Hoerner's r = 0.06*c_root asks for 14.5 mm. Ten
        times too small, and the docstring claimed the source's number while building
        a tenth of it.
      * EXTENT. It blended out to `fus_width/2 + 0.5*c_root` = 171 mm from the
        centreline. A fillet is a local corner blend; it should die away over about its
        own radius, not over half the wing.

    Now the section is OFFSET outward by r*g -- chord grows by 2*r*g, thickness by the
    same, and the leading edge eases forward by r*g -- which is what a rolling-ball
    fillet of radius r looks like in section. g(t) = (1+cos(pi t))/2 still has zero
    slope at both ends, so the fairing leaves the pod smoothly and lands TANGENT on the
    clean wing with no crease.

    NO DRAG NUMBER IS CLAIMED, and that is deliberate. Measured against Hoerner's own
    junction relation this fillet is worth roughly 0.7-3 drag counts, i.e. 0.15-0.65% of
    cruise drag -- while the tool's own `drag_margin` of 1.35 is 105-140 counts of
    modelling slop, and the VLM cannot see a fillet at all. The justification is
    STRUCTURAL (an acute corner at the highest-moment station) and MANUFACTURING (a
    slicer cannot fit two perimeters into an acute corner), not drag.

    Not attempted here: Hoerner's strong lever is a fairing extended >= 1 chord AFT of
    the trailing edge (interference drag x0.10 against x0.80 for radius alone, Fig.30).
    That is a separate body past the TE, and its only payoff is the drag this tool
    cannot measure, so it is left undone rather than half-done.
    """
    Cr, Ct = [c * MM for c in _trapezoid_chords(dv.wing_area_m2, dv.span_m, dv.taper)]
    b2 = dv.span_m / 2 * MM
    tan_sweep = math.tan(math.radians(dv.sweep_deg))
    r = WING_FAIRING_FRAC * Cr                        # the fillet RADIUS, in mm
    tc = float(__import__("tiltrotor.airfoils", fromlist=["resolve"])
               .resolve(dv.airfoil).max_thickness())
    y_in = max(lay.fus_width_mm * 0.15, 1.0)          # sunk deep: always intersects pod
    y_out = lay.fus_width_mm / 2 + WING_FAIRING_DECAY_RADII * r
    n_sec = 6
    out = []
    for sgn in (1, -1):
        faces = []
        for i in range(n_sec):
            t = i / (n_sec - 1)
            g = 0.5 * (1.0 + math.cos(math.pi * t))   # 1 -> 0, zero-slope both ends
            y = y_in + (y_out - y_in) * t
            c_loc = Cr - (Cr - Ct) * (y / b2)         # local wing chord at this station
            off = r * g                               # surface offset at this station
            c = c_loc + 2.0 * off
            # thickness must grow by the same 2*off, which for a section scaled about
            # its own chord means scaling z by more than the chord grew
            # `_section_face` multiplies the unit z by z_scale AND by the chord, so the
            # built thickness is tc * c * z_scale. Solve that for the thickness we want.
            z_scale = (tc * c_loc + 2.0 * off) / max(1e-6, tc * c)
            x = y * tan_sweep - off                   # LE eases forward by the offset
            faces.append(_section_face(dv.airfoil, c, sgn * y, x, z_scale=z_scale))
        try:
            out.append(bd.loft(faces, ruled=True))
        except Exception:
            try:
                out.append(bd.loft([faces[0], faces[-1]]))   # robust 2-section fallback
            except Exception:
                pass
    return bd.Compound(out) if out else None


def _combine_connected(base, *addons):
    """Fuse cosmetic/attachment additions into one printed body when OCC permits.

    A Compound fallback retains the geometry if a particular loft boolean is not
    supported on the installed OpenCascade build; it never silently drops a mount.
    """
    useful = [a for a in addons if a is not None]
    try:
        out = base
        for add in useful:
            out = out + add
        return out
    except Exception:
        solids = list(base.solids())
        for add in useful:
            solids.extend(add.solids())
        return bd.Compound(solids)


TAIL_BOOM_TIP_R_MM = 8.0    # slender tail-cone radius where the empennage sits


def _fuselage(lay: Layout):
    """Streamlined pod that flows CONTINUOUSLY into a slender tail boom carrying the
    empennage — one lofted body (no separate cone), so there is no kink at the
    pod->boom junction. When a tail exists the boat-tail closes to the boom radius
    (not a near-zero base) and then tapers gently to TAIL_BOOM_TIP_R_MM at the tail."""
    L, ry, rz = lay.fus_len_mm, lay.fus_width_mm / 2, lay.fus_height_mm / 2
    x0 = lay.x_cg_mm - L / 2
    x_pod_end = x0 + L
    has_tail = getattr(lay, "tail", None) is not None and lay.tail_x_ac_mm > x_pod_end
    # pod base radius: for a tail-carrying body, close to the boom radius so the boom
    # is a smooth continuation instead of a fat cone bulging out of a pinched pod.
    base_scale = max((TAIL_BOOM_TIP_R_MM + 6.0) / ry, FUS_BASE_SCALE) if has_tail else FUS_BASE_SCALE

    def scale(f: float) -> float:
        if f <= FUS_NOSE_FRAC:
            return _haack(f / FUS_NOSE_FRAC)
        if f >= FUS_TAIL_FRAC:
            return base_scale + (1.0 - base_scale) * _haack((1.0 - f) / (1.0 - FUS_TAIL_FRAC))
        return 1.0

    if not has_tail:
        faces = [_ellipse_face(x0 + (i / 24.0) * L, max(ry * scale(i / 24.0), 1.0),
                               max(rz * scale(i / 24.0), 1.0)) for i in range(25)]
        return bd.loft(faces)

    # WITH a tail: nose+mid as before, but the ENTIRE aft body (pod boat-tail + boom)
    # is ONE continuous Haack taper from full section down to the tail tip — a single
    # smooth radius curve. (Previously the pod closed steeply to base_scale and a
    # gentle linear boom taper began: the slope DISCONTINUITY at the junction made
    # the spline loft undershoot into a visible waist/"neck".)
    x_taper_start = x0 + FUS_TAIL_FRAC * L
    x_end = lay.tail_x_ac_mm + 15.0
    tip_sy, tip_sz = TAIL_BOOM_TIP_R_MM / ry, TAIL_BOOM_TIP_R_MM / rz
    faces = []
    for i in range(25):                      # nose + mid (up to FUS_TAIL_FRAC)
        f = i / 24.0
        if x0 + f * L > x_taper_start:
            break
        faces.append(_ellipse_face(x0 + f * L, max(ry * scale(f), 1.0),
                                   max(rz * scale(f), 1.0)))
    n = 14                                   # single smooth aft taper to the tail
    for i in range(1, n + 1):
        t = i / n
        x = x_taper_start + t * (x_end - x_taper_start)
        h = _haack(1.0 - t)                  # 1 -> 0 smoothly (Haack curve)
        sy = tip_sy + (1.0 - tip_sy) * h
        sz = tip_sz + (1.0 - tip_sz) * h
        faces.append(_ellipse_face(x, max(ry * sy, 1.0), max(rz * sz, 1.0)))
    # CLOSED tail tip: the loft used to STOP at the boom radius — a chopped-off flat
    # 8 mm disc at the very end. Continue past the tail with a short Haack closure
    # down to ~1 mm so the body ends in a smooth rounded point.
    x_close = x_end + 5.0 * TAIL_BOOM_TIP_R_MM
    for i in range(1, 7):
        t = i / 6.0
        h = _haack(1.0 - t)
        r_mm = 1.0 + (TAIL_BOOM_TIP_R_MM - 1.0) * h
        faces.append(_ellipse_face(x_end + t * (x_close - x_end), r_mm, r_mm))
    return bd.loft(faces)


BOOM_CARBON_OD_MM = 20.0      # carbon motor-boom tube outer diameter (hidden inside)
BOOM_WALL_MM = 2.5            # printed sleeve wall around the carbon tube


def _booms(lay: Layout):
    """Printed ROUND boom sleeve with a hidden internal channel for a carbon tube.

    The carbon tube (BOOM_CARBON_OD_MM) is the real structure, fully enclosed by a
    thin ROUND printed sleeve (outer diameter = OD + 2*wall) so the boom reads as an
    actual carbon rod, not a boxy prism — you slide the tube into the channel and
    nothing carbon shows on the outside."""
    xs = sorted({x for x, _ in lay.rotors_xy_mm})
    x_center = (xs[0] + xs[1]) / 2
    od = BOOM_CARBON_OD_MM
    outer_r = od / 2 + BOOM_WALL_MM
    solids = []
    for s in (1, -1):
        # round sleeve lying along the boom (X) axis
        body = bd.Rot(0, 90, 0) * bd.Cylinder(radius=outer_r, height=lay.boom_len_mm)
        # BLIND channel: capped ~15 mm each end so the carbon tube never shows outside
        channel = (bd.Rot(0, 90, 0)
                   * bd.Cylinder(radius=od / 2 + 0.2, height=max(lay.boom_len_mm - 30, 10)))
        try:
            boom = body - channel                 # hidden carbon channel (both ends closed)
        except Exception:
            boom = body
        solids.append(bd.Pos(x_center, s * lay.boom_y_mm, 0) * boom)
    return bd.Compound(solids)


LEG_LEN_MM = 175.0            # carbon landing-leg length (ground clearance)
LEG_OD_MM = 10.0             # carbon leg tube outer diameter
LEG_WALL_MM = 2.5            # printed socket wall around the leg
FOOT_R_MM = 10.0


def _landing_gear(lay: Layout):
    """4 fixed carbon legs (bought) + printed sockets & feet.

    A leg drops straight down from each boom corner (wide, stable stance that also
    keeps the props well clear of the ground). Each printed socket has a channel to
    insert & fix the carbon leg; feet are printed caps. Returns (printed, carbon)."""
    z_top = -(BOOM_CARBON_OD_MM / 2 + BOOM_WALL_MM)      # boom underside (~-12.5)
    down = (0, 0, -1)
    legs, mounts = [], []
    for (x, y) in lay.rotors_xy_mm:
        legs.append(bd.Solid.make_cylinder(
            LEG_OD_MM / 2, LEG_LEN_MM, bd.Plane(origin=(x, y, z_top), z_dir=down)))
        # socket sleeve straddling the boom underside, bored for the leg
        sleeve = bd.Solid.make_cylinder(
            LEG_OD_MM / 2 + LEG_WALL_MM, 60, bd.Plane(origin=(x, y, z_top + 20), z_dir=down))
        chan = bd.Solid.make_cylinder(
            LEG_OD_MM / 2 + 0.3, 80, bd.Plane(origin=(x, y, z_top + 25), z_dir=down))
        try:
            sleeve = sleeve - chan
        except Exception:
            pass
        mounts.append(sleeve)
        # printed foot cap at the leg end
        z_foot = z_top - LEG_LEN_MM
        mounts.append(bd.Solid.make_cylinder(
            FOOT_R_MM, 12, bd.Plane(origin=(x, y, z_foot - 6), z_dir=(0, 0, 1))))
    return bd.Compound(mounts), bd.Compound(legs)


def _motor_cans(lay: Layout):
    cans = []
    for (x, y) in lay.rotors_xy_mm:
        cans.append(bd.Pos(x, y, 0) * bd.Cylinder(radius=17, height=34))
    return bd.Compound(cans)


def _rotors(lay: Layout, blades: int = 2):
    """Proprotor blades at each hub, shown in the hover pose (disk horizontal).

    Makes the defining tiltrotor feature visible: <blades> tapered blades per
    rotor sweeping radius R, sitting just above the motor can. Off-the-shelf
    (not printed) — like the motors."""
    R = lay.rotor_radius_mm
    z = 24.0                                   # just above the 34 mm motor can
    root_w, tip_w, thick = 44.0, 24.0, 8.0     # readable blade planform
    out = []
    for (x, y) in lay.rotors_xy_mm:
        out.append(bd.Pos(x, y, z) * bd.Cylinder(radius=11, height=18))   # spinner
        for k in range(blades):
            ang = k * 360.0 / blades
            root = _ellipse_face(6.0, root_w / 2, thick / 2, smooth=False)              # near hub
            tipf = _ellipse_face(R - 8.0, tip_w / 2, thick / 2, smooth=False)  # at tip
            blade = bd.loft([root, tipf])                                 # tapered blade
            out.append(bd.Pos(x, y, z) * bd.Rot(0, 0, ang) * blade)
    return bd.Compound(out)


TAIL_TAPER = 0.6   # stabiliser taper ratio (typical 0.4-0.7: lower root bending +
                   # elliptic-ish loading, while staying above tip-stall-prone low taper)


def _nose_prop(lay: Layout, inp: DesignInputs):
    """LIFT_CRUISE nose tractor group: spinner + 2-blade cruise prop on the pod nose.

    The confirmed configuration's cruise thrust comes from here, and until 2026-09-01
    the solid did not draw it -- the STEP showed an aircraft with no way to cruise.
    The analysis charges this group (mission `cruise_motor_group_kg`, BOM row, nose CG
    station in layout), so the geometry has to carry it too or the model is not the
    aeroplane the numbers describe. Off-the-shelf parts, like the lift motors.

    Built around +z (the same frame `_rotors` uses), then rotated so the axis points
    forward (-x) and mounted on the nose tip. Blade radius comes straight from
    `inp.cruise_prop_radius_m` -- the same input the sizing reads.
    """
    R = float(getattr(inp, "cruise_prop_radius_m", 0.127)) * 1000.0   # mm
    pusher = str(getattr(inp, "cruise_prop_position", "nose")).lower().startswith("tail")
    root_w, tip_w, thick = 30.0, 16.0, 6.0     # readable blade planform (display)
    out = [bd.Pos(0, 0, 4) * bd.Cylinder(radius=13, height=30),      # hub/motor can
           bd.Pos(0, 0, 25) * bd.Cone(bottom_radius=13, top_radius=2.5, height=22)]
    for k in range(2):
        root = _ellipse_face(9.0, root_w / 2, thick / 2, smooth=False)
        tipf = _ellipse_face(R - 6.0, tip_w / 2, thick / 2, smooth=False)
        out.append(bd.Pos(0, 0, 14) * bd.Rot(0, 0, k * 180.0) * bd.loft([root, tipf]))
    grp = bd.Compound(out)
    # Rot(0,-90,0): +z -> -x, spinner into the flight direction (tractor, ahead of the
    # nose). Rot(0,+90,0): +z -> +x, spinner pointing aft (pusher, behind the tail).
    if pusher:
        x_p = (lay.tail_x_ac_mm + 50.0)
        return bd.Pos(x_p - 2.0, 0, 0) * bd.Rot(0, 90, 0) * grp
    x_nose = lay.x_cg_mm - lay.fus_len_mm / 2.0
    return bd.Pos(x_nose + 2.0, 0, 0) * bd.Rot(0, -90, 0) * grp


def _taper_chords(mean_chord: float, taper: float = TAIL_TAPER):
    """Root/tip chords keeping the mean chord (area) fixed, + quarter-chord LE sweep."""
    c_root = 2 * mean_chord / (1 + taper)
    c_tip = taper * c_root
    return c_root, c_tip, 0.25 * (c_root - c_tip)   # sweep_off keeps 1/4-chord straight


def _tandem_fin(dv: DesignVars, inp: DesignInputs, lay: Layout):
    """Fin + aft boom for the tandem, at the station the sizing chose.

    Same geometry `layout.tandem_fin` sizes and `mission` charges, so the solid
    and the analysis are the same aeroplane. Returns (fin, boom) or None.
    """
    from .layout import tandem_fin
    fin = tandem_fin(dv, inp)
    x_rear_te = fin.x_rear_te_mm / 1000.0
    cv_r, cv_t, cv_sw = _taper_chords(fin.c_v_mm)
    root = _vertical_section(cv_r, 0.0, fin.x_le_mm)
    tip = _vertical_section(cv_t, fin.b_v_mm, fin.x_le_mm + cv_sw)
    fin_solid = bd.loft([root, tip])
    od = BOOM_CARBON_OD_MM + 2 * BOOM_WALL_MM
    boom = (bd.Pos(x_rear_te * MM + fin.boom_len_mm / 2.0, 0, 0)
            * bd.Rot(0, 90, 0) * bd.Cylinder(radius=od / 2.0, height=fin.boom_len_mm))
    return fin_solid, boom


def _tail(dv: DesignVars, inp: DesignInputs, lay: Layout):
    if lay.tail is None:
        return None
    t = lay.tail
    parts = []
    # horizontal stab (tapered, lofted, mirrored)
    ch_r, ch_t, ch_sw = _taper_chords(t.c_h_mm)
    xh = lay.tail_x_ac_mm - 0.25 * ch_r
    parts.append(_lofted_surface(_TAIL_AF, ch_r, ch_t, t.b_h_mm / 2, xh, ch_sw))
    # vertical stab (tapered fin standing in the X-Z plane)
    cv_r, cv_t, cv_sw = _taper_chords(t.c_v_mm)
    xv = lay.tail_x_ac_mm - 0.25 * cv_r
    root = _vertical_section(cv_r, 0.0, xv)
    tip = _vertical_section(cv_t, t.b_v_mm, xv + cv_sw)
    parts.append(bd.loft([root, tip]))
    return bd.Compound(parts)


def _vertical_section(chord_mm: float, z_mm: float, x_le_mm: float) -> bd.Face:
    """Airfoil section in the X-Y plane at height z (vertical fin) — SMOOTH B-spline.

    This was the ONE section left as a Polyline after the smoothing pass (wing,
    H-stab, fuselage, booms all got splines) — so the fin alone showed flat
    faceted bands. Same treatment as _section_face: <=80 spline points, sharp
    trailing edge closed with a straight segment, Polyline fallback."""
    coords = asb.Airfoil(_TAIL_AF).coordinates
    pts = [(float(x * chord_mm + x_le_mm), float(zt * chord_mm), float(z_mm))
           for x, zt in coords]
    if len(pts) > 80:
        step = max(1, len(pts) // 80)
        pts = pts[::step] + ([pts[-1]] if (len(pts) - 1) % step else [])
    try:
        spline = bd.Spline(*pts)
        edges = [spline]
        if (abs(pts[0][0] - pts[-1][0]) > 1e-9 or abs(pts[0][1] - pts[-1][1]) > 1e-9):
            edges.append(bd.Line(pts[-1], pts[0]))     # sharp TE closure
        return bd.make_face(bd.Wire(edges) if len(edges) > 1 else spline)
    except Exception:
        return bd.make_face(bd.Polyline(*pts, close=True))   # robust fallback


def build_parts(dv: DesignVars, inp: DesignInputs, res: Result,
                lay: Layout | None = None) -> dict:
    """Each part as its own watertight solid (for per-part 3D printing / CAD)."""
    if lay is None:
        lay = compute_layout(dv, inp, res)
    # Full model, every element as its OWN body so STEP imports them separately
    # (Fusion can hide/delete any of them): printed airframe + carbon members + props.
    fuselage = _fuselage(lay)
    parts = {"fuselage": fuselage, "booms": _booms(lay),
             "motors": _motor_cans(lay), "rotors": _rotors(lay, inp.rotor_blades)}
    from .config import TiltConfig as _TC
    if getattr(inp, "tilt", None) == _TC.LIFT_CRUISE:
        parts["nose_prop"] = _nose_prop(lay, inp)
    if getattr(inp, "landing_gear", False):
        gm, gl = _landing_gear(lay)
        parts["gear_mount"], parts["gear_leg"] = gm, gl
    sc = inp.wing_spar_channel
    if inp.n_wings == 1:
        # CLEAN aerodynamic shape: one continuous wing through the pod (the buried
        # carbon spar is the only internal feature). No plug-in split, no mount lugs,
        # no external bolt/pin hardware — the model shows the optimal OML, not joinery.
        wing = _wing(dv, dv.wing_area_m2, 0.0, spar_channel=sc, lay=lay, mat=inp.material)
        # Control surfaces are NOT cut here (user direction 2026-07-21: "내가 자를게" —
        # the user cuts ailerons/elevator/rudder themselves in CAD). The wing and tail
        # ship as WHOLE smooth bodies; sizing guidance stays in flight.control_surfaces
        # and the drawings. (The cut seams were also part of the visual roughness.)
        parts["wing"] = wing
        if sc:
            parts["spar"] = _spar_rod(dv, dv.wing_area_m2, 0.0)   # carbon rod (separate)
        # ROOT FILLET (2026-09-03, `inp.wing_root_fillet`, default on). This reverses the
        # 2026-07-21 removal, on a different argument: not the interference drag the VLM
        # cannot see, but the acute printed corner at the wing-pod junction -- the
        # highest-moment station on the airframe and a place a slicer cannot fit two
        # perimeters. See config.DesignInputs.wing_root_fillet for both sides.
        #
        # Its OWN body, not fused into the pod. Fusing it there was tried and
        # `test_the_solid_is_the_aeroplane_the_numbers_describe` caught it immediately:
        # the fairing reaches half a root chord past the pod on each side, so the
        # fuselage part's bounding box went 116 -> 377 mm and no longer matched
        # `lay.fus_width_mm`. Keeping it separate also follows this function's own rule
        # that every element is its own STEP body the builder can hide or delete.
        # Field read directly, NOT `getattr(inp, ..., False)`: the dataclass default is
        # True, so a False fallback would give one input two defaults -- the exact defect
        # `test_no_getattr_default_disagrees_with_the_dataclass` exists to catch, and it
        # caught this one within the hour.
        if inp.wing_root_fillet:
            fair = _wing_root_fairings(dv, lay)
            if fair is not None:
                parts["root_fillet"] = fair
        parts["fuselage"] = fuselage
    else:
        half_area = dv.wing_area_m2 / 2
        c_r = _trapezoid_chords(half_area, dv.span_m, dv.taper)[0] * MM
        parts["wing_front"] = _wing(dv, half_area, 0.0, spar_channel=sc, lay=lay, mat=inp.material)
        parts["wing_rear"] = _wing(dv, half_area, REAR_WING_X_LE_OVER_ROOT * c_r,
                                   spar_channel=sc, lay=lay, mat=inp.material)
    # A TANDEM has no `lay.tail`, but since 2026-08-29 it HAS a fin on an aft boom that
    # the analysis sizes, charges mass for and gives to AVL. Drawing the aircraft without
    # it would mean the solid is not the aeroplane the numbers describe.
    if lay.tail is None and inp.n_wings == 2 and inp.add_tail:
        fin_parts = _tandem_fin(dv, inp, lay)
        if fin_parts is not None:
            parts["fin"], parts["tail_boom"] = fin_parts
    tail = _tail(dv, inp, lay)
    if tail is not None:
        # The tail boom is part of the continuous fuselage loft (_fuselage). Elevator/
        # rudder are NOT cut (user cuts control surfaces themselves) — whole smooth tail.
        parts["tail"] = tail
    return parts


def build_solid(dv: DesignVars, inp: DesignInputs, res: Result,
                lay: Layout | None = None, fuse: bool = False) -> bd.Compound:
    """Assemble the full outer-mould-line solid.

    fuse=False (default): fast connected multi-body (parts overlap/touch) — good
    for CAD (separate bodies) and quick preview.
    fuse=True: boolean-union into ONE watertight solid (~30 s) — a single complete
    mesh, at the cost of speed.
    """
    parts = build_parts(dv, inp, res, lay)
    comp = bd.Compound(list(parts.values()), label="tiltrotor")
    if fuse:
        import functools
        import operator
        try:
            return functools.reduce(operator.add, comp.solids())
        except Exception:
            return comp     # fall back to connected multi-body
    return comp


def export_step_bytes(compound: bd.Compound) -> bytes:
    tmp = Path(__file__).with_name("_tmp_export.step")
    bd.export_step(compound, str(tmp))
    data = tmp.read_bytes()
    tmp.unlink(missing_ok=True)
    return data


def export_stl_bytes(compound: bd.Compound, tolerance: float = 0.04,
                     angular_tolerance: float = 0.035) -> bytes:
    """Tessellation default 0.04 mm / 0.035 rad (2 deg), measured 2026-07-21:
    the visible faceting was SOURCE geometry (polyline sections) — fixed by spline
    sections (STEP now mathematically smooth). On the smooth NURBS source this
    setting gives ~1.05M triangles / ~50 MB / ~29 s: no hard creases (the crease
    source is gone), deviation 0.04 mm = 1/5 of a print layer. Finer settings sent
    OCC's tessellator into pathological territory on the heavy fuselage loft
    (147 MB / 195 s at 0.008/0.02; >9 min hangs below that). Note: OCC CACHES the
    mesh on the shape — the first (finest) export in a session wins."""
    tmp = Path(__file__).with_name("_tmp_export.stl")
    bd.export_stl(compound, str(tmp), tolerance=tolerance,
                  angular_tolerance=angular_tolerance)
    data = tmp.read_bytes()
    tmp.unlink(missing_ok=True)
    return data
