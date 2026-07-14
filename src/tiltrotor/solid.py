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

from .config import CARBON_SPAR_DIAMETER_MM, DesignInputs, DesignVars
from .geometry import _trapezoid_chords
from .layout import Layout, compute_layout, compute_tail
from .mission import Result

MM = 1000.0
_TAIL_AF = "naca0012"


def _section_face(airfoil: str, chord_mm: float, y_mm: float, x_le_mm: float) -> bd.Face:
    """Planar airfoil wire at spanwise station y (in the X-Z plane), as a face."""
    from .airfoils import resolve
    coords = resolve(airfoil).coordinates  # unit-chord (x, z); custom section aware
    pts = [(float(x * chord_mm + x_le_mm), float(y_mm), float(z * chord_mm))
           for x, z in coords]
    return bd.make_face(bd.Polyline(*pts, close=True))


def _lofted_surface(airfoil: str, c_root: float, c_tip: float, half_span: float,
                    x_le_root: float, sweep_off: float, mirror: bool = True):
    """Loft root->tip; optionally mirror to the other side. Returns a solid."""
    root = _section_face(airfoil, c_root, 0.0, x_le_root)
    tip = _section_face(airfoil, c_tip, half_span, x_le_root + sweep_off)
    half = bd.loft([root, tip])
    if not mirror:
        return half
    other = bd.mirror(half, about=bd.Plane.XZ)
    return bd.Compound([half, other])


SPAR_TUBE_DIAMETER_MM = CARBON_SPAR_DIAMETER_MM   # single source in config
SPAR_TIP_INSET_MM = 25.0      # channel stops this far from each tip (carbon stays hidden)
SPAR_SOCKET_CLEARANCE_MM = 0.25  # FDM clearance around the bought carbon tube

# Removable-wing interface.  The spar is the PRIMARY load path; the rear pin only
# prevents incidence/torsion play and the M3 bolt only retains the panel.  Keeping
# these three jobs separate is important: a printed M3 hole must never be asked to
# carry the wing-root bending moment.
ALIGNMENT_PIN_DIAMETER_MM = 3.0
ALIGNMENT_PIN_CLEARANCE_MM = 0.20
ALIGNMENT_PIN_CHORD_FRAC = 0.68       # far aft of the 30%-chord main spar
ALIGNMENT_PIN_ENGAGEMENT_MM = 90.0
WING_BOLT_DIAMETER_MM = 3.2           # M3 clearance, not a self-tapping hole
WING_BOLT_HEAD_DIAMETER_MM = 7.0      # recessed socket-head cap clearance
WING_BOLT_OUTBOARD_MM = 14.0
WING_LUG_WIDTH_MM = 30.0


def _wing(dv: DesignVars, area_m2: float, x_le_root_mm: float, spar_channel: bool = True,
          lay: Layout | None = None, js: dict | None = None):
    c_root, c_tip = [c * MM for c in _trapezoid_chords(area_m2, dv.span_m, dv.taper)]
    half = dv.span_m / 2 * MM
    sweep_off = half * math.tan(math.radians(dv.sweep_deg))
    wing = _lofted_surface(dv.airfoil, c_root, c_tip, half, x_le_root_mm, sweep_off)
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


def _y_cylinder(x_mm: float, y_mm: float, z_mm: float, radius_mm: float,
                length_mm: float, direction: int = 1):
    """Cylinder whose axis is spanwise (+/-Y), starting at ``(x,y,z)``."""
    return bd.Solid.make_cylinder(
        radius_mm, length_mm,
        bd.Plane(origin=(x_mm, y_mm, z_mm), z_dir=(0, direction, 0)),
    )


def _wing_joinery_cutters(dv: DesignVars, area_m2: float, x_le_root_mm: float,
                          lay: Layout, js: dict | None = None):
    """Bores used at each fuselage/wing-panel interface.

    The model's full-span wing is still convenient for analysis, but these bores
    make the printed root physically assemble like a plug-in RC wing: carbon tube
    at 30% chord, one rear anti-rotation pin, then an underside-accessed M3 retainer.
    The matching M3 hardpoint lives in ``_wing_mount_lugs`` below.
    """
    c_root = _trapezoid_chords(area_m2, dv.span_m, dv.taper)[0] * MM
    half = dv.span_m / 2 * MM
    pin_d = js["pin_diameter_chosen_mm"] if js else ALIGNMENT_PIN_DIAMETER_MM
    pin_engage = js["pin_engage_chosen_mm"] if js else ALIGNMENT_PIN_ENGAGEMENT_MM
    root_y = min(lay.fus_width_mm / 2, half - pin_engage - 5.0)
    x_pin = x_le_root_mm + ALIGNMENT_PIN_CHORD_FRAC * c_root
    x_bolt = x_le_root_mm + 0.50 * c_root
    cutters = []
    for sign in (1, -1):
        # Pin bore crosses the future panel split and is blind at its outer end.
        cutters.append(_y_cylinder(
            x_pin, sign * max(root_y - 2.0, 0.0), 0.0,
            pin_d / 2 + ALIGNMENT_PIN_CLEARANCE_MM,
            pin_engage + 4.0, sign,
        ))
        # Vertical M3 clearance/counterbore: accessible from the wing underside.
        y_bolt = sign * (root_y + WING_BOLT_OUTBOARD_MM)
        cutters.append(bd.Solid.make_cylinder(
            WING_BOLT_DIAMETER_MM / 2, 80.0,
            bd.Plane(origin=(x_bolt, y_bolt, -40.0), z_dir=(0, 0, 1)),
        ))
        cutters.append(bd.Solid.make_cylinder(
            WING_BOLT_HEAD_DIAMETER_MM / 2, 4.0,
            bd.Plane(origin=(x_bolt, y_bolt, -40.0), z_dir=(0, 0, 1)),
        ))
    return cutters


def _wing_with_channel(dv: DesignVars, wing, area_m2: float, x_le_root_mm: float,
                       lay: Layout | None = None, js: dict | None = None):
    # BLIND spanwise spar channel at 30% root chord: stops SPAR_TIP_INSET_MM short of
    # each tip so the carbon rod is fully buried (nothing shows on the outside).
    x_spar, ch_len = _spar_channel_geom(dv, area_m2, x_le_root_mm)
    spar = (bd.Pos(x_spar, 0, 0) * bd.Rot(90, 0, 0)
            * bd.Cylinder(radius=SPAR_TUBE_DIAMETER_MM / 2 + SPAR_SOCKET_CLEARANCE_MM,
                          height=ch_len))
    try:
        out = wing - spar
    except Exception:
        out = wing
    if lay is not None:
        for cutter in _wing_joinery_cutters(dv, area_m2, x_le_root_mm, lay, js):
            try:
                out = out - cutter
            except Exception:
                pass
    return out


# Fuselage profile from a VERIFIED body-of-revolution formula (not hand-tuned):
# the Haack series r/R = sqrt(theta - sin(2 theta)/2 + C sin^3 theta)/sqrt(pi),
# theta = arccos(1 - 2u).  C = 1/3 (LV-Haack) = minimum drag for a given VOLUME —
# the right objective for a pod that must hold payload+battery. Applied as a
# Haack nose (front FUS_NOSE_FRAC) + cylindrical mid + Haack boat-tail closing to
# FUS_BASE_SCALE at the rear (where the tapered tail cone emerges).
FUS_NOSE_FRAC = 0.30
FUS_TAIL_FRAC = 0.55
FUS_BASE_SCALE = 0.10


def _haack(u: float, C: float = 1.0 / 3.0) -> float:
    """Haack-series radius r/R at u in [0,1] (tip u=0 -> base r=R at u=1)."""
    th = math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * u)))
    return math.sqrt(max(0.0, th - math.sin(2 * th) / 2.0
                         + C * math.sin(th) ** 3)) / math.sqrt(math.pi)


def _fus_scale(xi: float) -> float:
    """Cross-section scale (0..1) along the fuselage fraction xi (0 nose, 1 tail)."""
    if xi <= FUS_NOSE_FRAC:
        return _haack(xi / FUS_NOSE_FRAC)
    if xi >= FUS_TAIL_FRAC:
        return FUS_BASE_SCALE + (1.0 - FUS_BASE_SCALE) * _haack((1.0 - xi) / (1.0 - FUS_TAIL_FRAC))
    return 1.0


# (x/L, width_scale, height_scale) sampled from the Haack formula (body of revolution:
# width and height share the profile; the W/H ellipse ratio is applied in _fuselage).
_FUS_STATIONS = [(round(i / 24, 4), _fus_scale(i / 24), _fus_scale(i / 24))
                 for i in range(25)]


def _ellipse_face(x_mm: float, ry_mm: float, rz_mm: float, n: int = 64) -> bd.Face:
    th = np.linspace(0, 2 * np.pi, n, endpoint=False)
    pts = [(float(x_mm), float(ry_mm * np.cos(t)), float(rz_mm * np.sin(t))) for t in th]
    return bd.make_face(bd.Polyline(*pts, close=True))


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


WING_FAIRING_FRAC = 0.06     # fillet size as a fraction of root chord (Hoerner 4-8%)


def _wing_root_fairings(dv: DesignVars, lay: Layout):
    """Wing-root fairings that blend the wing into the fuselage side (the fillet).

    A true concave fillet on lofted polyline surfaces is not robust in OCC, so this
    uses the equivalent wing-root FAIRING: an enlarged airfoil section at the
    fuselage flank (chord & thickness +2*frac, extended fore/aft) lofted out to the
    normal wing section a short span outboard. Same interference-drag intent
    (a smooth, large-angle junction); geometry only — no drag number is claimed."""
    Cr, Ct = [c * MM for c in _trapezoid_chords(dv.wing_area_m2, dv.span_m, dv.taper)]
    b2 = dv.span_m / 2 * MM
    tan_sweep = math.tan(math.radians(dv.sweep_deg))
    ff = WING_FAIRING_FRAC
    y_in = max(lay.fus_width_mm / 2 - 4.0, 1.0)      # start just inside the fuselage flank
    y_out = lay.fus_width_mm / 2 + 0.6 * Cr          # blend back to the wing outboard
    out = []
    for s in (1, -1):
        c_in = Cr * (1 + 2 * ff)                      # enlarged (fore+aft+thicker) root
        x_in = (y_in / b2) * b2 * tan_sweep - ff * Cr
        c_out = Cr - (Cr - Ct) * (y_out / b2)         # normal local wing section
        x_out = (y_out / b2) * b2 * tan_sweep
        f_in = _section_face(dv.airfoil, c_in, s * y_in, x_in)
        f_out = _section_face(dv.airfoil, c_out, s * y_out, x_out)
        try:
            out.append(bd.loft([f_in, f_out]))
        except Exception:
            pass
    return bd.Compound(out) if out else None


def _wing_mount_lugs(dv: DesignVars, area_m2: float, x_le_root_mm: float,
                     lay: Layout):
    """Printed root lugs with captive-nut pockets for the underside M3 retainers.

    They deliberately sit *under* the wing at the fuselage flank.  Therefore the
    bolt is accessible from below but the main spar is untouched.  A 4.6 mm x 6 mm
    pocket accepts a common M3 heat-set insert after printing.
    """
    c_root = _trapezoid_chords(area_m2, dv.span_m, dv.taper)[0] * MM
    x = x_le_root_mm + 0.50 * c_root
    y_root = lay.fus_width_mm / 2
    lugs = []
    for sign in (1, -1):
        y = sign * (y_root + WING_BOLT_OUTBOARD_MM)
        # The inboard edge overlaps the pod by 1 mm; the top overlaps the wing skin.
        lug = bd.Pos(x, y, -8.0) * bd.Box(24.0, WING_LUG_WIDTH_MM, 16.0)
        through = bd.Solid.make_cylinder(
            WING_BOLT_DIAMETER_MM / 2, 30.0,
            bd.Plane(origin=(x, y, -24.0), z_dir=(0, 0, 1)),
        )
        insert = bd.Solid.make_cylinder(
            2.3, 6.0,
            bd.Plane(origin=(x, y, -18.0), z_dir=(0, 0, 1)),
        )
        try:
            lugs.append(lug - through - insert)
        except Exception:
            lugs.append(lug)
    return bd.Compound(lugs)


WING_ROOT_POD_ENGAGE_MM = 15.0   # how far each panel root plugs INTO the pod flank


def _remove_wing_center(wing, dv: DesignVars, lay: Layout):
    """Split the full-span wing into two detachable panels that PLUG INTO the pod.

    The centre cut is deliberately NARROWER than the fuselage: each panel root runs
    ~WING_ROOT_POD_ENGAGE_MM past the pod surface into the flank, so in the assembly
    the wing visibly seats into the fuselage (no floating gap) while still being two
    separate print/assembly parts joined by the carbon spar + rear pin + M3 bolt.
    (The earlier version cut fus_width+0.8, leaving the panels ~0.4 mm proud of the
    pod — which read as a detached wing.)
    """
    c_root = dv.mean_chord_m * MM * 1.7
    gap_w = max(lay.fus_width_mm - 2.0 * WING_ROOT_POD_ENGAGE_MM, 8.0)
    cutter = bd.Pos(0.45 * c_root, 0, 0) * bd.Box(
        3.0 * c_root, gap_w, 160.0,
    )
    try:
        return wing - cutter
    except Exception:
        return wing


def _fuselage_joinery_bores(fuselage, dv: DesignVars, area_m2: float,
                            x_le_root_mm: float, lay: Layout, js: dict | None = None):
    """Matching spar and anti-rotation-pin sockets inside the fuselage."""
    x_spar, _ = _spar_channel_geom(dv, area_m2, x_le_root_mm)
    c_root = _trapezoid_chords(area_m2, dv.span_m, dv.taper)[0] * MM
    x_pin = x_le_root_mm + ALIGNMENT_PIN_CHORD_FRAC * c_root
    pin_d = js["pin_diameter_chosen_mm"] if js else ALIGNMENT_PIN_DIAMETER_MM
    bores = [
        _y_cylinder(x_spar, -lay.fus_width_mm / 2 - 1.0, 0.0,
                    SPAR_TUBE_DIAMETER_MM / 2 + SPAR_SOCKET_CLEARANCE_MM,
                    lay.fus_width_mm + 2.0),
        _y_cylinder(x_pin, -lay.fus_width_mm / 2 - 1.0, 0.0,
                    pin_d / 2 + ALIGNMENT_PIN_CLEARANCE_MM,
                    lay.fus_width_mm + 2.0),
    ]
    out = fuselage
    for bore in bores:
        try:
            out = out - bore
        except Exception:
            pass
    return out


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


def _fuselage(lay: Layout):
    """Streamlined pod: elliptical sections lofted nose->tail (not a box)."""
    L, ry, rz = lay.fus_len_mm, lay.fus_width_mm / 2, lay.fus_height_mm / 2
    x0 = lay.x_cg_mm - L / 2
    faces = [_ellipse_face(x0 + f * L, max(ry * ws, 1.0), max(rz * hs, 1.0))
             for f, ws, hs in _FUS_STATIONS]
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
            root = _ellipse_face(6.0, root_w / 2, thick / 2)              # near hub
            tipf = _ellipse_face(R - 8.0, tip_w / 2, thick / 2)           # at tip
            blade = bd.loft([root, tipf])                                 # tapered blade
            out.append(bd.Pos(x, y, z) * bd.Rot(0, 0, ang) * blade)
    return bd.Compound(out)


def _tail_boom(lay: Layout):
    """Tapered tail cone from the fuselage into the tail (smooth, natural junction).

    A CONSTANT tube looks wrong because the fuselage closes to a point and then a
    fat tube abruptly begins. Instead this lofts a cone that plugs deep into the
    fuselage (emerging where the body is still fat, ~r0) and tapers to a slim end
    at the tail (~r1): a shallow ~1-2deg boat-tail closure that continues the
    fuselage line instead of breaking it."""
    if lay.tail is None:
        return None
    x_start = lay.x_cg_mm + lay.fus_len_mm / 2 - 0.28 * lay.fus_len_mm   # deep plug-in
    x_end = lay.tail_x_ac_mm + 10
    r0, r1 = 18.0, 9.0                                  # fat at fuselage -> slim at tail
    try:
        return bd.loft([_ellipse_face(x_start, r0, r0), _ellipse_face(x_end, r1, r1)])
    except Exception:
        length = x_end - x_start
        tube = bd.Rot(0, 90, 0) * bd.Cylinder(radius=r1, height=length)
        return bd.Pos(x_start + length / 2, 0, 0) * tube


TAIL_TAPER = 0.6   # stabiliser taper ratio (typical 0.4-0.7: lower root bending +
                   # elliptic-ish loading, while staying above tip-stall-prone low taper)


def _taper_chords(mean_chord: float, taper: float = TAIL_TAPER):
    """Root/tip chords keeping the mean chord (area) fixed, + quarter-chord LE sweep."""
    c_root = 2 * mean_chord / (1 + taper)
    c_tip = taper * c_root
    return c_root, c_tip, 0.25 * (c_root - c_tip)   # sweep_off keeps 1/4-chord straight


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
    """Airfoil wire in the X-Y plane at height z (for the vertical fin)."""
    coords = asb.Airfoil(_TAIL_AF).coordinates
    pts = [(float(x * chord_mm + x_le_mm), float(zt * chord_mm), float(z_mm))
           for x, zt in coords]
    return bd.make_face(bd.Polyline(*pts, close=True))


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
    if getattr(inp, "landing_gear", False):
        gm, gl = _landing_gear(lay)
        parts["gear_mount"], parts["gear_leg"] = gm, gl
    # Load-DERIVED joint sizing (pin diameter/engagement, spar socket) from the wing-
    # root loads, so the bores are sized by formula, not picked. Never fatal to the build.
    try:
        from .joint_sizing import wing_joint_sizing
        js = wing_joint_sizing(dv, inp, res)
    except Exception:
        js = None
    sc = inp.wing_spar_channel
    if inp.n_wings == 1:
        wing = _wing(dv, dv.wing_area_m2, 0.0, spar_channel=sc, lay=lay, js=js)
        # The central bay is intentionally absent: each left/right panel slides
        # into the fuselage sockets over the carbon spar and rear alignment pin.
        wing = _remove_wing_center(wing, dv, lay)
        boxes = _aileron_boxes(dv)                    # cut ailerons as movable parts
        try:
            parts["aileron_R"] = wing & boxes[0]
            parts["aileron_L"] = wing & boxes[1]
            parts["wing"] = wing - boxes[0] - boxes[1]
        except Exception:
            parts["wing"] = wing                      # keep wing whole if the cut fails
        if sc:
            parts["spar"] = _spar_rod(dv, dv.wing_area_m2, 0.0)   # carbon rod (separate)
        # The old fairing was emitted as a floating, separate STEP body.  It is now
        # part of the fuselage/root structure, along with the two M3 captive-nut
        # lugs, so the CAD model communicates a real attachment rather than a
        # decorative blob beside the wing.
        fair = _wing_root_fairings(dv, lay)
        lugs = _wing_mount_lugs(dv, dv.wing_area_m2, 0.0, lay)
        fuselage = _fuselage_joinery_bores(fuselage, dv, dv.wing_area_m2, 0.0, lay, js)
        parts["fuselage"] = _combine_connected(fuselage, fair, lugs)
    else:
        half_area = dv.wing_area_m2 / 2
        c_r = _trapezoid_chords(half_area, dv.span_m, dv.taper)[0] * MM
        parts["wing_front"] = _wing(dv, half_area, 0.0, spar_channel=sc, lay=lay, js=js)
        parts["wing_rear"] = _wing(dv, half_area, 2.5 * c_r, spar_channel=sc, lay=lay, js=js)
    tail = _tail(dv, inp, lay)
    if tail is not None:
        # Tail boom is fused to the pod, not exported as a visually floating tube.
        # It already overlaps the stabiliser root; this gives a continuous printed
        # fuselage-to-tail load path in the STEP/STL model.
        parts["fuselage"] = _combine_connected(parts["fuselage"], _tail_boom(lay))
        e_box, r_box = _tail_control_boxes(lay)         # cut elevator + rudder
        try:
            parts["elevator"] = tail & e_box
            parts["rudder"] = tail & r_box
            parts["tail"] = tail - e_box - r_box
        except Exception:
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


def export_stl_bytes(compound: bd.Compound, tolerance: float = 0.02,
                     angular_tolerance: float = 0.05) -> bytes:
    """Finer default tessellation (0.02 mm / 0.05 rad) so curved surfaces come out
    smooth rather than coarsely faceted."""
    tmp = Path(__file__).with_name("_tmp_export.stl")
    bd.export_stl(compound, str(tmp), tolerance=tolerance,
                  angular_tolerance=angular_tolerance)
    data = tmp.read_bytes()
    tmp.unlink(missing_ok=True)
    return data
