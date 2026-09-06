"""Refined OML for the 2026 reconnaissance quadplane — same decisions, better shape.

The baseline generator (`generate_recon_vtol.py`) is a PLACEMENT check: it proves where
things go. Its outer mould line is hand-placed ellipses, a motor cylinder sticking out
of the pod tail, three stacked primitives for each nacelle, a fairing blob that does not
follow the wing section, and a wing tip that is a flat cut. This file takes every
decided number from that baseline UNCHANGED -- span, area, planform, section, stations,
tubes, tail -- and rebuilds the surfaces as things that can be printed and flown:

  * pod: LV-Haack nose / constant mid / Haack boat-tail (minimum drag for a given
    volume), with an asymmetric section whose upper half rises to meet the wing under-
    surface -- the shoulder IS the wing-body fairing, no separate blob -- and a tail
    cone that closes onto the pusher motor housing instead of ending 40 mm short of it;
  * wing: three-station Nimbus planform as decided, NACA 4415 root to tip, incidence,
    washout and dihedral carried in the CAD, trailing edge opened to the printable
    minimum wall, and a HOERNER tip (upper surface level, lower surface swept up to a
    sharp top edge) over the last 1.5 tip-thicknesses;
  * paired main spars at 15 mm vertical separation instead of 10 -- same two tubes,
    1.9x the bending stiffness of the pair, because the parallel-axis term goes as the
    separation squared and the 30 mm section has the room;
  * nacelles: one lofted teardrop pylon from boom to motor cup, not a cylinder stack;
  * boom saddles under the wing, ogive boom tail caps, thickness-tapered fin tips,
    faired camera blisters, leg sockets.

Everything is a SEPARATE body in the STEP so the builder can keep, hide or replace any
one. Coordinate frame (mm): +X aft, +Y right, +Z up, wing-root leading edge at X=0,
wing datum at Z = wing_z_mm.

The printed mass is reported by the same shell+infill rule the sizing tool uses, against
the 3.5 kg design point minus the BOM's electrics -- because a shape that looks better
and busts the mass class is not better.
"""
from __future__ import annotations

import json
import math
import struct
import sys
from dataclasses import asdict
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import build123d as bd

from generate_recon_vtol import MAT, P, _cylinder_axis, _swept_prop_blade   # decisions
from tiltrotor import airfoils
from tiltrotor.layout import haack
from tiltrotor.solid import _section_face, export_stl_bytes

OUT = ROOT / "outputs" / "recon_vtol_baseline"
PARTS = OUT / "oml_parts"

MIN_WALL = MAT.n_walls * MAT.line_width_mm              # 1.2 mm for 3 x 0.4 PETG
CARBON_DENSITY_G_CM3 = 1.60

# --- pod ---------------------------------------------------------------------------
POD_NOSE_X = P.pod_nose_x_mm                            # -330
POD_TAIL_X = 460.0          # was 420: the tail cone now houses the pusher motor
POD_HALF_W = 68.0           # baseline max half-width, keeps the equipment envelope
POD_R_DOWN = 62.0           # baseline max half-height below the centreline
POD_NOSE_LEN = 250.0        # LV-Haack nose
POD_TAIL_LEN = 260.0        # Haack boat-tail
MOTOR_HOUSING_R = 20.0      # LC3536 is 35 mm dia; 1.2 mm wall + clearance
# the shoulder: extra height above the centreline under the wing, so the pod's own
# skin rises to the wing lower surface instead of a separate fairing body
SHOULDER_X0, SHOULDER_X1 = -70.0, 250.0
# --- spars -------------------------------------------------------------------------
SPAR_SEP_MM = 15.0          # was 10; see docstring. SPAR_MID_Z_OFF is computed below from
#                             the BUILT section (it was a flat-section 7.5; rotated it is 5.4)
# --- nacelles / motors -------------------------------------------------------------
MOTOR_R, MOTOR_H = 17.5, 36.0
NACELLE_BASE_Z_OFF = 8.0    # boom top
NACELLE_TOP_Z_OFF = 35.0    # motor cup base above the wing datum
# --- legs --------------------------------------------------------------------------
LEG_R, LEG_LEN = 5.0, 175.0
FOOT_R, FOOT_H = 16.0, 8.0


# ====================================================================================
# helpers
# ====================================================================================
def _closed_spline_face(pts) -> bd.Face:
    """Smooth periodic B-spline through 3-D points (same recipe as solid._ellipse_face)."""
    try:
        return bd.make_face(bd.Spline(*pts, *pts[:1]))
    except Exception:
        return bd.make_face(bd.Polyline(*pts, close=True))


def _pod_section(x: float, half_w: float, r_down: float, r_up: float, n: int = 24):
    """YZ section at station x: two half-ellipses sharing the horizontal axis.

    Lower half radius `r_down`, upper half `r_up`; both meet the widest point with a
    horizontal tangent, so the join is C1 and the loft stays smooth.
    """
    th = np.linspace(0.0, 2 * np.pi, n, endpoint=False)
    pts = []
    for t in th:
        y = half_w * math.cos(t)
        z = (r_up if math.sin(t) >= 0 else r_down) * math.sin(t)
        pts.append((float(x), float(y), float(z)))
    return _closed_spline_face(pts)


def _pod_scale(x: float) -> float:
    """Longitudinal size factor 0..1: Haack nose, constant mid, Haack boat-tail."""
    L = POD_TAIL_X - POD_NOSE_X
    u = (x - POD_NOSE_X) / L
    u_nose = POD_NOSE_LEN / L
    u_tail0 = 1.0 - POD_TAIL_LEN / L
    base = MOTOR_HOUSING_R / POD_R_DOWN                 # closes onto the motor housing
    if u <= u_nose:
        return max(0.02, haack(u / u_nose))
    if u >= u_tail0:
        return base + (1.0 - base) * haack((1.0 - u) / (1.0 - u_tail0))
    return 1.0


def _root_section_coords():
    """The ROOT section exactly as `_section_face` builds it: catalogue 4415 with the
    trailing edge opened to the printable wall. Using the raw catalogue coordinates put
    the formula 0.28 mm off the built skin at the TE (review 2026-09-04)."""
    return np.asarray(airfoils.open_trailing_edge(
        airfoils.resolve(P.airfoil).coordinates,
        airfoils.printable_te_over_chord(P.root_chord_mm / 1000.0, MAT)), dtype=float)


def _wing_surface_z_at(x_mm: float, y_mm: float, upper: bool) -> float:
    c = P.root_chord_mm
    af = _root_section_coords()
    i_le = int(np.argmin(af[:, 0]))
    seg = af[:i_le + 1] if upper else af[i_le:]
    order = np.argsort(seg[:, 0])
    z_unit = float(np.interp(x_mm / c, seg[order, 0], seg[order, 1]))
    # incidence rotates the section nose-up about the LE (+Y rotation in this frame)
    inc = math.radians(P.wing_incidence_deg)
    z_rot = z_unit * c * math.cos(inc) - x_mm * math.sin(inc)
    return P.wing_z_mm + abs(y_mm) * math.tan(math.radians(P.dihedral_deg)) + z_rot


def _wing_lower_z_at(x_mm: float, y_mm: float) -> float:
    """Z of the wing LOWER surface at (x, y) for the ROOT-panel section (chord 200)."""
    return _wing_surface_z_at(x_mm, y_mm, upper=False)


def _wing_upper_z_at(x_mm: float, y_mm: float) -> float:
    return _wing_surface_z_at(x_mm, y_mm, upper=True)


# --- everything that hangs off the wing is keyed to the BUILT (rotated) section -------
# [2026-09-04, adversarial review] Two constants were unrotated numbers. SPAR_MID_Z_OFF
# was 7.5 = the camber height at 30% chord with the section flat; with +2 deg about the
# LE the section mid at x=60 is 7.5*cos2 - 60*sin2 = 5.40, and the upper tube sat
# 0.41 mm under the upper skin (a 1.2 mm wall needs to fit). The booms sat on the wing
# DATUM z=80 while at y=390 the section is lifted 13.6 mm by dihedral and dropped by
# incidence, so the 16 mm boom was 2-4 mm INSIDE the wing skin over the whole chord
# (10.3 cm3 of overlap) and the saddle meant to wrap it topped out 3 mm below its crown.
SPAR_MID_Z_OFF = 0.5 * (_wing_upper_z_at(P.spar_x_mm, 0.0)
                        + _wing_lower_z_at(P.spar_x_mm, 0.0)) - P.wing_z_mm     # ~5.40
# boom crown one printable wall under the wing skin at the spar station, at boom y
BOOM_Z = _wing_lower_z_at(P.spar_x_mm, P.boom_y_mm) - P.boom_od_mm / 2 - MIN_WALL   # ~74.8


SHOULDER_TUCK_MM = 0.5      # pod top sits this far below the wing skin: touching, not through


def _shoulder_target_z(xc: float, half_span: float = 2.5) -> float:
    """Lowest wing lower-surface z within +/- half a station of xc.

    [2026-09-04, adversarial review] Aiming at the LE POINT (z = datum) put the pod
    1.5 mm INTO the wing nose: the skin 2 mm aft of the LE is 3.4 mm below that point
    (nose radius), and the smooth loft arrived there with zero slope. Aiming at the
    lowest skin in the neighbourhood is what keeps the loft under it."""
    c = P.root_chord_mm
    xs = np.clip(np.arange(xc - half_span, xc + half_span + 1e-6, 0.25), 0.0, c)
    return min(_wing_lower_z_at(float(v), 0.0) for v in xs)


def _shoulder_bump(x: float) -> float:
    """Extra upper radius under the wing so the pod top FOLLOWS the wing lower surface.

    [2026-09-04] The first version was a cosine window peaking mid-chord: it met the
    wing at the spar station and left the pod top 4 mm short of the skin at the leading
    edge and 9 mm short at the trailing edge -- a visible gap at both ends. Now, over the
    whole chord the target is the wing lower surface itself (minus a tuck so the bodies
    touch rather than intersect), and the shoulder fades to nothing over 70 mm ahead of
    the LE and 50 mm behind the TE with a smoothstep.
    """
    c = P.root_chord_mm
    fade_in, fade_out = 70.0, 50.0
    if x <= -fade_in or x >= c + fade_out:
        return 0.0
    xc = min(max(x, 0.0), c)
    target = _shoulder_target_z(xc) - SHOULDER_TUCK_MM - POD_R_DOWN * _pod_scale(x)
    if target <= 0.0:
        return 0.0
    if x < 0.0:
        u = (x + fade_in) / fade_in
    elif x > c:
        u = (c + fade_out - x) / fade_out
    else:
        return target
    return target * (u * u * (3.0 - 2.0 * u))


def _mesh_props(shape, tol=0.3, ang=0.15):
    """(surface m2, volume cm3) from the tessellation -- Shape.volume is not trusted
    on spline lofts (measured 24% low on a constant prism, 2026-09-03)."""
    d = export_stl_bytes(shape, tolerance=tol, angular_tolerance=ang)
    n = struct.unpack_from("<I", d, 80)[0]
    raw = np.frombuffer(bytearray(d[84:84 + 50 * n]), dtype=np.uint8).reshape(n, 50)
    f = raw[:, :48].copy().view(np.float32).reshape(n, 12).astype(np.float64)
    t = f[:, 3:12].reshape(n, 3, 3)
    a, b, c = t[:, 0], t[:, 1], t[:, 2]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1).sum()
    vol = abs(np.einsum("ij,ij->i", a, np.cross(b, c)).sum()) / 6.0
    return area / 1e6, vol / 1e3, d


# Bodies that are HOLLOW enclosures (an equipment bay is a shell, not a gyroid-filled
# solid) -- the infill term does not apply to them. Everything else printed is a filled
# body: wing, stab, fins, saddles, pylons, caps, feet, sockets.
HOLLOW = {"printed_pod"}


def _printed_mass_g(area_m2: float, vol_cm3: float, hollow: bool = False,
                    walls: int = MAT.n_walls, infill: float = MAT.infill_fraction,
                    density: float = MAT.density_kg_m3) -> float:
    """Shell + infill, the sizing tool's own rule, in grams.

    `hollow` drops the infill term (a pod is a bay, not a filled solid); the other
    keyword arguments let the same body be priced under a different print spec, which
    is how the material-variant table below is produced."""
    t = walls * MAT.line_width_mm / 1000.0
    shell = area_m2 * t                                  # m3
    fill = 0.0 if hollow else max(vol_cm3 / 1e6 - shell, 0.0) * infill
    return (shell + fill) * density * 1000.0


# ====================================================================================
# wing
# ====================================================================================
# --- wing planform / stations (2026-09-04 wing pass) --------------------------------
PRINT_SEGMENT_MM = 225.0    # 900 mm half-span on a 250 mm bed = 4 segments; loft stations
#                             sit on the joints so each printed piece is one clean loft panel
CAP_THICKNESSES = 2.0       # Hoerner run: was 1.5 (36 mm, ~32 deg mean upsweep); 2.0 = 48 mm
CAP_SECTIONS = 12           # was 7; ruled panels between them, so more = smaller ridges
TE_BLEND_HALF_MM = 60.0     # the y=700 planform corner is rounded over +/- this


def _tip_chord_effective() -> float:
    """Tip chord that keeps the planform at EXACTLY `wing_area_mm2` once the y=700
    trailing-edge corner is rounded.

    Rounding a convex corner cuts inside it: the smoothed hinge below loses
    slope * L^2 / 6 per side against the sharp corner. That area is put back on the
    tip chord (each mm of tip chord is half the taper span of area per side). The slope
    depends on the tip chord, so iterate; it converges in two passes.
    """
    b2 = P.span_mm / 2
    taper_span = b2 - P.straight_panel_mm
    c_tip = P.tip_chord_mm
    for _ in range(3):
        slope = (P.root_chord_mm - c_tip) / taper_span
        loss = slope * TE_BLEND_HALF_MM ** 2 / 6.0
        c_tip = P.tip_chord_mm + loss / (taper_span / 2.0)
    return c_tip


def planform_chord(y: float) -> float:
    """Chord at span station y: constant, then a C1-rounded corner into the taper.

    The decision doc's planform is a straight 200 mm panel to y=700 and a straight taper
    to the tip, which meets at a CORNER on the trailing edge. A corner is a crease in the
    skin and a kink a viewer sees at once; the doc itself calls the outer panel a "mild
    taper". Here the drop below the constant chord is a smoothed hinge,
        drop = slope * L * f((y - 700)/L),   f(t) = 0 | (t+1)^2/4 | t   for t <= -1 | |t|<1 | t >= 1
    which is zero and flat at y = 700 - L and meets the taper line tangentially at
    700 + L. The sliver it cuts off is returned on the TIP CHORD (`_tip_chord_effective`,
    160 -> 161.165), which re-slings the taper line: against the DECIDED 160-tip planform
    the built wing is therefore inside the corner (640 < y < ~743) and OUTSIDE by up to
    +1.17 mm at the tip -- 110 mm^2 per side each way, net zero, area still 352,000 mm^2.
    An earlier docstring said "never lies outside"; the adversarial review of 2026-09-04
    measured that it does, and the two claims could not both be true.

    C1, not C2: the function's curvature is finite but its second derivative jumps at
    700 +/- L. And the BUILT trailing edge is a RULED polyline through the stations, so
    the decided 11 deg corner becomes six corners of 1.4-2.7 deg -- split, not removed.
    """
    b2 = P.span_mm / 2
    slope = (P.root_chord_mm - _tip_chord_effective()) / (b2 - P.straight_panel_mm)
    L = TE_BLEND_HALF_MM
    t = (y - P.straight_panel_mm) / L
    if t <= -1.0:
        f = 0.0
    elif t < 1.0:
        f = (t + 1.0) ** 2 / 4.0
    else:
        f = t
    return P.root_chord_mm - slope * L * f


def wing_stations() -> list:
    """Every loft station on a half-span, sorted: print joints, the rounded corner, the
    taper, and the Hoerner cap."""
    b2 = P.span_mm / 2
    tc = float(airfoils.resolve(P.airfoil).max_thickness())
    cap = CAP_THICKNESSES * tc * P.tip_chord_mm
    y_cap0 = b2 - cap
    st = set()
    y = 0.0
    while y < P.straight_panel_mm:                       # print joints: 0, 225, 450, 675
        st.add(round(y, 3)); y += PRINT_SEGMENT_MM
    L = TE_BLEND_HALF_MM
    for y in (P.straight_panel_mm - L, P.straight_panel_mm - L / 2, P.straight_panel_mm,
              P.straight_panel_mm + L / 2, P.straight_panel_mm + L):
        st.add(round(y, 3))
    st.add(round(0.5 * (P.straight_panel_mm + L + y_cap0), 3))     # mid-taper
    st.add(round(y_cap0, 3))
    for i in range(1, CAP_SECTIONS):
        st.add(round(y_cap0 + cap * i / (CAP_SECTIONS - 1), 3))
    return sorted(s for s in st if s <= b2 + 1e-6)


def _wing_half(sign: int) -> bd.Solid:
    """Nimbus planform, rounded corner, Hoerner tip -- one RULED loft.

    Ruled on purpose, and the reason is stronger than first written. bd.loft(ruled=False)
    on these same stations returns a solid that BRepCheck calls valid but whose surface
    leaves the wing by up to 0.9 m on the straight panel (spline overshoot from mixing
    225 mm station pitches with the 4-30 mm pitches of the corner blend and the cap;
    stations <= 640 alone, or >= 640 alone, loft fine), and OCC booleans against it
    return garbage. A "0.89 deg median facet angle" quoted here earlier was measured on
    that broken surface and meant nothing. Ruled is exact on the straight panel
    (0.000 mm deviation from the root section), boolean-robust, and puts a real face
    edge at every print joint.

    Tip numbers, measured at fixed x/c = 0.30 on the built solid (the whole-chord z_min
    probe used before walked chordwise as the blend rose and under-read by ~16 deg):
    2.0 x 12 -> panel slopes up to 37.5 deg, station creases <= 6.1 deg;
    1.5 x 7  -> up to 44.8 deg, creases <= 13.2 deg. The print reason for 2.0 x 12 is
    that 44.8 deg sits at PETG's ~45-50 deg unsupported-overhang limit.
    """
    b2 = P.span_mm / 2
    tc = float(airfoils.resolve(P.airfoil).max_thickness())
    cap = CAP_THICKNESSES * tc * P.tip_chord_mm
    y_cap0 = b2 - cap
    # 1.0, not 1 - wall/thickness: `hoerner_tip_section` now clamps the lower surface
    # one printable wall under the upper at every x, so full blend gives a uniform
    # 1.2 mm strip under a level upper surface (review 2026-09-04: the old blend_end
    # left 0.35-0.49 mm at 1-2% and 90-98% chord on the last station).
    blend_end = 1.0

    def twist_at(y):
        if y <= P.straight_panel_mm:
            return P.wing_incidence_deg
        u = (y - P.straight_panel_mm) / (b2 - P.straight_panel_mm)
        return P.wing_incidence_deg + P.washout_deg * u

    faces = []
    for y in wing_stations():
        blend = 0.0
        if y > y_cap0 + 1e-6:
            u = (y - y_cap0) / cap
            blend = blend_end * (1.0 - math.cos(0.5 * math.pi * u))   # convex upsweep
        sec = _section_face(P.airfoil, planform_chord(y), sign * y, 0.0, mat=MAT,
                            tip_blend=blend)
        z = P.wing_z_mm + y * math.tan(math.radians(P.dihedral_deg))
        # SIGN. In this frame (+X aft, +Z up) a positive rotation about +Y drops the
        # trailing edge, i.e. is NOSE-UP -- so +incidence is Rot(0, +inc, 0). The
        # baseline generator wrote Rot(0, -twist, 0) and this file copied it; measured on
        # the built root section (2026-09-04) the lower surface rose 13.4 mm from x=30 to
        # x=195, which is the 4415's own 6 mm plus 2 deg NOSE-DOWN. That made the CAD
        # wing -2 deg where RECON_VTOL_BASELINE.md analyses +2, and turned the -2 deg
        # washout into +2 deg wash-IN (tip at higher incidence than root).
        faces.append(bd.Pos(0, 0, z) * bd.Rot(0, +twist_at(y), 0) * sec)
    return bd.loft(faces, ruled=True)


def _wing() -> bd.Compound:
    return bd.Compound([_wing_half(-1), _wing_half(1)], label="printed_wing_shell")


# ====================================================================================
# spars
# ====================================================================================
def _main_spars() -> bd.Compound:
    """Paired 10x8 tubes at 15 mm vertical separation over the straight panel, one 8 mm
    tube through the taper. Same tubes as the baseline; the pair is 1.9x stiffer."""
    return bd.Compound([_cylinder_axis(r, L, o, a) for r, L, o, a in _spar_specs()],
                       label="carbon_main_spars")


def _spar_specs() -> list:
    """Every spar tube as (radius, length, origin, axis) -- ONE source for the bodies
    `_main_spars` builds and the grown envelopes `verify()` tests. The first envelope
    check rebuilt the tubes from their bounding boxes and started each at the box's
    mid-height; with 2 deg of dihedral a 700 mm tube rises 24 mm, so the envelope sat
    12 mm above the real tube at the root and 'left the wing' that the tube itself never
    left. A probe that shares no geometry with its target cannot be trusted either."""
    specs = []
    z_mid = P.wing_z_mm + SPAR_MID_Z_OFF
    tan_d = math.tan(math.radians(P.dihedral_deg))
    for sign in (-1, 1):
        axis = (0.0, sign, tan_d)
        for z_off in (-SPAR_SEP_MM / 2, SPAR_SEP_MM / 2):
            specs.append((P.spar_od_mm / 2, P.spar_reinforced_run_mm,
                          (P.spar_x_mm, 0.0, z_mid + z_off), axis))
        y0 = sign * (P.spar_reinforced_run_mm - 8)
        z0 = z_mid + (P.spar_reinforced_run_mm - 8) * tan_d
        specs.append((P.outer_spar_od_mm / 2, _outer_spar_len_mm(),
                      (P.spar_x_mm, y0, z0), axis))
    return specs


def _outer_spar_len_mm() -> float:
    """The 8 mm outer tube ends 2 mm inboard of the Hoerner cap root. Run to the tip it
    stood bare outside the swept-up cap over the last 19 mm (bottom 12.4 mm below the
    wing at y=899, review 2026-09-04)."""
    cap = CAP_THICKNESSES * float(airfoils.resolve(P.airfoil).max_thickness()) * P.tip_chord_mm
    return (P.span_mm / 2 - cap - 2.0) - (P.spar_reinforced_run_mm - 8)


def spar_pair_stiffness() -> dict:
    """EI of the tube pair about its own mid-height, baseline vs this separation."""
    ro, ri = P.spar_od_mm / 2, P.spar_id_mm / 2
    I1 = math.pi * (ro ** 4 - ri ** 4) / 4
    A = math.pi * (ro ** 2 - ri ** 2)
    out = {}
    for name, d in (("baseline_10mm", P.spar_pair_separation_mm), ("oml_15mm", SPAR_SEP_MM)):
        I = 2 * I1 + 2 * A * (d / 2) ** 2
        out[name] = {"separation_mm": d, "I_mm4": I, "EI_Nm2": 70e9 * I * 1e-12}
    out["ratio"] = out["oml_15mm"]["I_mm4"] / out["baseline_10mm"]["I_mm4"]
    return out


# ====================================================================================
# pod + pusher
# ====================================================================================
def _pod_stations() -> list:
    """Loft stations along the pod: 30 mm over the body, but 5 mm through the shoulder
    ramps. A smooth loft overshoots where its input changes fast, and the shoulder's
    fade-in/out are the only fast changes on the pod: sampled every ~27 mm the pod top
    poked 3.2 mm THROUGH the wing skin at the leading edge (measured 2026-09-04) while
    the mid-chord sat at the intended +0.5 mm."""
    c = P.root_chord_mm
    st = set(np.round(np.linspace(POD_NOSE_X + 3.0, POD_TAIL_X, 30), 3))
    for a, b in ((-75.0, 30.0), (c - 30.0, c + 55.0)):
        st.update(np.round(np.arange(a, b + 1e-6, 5.0), 3))
    st.update(np.round(np.arange(-10.0, 15.0 + 1e-6, 2.5), 3))     # through the nose radius
    return sorted(s for s in st if POD_NOSE_X + 3.0 <= s <= POD_TAIL_X)


def _pod() -> bd.Solid:
    xs = _pod_stations()
    faces = []
    for x in xs:
        s = _pod_scale(x)
        hw, rd = POD_HALF_W * s, POD_R_DOWN * s
        ru = rd + _shoulder_bump(x)
        faces.append(_pod_section(x, max(hw, 1.5), max(rd, 1.5), max(ru, 1.5)))
    return bd.loft(faces, ruled=False)


def _pusher() -> dict:
    """Motor inside the tail-cone housing, spinner continuing the cone, two blades."""
    x_disc = P.pusher_x_mm                                # 485, the decided prop plane
    motor = _cylinder_axis(MOTOR_R, MOTOR_H, (POD_TAIL_X - MOTOR_H + 2, 0, 0), (1, 0, 0))
    spinner = (bd.Pos(POD_TAIL_X, 0, 0) * bd.Rot(0, 90, 0)
               * bd.Cone(bottom_radius=MOTOR_HOUSING_R, top_radius=3.5,
                         height=(x_disc + 20) - POD_TAIL_X))
    blades = []
    for angle in (0, 180):
        blades.append(bd.Pos(x_disc, 0, 0) * bd.Rot(0, 90, 0) * bd.Rot(0, 0, angle)
                      * _swept_prop_blade(P.pusher_radius_mm, 34, 15, 5))
    return {"pusher_motor": motor, "pusher_spinner": spinner,
            "pusher_prop": bd.Compound(blades)}


# ====================================================================================
# booms, saddles, caps, nacelles, legs
# ====================================================================================
def _booms() -> bd.Compound:
    return bd.Compound([
        _cylinder_axis(P.boom_od_mm / 2, P.boom_x_end_mm - P.boom_x_start_mm,
                       (P.boom_x_start_mm, y, BOOM_Z), (1, 0, 0))
        for y in (-P.boom_y_mm, P.boom_y_mm)], label="carbon_twin_booms")


def _saddle_section(x: float, y: float, z_top: float, half_w: float, n: int = 28) -> bd.Face:
    """D-shaped YZ section: a flat top that sits on the wing skin, rounded flanks, and a
    semicircle wrapping under the boom. Replaces the two-half-ellipse pod section that
    was borrowed here, whose pointed top touched the wing along a line."""
    r_boom = P.boom_od_mm / 2 + 0.6
    z_boom = BOOM_Z
    pts = []
    # top edge, right to left, slightly crowned so the loft stays smooth
    for t in np.linspace(1.0, -1.0, 7):
        pts.append((float(x), float(y + half_w * t), float(z_top - 0.4 * (1 - t * t) * 0)))
    # left flank down to the boom, then the underside semicircle, then the right flank
    for a in np.linspace(math.pi, 2 * math.pi, n - 7 - 2)[1:-1]:
        pts.append((float(x), float(y + r_boom * math.cos(a)), float(z_boom + r_boom * math.sin(a))))
    return _closed_spline_face(pts)


def _boom_saddles() -> bd.Compound:
    """Printed sleeve tying each boom into the wing lower surface over the chord.

    [2026-09-04] Ten stations, and the top of every section is the ACTUAL wing lower
    surface at that (x, y) -- sampled from the section coordinates with incidence and
    dihedral applied -- so the sleeve follows the skin instead of approximating it.
    """
    pieces = []
    c = P.root_chord_mm
    # [2026-09-04, adversarial review] RULED, 6 mm stations, ends at c+18. The smooth
    # loft through uneven stations oscillated (a test build reached z = 5..101 mm); the
    # aft end at c+30 overlapped the rear nacelle pylon's footprint (x 220..280) by
    # 0.7 mm; and the ends aimed at the LE/TE POINTS, which sit above the skin.
    for sy in (-1, 1):
        y = sy * P.boom_y_mm
        faces = []
        xs = [-30.0, -10.0] + list(np.arange(2.0, c - 1.0 + 1e-6, 6.0)) + [c + 8.0, c + 18.0]
        base = BOOM_Z + P.boom_od_mm / 2 + 0.6
        for x in xs:
            inside = 0.0 < x <= c
            if inside:
                z_top = _wing_lower_z_at(x, y) + 1.0          # tuck 1 mm into the skin
                w = 11.0
            else:                                            # ends fair down onto the boom
                d = abs(x) if x <= 0 else abs(x - c)
                u = max(0.0, 1.0 - d / 20.0)
                aim = _wing_lower_z_at(2.0 if x <= 0 else c - 2.0, y) + 1.0
                z_top = base + (aim - base) * (u * u * (3 - 2 * u))
                w = 8.6 + (11.0 - 8.6) * u
            faces.append(_saddle_section(x, y, z_top, w))
        pieces.append(bd.loft(faces, ruled=True))
    return bd.Compound(pieces, label="printed_boom_saddles")


def _boom_tail_caps() -> bd.Compound:
    pieces = []
    for y in (-P.boom_y_mm, P.boom_y_mm):
        pieces.append(bd.Pos(P.boom_x_end_mm, y, BOOM_Z) * bd.Rot(0, 90, 0)
                      * bd.Cone(bottom_radius=P.boom_od_mm / 2 + 0.6, top_radius=2.0,
                                height=28.0))
    return bd.Compound(pieces, label="printed_boom_tail_caps")


def _nacelles() -> dict:
    pylons, motors, props = [], [], []
    z0 = BOOM_Z + NACELLE_BASE_Z_OFF                    # the boom crown
    z1 = BOOM_Z + NACELLE_TOP_Z_OFF
    for x in (P.rotor_front_x_mm, P.rotor_rear_x_mm):
        for y in (-P.boom_y_mm, P.boom_y_mm):
            # teardrop pylon: streamwise-long footprint on the boom, round cup at the top
            faces = []
            for u in (0.0, 0.35, 0.7, 1.0):
                z = z0 + (z1 - z0) * u
                rx = 30.0 + (MOTOR_R + 1.5 - 30.0) * u
                ry = 10.5 + (MOTOR_R + 1.5 - 10.5) * u
                th = np.linspace(0, 2 * np.pi, 24, endpoint=False)
                pts = [(float(x + rx * math.cos(t)), float(y + ry * math.sin(t)), float(z))
                       for t in th]
                faces.append(_closed_spline_face(pts))
            # motor cup: short cylinder the motor sits in. NOT unioned with the loft --
            # their coincident top/bottom faces gave OCC 12 null-triangulation faces in
            # the STL. Two clean solids in one compound tessellate without a hole.
            cup = bd.Pos(x, y, z1 + 3.0) * bd.Cylinder(radius=MOTOR_R + 1.5, height=6.0)
            pylons.append(bd.loft(faces, ruled=False))
            pylons.append(cup)
            motors.append(bd.Pos(x, y, z1 + 6.0 + MOTOR_H / 2)
                          * bd.Cylinder(radius=MOTOR_R, height=MOTOR_H))
            hub_z = z1 + 6.0 + MOTOR_H
            hub = bd.Pos(x, y, hub_z + 7.0) * bd.Cone(bottom_radius=12, top_radius=7,
                                                      height=14)
            blades = [bd.Pos(x, y, hub_z + 14.0) * bd.Rot(0, 0, a)
                      * _swept_prop_blade(P.rotor_radius_mm, 42, 18, 6) for a in (0, 180)]
            props.append(bd.Compound([hub, *blades]))
    return {"printed_nacelle_pylons": bd.Compound(pylons),
            "lift_motors": bd.Compound(motors),
            "lift_props": bd.Compound(props)}


def _legs() -> dict:
    legs, feet, sockets = [], [], []
    for x in (P.rotor_front_x_mm, P.rotor_rear_x_mm):
        for y in (-P.boom_y_mm, P.boom_y_mm):
            top = BOOM_Z - P.boom_od_mm / 2
            legs.append(_cylinder_axis(LEG_R, LEG_LEN, (x, y, top), (0, 0, -1)))
            feet.append(bd.Pos(x, y, top - LEG_LEN - FOOT_H / 2)
                        * bd.Cylinder(radius=FOOT_R, height=FOOT_H))
            sockets.append(bd.Pos(x, y, top - 9.0) * bd.Cylinder(radius=LEG_R + 3.0,
                                                                  height=18.0))
    return {"carbon_landing_legs": bd.Compound(legs),
            "printed_feet": bd.Compound(feet),
            "printed_leg_sockets": bd.Compound(sockets)}


# ====================================================================================
# tail
# ====================================================================================
def _h_stab() -> bd.Solid:
    z = BOOM_Z                                           # the stab sits ON the booms
    secs = []
    for y in (-P.tail_span_mm / 2, P.tail_span_mm / 2):
        # Same sign convention as the wing (+Y rotation = nose-up), so the decided -3 deg
        # (leading edge DOWN) is Rot(0, -3, 0). The baseline's Rot(0, -tail_incidence, 0)
        # gave +3 -- the wrong way for trim.
        #
        # PIVOT [2026-09-04, adversarial review]: the section is built at x_le = 0 and
        # TRANSLATED to the tail LE after rotating. Building it at x_le = 650 and then
        # rotating about the origin lifted the whole stab by 650*sin(3 deg) = 34 mm --
        # measured z 110.9..120.0 against a datum of 80, crossing the fins mid-height.
        # With the old sign it sat 34 mm BELOW; the sign flip mirrored the error, it
        # never fixed it. The wing never had this problem because its x_le IS 0.
        secs.append(bd.Pos(P.tail_x_le_mm, 0, z) * bd.Rot(0, +P.tail_incidence_deg, 0)
                    * _section_face("naca0010", P.tail_chord_mm, y, 0.0, mat=MAT))
    return bd.loft(secs)


def _fin_section(chord: float, z: float, x_le: float, t_scale: float = 1.0) -> bd.Face:
    """naca0012 in the X-Y plane at height z, thickness scaled (for the tip taper)."""
    co = np.array(airfoils.resolve("naca0012").coordinates, dtype=float)
    co[:, 1] *= t_scale
    co = airfoils.open_trailing_edge(co, airfoils.printable_te_over_chord(chord / 1000, MAT))
    pts = [(float(x * chord + x_le), float(zt * chord), float(z)) for x, zt in co]
    if len(pts) > 80:
        step = max(1, len(pts) // 80)
        pts = pts[::step] + ([pts[-1]] if (len(pts) - 1) % step else [])
    try:
        spline = bd.Spline(*pts)
        edges = [spline]
        if abs(pts[0][0] - pts[-1][0]) > 1e-9 or abs(pts[0][1] - pts[-1][1]) > 1e-9:
            edges.append(bd.Line(pts[-1], pts[0]))
        return bd.make_face(bd.Wire(edges))
    except Exception:
        return bd.make_face(bd.Polyline(*pts, close=True))


def _fins() -> bd.Compound:
    pieces = []
    z0, z1 = BOOM_Z, BOOM_Z + P.fin_height_mm           # fins root on the booms
    tc = 0.12
    cap = 1.5 * tc * P.fin_tip_chord_mm
    t_end = max(0.06, MIN_WALL / (tc * P.fin_tip_chord_mm))
    for y in (-P.boom_y_mm, P.boom_y_mm):
        faces = []
        for z in (z0, z1 - cap, z1 - cap * 0.5, z1 - cap * 0.15, z1):
            u = (z - z0) / (z1 - z0)
            chord = P.fin_root_chord_mm + (P.fin_tip_chord_mm - P.fin_root_chord_mm) * u
            x_le = P.tail_x_le_mm + 15.0 * u
            ts = 1.0
            if z > z1 - cap:
                v = (z - (z1 - cap)) / cap
                ts = 1.0 - (1.0 - t_end) * (1.0 - math.cos(0.5 * math.pi * v))
            faces.append(bd.Pos(0, y, 0) * _fin_section(chord, z, x_le, ts))
        pieces.append(bd.loft(faces, ruled=True))
    return bd.Compound(pieces, label="printed_twin_fins")


# ====================================================================================
# cameras
# ====================================================================================
def _cameras() -> bd.Compound:
    nose = bd.Pos(POD_NOSE_X + 14, 0, -4) * bd.Sphere(16)
    nose_lens = _cylinder_axis(11, 7, (POD_NOSE_X - 1, 0, -4), (-1, 0, 0))
    # belly dome: a low loft of ellipses, bottom at z = -70
    faces = []
    for z, rx, ry in ((-56.0, 34.0, 26.0), (-63.0, 30.0, 23.0), (-68.0, 20.0, 15.0),
                      (-70.0, 8.0, 6.0)):
        th = np.linspace(0, 2 * np.pi, 24, endpoint=False)
        faces.append(_closed_spline_face(
            [(float(-95 + rx * math.cos(t)), float(ry * math.sin(t)), float(z)) for t in th]))
    belly = bd.loft(faces, ruled=False)
    belly_lens = bd.Pos(-95, 0, -73) * bd.Cylinder(radius=14, height=6)
    return bd.Compound([nose, nose_lens, belly, belly_lens],
                       label="forward_and_downward_cameras")


# ====================================================================================
# assembly + checks + export
# ====================================================================================
def build_parts() -> dict:
    parts = {"printed_pod": _pod(), "printed_wing_shell": _wing(),
             "carbon_main_spars": _main_spars(), "carbon_twin_booms": _booms(),
             "printed_boom_saddles": _boom_saddles(),
             "printed_boom_tail_caps": _boom_tail_caps()}
    parts.update(_nacelles())
    parts.update(_pusher())
    parts["printed_h_stab"] = _h_stab()
    parts["printed_twin_fins"] = _fins()
    parts["cameras"] = _cameras()
    parts.update(_legs())
    return parts


BOUGHT = {"carbon_main_spars", "carbon_twin_booms", "lift_motors", "lift_props",
          "pusher_motor", "pusher_prop", "carbon_landing_legs", "cameras"}


def _slab_chord(w, y):
    s = w & (bd.Pos(0, y, 0) * bd.Box(4000, 0.3, 4000))
    b = s.bounding_box()
    return (b.max.X - b.min.X) if b.max.X - b.min.X > 0 else 0.0


def verify(parts: dict) -> dict:
    wing = parts["printed_wing_shell"]
    wb = wing.bounding_box()
    span = wb.max.Y - wb.min.Y
    # projected planform by chord integration over the span (both halves)
    n = 60
    area = 0.0
    for i in range(n):
        y = (i + 0.5) / n * (P.span_mm / 2)
        area += _slab_chord(wing, y) * (P.span_mm / 2 / n)
    area *= 2
    # trailing edge on the built solid -- INCLUDING inside the Hoerner cap. The review
    # of 2026-09-04 found the TE at 0.20-0.62 mm over the last 8 mm of span while the
    # three stations sampled here (100/700/850) all sat outside the cap and passed.
    te = {}
    for y in (100.0, 700.0, 850.0, 885.0, 895.0, 899.0):
        s = wing & (bd.Pos(0, y, 0) * bd.Box(4000, 0.3, 4000))
        b = s.bounding_box()
        t = s & (bd.Pos(b.max.X - 0.2, y, 0) * bd.Box(0.4, 0.3, 4000))
        tb = t.bounding_box()
        te[f"y{int(y)}"] = float(tb.max.Z - tb.min.Z)
    # INCIDENCE SIGN GUARD. The built root section must agree with `_wing_lower_z_at`
    # (which assumes nose-up) to within a print layer at the trailing edge; with the sign
    # reversed they disagree by 13 mm there, and the shoulder and saddles -- both aimed
    # by that formula -- land in the wrong place while every other check still passes.
    def _built_lower(x):
        s = wing & (bd.Pos(float(x), 0.0, 0.0) * bd.Box(0.4, 3.0, 4000.0))
        b = s.bounding_box()
        return float(b.min.Z)
    inc_disagreement = {x: _built_lower(x) - _wing_lower_z_at(float(x), 0.0)
                        for x in (60.0, 130.0, 195.0)}
    te_lower_built = _built_lower(195.0)
    le_lower_built = _built_lower(5.0)
    prop_plane = P.pusher_x_mm
    htail_clear = P.tail_x_le_mm - prop_plane
    # lift-prop clearance from the ACTUAL wing under the rear disc, not an x=60 proxy
    hub_z = BOOM_Z + NACELLE_TOP_Z_OFF + 6.0 + MOTOR_H + 14.0
    disc_col = (bd.Pos(P.rotor_rear_x_mm, P.boom_y_mm, 0.5 * hub_z)
                * bd.Cylinder(radius=P.rotor_radius_mm, height=hub_z))
    under = disc_col & wing
    ub = under.bounding_box()
    lift_clear = hub_z - float(ub.max.Z) if ub.max.X - ub.min.X > 0 else float("inf")

    # INTERFERENCE, measured with booleans on the bodies the pass touched. Every one of
    # these was true on 2026-09-04 while the parameter checks all passed.
    def _overlap(a, b):
        s = a & b
        bb = s.bounding_box()
        return (bb.max.X - bb.min.X) > 1e-6 and len(list(s.solids())) > 0

    def _tube_inside(wall):
        """Every spar tube grown by one printable wall must lie entirely inside the
        wing. Built from `_spar_specs()` -- the same numbers as the tubes themselves."""
        for r, L, o, a in _spar_specs():
            grown = _cylinder_axis(r + wall, L, o, a)
            left = grown.cut(*wing.solids())
            lb = left.bounding_box()
            if (lb.max.X - lb.min.X) > 1e-6 and len(list(left.solids())) > 0:
                return False
        return True

    interference = {
        "booms_in_wing": _overlap(parts["carbon_twin_booms"], wing),
        "pod_in_wing": _overlap(parts["printed_pod"], wing),
        "saddles_in_pylons": _overlap(parts["printed_boom_saddles"], parts["printed_nacelle_pylons"]),
        "saddles_in_spars": _overlap(parts["printed_boom_saddles"], parts["carbon_main_spars"]),
        "hstab_in_fins_offset_mm": float(0.5 * (parts["printed_h_stab"].bounding_box().min.Z
                                                + parts["printed_h_stab"].bounding_box().max.Z)
                                         - BOOM_Z),
        "spars_inside_wing_with_wall": _tube_inside(MIN_WALL),
    }
    # last-station thickness on a coordinate grid: the Hoerner clamp must hold everywhere
    tc = float(airfoils.resolve(P.airfoil).max_thickness())
    c_tip = float(_tip_chord_effective())
    sec = airfoils.hoerner_tip_section(
        airfoils.resolve(P.airfoil).coordinates, 1.0,
        min_gap_over_c=airfoils.printable_te_over_chord(c_tip / 1000.0, MAT))
    sec = np.asarray(airfoils.open_trailing_edge(
        sec, airfoils.printable_te_over_chord(c_tip / 1000.0, MAT)), dtype=float)
    i_le = int(np.argmin(sec[:, 0]))
    ux, uz = sec[:i_le + 1, 0][::-1], sec[:i_le + 1, 1][::-1]
    lx, lz = sec[i_le + 1:, 0], sec[i_le + 1:, 1]
    grid = np.linspace(0.02, 1.0, 400)
    t_last = (np.interp(grid, ux, uz) - np.interp(grid, lx, lz)) * c_tip
    assembly = bd.Compound(list(parts.values()))
    ab = assembly.bounding_box()
    checks = {
        "projected_span_mm": float(span),
        "planform_area_mm2": float(area),
        "planform_area_target_mm2": P.wing_area_mm2,
        "planform_error_pct": float(100 * (area / P.wing_area_mm2 - 1)),
        "trailing_edge_mm": te, "min_wall_mm": MIN_WALL,
        "h_tail_pusher_plane_clearance_mm": float(htail_clear),
        "lift_prop_plane_to_wing_top_mm": float(lift_clear),
        "assembly_bbox_mm": {"x": [float(ab.min.X), float(ab.max.X)],
                             "y": [float(ab.min.Y), float(ab.max.Y)],
                             "z": [float(ab.min.Z), float(ab.max.Z)]},
        "spar_pair": spar_pair_stiffness(),
        "interference": interference,
        "tip_last_station_min_thickness_mm": float(t_last.min()),
        "boom_z_mm": float(BOOM_Z), "spar_mid_z_off_mm": float(SPAR_MID_Z_OFF),
        "incidence": {"built_lower_minus_formula_mm": inc_disagreement,
                      "root_te_lower_z_mm": te_lower_built,
                      "root_le_lower_z_mm": le_lower_built,
                      "nose_up": bool(te_lower_built < le_lower_built + 8.0)},
        "wing_pass": {"loft_stations_mm": wing_stations(),
                      "print_segment_mm": PRINT_SEGMENT_MM,
                      "tip_chord_effective_mm": float(_tip_chord_effective()),
                      "te_corner_blend_half_mm": TE_BLEND_HALF_MM,
                      "hoerner_run_mm": float(CAP_THICKNESSES * 0.15 * P.tip_chord_mm),
                      "cap_sections": CAP_SECTIONS},
    }
    checks["pass"] = (abs(span - P.span_mm) < 1.0 and abs(checks["planform_error_pct"]) < 1.0
                      and htail_clear >= 120.0 and lift_clear >= 35.0
                      and all(v >= MIN_WALL - 0.1 for v in te.values())
                      and all(abs(d) < 1.5 for d in inc_disagreement.values())
                      and not interference["booms_in_wing"]
                      and not interference["pod_in_wing"]
                      and not interference["saddles_in_pylons"]
                      and not interference["saddles_in_spars"]
                      and abs(interference["hstab_in_fins_offset_mm"]) < 3.0
                      and interference["spars_inside_wing_with_wall"]
                      and float(t_last.min()) >= MIN_WALL - 0.05)
    return checks


def mass_report(parts: dict, meshes: dict) -> dict:
    printed, carbon = {}, {}
    for name, (area, vol) in meshes.items():
        if name in BOUGHT:
            continue
        printed[name] = round(_printed_mass_g(area, vol, hollow=name in HOLLOW), 1)
    # The same bodies under other print specs. The baseline's PETG / 3 walls / 6% is
    # inherited, not decided, and the class reference (Titan Cobra, same span and MTOW)
    # builds its entire airframe from 1.5 kg of single-wall LW-PLA. LW-PLA foams to
    # roughly 0.5-0.8 g/cm3 depending on settings -- 0.70 is used here and is an
    # ASSUMPTION, not a datasheet value. Thinner walls also lower skin-buckling margin
    # (measured this morning on the other airframe: 2->1 wall took it 1.08 -> 0.07), so
    # a lighter row is only viable with the load moved into the spars. That is what the
    # rows are for: to show the SIZE of the gap, not to pick a spec.
    variants = {}
    for label, walls, infill, dens in (("PETG 3w 6% (baseline spec)", 3, 0.06, 1270.0),
                                       ("PETG 2w 5%", 2, 0.05, 1270.0),
                                       ("PETG 1w 3%", 1, 0.03, 1270.0),
                                       ("PLA 1w 3%", 1, 0.03, 1240.0),
                                       ("LW-PLA 1w 3% (Cobra spec, rho 0.70 assumed)",
                                        1, 0.03, 700.0)):
        tot = sum(_printed_mass_g(a, v, hollow=n in HOLLOW, walls=walls, infill=infill,
                                  density=dens)
                  for n, (a, v) in meshes.items() if n not in BOUGHT)
        variants[label] = round(tot, 1)
    # carbon by geometry (tube walls), 1.6 g/cm3
    ro, ri = P.spar_od_mm / 2, P.spar_id_mm / 2
    spar_pair = 4 * math.pi * (ro ** 2 - ri ** 2) * P.spar_reinforced_run_mm / 1000 * CARBON_DENSITY_G_CM3
    outer = 2 * math.pi * (4 ** 2 - 3 ** 2) * _outer_spar_len_mm() / 1000 * CARBON_DENSITY_G_CM3
    boom = 2 * math.pi * (8 ** 2 - 7 ** 2) * (P.boom_x_end_mm - P.boom_x_start_mm) / 1000 * CARBON_DENSITY_G_CM3
    legs = 4 * math.pi * (LEG_R ** 2 - (LEG_R - 1) ** 2) * LEG_LEN / 1000 * CARBON_DENSITY_G_CM3
    carbon = {"main_spar_pair_10x8": round(spar_pair, 1), "outer_spars_8x6": round(outer, 1),
              "booms_16x14": round(boom, 1), "legs_10x8": round(legs, 1)}
    # BOM electrics (RECON_VTOL_BOM_DRAFT + typical masses), for the airframe budget
    electrics = {"motors_5x95": 475, "battery_4S_8Ah": 700, "escs_5x35": 175,
                 "fc_gps_rx": 90, "servos_4x20": 80, "cameras": 60, "wiring_power": 90}
    tot_print = sum(printed.values())
    tot_carbon = sum(carbon.values())
    tot_elec = sum(electrics.values())
    return {"printed_g": printed, "printed_total_g": round(tot_print, 1),
            "printed_total_by_spec_g": variants,
            "carbon_g": carbon, "carbon_total_g": round(tot_carbon, 1),
            "electrics_assumed_g": electrics, "electrics_total_g": tot_elec,
            "airframe_total_g": round(tot_print + tot_carbon, 1),
            "all_up_estimate_g": round(tot_print + tot_carbon + tot_elec, 1),
            "design_point_g": P.design_mtow_kg * 1000,
            "margin_to_design_point_g": round(P.design_mtow_kg * 1000
                                              - (tot_print + tot_carbon + tot_elec), 1),
            "rule": "shell (area x wall) + infill x remaining volume, PETG 1270 kg/m3, "
                    "3 walls x 0.4 mm, 6% infill; carbon 1.6 g/cm3 on tube wall area; "
                    "electrics are BOM-draft class masses, not weighed parts"}


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    PARTS.mkdir(parents=True, exist_ok=True)
    print("[1/4] building parts ...", flush=True)
    parts = build_parts()
    print("[2/4] geometry checks ...", flush=True)
    checks = verify(parts)
    print(json.dumps({k: v for k, v in checks.items() if k != "spar_pair"}, indent=1))
    print("      spar pair I: baseline %.0f -> oml %.0f mm4  (x%.2f)" % (
        checks["spar_pair"]["baseline_10mm"]["I_mm4"], checks["spar_pair"]["oml_15mm"]["I_mm4"],
        checks["spar_pair"]["ratio"]), flush=True)

    print("[3/4] meshes + mass ...", flush=True)
    meshes, manifest = {}, []
    for name, shape in parts.items():
        area, vol, stl = _mesh_props(shape)
        meshes[name] = (area, vol)
        (PARTS / f"{name}.stl").write_bytes(stl)
        ntri = struct.unpack_from("<I", stl, 80)[0]
        bb = shape.bounding_box()
        manifest.append({"name": name, "triangles": ntri, "volume_cm3": round(vol, 2),
                         "surface_m2": round(area, 5), "bought": name in BOUGHT,
                         "bbox_min": [round(bb.min.X, 2), round(bb.min.Y, 2), round(bb.min.Z, 2)],
                         "bbox_max": [round(bb.max.X, 2), round(bb.max.Y, 2), round(bb.max.Z, 2)]})
        print("      %-26s %7d tri  %8.1f cm3" % (name, ntri, vol), flush=True)
    mass = mass_report(parts, meshes)
    print("      printed %.0f g + carbon %.0f g = airframe %.0f g; with electrics %.0f g "
          "vs design point %.0f g  (margin %+.0f g)" % (
              mass["printed_total_g"], mass["carbon_total_g"], mass["airframe_total_g"],
              mass["all_up_estimate_g"], mass["design_point_g"],
              mass["margin_to_design_point_g"]), flush=True)
    meta = {"span_mm": P.span_mm, "total_length_mm": checks["assembly_bbox_mm"]["x"][1]
            - checks["assembly_bbox_mm"]["x"][0],
            # the BUILT tip chord, not the decided 160: the rounded TE corner returns
            # its sliver here (see _tip_chord_effective), and the viewer must say so
            "c_root_mm": P.root_chord_mm, "c_tip_mm": float(_tip_chord_effective()),
            "fus_len_mm": POD_TAIL_X - POD_NOSE_X, "fus_dia_mm": 2 * POD_HALF_W,
            "rotor_radius_mm": P.rotor_radius_mm, "rotor_lat_sep_mm": 2 * P.boom_y_mm,
            "rotor_long_sep_mm": P.rotor_rear_x_mm - P.rotor_front_x_mm,
            "tail_arm_mm": P.tail_x_le_mm + 0.25 * P.tail_chord_mm - 0.25 * P.root_chord_mm,
            "mtow_kg": P.design_mtow_kg, "aspect_ratio": P.span_mm ** 2 / P.wing_area_mm2,
            "taper": P.tip_chord_mm / P.root_chord_mm, "sweep_deg": 0.0,
            "twist_deg": P.washout_deg, "airfoil": P.airfoil,
            "cruise_LD": None, "static_margin": None,
            "printed_mass_g": mass["printed_total_g"],
            "all_up_estimate_g": mass["all_up_estimate_g"]}
    (PARTS / "manifest.json").write_text(json.dumps({"parts": manifest, "meta": meta}, indent=1),
                                        encoding="utf-8")

    print("[4/4] STEP ...", flush=True)
    assembly = bd.Compound(list(parts.values()), label="recon_quadplane_oml")
    step = OUT / "recon_quadplane_oml.step"
    bd.export_step(assembly, str(step))
    record = {"decisions_from": "tools/generate_recon_vtol.py Baseline (unchanged)",
              "baseline": asdict(P), "material": asdict(MAT),
              "oml_parameters": {"pod_tail_x_mm": POD_TAIL_X, "pod_half_w_mm": POD_HALF_W,
                                 "pod_r_down_mm": POD_R_DOWN, "nose_len_mm": POD_NOSE_LEN,
                                 "tail_len_mm": POD_TAIL_LEN,
                                 "motor_housing_r_mm": MOTOR_HOUSING_R,
                                 "spar_separation_mm": SPAR_SEP_MM,
                                 "shoulder_x_mm": [SHOULDER_X0, SHOULDER_X1]},
              "geometry_checks": checks, "mass": mass,
              "status": "Refined OML on the approved decisions. Geometry and mass screen "
                        "only -- propulsion bench data, structural FEM, stability and a "
                        "flight-test programme remain open."}
    (OUT / "recon_quadplane_oml.json").write_text(json.dumps(record, indent=2),
                                                  encoding="utf-8")
    print("wrote", step, "(%.1f MB)" % (step.stat().st_size / 1e6))
    print("OML DONE" if checks["pass"] else "OML DONE -- CHECKS FAILED")


if __name__ == "__main__":
    main()
