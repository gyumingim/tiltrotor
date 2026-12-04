"""Generate a review-quality wing-only STEP for the reconnaissance quadplane.

This is intentionally a standalone study.  It lets the team approve the visual and
manufacturing layout of the selected Nimbus-style wing before replacing the wing in
the full-aircraft assembly.
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import build123d as bd

from tiltrotor.config import MaterialSpec
from tiltrotor.solid import _section_face


OUT = ROOT / "outputs" / "recon_vtol_baseline"
MAT = MaterialSpec(use_printed=True, name="PETG", density_kg_m3=1270.0,
                   n_walls=3, line_width_mm=0.4, infill_fraction=0.06,
                   yield_strength_MPa=28.0, youngs_modulus_GPa=2.1)

# Wing study v3: a genuinely near-rectangular planform.  The root and tip chords
# differ by only 8.8%, and taper occurs only across the final 20% of semi-span.
# Root chord is adjusted slightly so the existing 0.352 m^2 sizing reference holds.
SPAN = 1800.0
ROOT_CHORD = 197.2839506173
TIP_CHORD = 180.0
STRAIGHT_PANEL = 720.0
WING_Z = 80.0
DIHEDRAL_DEG = 2.0
INCIDENCE_DEG = 2.0
WASHOUT_DEG = -2.0
AIRFOIL = "naca4415"


def cylinder_axis(radius: float, length: float, origin, axis) -> bd.Solid:
    return bd.Solid.make_cylinder(radius, length, bd.Plane(origin=origin, z_dir=axis))


def local_chord(semi_y: float) -> float:
    if semi_y <= STRAIGHT_PANEL:
        return ROOT_CHORD
    fraction = (semi_y - STRAIGHT_PANEL) / (SPAN / 2 - STRAIGHT_PANEL)
    return ROOT_CHORD + fraction * (TIP_CHORD - ROOT_CHORD)


def wing_half(sign: int) -> bd.Solid:
    """Three-station, incidence-and-washout-carrying half wing."""
    stations = (
        (0.0, ROOT_CHORD, INCIDENCE_DEG),
        (STRAIGHT_PANEL, ROOT_CHORD, INCIDENCE_DEG),
        (SPAN / 2, TIP_CHORD, INCIDENCE_DEG + WASHOUT_DEG),
    )
    faces = []
    for semi_y, chord, twist in stations:
        z = WING_Z + semi_y * math.tan(math.radians(DIHEDRAL_DEG))
        profile = _section_face(AIRFOIL, chord, sign * semi_y, 0.0, mat=MAT)
        faces.append(bd.Pos(0, 0, z) * bd.Rot(0, -twist, 0) * profile)
    # Do not spline-interpolate through the span stations: that turns mathematically
    # straight planform edges into a visibly bowed outline in a top-view CAD viewer.
    # Ruled loft gives the requested straight inner panel and straight final taper.
    return bd.loft(faces, ruled=True)


def control_volume(sign: int) -> bd.Solid:
    """Tapered outboard aileron volume, from 73% chord to the trailing edge."""
    y0, y1 = 470.0, 865.0
    c0, c1 = local_chord(y0), local_chord(y1)
    # A slightly oversized, through-thickness prism guarantees a clean boolean cut
    # through a twisted wing; the aileron itself is recovered by intersection.
    pts = [
        (0.73 * c0, sign * y0, -40.0),
        (c0 + 18.0, sign * y0, -40.0),
        (c1 + 18.0, sign * y1, -40.0),
        (0.73 * c1, sign * y1, -40.0),
    ]
    # ``Polyline`` is a compound outside a build context; make the closed Wire
    # explicitly so extrusion is a single watertight prism on every build123d version.
    face = bd.Face(bd.Wire.make_polygon(pts, close=True))
    return bd.Solid.extrude(face, (0, 0, 250.0))


def split_half(sign: int) -> tuple[bd.Solid, bd.Solid]:
    raw = wing_half(sign)
    cutter = control_volume(sign)
    # The small aft/down displacement is a display-safe hinge gap.  It also prevents
    # coincident STEP faces, which otherwise hide the intended control-surface seam.
    aileron = bd.Pos(1.4, 0, -0.7) * (raw & cutter)
    fixed = raw - cutter
    return fixed, aileron


def spar_system() -> bd.Compound:
    """Visible structural reference: two inboard tubes, one tapered-panel continuation."""
    pieces = []
    slope = math.tan(math.radians(DIHEDRAL_DEG))
    for sign in (-1, 1):
        axis = (0, sign, slope)
        for z_offset in (-5.0, 5.0):
            pieces.append(cylinder_axis(5.0, 700.0, (60.0, 0.0, WING_Z + 6 + z_offset), axis))
        pieces.append(cylinder_axis(4.0, 208.0,
                                    (60.0, sign * 692.0, WING_Z + 6 + 700.0 * slope), axis))
    return bd.Compound(pieces, label="carbon_spar_reference")


def aileron_hinges() -> bd.Compound:
    pieces = []
    for sign in (-1, 1):
        # Hinge pins are short, deliberately separate visual references.  Final hinge
        # design still depends on print orientation and chosen servo/linkage.
        for semi_y in (520.0, 650.0, 780.0):
            chord = local_chord(semi_y)
            z = WING_Z + semi_y * math.tan(math.radians(DIHEDRAL_DEG))
            pieces.append(cylinder_axis(2.3, 42.0, (0.73 * chord, sign * (semi_y - 21), z),
                                        (0, sign, 0)))
    return bd.Compound(pieces, label="aileron_hinge_reference")


def root_joiner_reference() -> bd.Compound:
    # This is a review cue for the removable two-panel assembly, not an exposed flight
    # part: the actual paired spar sockets must be designed with test-coupon results.
    pieces = [
        cylinder_axis(7.0, 150.0, (60.0, -75.0, WING_Z + 1.0), (0, 1, 0)),
        cylinder_axis(7.0, 150.0, (60.0, -75.0, WING_Z + 11.0), (0, 1, 0)),
    ]
    return bd.Compound(pieces, label="root_joiner_reference")


def build() -> bd.Compound:
    left_fixed, left_aileron = split_half(-1)
    right_fixed, right_aileron = split_half(1)
    return bd.Compound([
        left_fixed, right_fixed,
        bd.Compound([left_aileron, right_aileron], label="separate_ailerons"),
        spar_system(), aileron_hinges(), root_joiner_reference(),
    ], label="recon_nimbus_style_wing_study")


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    assembly = build()
    bb = assembly.bounding_box()
    span = bb.size.Y
    if abs(span - SPAN) > 1.0:
        raise RuntimeError(f"unexpected wing span: {span:.3f} mm")
    step = OUT / "recon_wing_study_v4_straight_edges.step"
    bd.export_step(assembly, str(step))
    record = {
        "status": "Wing-only review model; not a manufacturing or flight-release drawing.",
        "airfoil": AIRFOIL,
        "span_mm": SPAN,
        "area_mm2": 352000.0,
        "planform": "720 mm straight inner panel; final 180 mm tapered 197.3 to 180 mm",
        "controls": "separate outboard ailerons from 470 to 865 mm semi-span",
        "geometry": {"bbox_mm": [bb.size.X, bb.size.Y, bb.size.Z]},
    }
    (OUT / "recon_wing_study_v4_straight_edges.json").write_text(
        json.dumps(record, indent=2), encoding="utf-8")
    print(step)
    print(json.dumps(record, indent=2))


if __name__ == "__main__":
    main()
