"""Generate the independent baseline CAD assembly for the 2026 reconnaissance VTOL.

This deliberately does not reuse the legacy optimized airframe: that configuration
assumes a centreline tail and historical 6--7 kg requirements.  The generated STEP is
an editable *baseline assembly*, not a flight-certified manufacturing drawing.

Coordinate system (mm): +X aft, +Y right, +Z up.  Wing-root leading edge is X=0.
"""
from __future__ import annotations

import json
import math
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

import build123d as bd

from tiltrotor.config import MaterialSpec
from tiltrotor.solid import _ellipse_face, _section_face, _vertical_section


@dataclass(frozen=True)
class Baseline:
    """User-approved constraints plus the research-backed initial geometry, in mm."""

    span_mm: float = 1800.0
    # 2 * (700*200 + 200*(200+160)/2) = 352,000 mm² exactly. The 0.35 m²
    # requirement is a rounded sizing reference; do not report a different CAD area.
    wing_area_mm2: float = 352_000.0
    root_chord_mm: float = 200.0
    tip_chord_mm: float = 160.0
    straight_panel_mm: float = 700.0
    wing_z_mm: float = 80.0
    dihedral_deg: float = 2.0
    wing_incidence_deg: float = 2.0
    washout_deg: float = -2.0
    tail_incidence_deg: float = -3.0
    airfoil: str = "naca4415"
    rotor_radius_mm: float = 139.7       # selected 11-inch lift propeller
    rotor_front_x_mm: float = -170.0
    rotor_rear_x_mm: float = 250.0
    boom_y_mm: float = 390.0
    boom_x_start_mm: float = -185.0
    boom_x_end_mm: float = 745.0
    boom_od_mm: float = 16.0
    spar_od_mm: float = 10.0
    spar_id_mm: float = 8.0
    spar_pair_separation_mm: float = 10.0
    spar_reinforced_run_mm: float = 700.0
    outer_spar_od_mm: float = 8.0
    spar_x_mm: float = 60.0              # 30% root chord
    tail_x_le_mm: float = 650.0
    tail_chord_mm: float = 85.0
    tail_span_mm: float = 780.0
    fin_root_chord_mm: float = 100.0
    fin_tip_chord_mm: float = 70.0
    fin_height_mm: float = 180.0
    pusher_x_mm: float = 485.0
    pusher_radius_mm: float = 127.0      # 10-inch pusher clearance envelope
    pod_nose_x_mm: float = -330.0
    pod_tail_x_mm: float = 420.0
    design_mtow_kg: float = 3.5
    cruise_speed_ms: float = 16.0
    endurance_min: float = 20.0
    design_wind_ms: float = 6.0
    gust_ms: float = 8.0


P = Baseline()
OUT = ROOT / "outputs" / "recon_vtol_baseline"
MAT = MaterialSpec(use_printed=True, name="PETG", density_kg_m3=1270.0,
                   n_walls=3, line_width_mm=0.4, infill_fraction=0.06,
                   yield_strength_MPa=28.0, youngs_modulus_GPa=2.1)


def _cylinder_axis(radius: float, length: float, origin, axis) -> bd.Solid:
    """Build a cylinder with its length along ``axis`` rather than global Z."""
    return bd.Solid.make_cylinder(radius, length, bd.Plane(origin=origin, z_dir=axis))


def _wing_half(sign: int) -> bd.Solid:
    """One Nimbus-style panel: straight inboard chord and taper only near the tip."""
    faces = []
    for semi_y, chord, twist in ((0.0, P.root_chord_mm, P.wing_incidence_deg),
                                 (P.straight_panel_mm, P.root_chord_mm, P.wing_incidence_deg),
                                 (P.span_mm / 2, P.tip_chord_mm,
                                  P.wing_incidence_deg + P.washout_deg)):
        y = sign * semi_y
        # Geometric dihedral is represented at every section; the small chord-plane
        # rotation error (<0.04 mm over chord at 2 deg) is below print resolution.
        z = P.wing_z_mm + semi_y * math.tan(math.radians(P.dihedral_deg))
        sec = _section_face(P.airfoil, chord, y, 0.0, mat=MAT)
        # Rotate around the local leading edge: the CAD must carry the same
        # incidence and washout as the AeroBuildup model, not just list them.
        # [2026-09-04 SIGN FIX] In this frame (+X aft, +Z up) a positive rotation about
        # +Y drops the trailing edge = nose-UP, so +incidence is Rot(0, +twist, 0). With
        # the minus sign the built root section measured 2 deg NOSE-DOWN, and the -2 deg
        # washout became +2 deg wash-in -- while RECON_VTOL_BASELINE.md's AeroBuildup
        # numbers assume +2/-2. The comment above states the intent; the code now does it.
        faces.append(bd.Pos(0, 0, z) * bd.Rot(0, +twist, 0) * sec)
    return bd.loft(faces, ruled=False)


def _wing() -> bd.Compound:
    return bd.Compound([_wing_half(-1), _wing_half(1)], label="printed_wing_shell")


def _main_spars() -> bd.Compound:
    """Paired carbon tubes at the high-moment root plus an 8 mm tip continuation.

    A single 12 mm tube failed the preliminary 5.25 g root-bending screen. Two
    10x8 mm tubes, vertically separated 10 mm over the straight inner panel,
    create the needed bending couple; a printed socket continues the load into
    one lighter 8 mm tube through the tapered outer panel.
    """
    pieces = []
    for sign in (-1, 1):
        axis = (0.0, sign, math.tan(math.radians(P.dihedral_deg)))
        for z_off in (-P.spar_pair_separation_mm / 2, P.spar_pair_separation_mm / 2):
            pieces.append(_cylinder_axis(P.spar_od_mm / 2, P.spar_reinforced_run_mm,
                                         (P.spar_x_mm, 0.0, P.wing_z_mm + 6 + z_off), axis))
        y0 = sign * (P.spar_reinforced_run_mm - 8)
        z0 = P.wing_z_mm + 6 + P.spar_reinforced_run_mm * math.tan(math.radians(P.dihedral_deg))
        pieces.append(_cylinder_axis(P.outer_spar_od_mm / 2,
                                     P.span_mm / 2 - P.spar_reinforced_run_mm + 8,
                                     (P.spar_x_mm, y0, z0), axis))
    return bd.Compound(pieces, label="carbon_main_spars")


def _pod() -> bd.Solid:
    """Lofted printed equipment pod: room for battery, FC, GPS and two cameras."""
    stations = [
        (P.pod_nose_x_mm, 2.0, 2.0),
        (-285.0, 28.0, 25.0),
        (-180.0, 58.0, 52.0),
        (40.0, 68.0, 62.0),
        (230.0, 60.0, 55.0),
        (350.0, 35.0, 34.0),
        (P.pod_tail_x_mm, 10.0, 10.0),
    ]
    return bd.loft([_ellipse_face(x, ry, rz) for x, ry, rz in stations])


def _wing_root_fairing() -> bd.Solid:
    """Low, smooth fuselage-to-wing fairing rather than a visually detached wing.

    It deliberately intersects both the pod and the wing shell.  This is a printed
    fairing/cover concept, not a claim that the wing is bonded to the fuselage; the
    carbon spar carry-through remains the primary structural connection.
    """
    stations = [
        (-210.0, 24.0, 8.0, 52.0),
        (-130.0, 52.0, 15.0, 64.0),
        (25.0, 82.0, 18.0, 68.0),
        (175.0, 68.0, 15.0, 66.0),
        (275.0, 30.0, 8.0, 57.0),
    ]
    faces = [bd.Pos(0, 0, z) * _ellipse_face(x, half_width, half_height)
             for x, half_width, half_height, z in stations]
    return bd.loft(faces)


def _booms() -> bd.Compound:
    pieces = []
    for y in (-P.boom_y_mm, P.boom_y_mm):
        pieces.append(_cylinder_axis(P.boom_od_mm / 2, P.boom_x_end_mm - P.boom_x_start_mm,
                                     (P.boom_x_start_mm, y, P.wing_z_mm), (1, 0, 0)))
    return bd.Compound(pieces, label="carbon_twin_booms")


def _swept_prop_blade(radius: float, root_width: float, tip_width: float,
                       thickness: float) -> bd.Solid:
    """A readable tapered, swept blade in a horizontal rotor plane.

    The profiles are deliberately faceted at this small scale: smooth ultra-thin
    splines create unstable OCC triangulation while contributing no useful detail in
    a normal STEP viewer.
    """
    root = _ellipse_face(10.0, root_width / 2, thickness / 2, smooth=False)
    mid = bd.Pos(0, 6.0, 0) * _ellipse_face(
        radius * 0.56, (root_width * 0.78) / 2, (thickness * 0.78) / 2, smooth=False)
    tip = bd.Pos(0, 15.0, 0) * _ellipse_face(
        radius - 7.0, tip_width / 2, (thickness * 0.48) / 2, smooth=False)
    return bd.loft([root, mid, tip])


def _lift_groups() -> bd.Compound:
    """Faired lift nacelles with tapered two-blade 11-inch propellers."""
    pieces = []
    for x in (P.rotor_front_x_mm, P.rotor_rear_x_mm):
        for y in (-P.boom_y_mm, P.boom_y_mm):
            # Broad base, tapered pylon and motor can make the mount read as an
            # aircraft nacelle, while the boom remains visibly continuous beneath it.
            saddle = bd.Pos(x, y, P.wing_z_mm + 3) * bd.Cylinder(radius=26, height=8)
            pylon = bd.Pos(x, y, P.wing_z_mm + 11) * bd.Cone(
                bottom_radius=24, top_radius=18, height=24)
            motor = bd.Pos(x, y, P.wing_z_mm + 35) * bd.Cylinder(radius=18, height=36)
            hub_z = P.wing_z_mm + 71
            hub = bd.Pos(x, y, hub_z) * bd.Cone(bottom_radius=13, top_radius=8, height=14)
            pieces.extend((saddle, pylon, motor, hub))
            for angle in (0, 180):
                blade = _swept_prop_blade(P.rotor_radius_mm, 42, 18, 6)
                pieces.append(bd.Pos(x, y, hub_z + 7)
                              * bd.Rot(0, 0, angle) * blade)
    return bd.Compound(pieces, label="four_lift_motor_groups")


def _h_tail() -> bd.Compound:
    """Conventional H-tail: horizontal stabilizer plus two outward vertical fins."""
    z = P.wing_z_mm + (P.boom_y_mm * 0.0)  # same datum as the boom centreline
    # [2026-09-04] sign (see _wing_half) AND pivot: the section is built at x_le = 0,
    # rotated about its own leading edge, then translated to the tail LE. Rotating a
    # section built at x = 650 about the origin lifted the stab 34 mm off the datum.
    hstab = bd.loft([
        bd.Pos(P.tail_x_le_mm, 0, z) * bd.Rot(0, +P.tail_incidence_deg, 0)
        * _section_face("naca0010", P.tail_chord_mm, -P.tail_span_mm / 2, 0.0, mat=MAT),
        bd.Pos(P.tail_x_le_mm, 0, z) * bd.Rot(0, +P.tail_incidence_deg, 0)
        * _section_face("naca0010", P.tail_chord_mm, P.tail_span_mm / 2, 0.0, mat=MAT),
    ])
    fins = []
    for y in (-P.boom_y_mm, P.boom_y_mm):
        root = _vertical_section(P.fin_root_chord_mm, z, P.tail_x_le_mm)
        tip = _vertical_section(P.fin_tip_chord_mm, z + P.fin_height_mm,
                                P.tail_x_le_mm + 15.0)
        fins.append(bd.Pos(0, y, 0) * bd.loft([root, tip]))
    return bd.Compound([hstab, *fins], label="printed_H_tail")


def _pusher() -> bd.Compound:
    """Dedicated rear pusher with a tapered two-blade propeller."""
    x = P.pusher_x_mm
    z = P.wing_z_mm
    motor = _cylinder_axis(20, 45, (x - 35, 0, z), (1, 0, 0))
    spinner = (bd.Pos(x + 10, 0, z) * bd.Rot(0, 90, 0)
               * bd.Cone(bottom_radius=14, top_radius=3, height=28))
    blades = []
    for angle in (0, 180):
        blades.append(bd.Pos(x + 11, 0, z) * bd.Rot(0, 90, 0)
                      * bd.Rot(0, 0, angle)
                      * _swept_prop_blade(P.pusher_radius_mm, 34, 15, 5))
    return bd.Compound([motor, spinner, *blades], label="rear_pusher_group")


def _cameras() -> bd.Compound:
    # Lens geometry is intentionally opaque in STEP.  The mounting blisters show
    # actual placement without pretending a transparent optical assembly is printable.
    forward_mount = bd.Pos(P.pod_nose_x_mm + 16, 0, -3) * bd.Sphere(18)
    forward_lens = _cylinder_axis(12, 8, (P.pod_nose_x_mm - 2, 0, -3), (-1, 0, 0))
    down_mount = bd.Pos(-95, 0, -56) * bd.Sphere(21)
    downward_lens = bd.Pos(-95, 0, -76) * bd.Cylinder(radius=15, height=8)
    return bd.Compound([forward_mount, forward_lens, down_mount, downward_lens],
                       label="forward_and_downward_cameras")


def _landing_skids() -> bd.Compound:
    """Four carbon legs make pusher and belly-camera ground clearance explicit."""
    pieces = []
    for x in (P.rotor_front_x_mm, P.rotor_rear_x_mm):
        for y in (-P.boom_y_mm, P.boom_y_mm):
            pieces.append(_cylinder_axis(5, 175, (x, y, P.wing_z_mm - 8), (0, 0, -1)))
            pieces.append(bd.Pos(x, y, -102) * bd.Cylinder(radius=16, height=8))
    return bd.Compound(pieces, label="carbon_landing_legs_and_printed_feet")


def build() -> bd.Compound:
    return bd.Compound([
        _wing(), _main_spars(), _pod(), _wing_root_fairing(), _booms(), _lift_groups(), _h_tail(),
        _pusher(), _cameras(), _landing_skids(),
    ], label="recon_quadplane_baseline")


def _bbox(shape) -> dict[str, float]:
    bb = shape.bounding_box()
    return {"xmin_mm": float(bb.min.X), "xmax_mm": float(bb.max.X),
            "ymin_mm": float(bb.min.Y), "ymax_mm": float(bb.max.Y),
            "zmin_mm": float(bb.min.Z), "zmax_mm": float(bb.max.Z)}


def verify(assembly: bd.Compound) -> dict:
    wing = _wing()
    wing_box = _bbox(wing)
    htail_clearance_x = P.tail_x_le_mm - (P.pusher_x_mm + 25.0)
    lift_clearance_z = (P.wing_z_mm + 53.0) - (P.wing_z_mm + P.root_chord_mm * 0.15 / 2)
    checks = {
        "projected_span_mm": wing_box["ymax_mm"] - wing_box["ymin_mm"],
        "wing_area_target_mm2": P.wing_area_mm2,
        "h_tail_pusher_plane_clearance_mm": htail_clearance_x,
        "lift_prop_hub_to_wing_top_clearance_mm": lift_clearance_z,
        "assembly_bbox": _bbox(assembly),
        "pass": (abs((wing_box["ymax_mm"] - wing_box["ymin_mm"]) - P.span_mm) < 1.0
                 and htail_clearance_x >= 120.0 and lift_clearance_z >= 35.0),
    }
    if not checks["pass"]:
        raise RuntimeError(f"baseline geometry checks failed: {checks}")
    return checks


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    assembly = build()
    checks = verify(assembly)
    # Preserve the first geometry-only export so reviewers can compare the refinement.
    step = OUT / "recon_quadplane_refined.step"
    bd.export_step(assembly, str(step))
    record = {
        "baseline": asdict(P),
        "material": asdict(MAT),
        "geometry_checks": checks,
        "status": "Preliminary CAD baseline only; verify mass, propulsion, structural loads, "
                  "and aerodynamic stability before manufacture or flight.",
    }
    (OUT / "recon_quadplane_refined.json").write_text(
        json.dumps(record, indent=2), encoding="utf-8")
    print(step)
    print(json.dumps(checks, indent=2))


if __name__ == "__main__":
    main()
