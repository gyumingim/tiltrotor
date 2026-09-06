"""Print-ready part set for the recon quadplane (decided layout, 650 mm pod, shoulder wing).

Every printed part is a separate solid, sized for a 256 x 256 x 256 mm bed, exported as an STL
already standing in its print orientation (Z up, bottom on z = 0), plus one STEP of the whole
aircraft in the design frame and a manifest with sizes, counts and print notes.

Frame (design): X aft from the pod nose, Y span (+right), Z up.  All mm.
Versioning: outputs/print/vNNN/ -- a new folder every run, never overwritten (roll back = older folder).

Parts
  pod_1_nose_a  0-160    pod_2_nose_b 160-320    pod_3_mid 320-550 (wing root box joined)    pod_4_tail 550-650
      shell 1.2 mm, joint lips 8 mm, M5015 recess with mount plate + cooling slots
  wing_{L,R}_1..4   225 mm each from |y| = 50 ; wing_{L,R}_tip 50 mm ; segment 2 carries the boom boss
  hstab_1..4        212.5 mm each, 5.3 mm joiner-rod bore at 30 % chord
  fin_{L,R}         one piece, boom clamp boss at the root (print flat, 45 deg on the bed)
  motor_mount x4    boom clamp + 19x16 M3 plate
  boom_cap x2, spinner
Carbon (not printed, listed): spars 14x12 & 12x10 x 2000, booms 16x14 x 996.5, stab rod 5 mm x 850.
"""
from __future__ import annotations

import json, math, sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(ROOT / "tools"))

import build123d as bd  # noqa: E402
import aerosandbox as asb  # noqa: E402

from tiltrotor.airfoils import open_trailing_edge  # noqa: E402
import build_pod_firstcut as fc  # noqa: E402

# ---------------- decided numbers ----------------
POD_L, POD_D, NOSE_L, TAIL0 = 650.0, 100.6, 120.0, 400.0
WALL, CLEAR = 1.2, 0.3
MOTOR_OD, MOTOR_L, RING_OD = 58.5, 36.0, 58.5 + 2 * 1.2
X_W, Z_W, INC = 335.0, 31.25, -3.0          # wing LE, chord datum (shoulder), nose-up 3 deg = Rot(0,-3,0)
CHORD, SPAN = 200.0, 2000.0
SPARS = [(35.0, 6.55, 14.0), (100.0, 7.59, 12.0)]   # (x from LE, z above chord line, OD) in the unrotated wing frame
BOOM_Y, BOOM_OD, BOOM_Z = 420.0, 16.0, 15.3
BOOM_X0, BOOM_X1 = 65.0, 1061.5
XR_F, XR_R = 97.0, 685.0
STAB_LE, C_H, STAB_Z, STAB_SPAN = 968.5, 90.0, 275.3, 850.0
FIN_LE, FIN_R, FIN_T, FIN_H = 948.5, 110.0, 90.0, 260.0
POD_CUTS = [160.0, 320.0, 550.0]
WING_CUTS = [50.0, 275.0, 500.0, 725.0, 950.0, 1000.0]
BED = 256.0


def out_dir() -> Path:
    base = ROOT / "outputs" / "print"; base.mkdir(parents=True, exist_ok=True)
    n = 1 + max([int(p.name[1:]) for p in base.glob("v[0-9][0-9][0-9]") if p.is_dir()] or [0])
    d = base / f"v{n:03d}"; d.mkdir(); (d / "stl").mkdir(); return d


def section(name, chord, x_le=0.0, z=0.0, rot_y=0.0, te_open_mm=0.8, plane="xz", y=0.0):
    co = np.array(asb.Airfoil(name).coordinates)
    if te_open_mm > 0: co = open_trailing_edge(co, te_open_mm / chord)
    co = co * chord
    a = math.radians(rot_y); R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    co = co @ R.T
    if plane == "xz":
        pts = [(float(x) + x_le, y, float(zz) + z) for x, zz in co]
    else:  # "xy": chord along x, thickness along y (fins), at height z
        pts = [(float(x) + x_le, float(zz) + y, z) for x, zz in co]
    if np.allclose(pts[0], pts[-1]):
        return bd.make_face(bd.Wire([bd.Spline(*pts[:-1], periodic=True)]))
    return bd.make_face(bd.Wire([bd.Spline(*pts), bd.Line(pts[-1], pts[0])]))


def slab(x0, x1, y0=-5000, y1=5000, z0=-5000, z1=5000):
    return bd.Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * bd.Box(x1 - x0, y1 - y0, z1 - z0)


def cyl_x(x0, x1, y, z, r):
    return bd.Pos((x0 + x1) / 2, y, z) * bd.Rot(0, 90, 0) * bd.Cylinder(r, x1 - x0)


def cyl_y(y0, y1, x, z, r):
    return bd.Pos(x, (y0 + y1) / 2, z) * bd.Rot(90, 0, 0) * bd.Cylinder(r, y1 - y0)


def bbox(s):
    b = s.bounding_box(); return [round(b.max.X - b.min.X, 1), round(b.max.Y - b.min.Y, 1), round(b.max.Z - b.min.Z, 1)]


def export_print(shape, path, up_axis):
    """Rotate so `up_axis` ('x'|'y'|'z') becomes +Z, put the part on z=0 centred on x,y; export STL."""
    if up_axis == "y": shape = bd.Rot(-90, 0, 0) * shape
    elif up_axis == "x": shape = bd.Rot(0, 90, 0) * shape
    b = shape.bounding_box()
    shape = bd.Pos(-(b.min.X + b.max.X) / 2, -(b.min.Y + b.max.Y) / 2, -b.min.Z) * shape
    bd.export_stl(shape, str(path), tolerance=0.03, angular_tolerance=0.08)
    return bbox(shape)


def main() -> None:
    D = out_dir(); parts = {}; notes = {}

    # ================= POD (designed profile, hollow) =================
    fc.SUPER_N = 2.0; fc.POD_W = fc.POD_H = POD_D; fc.POD_L = POD_L; fc.NOSE_L = NOSE_L; fc.TAIL_START = TAIL0; fc.MOTOR_RING_D = RING_OD
    outer = bd.loft([bd.Vertex(0, 0, 0)] + [fc.section(x) for x in fc.stations()], ruled=False)
    inner_faces = []
    for x in [3.0] + [s for s in fc.stations() if 3.0 < s < POD_L - WALL] + [POD_L - WALL]:
        a, b_ = fc.half_size(x); a, b_ = max(0.4, a - WALL), max(0.4, b_ - WALL)
        pts = [(x, a * math.cos(t), b_ * math.sin(t)) for t in np.linspace(0, 2 * math.pi, 72, endpoint=False)]
        inner_faces.append(bd.make_face(bd.Wire([bd.Spline(*pts, periodic=True)])))
    shell = outer - bd.loft(inner_faces, ruled=False)
    # motor recess + mount plate (3 mm, 4 x M3 on a 25 mm circle + 10 mm centre) + 4 cooling slots
    shell = shell - cyl_x(POD_L - MOTOR_L, POD_L + 1, 0, 0, MOTOR_OD / 2 + 0.3)
    plate = cyl_x(POD_L - MOTOR_L - 3.0, POD_L - MOTOR_L, 0, 0, MOTOR_OD / 2 + WALL)
    plate = plate - cyl_x(POD_L - MOTOR_L - 4, POD_L - MOTOR_L + 1, 0, 0, 5.0)
    for k in range(4):
        ang = math.radians(45 + 90 * k)
        plate = plate - cyl_x(POD_L - MOTOR_L - 4, POD_L - MOTOR_L + 1, 12.5 * math.cos(ang), 12.5 * math.sin(ang), 1.6)
    shell = shell + plate
    for k in range(4):
        ang = 45 + 90 * k
        shell = shell - (bd.Pos(POD_L - MOTOR_L / 2, 0, 0) * bd.Rot(ang, 0, 0) * bd.Pos(0, 0, RING_OD / 2) * bd.Box(20, 6, 6))
    # wing root box: the wing solid inside |y| <= 50, joined to the shell
    wing_full = bd.extrude(section("sd7062", CHORD, X_W, Z_W, INC), amount=SPAN / 2, dir=(0, 1, 0), both=True)
    a = math.radians(INC); R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    spar_xz = [(float((R @ np.array([sx, sz]))[0] + X_W), float((R @ np.array([sx, sz]))[1] + Z_W), od) for sx, sz, od in SPARS]
    for sx, sz, od in spar_xz:
        wing_full = wing_full - cyl_y(-SPAN / 2 - 5, SPAN / 2 + 5, sx, sz, (od + CLEAR) / 2)
    root_box = wing_full & slab(0, POD_L, -POD_D / 2 + 0.5, POD_D / 2 - 0.5)
    shell = shell + root_box
    # split with joint lips
    cuts = [0.0] + POD_CUTS + [POD_L]
    for i in range(len(cuts) - 1):
        seg = shell & slab(cuts[i], cuts[i + 1])
        if i < len(cuts) - 2:                                   # lip on the aft face, fits inside the next segment
            r_in = fc.half_size(cuts[i + 1] + 8.0)[0] - WALL
            lip = cyl_x(cuts[i + 1] - 0.01, cuts[i + 1] + 8.0, 0, 0, r_in - 0.2) - cyl_x(cuts[i + 1] - 1, cuts[i + 1] + 9, 0, 0, r_in - 1.2)
            seg = seg + lip
        name = ["pod_1_nose_a", "pod_2_nose_b", "pod_3_mid", "pod_4_tail"][i]
        parts[name] = seg; notes[name] = "print standing on the aft cut face; 3 walls (1.2 mm); infill n/a (shell); lip 8 mm slides into next segment"

    # ================= WING segments =================
    for side, sgn in (("R", 1), ("L", -1)):
        for j in range(len(WING_CUTS) - 1):
            y0, y1 = WING_CUTS[j], WING_CUTS[j + 1]
            ylo, yhi = (y0, y1) if sgn > 0 else (-y1, -y0)
            seg = wing_full & slab(-1e4, 1e4, ylo, yhi)
            if j == 1:  # boom boss: cylinder along x under the wing, bore for the 16 mm boom
                boss = cyl_x(320.0, 540.0, sgn * BOOM_Y, BOOM_Z, 13.0)
                seg = (seg + boss) - cyl_x(300.0, 560.0, sgn * BOOM_Y, BOOM_Z, (BOOM_OD + CLEAR) / 2)
            name = f"wing_{side}_{j + 1}" if j < 4 else f"wing_{side}_tip"
            parts[name] = seg
            notes[name] = "print standing (span vertical) on the root cut face; 2 walls (0.8 mm), 5 % gyroid, 0 top/bottom layers; spars slide through" + (" ; boom boss underneath" if j == 1 else "")

    # ================= H-STAB segments =================
    stab = bd.extrude(section("naca0010", C_H, STAB_LE, STAB_Z, +2.0), amount=STAB_SPAN / 2, dir=(0, 1, 0), both=True)
    a2 = math.radians(2.0); rod_x = STAB_LE + 0.3 * C_H * math.cos(a2); rod_z = STAB_Z + 0.3 * C_H * math.sin(a2)
    stab = stab - cyl_y(-STAB_SPAN / 2 - 5, STAB_SPAN / 2 + 5, rod_x, rod_z, 5.3 / 2)
    sc = [-425.0, -212.5, 0.0, 212.5, 425.0]
    for j in range(4):
        parts[f"hstab_{j + 1}"] = stab & slab(-1e4, 1e4, sc[j], sc[j + 1])
        notes[f"hstab_{j + 1}"] = "print standing (span vertical); 2 walls, 5 % gyroid; 5 mm carbon rod through the 5.3 mm bore joins the 4 pieces"

    # ================= FINS (boom clamp boss at the root; split at half height, 5 mm rod joiner) =================
    for side, sgn in (("R", 1), ("L", -1)):
        root = section("naca0010", FIN_R, x_le=FIN_LE, plane="xy", y=sgn * BOOM_Y, z=BOOM_Z)
        tip = section("naca0010", FIN_T, x_le=FIN_LE + (FIN_R - FIN_T), plane="xy", y=sgn * BOOM_Y, z=BOOM_Z + FIN_H)
        fin = bd.loft([root, tip], ruled=True)
        boss = cyl_x(FIN_LE, FIN_LE + FIN_R, sgn * BOOM_Y, BOOM_Z, 12.0)
        fin = (fin + boss) - cyl_x(FIN_LE - 5, FIN_LE + FIN_R + 5, sgn * BOOM_Y, BOOM_Z, (BOOM_OD + CLEAR) / 2)
        # vertical joiner rod bore at ~35 % of the local chord (chord shrinks 110 -> 90, LE sweeps 0 -> 20)
        zc = BOOM_Z + FIN_H / 2
        x_rod = FIN_LE + 0.5 * (0.0 + (FIN_R - FIN_T)) + 0.35 * (FIN_R + FIN_T) / 2
        fin = fin - (bd.Pos(x_rod, sgn * BOOM_Y, zc) * bd.Cylinder(5.3 / 2, FIN_H + 20))
        zsplit = BOOM_Z + FIN_H / 2
        parts[f"fin_{side}_root"] = fin & slab(-1e4, 1e4, -1e4, 1e4, -1e4, zsplit)
        parts[f"fin_{side}_tip"] = fin & slab(-1e4, 1e4, -1e4, 1e4, zsplit, 1e4)
        notes[f"fin_{side}_root"] = "print standing on the split face (130 mm); 2 walls, 5 % gyroid; boss slides onto the boom end"
        notes[f"fin_{side}_tip"] = "print standing on the split face; 5 mm carbon rod (150 mm) through the 5.3 mm bore joins root and tip"

    # ================= MOTOR MOUNTS, BOOM CAPS, SPINNER =================
    for xr, tag in ((XR_F, "F"), (XR_R, "R")):
        for side, sgn in (("R", 1), ("L", -1)):
            m = cyl_x(xr - 20, xr + 20, sgn * BOOM_Y, BOOM_Z, 14.0)
            plate = bd.Pos(xr, sgn * BOOM_Y, BOOM_Z + 14 + 1.5) * bd.Box(42, 42, 3)
            m = (m + plate) - cyl_x(xr - 25, xr + 25, sgn * BOOM_Y, BOOM_Z, (BOOM_OD + CLEAR) / 2)
            m = m - (bd.Pos(xr, sgn * BOOM_Y, BOOM_Z + 14 + 1.5) * bd.Cylinder(4.5, 10))
            for dx, dy in ((9.5, 8), (-9.5, 8), (9.5, -8), (-9.5, -8)):
                m = m - (bd.Pos(xr + dx, sgn * BOOM_Y + dy, BOOM_Z + 14 + 1.5) * bd.Cylinder(1.6, 10))
            parts[f"motor_mount_{tag}{side}"] = m; notes[f"motor_mount_{tag}{side}"] = "print plate-down; 3 walls, 30 % infill; slides onto the boom; 19x16 M3 pattern (change to your lift motor)"
    for side, sgn in (("R", 1), ("L", -1)):
        cap = cyl_x(BOOM_X0 - 4, BOOM_X0, sgn * BOOM_Y, BOOM_Z, 9.0) + cyl_x(BOOM_X0, BOOM_X0 + 15, sgn * BOOM_Y, BOOM_Z, (BOOM_OD - 2 * 1.0) / 2 - 0.15)
        parts[f"boom_cap_{side}"] = cap; notes[f"boom_cap_{side}"] = "plug for the boom front end"
    sp = bd.Pos(POD_L + 50.0, 0, 0) * bd.Rot(0, 90, 0) * bd.Cone(15.0, 0.3, 35.0)
    sp = sp - cyl_x(POD_L + 50 - 1, POD_L + 50 + 12, 0, 0, 5.0)
    parts["spinner"] = sp; notes["spinner"] = "print tip-up; 3 walls"

    # ================= reference (not printed) =================
    ref = {}
    for sx, sz, od in spar_xz:
        ref[f"spar_{od:.0f}"] = cyl_y(-SPAN / 2, SPAN / 2, sx, sz, od / 2) - cyl_y(-SPAN / 2 - 1, SPAN / 2 + 1, sx, sz, od / 2 - 1.0)
    for side, sgn in (("R", 1), ("L", -1)):
        ref[f"boom_{side}"] = cyl_x(BOOM_X0, BOOM_X1, sgn * BOOM_Y, BOOM_Z, BOOM_OD / 2) - cyl_x(BOOM_X0 - 1, BOOM_X1 + 1, sgn * BOOM_Y, BOOM_Z, BOOM_OD / 2 - 1.0)
    ref["motor_pusher"] = cyl_x(POD_L - MOTOR_L, POD_L, 0, 0, MOTOR_OD / 2)
    ref["prop_pusher_18in"] = cyl_x(POD_L + 44, POD_L + 45.5, 0, 0, 9 * 25.4)
    for xr, tag in ((XR_F, "F"), (XR_R, "R")):
        for side, sgn in (("R", 1), ("L", -1)):
            ref[f"disc_lift_{tag}{side}"] = bd.Pos(xr, sgn * BOOM_Y, BOOM_Z + 14 + 3 + 30 + 6) * bd.Cylinder(139.7, 1.5)

    # ================= export =================
    manifest = {"version": D.name, "bed_mm": BED, "frame": "design STEP: X aft from nose, Y span, Z up; STLs: print orientation, Z up", "parts": {}, "carbon_not_printed": {
        "spar_front": "14x12 x 2000 mm", "spar_rear": "12x10 x 2000 mm", "booms": "2 x 16x14 x 996.5 mm", "stab_rod": "5 mm x 850 mm", "legs": "not designed yet"}}
    up = {"pod": "x", "wing": "y", "hstab": "y", "fin": "z", "motor": "z", "boom": "x", "spinner": "x"}
    for name, shape in parts.items():
        key = next(k for k in up if name.startswith(k))
        size = export_print(shape, D / "stl" / f"{name}.stl", up[key])
        fits = all(s <= BED + 0.01 for s in size)
        manifest["parts"][name] = {"print_size_mm": size, "fits_256_bed": fits, "design_bbox_mm": bbox(shape), "volume_cm3": round(shape.volume / 1000, 1), "note": notes[name]}
        print(f"{name:18s} print size {size}  fits={fits}")
    bd.export_step(bd.Compound(list(parts.values()) + list(ref.values())), str(D / "quadplane_print_assembly.step"))
    bd.export_step(bd.Compound(list(parts.values())), str(D / "printed_parts_only.step"))
    (D / "manifest.json").write_text(json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8")
    print("\nwrote", D)


if __name__ == "__main__":
    main()
