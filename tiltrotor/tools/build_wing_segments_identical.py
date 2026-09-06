# -*- coding: utf-8 -*-
"""One identical wing segment, repeated N times along the straight 2000 mm SD7062 wing.

Section: SD7062 chord 200, TE opened to TE_H (2.5 mm) and closed with a semicircle (full round), spar bores
14.3 / 12.3 (tube OD + 0.3) at the decided positions. No root/tip specials, no lips: the two carbon spars running
through every segment align and join them, so every part is the same STL.

Usage: python build_wing_segments_identical.py [segment_length_mm ...]   (default 250 and 222.222)
Writes outputs/print/wing_identical/{wing_segment_<L>.stl (standing, span vertical), wing_segment_<L>.step, manifest.json}.
"""
import json, math, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(ROOT / "tools"))
import build123d as bd  # noqa: E402
from tiltrotor.airfoils import open_trailing_edge, resolve  # noqa: E402
from build_print_parts import export_print, bbox  # noqa: E402

CHORD, SPAN, TE_H = 200.0, 2000.0, 2.5
SPARS = [(35.0, 6.55, 14.0), (100.0, 7.59, 12.0)]     # (x from LE, z above chord line, OD); bore = OD + 0.3
CLEAR = 0.3
BED_XY, BED_Z = 250.0, 250.0
SKIN, INFILL, END_LAYERS_MM, PLA = 0.8, 0.05, 0.8, 1.24e-3
GAPFILL = 1.2                                          # skins closer than this print solid (slicer gap fill)

def section_coords():
    co = np.array(resolve("sd7062").coordinates, dtype=float)
    co = open_trailing_edge(co, TE_H / CHORD)
    if len(co) > 80:
        step = max(1, len(co) // 80)
        idx = list(range(0, len(co), step)) + ([len(co) - 1] if (len(co) - 1) % step else [])
        co = co[idx]
    return co * CHORD                                  # x aft from LE, z up; Selig order TE-upper-LE-lower-TE

def section_face(co):
    pts = [(float(x), 0.0, float(z)) for x, z in co]
    te_mid = ((pts[0][0] + pts[-1][0]) / 2, 0.0, (pts[0][2] + pts[-1][2]) / 2)
    arc_mid = (te_mid[0] + TE_H / 2, 0.0, te_mid[2])
    wire = bd.Wire([bd.Spline(*pts), bd.ThreePointArc(pts[-1], arc_mid, pts[0])])
    return bd.make_face(wire)                          # bores are cut as cylinders in segment()

def segment(L):
    co = section_coords(); face = section_face(co)
    solid = bd.extrude(face, amount=L, dir=(0, 1, 0))
    for x, z, od in SPARS:
        solid = solid - (bd.Pos(x, L / 2, z) * bd.Rot(90, 0, 0) * bd.Cylinder((od + CLEAR) / 2, L + 2))
    assert solid.is_valid
    return solid, co

def mass_estimate(co, L, area_mm2):
    """PLA mass: outer skin + bore skins + solid TE strip + 5 % core + solid end layers."""
    per = float(np.sum(np.hypot(*np.diff(co, axis=0).T))) + math.pi * TE_H / 2
    i_le = int(np.argmin(co[:, 0])); up, lo = co[:i_le + 1][::-1], co[i_le:]
    xs = np.linspace(0.6 * CHORD, CHORD, 400); t = np.interp(xs, up[:, 0], up[:, 1]) - np.interp(xs, lo[:, 0], lo[:, 1])
    m = t < 2 * SKIN + GAPFILL
    a_te_extra = float(np.trapezoid(np.clip(t[m] - 2 * SKIN, 0, None), xs[m])) if m.any() else 0.0
    a_bores = sum(math.pi * ((od + CLEAR) / 2) ** 2 for _, _, od in SPARS)
    a_skin = per * SKIN + sum(math.pi * (od + CLEAR) * SKIN for _, _, od in SPARS)
    a_core = max(area_mm2 - a_bores - a_skin - a_te_extra, 0.0)
    vol = (a_skin + a_te_extra + a_core * INFILL) * L + 2 * (area_mm2 - a_bores) * END_LAYERS_MM
    return dict(skin_g=a_skin * L * PLA, te_solid_g=a_te_extra * L * PLA, core_g=a_core * INFILL * L * PLA,
                end_layers_g=2 * (area_mm2 - a_bores) * END_LAYERS_MM * PLA, total_g=vol * PLA, perimeter_mm=per)

def main():
    out = ROOT / "outputs" / "print" / "wing_identical"; out.mkdir(parents=True, exist_ok=True)
    lengths = [float(a) for a in sys.argv[1:]] or [250.0, SPAN / 9]
    manifest = {"airfoil": "SD7062", "chord_mm": CHORD, "span_mm": SPAN, "te_mm": TE_H, "spar_bores_mm": [od + CLEAR for _, _, od in SPARS],
                "print": "standing, span vertical, 2 walls (0.8 mm), 5 % gyroid, TE prints solid by gap fill", "variants": []}
    for L in lengths:
        n = SPAN / L; tag = ("%.0f" % L) if abs(L - round(L)) < 1e-6 else ("%.1f" % L).replace(".", "p")
        solid, co = segment(L)
        area = float(solid.volume / L)
        stl = out / f"wing_segment_{tag}.stl"; size = export_print(solid, stl, "y")
        bd.export_step(solid, str(out / f"wing_segment_{tag}.step"))
        fits = size[0] <= BED_XY and size[1] <= BED_XY and size[2] <= BED_Z + 1e-6
        m = mass_estimate(co, L, area)
        v = dict(segment_mm=L, count=n, print_size_xyz_mm=size, fits_250x250x250=fits, solid_volume_cm3=round(solid.volume / 1000, 1),
                 pla_g_per_segment=round(m["total_g"], 1), pla_g_wing=round(m["total_g"] * n, 0),
                 breakdown_g=dict(skin=round(m["skin_g"], 1), te_solid=round(m["te_solid_g"], 1), core_5pct=round(m["core_g"], 1), end_layers=round(m["end_layers_g"], 1)),
                 stl=stl.name)
        manifest["variants"].append(v)
        print("L %.1f x %.1f pcs: print size %s mm, fits 250^3: %s, solid %.0f cm3, PLA %.0f g/segment (skin %.0f, TE %.0f, core %.0f, ends %.0f) -> wing %.0f g" % (
            L, n, size, fits, solid.volume / 1000, m["total_g"], m["skin_g"], m["te_solid_g"], m["core_g"], m["end_layers_g"], m["total_g"] * n))
    (out / "manifest.json").write_text(json.dumps(manifest, indent=1, ensure_ascii=False), encoding="utf-8")
    print("wrote", out)

if __name__ == "__main__":
    main()
