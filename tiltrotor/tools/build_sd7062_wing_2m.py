"""SD7062 wing, span 2.0 m, and nothing else.

A plain rectangular loft: SD7062 catalogue section (same coordinates the polar comparison
used), chord 200 mm, span 2000 mm, leading edge at x = 0, no twist, no taper, no dihedral,
no tip cap, no trailing-edge opening, no spar holes. Frame: +X aft, +Y right, +Z up.

Writes  outputs/sd7062_wing_2m/sd7062_wing_2m.step
        outputs/sd7062_wing_2m/parts/{wing.stl, manifest.json}   (for build_viewer3d.py)
"""
from __future__ import annotations

import json
import struct
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

import build123d as bd  # noqa: E402

from tiltrotor.solid import _section_face  # noqa: E402

AIRFOIL = "sd7062"
SPAN_MM = 2000.0
CHORD_MM = float(sys.argv[1]) if len(sys.argv) > 1 else 200.0
OUT = ROOT / "outputs" / "sd7062_wing_2m"


def mesh_volume_cm3(stl_path: Path) -> float:
    """Divergence-theorem volume of a binary STL -- `Shape.volume` is not trusted on
    spline solids in this project."""
    b = stl_path.read_bytes()
    n = struct.unpack("<I", b[80:84])[0]
    tri = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    v = tri["v"].reshape(-1, 3, 3).astype(np.float64)
    return float(abs(np.einsum("ij,ij->i", v[:, 0], np.cross(v[:, 1], v[:, 2])).sum()) / 6.0 / 1000.0)


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "parts").mkdir(exist_ok=True)

    sec = _section_face(AIRFOIL, CHORD_MM, 0.0, 0.0)          # mat=None: catalogue section
    wing = bd.extrude(sec, amount=SPAN_MM / 2, dir=(0, 1, 0), both=True)

    assert wing.is_valid, "extrude produced an invalid solid"
    bb = wing.bounding_box()
    step = OUT / "sd7062_wing_2m.step"
    bd.export_step(wing, str(step))
    stl = OUT / "parts" / "wing.stl"
    bd.export_stl(wing, str(stl), tolerance=0.02, angular_tolerance=0.05)
    vol = mesh_volume_cm3(stl)

    # measure the built section at mid-span: thickness and TE gap from the solid itself
    slab = wing & (bd.Pos(0.0, 250.0, 0.0) * bd.Box(4000.0, 0.4, 4000.0))
    sb = slab.bounding_box()
    te = wing & (bd.Pos(CHORD_MM - 0.15, 250.0, 0.0) * bd.Box(0.3, 0.4, 4000.0))
    tb = te.bounding_box()
    tmax = 0.0
    for x in np.linspace(0.05, 0.6, 23) * CHORD_MM:
        col = wing & (bd.Pos(float(x), 250.0, 0.0) * bd.Box(0.3, 0.4, 4000.0))
        cb = col.bounding_box()
        tmax = max(tmax, cb.max.Z - cb.min.Z)

    info = {
        "airfoil": AIRFOIL, "span_mm": SPAN_MM, "chord_mm": CHORD_MM,
        "area_m2": SPAN_MM * CHORD_MM * 1e-6, "aspect_ratio": SPAN_MM / CHORD_MM,
        "bbox_mm": [round(bb.max.X - bb.min.X, 2), round(bb.max.Y - bb.min.Y, 2), round(bb.max.Z - bb.min.Z, 2)],
        "section_z_extent_mm": round(sb.max.Z - sb.min.Z, 2),
        "max_thickness_mm": round(tmax, 2),
        "te_thickness_mm": round(tb.max.Z - tb.min.Z, 3),
        "solid_volume_cm3": round(vol, 1),
        "step": str(step),
    }
    manifest = {"meta": {"title": "SD7062 wing 2 m", **info},
                "parts": [{"name": "wing", "volume_cm3": round(vol, 1)}]}
    (OUT / "parts" / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    (OUT / "sd7062_wing_2m.json").write_text(json.dumps(info, indent=2), encoding="utf-8")
    print(json.dumps(info, indent=2))


if __name__ == "__main__":
    main()
