"""SD7062 2 m wing with its two carbon spar bores -- positions and diameters as decided (2026-09-06).

Main spar  14 x 12 mm at 17.5 % chord   Rear spar  12 x 10 mm at 50 % chord
Positions come from a two-constraint search (tools session):
  - load share R_front = (x_rear - x_ac)/(x_rear - x_front) with x_ac = 23.8 % c (NeuralFoil Cm slope):
    front spar ALONE must stay under 500 MPa at 6 g ultimate (W = 42.1 N) -> here 349 MPa, margin 1.43
  - skin gap measured around the whole bore (skin 0.8, bore = OD + 0.3) >= ~4.4 mm, the value the user
    accepted for the rear spar -> front 5.1 mm, rear 4.4 mm
  - torque-box width (spar spacing) as large as the two above allow -> 65 mm
Both bores run the full span, centred on the local mid-thickness.

Writes  outputs/wing_spars/wing_sd7062_2m_spars.step   (wing with the two bores)
        outputs/wing_spars/wing_with_tubes.step        (wing + two tube solids, for the viewer)
        outputs/wing_spars/parts + viewer.html, section.png, wing_spars.json
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

import build123d as bd  # noqa: E402
import aerosandbox as asb  # noqa: E402

from tiltrotor.solid import _section_face  # noqa: E402

OUT = ROOT / "outputs" / "wing_spars"
AIRFOIL, SPAN, CHORD = "sd7062", 2000.0, 200.0
SKIN, CLEAR = 0.8, 0.3
SPARS = [  # name, x/c, OD, ID
    ("main", 0.175, 14.0, 12.0),
    ("rear", 0.50, 12.0, 10.0),
]


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "parts").mkdir(exist_ok=True)
    co = np.array(asb.Airfoil(AIRFOIL).coordinates)
    i = co[:, 0].argmin()
    up, lo = co[:i + 1][::-1], co[i:]
    zu = lambda xc: float(np.interp(xc, up[:, 0], up[:, 1])) * CHORD  # noqa: E731
    zl = lambda xc: float(np.interp(xc, lo[:, 0], lo[:, 1])) * CHORD  # noqa: E731

    sec = _section_face(AIRFOIL, CHORD, 0.0, 0.0)
    wing = bd.extrude(sec, amount=SPAN / 2, dir=(0, 1, 0), both=True)
    tubes, info = [], []
    for name, xc, od, idm in SPARS:
        x = xc * CHORD
        zc = 0.5 * (zu(xc) + zl(xc))
        bore = bd.Pos(x, 0.0, zc) * bd.Rot(90, 0, 0) * bd.Cylinder((od + CLEAR) / 2, SPAN + 10.0)
        wing = wing - bore
        tube = (bd.Pos(x, 0.0, zc) * bd.Rot(90, 0, 0) * bd.Cylinder(od / 2, SPAN)) - \
               (bd.Pos(x, 0.0, zc) * bd.Rot(90, 0, 0) * bd.Cylinder(idm / 2, SPAN + 2.0))
        tubes.append((name, tube))
        info.append({"spar": name, "x_mm_from_LE": round(x, 1), "x_over_c": xc, "z_mm_above_chord_line": round(zc, 2),
                     "tube_OD_ID_mm": [od, idm], "bore_mm": round(od + CLEAR, 1),
                     "local_thickness_mm": round(zu(xc) - zl(xc), 1),
                     "skin_gap_upper_mm": round(zu(xc) - (zc + od / 2), 2) - SKIN,
                     "skin_gap_lower_mm": round((zc - od / 2) - zl(xc), 2) - SKIN,
                     "mass_g_2m": round(np.pi / 4 * (od ** 2 - idm ** 2) * 2000 * 1.6e-3, 0)})
    assert wing.is_valid
    bd.export_step(wing, str(OUT / "wing_sd7062_2m_spars.step"))
    bd.export_step(bd.Compound([wing] + [t for _, t in tubes]), str(OUT / "wing_with_tubes.step"))
    bd.export_stl(wing, str(OUT / "parts" / "wing.stl"), tolerance=0.02, angular_tolerance=0.05)
    for name, t in tubes:
        bd.export_stl(t, str(OUT / "parts" / f"spar_{name}.stl"), tolerance=0.02, angular_tolerance=0.05)
    manifest = {"meta": {"title": "SD7062 wing with spars"},
                "parts": [{"name": "wing", "volume_cm3": 0.0}] + [{"name": f"spar_{n}", "volume_cm3": 0.0} for n, _ in tubes]}
    (OUT / "parts" / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")

    # section drawing
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle
    for f in ("Malgun Gothic", "Apple SD Gothic Neo"):
        try:
            matplotlib.font_manager.findfont(f, fallback_to_default=False); plt.rcParams["font.family"] = f; break
        except Exception:
            pass
    plt.rcParams["axes.unicode_minus"] = False
    fig, ax = plt.subplots(figsize=(12, 4.2), dpi=140)
    ax.fill(co[:, 0] * CHORD, co[:, 1] * CHORD, color="#f8d9c9"); ax.plot(co[:, 0] * CHORD, co[:, 1] * CHORD, color="#c8501e", lw=2)
    # skin inner line (offset approx: shift up/lo by skin)
    ax.plot(up[:, 0] * CHORD, up[:, 1] * CHORD - SKIN, color="#c8501e", lw=.8, ls="--")
    ax.plot(lo[:, 0] * CHORD, lo[:, 1] * CHORD + SKIN, color="#c8501e", lw=.8, ls="--")
    for d, (name, xc, od, idm) in zip(info, SPARS):
        x, zc = d["x_mm_from_LE"], d["z_mm_above_chord_line"]
        ax.add_patch(Circle((x, zc), od / 2, fc="#444", ec="k")); ax.add_patch(Circle((x, zc), idm / 2, fc="#f8d9c9", ec="k"))
        ax.text(x, zc - od / 2 - 6, f"{name} {od:.0f}×{idm:.0f}\nx {x:.0f} ({xc:.0%}c)  z {zc:+.1f}\n윗스킨 틈 {d['skin_gap_upper_mm']:.1f} / 아래 {d['skin_gap_lower_mm']:.1f}",
                ha="center", va="top", fontsize=8)
    ax.plot([0, CHORD], [0, 0], color="#333", lw=.6, ls=":")
    ax.set_aspect("equal"); ax.set_xlim(-8, 210); ax.set_ylim(-42, 32); ax.grid(alpha=.15)
    ax.set_title(f"SD7062 시위 200 — 카본 스파 2개 위치 (스킨 {SKIN}, 구멍 = OD + {CLEAR})", loc="left", fontsize=11)
    ax.set_xlabel("x [mm]"); ax.set_ylabel("z [mm]")
    fig.tight_layout(); fig.savefig(OUT / "section_v4.png", bbox_inches="tight")

    (OUT / "wing_spars.json").write_text(json.dumps(info, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(info, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
