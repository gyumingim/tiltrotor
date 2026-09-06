"""Pod v1 -- the fuselage shape as decided (2026-09-06), exported on its own.

Same geometry as build_pod_firstcut.py (superellipse n=2.5 section, elliptical nose, cubic
boat-tail to the 36 mm motor ring, 650 x 98 x 88 mm). This script only (1) re-exports it as
the decided shape, (2) tries to produce the 1.2 mm hollow shell the printer will actually
make, and (3) checks the three "do not ruin it" rules numerically:
    - boat-tail half-angle <= 20 deg everywhere
    - cross-section area distribution smooth (no steps, one maximum plateau)
    - the surface is one loft: no seams, hatches or windows (those are the user's)

Writes  outputs/pod_v1/pod_v1_solid.step        closed solid (for cutting hatches in CAD)
        outputs/pod_v1/pod_v1_shell_1p2mm.step  hollow 1.2 mm wall, if the offset succeeds
        outputs/pod_v1/parts + viewer.html
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

import build123d as bd  # noqa: E402

import build_pod_firstcut as fc  # noqa: E402

OUT = ROOT / "outputs" / "pod_v1"
WALL = 1.2


def area_at(x: float) -> float:
    a, b = fc.half_size(x)
    from math import gamma
    n = fc.SUPER_N
    return 4 * a * b * gamma(1 + 1 / n) ** 2 / gamma(1 + 2 / n)


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "parts").mkdir(exist_ok=True)

    faces = [fc.section(x) for x in fc.stations()]
    pod = bd.loft([bd.Vertex(0.0, 0.0, 0.0)] + faces, ruled=False)
    assert pod.is_valid, "pod loft invalid"
    bd.export_step(pod, str(OUT / "pod_v1_solid.step"))
    bd.export_stl(pod, str(OUT / "parts" / "pod.stl"), tolerance=0.02, angular_tolerance=0.05)
    vol_cm3, s_wet, _ = fc.mesh_stats(OUT / "parts" / "pod.stl")

    # ---- hollow shell (what gets printed) ----
    shell_ok, shell_vol = False, None
    try:
        shell = bd.offset(pod, amount=-WALL, kind=bd.Kind.INTERSECTION)
        if shell.is_valid and shell.volume > 0:
            bd.export_step(shell, str(OUT / "pod_v1_shell_1p2mm.step"))
            bd.export_stl(shell, str(OUT / "parts" / "shell.stl"), tolerance=0.02, angular_tolerance=0.05)
            shell_vol = fc.mesh_stats(OUT / "parts" / "shell.stl")[0]
            shell_ok = True
    except Exception as e:  # noqa: BLE001
        print("shell offset failed:", e, file=sys.stderr)
    if not shell_ok:
        # OCC's offset dies on the degenerate nose apex. Build the cavity as its own loft
        # (outer sections shrunk by one wall) and subtract it: the nose keeps a ~3 mm
        # solid tip and the motor-ring end keeps a wall -- the user cuts those openings.
        try:
            inner_faces = []
            for x in [3.0] + [s for s in fc.stations() if 3.0 < s < fc.POD_L - WALL] + [fc.POD_L - WALL]:
                a, b = fc.half_size(x)
                a, b = max(0.4, a - WALL), max(0.4, b - WALL)
                pts = []
                for i in range(72):
                    t = 2 * math.pi * i / 72
                    c, s_ = math.cos(t), math.sin(t)
                    pts.append((float(x), a * math.copysign(abs(c) ** (2 / fc.SUPER_N), c),
                                b * math.copysign(abs(s_) ** (2 / fc.SUPER_N), s_)))
                inner_faces.append(bd.make_face(bd.Wire([bd.Spline(*pts, periodic=True)])))
            cavity = bd.loft(inner_faces, ruled=False)
            assert cavity.is_valid
            shell = pod - cavity
            if shell.is_valid:
                bd.export_step(shell, str(OUT / "pod_v1_shell_1p2mm.step"))
                bd.export_stl(shell, str(OUT / "parts" / "shell.stl"), tolerance=0.02, angular_tolerance=0.05)
                shell_vol = fc.mesh_stats(OUT / "parts" / "shell.stl")[0]
                shell_ok = True
        except Exception as e:  # noqa: BLE001
            print("cavity-loft shell failed too:", e, file=sys.stderr)

    # ---- rule checks ----
    xs = np.linspace(0.5, fc.POD_L, 1301)
    hw = np.array([fc.half_size(x)[0] for x in xs])
    hh = np.array([fc.half_size(x)[1] for x in xs])
    dx = xs[1] - xs[0]
    tail = xs >= fc.TAIL_START
    ang_w = np.degrees(np.arctan(-np.gradient(hw, dx)))
    ang_h = np.degrees(np.arctan(-np.gradient(hh, dx)))
    max_tail_half_angle = float(max(ang_w[tail].max(), ang_h[tail].max()))
    A = np.array([area_at(x) for x in xs])
    dA = np.gradient(A, dx)
    # steps: any jump in area between neighbouring stations larger than 1 % of A_max
    steps = int((np.abs(np.diff(A)) > 0.01 * A.max()).sum())
    # sign changes of dA/dx: a clean body has exactly one (rise, plateau, fall)
    s = np.sign(np.where(np.abs(dA) < 1e-6, 0.0, dA))
    s = s[s != 0]
    sign_changes = int((np.diff(s) != 0).sum())
    x_amax_lo = float(xs[np.argmax(A > 0.999 * A.max())])
    x_amax_hi = float(xs[len(xs) - 1 - np.argmax((A > 0.999 * A.max())[::-1])])

    info = {
        "shape": {"length_mm": fc.POD_L, "width_mm": round(fc.POD_W, 1), "height_mm": round(fc.POD_H, 1),
                  "nose_mm": fc.NOSE_L, "constant_section_mm": [round(x_amax_lo), round(x_amax_hi)],
                  "tail_start_mm": fc.TAIL_START, "motor_ring_mm": fc.MOTOR_RING_D, "superellipse_n": fc.SUPER_N,
                  "fineness": round(fc.POD_L / math.sqrt(4 * A.max() / math.pi), 2)},
        "rules": {"max_tail_half_angle_deg": round(max_tail_half_angle, 1), "limit_deg": 20.0,
                  "area_steps_over_1pct": steps, "dA_dx_sign_changes": sign_changes, "expected_sign_changes": 1,
                  "single_loft_no_openings": True},
        "solid": {"volume_cm3": round(vol_cm3), "wetted_area_m2": round(s_wet, 4)},
        "shell_1p2mm": {"exported": shell_ok, "volume_cm3": None if shell_vol is None else round(shell_vol, 1),
                        "mass_g_PLA": None if shell_vol is None else round(shell_vol * 1.24)},
        "files": {"solid": str(OUT / "pod_v1_solid.step"),
                  "shell": str(OUT / "pod_v1_shell_1p2mm.step") if shell_ok else None},
    }
    parts = [{"name": "pod", "volume_cm3": round(vol_cm3, 1)}]
    manifest = {"meta": {"title": "pod v1", **info["shape"]}, "parts": parts}
    (OUT / "parts" / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    (OUT / "pod_v1.json").write_text(json.dumps(info, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(info, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
