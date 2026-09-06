"""First-cut fuselage pod for the 3.5 kg recon quadplane -- sized from the inside out.

Nothing here is optimised. The pod is the smallest smooth shell that wraps an ASSUMED
component set (battery, camera, avionics, pusher motor) with a printable wall and
clearance, and the wing is placed where the resulting mass budget puts the CG at 28 % of
the chord. Every assumption is a named constant below so it can be swapped for real parts.

Frame: pod nose at x = 0, +X aft, +Y right, +Z up, pod axis on z = 0.
Cross-section: superellipse |y/a|^n + |z/b|^n = 1 (n = 2.5, a rounded rectangle) -- packs
rectangular components better than a circle at the same frontal area.

Writes  outputs/pod_firstcut/pod_firstcut.step           (pod only)
        outputs/pod_firstcut/pod_wing_assembly.step      (pod + SD7062 2 m wing + prop disc)
        outputs/pod_firstcut/parts/*.stl + manifest.json  (build_viewer3d.py input)
        outputs/pod_firstcut/pod_firstcut.json           (all numbers)
"""
from __future__ import annotations

import json
import math
import struct
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

import build123d as bd  # noqa: E402

from tiltrotor.solid import _section_face  # noqa: E402

OUT = ROOT / "outputs" / "pod_firstcut"

# ---------------- assumptions (mm, g) ----------------
WALL_MM = 1.2            # 3 x 0.4 PLA perimeters
CLEAR_MM = 3.0           # component-to-wall clearance each side
# component: (name, mass_g, x_start_from_nose, length, width, height)
BATTERY = ("battery 4S 10000 mAh LiPo", 800.0, 95.0, 165.0, 65.0, 40.0)
CAMERA = ("gimbal camera", 100.0, 0.0, 90.0, 60.0, 60.0)      # sits in the nose, window below
AVIONICS = ("FC + GPS + RX + telemetry", 150.0, 270.0, 100.0, 90.0, 50.0)
PUSHER = ("pusher motor + ESC + prop", 200.0)
WIRING = ("wiring / misc", 150.0, 300.0)
WING_MASS_G = 900.0      # PLA 2-wall wing, 2.0 x 0.2 m -- placeholder until the wing is weighed
BOOMS_TAIL_G = 400.0     # two 16 mm carbon booms + H-tail + fins
LIFT_SET_G = 480.0       # 4 x (motor 70 + ESC 30 + prop/mount 20)
CG_FRAC = 0.28           # target CG as fraction of wing chord

WING_AIRFOIL, WING_SPAN, WING_CHORD = "sd7062", 2000.0, 200.0
PROP_D_MM = 11 * 25.4
POD_L = 650.0            # nose to motor mount face
NOSE_L = 120.0           # elliptical nose length
TAIL_START = 400.0       # boat-tail begins
MOTOR_RING_D = 36.0      # 35xx motor mount face
SUPER_N = 2.5

# inside-out sizing: widest / tallest component + clearance + wall, both sides
INNER_W = max(BATTERY[4], CAMERA[4], AVIONICS[4]) + 2 * CLEAR_MM
INNER_H = max(BATTERY[5] + 40.0, CAMERA[5], AVIONICS[5])  # battery + 40 mm for FC stack above it
INNER_H += 2 * CLEAR_MM
POD_W = INNER_W + 2 * WALL_MM
POD_H = INNER_H + 2 * WALL_MM


def half_size(x: float) -> tuple[float, float]:
    """(a, b) = half-width, half-height of the superellipse at station x."""
    A, B = POD_W / 2, POD_H / 2
    if x <= NOSE_L:                                   # ellipse nose
        u = (NOSE_L - x) / NOSE_L
        s = math.sqrt(max(0.0, 1.0 - u * u))
        return A * s, B * s
    if x < TAIL_START:
        return A, B
    t = min(1.0, (x - TAIL_START) / (POD_L - TAIL_START))
    s = 3 * t * t - 2 * t ** 3                        # Hermite: zero slope at the start
    r = MOTOR_RING_D / 2
    return A + (r - A) * s, B + (r - B) * s


def section(x: float, n_pts: int = 72) -> bd.Face:
    a, b = half_size(x)
    pts = []
    for i in range(n_pts):
        t = 2 * math.pi * i / n_pts
        c, s = math.cos(t), math.sin(t)
        y = a * math.copysign(abs(c) ** (2 / SUPER_N), c)
        z = b * math.copysign(abs(s) ** (2 / SUPER_N), s)
        pts.append((float(x), y, z))
    return bd.make_face(bd.Wire([bd.Spline(*pts, periodic=True)]))


def stations() -> list[float]:
    nose = [NOSE_L * (1 - math.cos(math.pi / 2 * k / 9)) for k in range(1, 10)]  # cosine-spaced 0..NOSE_L
    nose = [max(2.0, v) for v in nose]
    mid = [200.0, 300.0, TAIL_START]
    tail = [TAIL_START + (POD_L - TAIL_START) * k / 8 for k in range(1, 9)]
    seen, out = set(), []
    for v in nose + mid + tail:
        if round(v, 3) not in seen:
            seen.add(round(v, 3)); out.append(v)
    return out


def mesh_stats(stl_path: Path) -> tuple[float, float, float]:
    """(volume cm3, surface area m2, x-centroid of area mm) from a binary STL."""
    b = stl_path.read_bytes()
    n = struct.unpack("<I", b[80:84])[0]
    tri = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
    v = tri["v"].reshape(-1, 3, 3).astype(np.float64)
    vol = abs(np.einsum("ij,ij->i", v[:, 0], np.cross(v[:, 1], v[:, 2])).sum()) / 6.0
    ar = 0.5 * np.linalg.norm(np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0]), axis=1)
    xc = float((ar * v[:, :, 0].mean(axis=1)).sum() / ar.sum())
    return float(vol / 1000.0), float(ar.sum() * 1e-6), xc


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "parts").mkdir(exist_ok=True)

    faces = [section(x) for x in stations()]
    pod = bd.loft(faces, ruled=False)
    nose_vertex_ok = True
    try:
        pod = bd.loft([bd.Vertex(0.0, 0.0, 0.0)] + faces, ruled=False)
        if not pod.is_valid:
            raise RuntimeError
    except Exception:
        nose_vertex_ok = False
        pod = bd.loft(faces, ruled=False)
    assert pod.is_valid, "pod loft invalid"

    bd.export_step(pod, str(OUT / "pod_firstcut.step"))
    bd.export_stl(pod, str(OUT / "parts" / "pod.stl"), tolerance=0.02, angular_tolerance=0.05)
    vol_cm3, s_wet_m2, x_area_c = mesh_stats(OUT / "parts" / "pod.stl")
    shell_g = s_wet_m2 * 1e6 * WALL_MM / 1000.0 * 1.24     # area x wall x PLA density, cm3 -> g
    shell_g_budget = shell_g + 80.0                          # bulkheads, hatch frame, spar saddle

    # ---- mass budget & wing placement: CG at CG_FRAC of chord ----
    fixed = [(CAMERA[0], CAMERA[1], CAMERA[2] + CAMERA[3] / 2),
             (BATTERY[0], BATTERY[1], BATTERY[2] + BATTERY[3] / 2),
             (AVIONICS[0], AVIONICS[1], AVIONICS[2] + AVIONICS[3] / 2),
             ("pod shell + frames", shell_g_budget, x_area_c),
             (PUSHER[0], PUSHER[1], POD_L + 12.0),
             (WIRING[0], WIRING[1], WIRING[2])]
    # items that ride with the wing: (name, mass, offset from wing LE)
    with_wing = [("wing (PLA, placeholder)", WING_MASS_G, 0.40 * WING_CHORD),
                 ("booms + H-tail + fins", BOOMS_TAIL_G, 300.0),
                 ("4 lift motors + ESCs", LIFT_SET_G, 40.0)]
    m_fixed = sum(m for _, m, _ in fixed); mx_fixed = sum(m * x for _, m, x in fixed)
    m_w = sum(m for _, m, _ in with_wing); mx_w_off = sum(m * o for _, m, o in with_wing)
    m_tot = m_fixed + m_w
    # (mx_fixed + m_w*x_w + mx_w_off) / m_tot = x_w + CG_FRAC*c
    x_w = (mx_fixed + mx_w_off - m_tot * CG_FRAC * WING_CHORD) / (m_tot - m_w)
    cg_x = (mx_fixed + m_w * x_w + mx_w_off) / m_tot

    # ---- wing: SD7062 2 m, sitting on the pod top (lower surface tangent to pod top) ----
    sec = _section_face(WING_AIRFOIL, WING_CHORD, 0.0, 0.0)
    coords = np.array(__import__("tiltrotor.airfoils", fromlist=["resolve"]).resolve(WING_AIRFOIL).coordinates)
    z_low_min = float(coords[:, 1].min()) * WING_CHORD
    z_w = POD_H / 2 - z_low_min                          # lower surface just touches the pod top
    wing = bd.extrude(sec, amount=WING_SPAN / 2, dir=(0, 1, 0), both=True)
    wing = bd.Pos(x_w, 0.0, z_w) * wing
    # ---- pusher prop disc (clearance visual only) ----
    prop_x = POD_L + 18.0
    disc = bd.Pos(prop_x, 0.0, 0.0) * bd.Rot(0, 90, 0) * bd.Cylinder(PROP_D_MM / 2, 2.0)
    bd.export_stl(wing, str(OUT / "parts" / "wing.stl"), tolerance=0.02, angular_tolerance=0.05)
    bd.export_stl(disc, str(OUT / "parts" / "prop_disc.stl"), tolerance=0.05, angular_tolerance=0.1)
    bd.export_step(bd.Compound([pod, wing, disc]), str(OUT / "pod_wing_assembly.step"))

    wing_te = x_w + WING_CHORD
    prop_top_z = PROP_D_MM / 2
    wing_root_top_z = z_w + float(coords[:, 1].max()) * WING_CHORD
    # ---- drag estimate: Raymer form factor on wetted area ----
    V, nu = 16.0, 1.46e-5
    Re_L = V * POD_L / 1000.0 / nu
    Cf = 0.455 / (math.log10(Re_L) ** 2.58)
    # exact superellipse area: 4ab * Gamma(1+1/n)^2 / Gamma(1+2/n)
    from math import gamma
    A_max = 4 * (POD_W / 2) * (POD_H / 2) * gamma(1 + 1 / SUPER_N) ** 2 / gamma(1 + 2 / SUPER_N) * 1e-6
    d_eq = math.sqrt(4 * A_max / math.pi)
    f = POD_L / 1000.0 / d_eq
    FF = 1 + 60 / f ** 3 + f / 400
    Q = 1.2
    drag_area_pod = s_wet_m2 * Cf * FF * Q
    wing_profile_area = WING_SPAN * WING_CHORD * 1e-6 * 0.0127

    info = {
        "assumptions": {"wall_mm": WALL_MM, "clearance_mm": CLEAR_MM, "battery": BATTERY, "camera": CAMERA,
                        "avionics": AVIONICS, "pusher_g": PUSHER[1], "wing_g": WING_MASS_G,
                        "booms_tail_g": BOOMS_TAIL_G, "lift_set_g": LIFT_SET_G, "cg_frac": CG_FRAC},
        "pod": {"length_mm": POD_L, "width_mm": round(POD_W, 1), "height_mm": round(POD_H, 1),
                "nose_mm": NOSE_L, "tail_start_mm": TAIL_START, "motor_ring_mm": MOTOR_RING_D,
                "superellipse_n": SUPER_N, "nose_closed_to_point": nose_vertex_ok,
                "max_boattail_half_angle_deg": round(math.degrees(math.atan(1.5 * (POD_H / 2 - MOTOR_RING_D / 2) / (POD_L - TAIL_START))), 1),
                "volume_cm3": round(vol_cm3, 0), "wetted_area_m2": round(s_wet_m2, 4),
                "shell_mass_g": round(shell_g, 0), "shell_plus_frames_g": round(shell_g_budget, 0),
                "fineness_ratio": round(f, 2), "d_eq_mm": round(d_eq * 1000, 1)},
        "mass_budget_g": {n: round(m, 0) for n, m, _ in fixed} | {n: round(m, 0) for n, m, _ in with_wing} | {"TOTAL": round(m_tot, 0)},
        "layout": {"wing_le_x_mm": round(x_w, 1), "wing_te_x_mm": round(wing_te, 1), "cg_x_mm": round(cg_x, 1),
                   "cg_frac_chord": CG_FRAC, "wing_datum_z_mm": round(z_w, 1), "wing_root_top_z_mm": round(wing_root_top_z, 1),
                   "prop_plane_x_mm": prop_x, "prop_tip_z_mm": round(prop_top_z, 1),
                   "prop_to_wing_te_mm": round(prop_x - wing_te, 1)},
        "drag_estimate": {"Re_L": round(Re_L), "Cf_turbulent": round(Cf, 5), "form_factor_raymer": round(FF, 3), "Q": Q,
                          "pod_drag_area_m2": round(drag_area_pod, 5), "wing_profile_drag_area_m2": round(wing_profile_area, 5),
                          "pod_share_of_pod_plus_wing_profile_pct": round(100 * drag_area_pod / (drag_area_pod + wing_profile_area), 1)},
    }
    manifest = {"meta": {"title": "pod first cut", **info["pod"]},
                "parts": [{"name": "pod", "volume_cm3": round(vol_cm3, 1)},
                          {"name": "wing", "volume_cm3": 7041.3},
                          {"name": "prop_disc", "volume_cm3": 0.0}]}
    (OUT / "parts" / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    (OUT / "pod_firstcut.json").write_text(json.dumps(info, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(info, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
