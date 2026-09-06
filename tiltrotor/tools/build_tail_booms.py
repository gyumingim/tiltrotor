"""Tail + booms for the recon quadplane, sized by tail-volume coefficients, assembled with the
decided wing (SD7062 2 m, two spars) and pod (v3 circle, M5015 pusher).

Frame: POD frame -- nose at x = 0, +X aft, +Y right, +Z up, pod axis z = 0.
Wing LE at X_W (from the v3 CG solution), wing datum z = Z_W.

Decisions made here (2026-09-06):
  booms      2 x carbon 16x14, at y = +-BOOM_Y, under the wing, from the front motor to the fin TE
  lift rotors 11 in at (X_ROTOR_F, X_ROTOR_R): discs clear of the wing planform, rectangle centred on CG
  H-stab     NACA 0010, chord C_H, span = boom spacing, quarter-chord L_H behind the CG  (V_H ~ 0.57)
  fins       NACA 0010, root/tip chord, height H_V above the boom, on the boom ends   (V_V ~ 0.035)
Everything is a constant below.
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
import aerosandbox as asb  # noqa: E402

from tiltrotor.solid import _section_face  # noqa: E402
import build_pod_firstcut as fc  # noqa: E402

OUT = ROOT / "outputs" / "tail_v1"

# ---- inherited layout (pod v3 circle, from outputs/pod_v3_circle/pod_v2_summary.json) ----
V3 = json.loads((ROOT / "outputs" / "pod_v3_circle" / "pod_v2_summary.json").read_text(encoding="utf-8"))
X_W = V3["layout"]["wing_le_x_mm"]          # 314.8
Z_W = V3["layout"]["wing_datum_z_mm"]       # 50.1
X_CG = V3["layout"]["cg_x_mm"]              # 370.8  (= X_W + 0.28 c)
POD_D = V3["pod"]["width_mm"]               # 100.6
X_PROP = V3["layout"]["prop_plane_x_mm"]    # 668
R_PUSH = V3["layout"]["prop_tip_z_mm"]      # 228.6 (18 in placeholder)
MASS_V3 = V3["mass_budget_g"]["TOTAL"]

# ---- wing ----
S_W, B_W, C_W = 0.40, 2.0, 0.20
# ---- tail decisions ----
BOOM_Y, BOOM_OD, BOOM_ID = 420.0, 16.0, 14.0
R_LIFT = 11 * 25.4 / 2
X_ROTOR_R = 350.0                            # wing frame: rear disc LE = 350-140 = 210 > TE (200)
X_ROTOR_F = 2 * 0.28 * C_W * 1000 - X_ROTOR_R  # mirror about the CG (x = 56): -238
L_H = 600.0                                  # CG -> stab quarter chord
C_H = 90.0
V_H_TARGET = None                            # chord chosen directly; V_H reported
FIN_ROOT, FIN_TIP, FIN_H = 110.0, 70.0, 260.0
STAB_INCIDENCE_DEG = -2.0                    # nose-down (TE up) relative to pod axis, trim placeholder
MOTOR_D, MOTOR_H = 28.0, 30.0


def sd7062_lower_z(xc: float) -> float:
    co = np.array(asb.Airfoil("sd7062").coordinates); i = co[:, 0].argmin(); lo = co[i:]
    return float(np.interp(xc, lo[:, 0], lo[:, 1])) * C_W * 1000


def naca_face(name: str, chord: float, x_le: float, y: float, z: float, rot_y_deg: float = 0.0, vertical=False) -> bd.Face:
    """Symmetric section face at spanwise station. Horizontal: in XZ plane at y. Vertical (fin): in XY plane at z."""
    f = _section_face(name, chord, 0.0, 0.0)             # XZ plane at y=0, LE at origin
    if vertical:
        # rotate the XZ section about X so its thickness lies along Y, then lift to height z
        return bd.Pos(x_le, y, z) * bd.Rot(90, 0, 0) * f
    return bd.Pos(x_le, y, z) * bd.Rot(0, rot_y_deg, 0) * f


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True); (OUT / "parts").mkdir(exist_ok=True)
    parts = {}

    # ---- pod v3 (circle) ----
    fc.SUPER_N = 2.0; fc.POD_W = fc.POD_H = POD_D; fc.MOTOR_RING_D = V3["pod"]["motor_ring_mm"]
    pod = bd.loft([bd.Vertex(0, 0, 0)] + [fc.section(x) for x in fc.stations()], ruled=False)
    parts["pod"] = pod

    # ---- wing with spar bores ----
    sec = _section_face("sd7062", C_W * 1000, 0.0, 0.0)
    wing = bd.extrude(sec, amount=B_W * 1000 / 2, dir=(0, 1, 0), both=True)
    co = np.array(asb.Airfoil("sd7062").coordinates); i = co[:, 0].argmin(); up, lo = co[:i + 1][::-1], co[i:]
    for xc, od in ((0.175, 14.0), (0.50, 12.0)):
        zc = 0.5 * (np.interp(xc, up[:, 0], up[:, 1]) + np.interp(xc, lo[:, 0], lo[:, 1])) * C_W * 1000
        wing = wing - (bd.Pos(xc * C_W * 1000, 0, zc) * bd.Rot(90, 0, 0) * bd.Cylinder((od + 0.3) / 2, B_W * 1000 + 10))
    wing = bd.Pos(X_W, 0, Z_W) * wing
    parts["wing"] = wing

    # ---- booms ----
    z_lower_at_spar = Z_W + min(sd7062_lower_z(xc) for xc in np.linspace(0.05, 0.6, 56))  # lowest point of the lower skin
    BOOM_Z = z_lower_at_spar - BOOM_OD / 2 - 1.2           # one saddle wall between boom and skin
    x_boom0 = X_W + X_ROTOR_F - 32.0                       # 32 mm ahead of the front motor axis
    x_stab_le = X_CG + L_H - 0.25 * C_H
    x_fin_le_root = x_stab_le + C_H - FIN_ROOT              # fin TE flush with stab TE
    x_boom1 = x_stab_le + C_H + 3.0                         # -> boom 996 mm: a stock 1000 mm tube
    boom_len = x_boom1 - x_boom0
    for s, name in ((1, "boom_R"), (-1, "boom_L")):
        b = bd.Pos(x_boom0 + boom_len / 2, s * BOOM_Y, BOOM_Z) * bd.Rot(0, 90, 0) * bd.Cylinder(BOOM_OD / 2, boom_len)
        parts[name] = b - (bd.Pos(x_boom0 + boom_len / 2, s * BOOM_Y, BOOM_Z) * bd.Rot(0, 90, 0) * bd.Cylinder(BOOM_ID / 2, boom_len + 2))

    # ---- H-stab (between the booms, through the boom axes) ----
    faces = [naca_face("naca0010", C_H, x_stab_le, y, BOOM_Z, STAB_INCIDENCE_DEG) for y in (-BOOM_Y, 0.0, BOOM_Y)]
    hstab = bd.loft(faces, ruled=True)
    parts["hstab"] = hstab
    # ---- fins (on the boom ends, above the boom) ----
    for s, name in ((1, "fin_R"), (-1, "fin_L")):
        root = naca_face("naca0010", FIN_ROOT, x_fin_le_root, s * BOOM_Y, BOOM_Z, vertical=True)
        tip = naca_face("naca0010", FIN_TIP, x_fin_le_root + (FIN_ROOT - FIN_TIP), s * BOOM_Y, BOOM_Z + FIN_H, vertical=True)
        parts[name] = bd.loft([root, tip], ruled=True)

    # ---- lift motors + discs, pusher disc ----
    z_motor = BOOM_Z + BOOM_OD / 2 + MOTOR_H / 2 + 3.0
    for xr, tag in ((X_ROTOR_F, "F"), (X_ROTOR_R, "R")):
        for s, side in ((1, "R"), (-1, "L")):
            parts[f"motor_{tag}{side}"] = bd.Pos(X_W + xr, s * BOOM_Y, z_motor) * bd.Cylinder(MOTOR_D / 2, MOTOR_H)
            parts[f"disc_{tag}{side}"] = bd.Pos(X_W + xr, s * BOOM_Y, z_motor + MOTOR_H / 2 + 6.0) * bd.Cylinder(R_LIFT, 1.5)
    parts["prop_disc"] = bd.Pos(X_PROP, 0, 0) * bd.Rot(0, 90, 0) * bd.Cylinder(R_PUSH, 2.0)

    # ---- export ----
    bd.export_step(bd.Compound(list(parts.values())), str(OUT / "quadplane_v1_assembly.step"))
    bd.export_step(bd.Compound([parts[k] for k in ("hstab", "fin_R", "fin_L", "boom_R", "boom_L")]), str(OUT / "tail_booms.step"))
    mf = []
    for k, v in parts.items():
        bd.export_stl(v, str(OUT / "parts" / f"{k}.stl"), tolerance=0.03, angular_tolerance=0.08)
        mf.append({"name": k, "volume_cm3": 0.0})
    (OUT / "parts" / "manifest.json").write_text(json.dumps({"meta": {"title": "quadplane v1"}, "parts": mf}, indent=2), encoding="utf-8")

    # ---- numbers ----
    S_h = C_H * 2 * BOOM_Y * 1e-6
    S_v = 2 * 0.5 * (FIN_ROOT + FIN_TIP) * FIN_H * 1e-6
    l_v = (x_fin_le_root + 0.25 * (FIN_ROOT + FIN_TIP) / 2 + 0.5 * (FIN_ROOT - FIN_TIP) / 2) - X_CG
    V_H = S_h * (L_H / 1000) / (S_W * C_W)
    V_V = S_v * (l_v / 1000) / (S_W * B_W)
    # static margin estimate (wing + tail, pod destabilising ~ -0.08 c)
    a_w = 4.8; AR_h = (2 * BOOM_Y) / C_H; a_h = 2 * math.pi * AR_h / (AR_h + 2) * 0.9
    deda = 2 * a_w / (math.pi * (B_W ** 2 / S_W))
    x_np = 0.25 + 0.9 * V_H * (a_h / a_w) * (1 - deda) - 0.08
    sm = x_np - 0.28
    # clearances
    gap_push_lift = (BOOM_Y - R_LIFT) - R_PUSH
    gap_rearlift_stab = x_stab_le - (X_W + X_ROTOR_R + R_LIFT)
    gap_rearlift_te = (X_W + X_ROTOR_R - R_LIFT) - (X_W + C_W * 1000)
    gap_frontlift_le = X_W - (X_W + X_ROTOR_F + R_LIFT)
    rotor_ctr = X_W + 0.5 * (X_ROTOR_F + X_ROTOR_R)
    # tail group mass (PLA 0.8 skin + 5 % gyroid, carbon booms)
    PLA = 1.24                                               # g/cm3
    def pla_part(chord_mm, span_mm, skin_mm=0.8, infill=0.05, t_over_c=0.10):
        skin_cm3 = 2.05 * chord_mm * span_mm * skin_mm * 1e-3           # perimeter ~2.05c, skin both faces
        interior_cm3 = 0.685 * t_over_c * chord_mm * chord_mm * span_mm * 1e-3
        return (skin_cm3 + infill * interior_cm3) * PLA
    m_boom = 2 * math.pi / 4 * (BOOM_OD ** 2 - BOOM_ID ** 2) * boom_len * 1.6e-3
    m_stab = pla_part(C_H, 2 * BOOM_Y)
    m_fins = 2 * pla_part((FIN_ROOT + FIN_TIP) / 2, FIN_H)
    m_mounts = 80.0
    info = {
        "frame": "pod frame: nose x=0, +X aft, +Z up",
        "layout": {"wing_LE_x": X_W, "cg_x": X_CG, "boom_y": BOOM_Y, "boom_z": round(BOOM_Z, 1), "boom_x": [round(x_boom0, 1), round(x_boom1, 1)],
                   "boom_length_mm": round(boom_len, 1), "lift_rotor_x_pod_frame": [round(X_W + X_ROTOR_F, 1), round(X_W + X_ROTOR_R, 1)],
                   "lift_rotor_x_wing_frame": [X_ROTOR_F, X_ROTOR_R], "rotor_rectangle_centre_x": round(rotor_ctr, 1),
                   "stab_LE_x": round(x_stab_le, 1), "stab_chord": C_H, "stab_span": 2 * BOOM_Y, "stab_incidence_deg": STAB_INCIDENCE_DEG,
                   "fin_root_LE_x": round(x_fin_le_root, 1), "fin_root_tip_height": [FIN_ROOT, FIN_TIP, FIN_H]},
        "coefficients": {"S_h_m2": round(S_h, 4), "l_h_mm": L_H, "V_H": round(V_H, 3), "S_v_total_m2": round(S_v, 4), "l_v_mm": round(l_v, 1), "V_V": round(V_V, 4),
                         "AR_h": round(AR_h, 1), "static_margin_est_frac_c": round(sm, 2)},
        "clearances_mm": {"pusher_disc_to_rear_lift_disc_lateral": round(gap_push_lift, 1), "rear_lift_disc_to_stab_LE": round(gap_rearlift_stab, 1),
                          "rear_lift_disc_behind_wing_TE": round(gap_rearlift_te, 1), "front_lift_disc_ahead_of_wing_LE": round(gap_frontlift_le, 1),
                          "stab_LE_behind_pusher_plane": round(x_stab_le - X_PROP, 1), "rotor_centre_minus_cg": round(rotor_ctr - X_CG, 1)},
        "mass_g": {"booms_carbon": round(m_boom), "hstab_PLA": round(m_stab), "fins_PLA": round(m_fins), "mounts_saddles": m_mounts,
                   "tail_group_total": round(m_boom + m_stab + m_fins + m_mounts), "budget_was": 400,
                   "aircraft_total_est": round(MASS_V3 - 400 + (m_boom + m_stab + m_fins + m_mounts) + (1344 - 900))},
    }
    (OUT / "tail_v1.json").write_text(json.dumps(info, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps(info, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
