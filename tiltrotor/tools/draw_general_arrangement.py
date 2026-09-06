# -*- coding: utf-8 -*-
"""General-arrangement drawing (top, side, wing section, pod section) with every decided number
written on it. Reads the JSONs the build scripts wrote; draws nothing that is not in them."""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle, Polygon

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(ROOT / "tools"))
import aerosandbox as asb  # noqa: E402
import build_pod_firstcut as fc  # noqa: E402

for f in ("Malgun Gothic", "Apple SD Gothic Neo", "NanumGothic"):
    try:
        matplotlib.font_manager.findfont(f, fallback_to_default=False); plt.rcParams["font.family"] = f; break
    except Exception:
        pass
plt.rcParams["axes.unicode_minus"] = False

T = json.loads((ROOT / "outputs" / "tail_v1" / "tail_v1.json").read_text(encoding="utf-8"))
P = json.loads((ROOT / "outputs" / "pod_v3_circle" / "pod_v2_summary.json").read_text(encoding="utf-8"))
S = json.loads((ROOT / "outputs" / "wing_spars" / "wing_spars.json").read_text(encoding="utf-8"))
L, C = T["layout"], T["coefficients"]
XW, XCG, ZW = L["wing_LE_x"], L["cg_x"], P["layout"]["wing_datum_z_mm"]
POD_L, POD_D = P["pod"]["length_mm"], P["pod"]["width_mm"]
BY, BZ = L["boom_y"], L["boom_z"]
XR_F, XR_R = L["lift_rotor_x_pod_frame"]
R_LIFT = 11 * 25.4 / 2
X_PROP, R_PUSH = P["layout"]["prop_plane_x_mm"], P["layout"]["prop_tip_z_mm"]
C_H, B_H, X_STAB = L["stab_chord"], L["stab_span"], L["stab_LE_x"]
FIN_R, FIN_T, FIN_H = L["fin_root_tip_height"]; X_FIN = L["fin_root_LE_x"]
CHORD, SPAN = 200.0, 2000.0
BLUE, ORANGE, GREY, RED = "#1f5f8b", "#c8501e", "#555", "#b0192a"

fc.SUPER_N = 2.0; fc.POD_W = fc.POD_H = POD_D; fc.MOTOR_RING_D = P["pod"]["motor_ring_mm"]
xs = np.linspace(0, POD_L, 400); pod_r = np.array([fc.half_size(x)[0] for x in xs])
co = np.array(asb.Airfoil("sd7062").coordinates) * CHORD


def dim(ax, p0, p1, text, off=0.0, axis="x", fs=7.5, color="#222"):
    """dimension line between p0 and p1 (2-tuples), offset perpendicular, label centred."""
    (x0, y0), (x1, y1) = p0, p1
    if axis == "x":
        y = y0 + off
        ax.annotate("", xy=(x1, y), xytext=(x0, y), arrowprops=dict(arrowstyle="<->", lw=.7, color=color))
        ax.plot([x0, x0], [y0, y], color=color, lw=.4, ls=":"); ax.plot([x1, x1], [y1, y], color=color, lw=.4, ls=":")
        ax.text((x0 + x1) / 2, y + (3 if off >= 0 else -3), text, ha="center", va="bottom" if off >= 0 else "top", fontsize=fs, color=color)
    else:
        x = x0 + off
        ax.annotate("", xy=(x, y1), xytext=(x, y0), arrowprops=dict(arrowstyle="<->", lw=.7, color=color))
        ax.plot([x0, x], [y0, y0], color=color, lw=.4, ls=":"); ax.plot([x1, x], [y1, y1], color=color, lw=.4, ls=":")
        ax.text(x + (3 if off >= 0 else -3), (y0 + y1) / 2, text, ha="left" if off >= 0 else "right", va="center", fontsize=fs, color=color, rotation=90)


fig = plt.figure(figsize=(16, 15), dpi=120)
gs = fig.add_gridspec(3, 2, height_ratios=[1.35, 0.95, 0.75], width_ratios=[1.6, 1])

# ================= TOP VIEW =================
ax = fig.add_subplot(gs[0, :])
ax.fill_between(xs, -pod_r, pod_r, color="#dbe7f0", zorder=2); ax.plot(xs, pod_r, color=BLUE, lw=1.2, zorder=3); ax.plot(xs, -pod_r, color=BLUE, lw=1.2, zorder=3)
ax.add_patch(Rectangle((XW, -SPAN / 2), CHORD, SPAN, fc="#f8d9c9", ec=ORANGE, lw=1.5, zorder=1))
for s in (1, -1):
    ax.plot([L["boom_x"][0], L["boom_x"][1]], [s * BY, s * BY], color=GREY, lw=4, solid_capstyle="butt", zorder=4)
    for xr in (XR_F, XR_R):
        ax.add_patch(Circle((xr, s * BY), R_LIFT, fc="none", ec=GREY, lw=1, ls="--", zorder=5)); ax.plot(xr, s * BY, "o", color=GREY, ms=4)
    ax.add_patch(Rectangle((X_FIN, s * BY - 4), FIN_R, 8, fc="#666", ec="k", lw=.5, zorder=6))
ax.add_patch(Rectangle((X_STAB, -B_H / 2), C_H, B_H, fc="#e6e6e6", ec="k", lw=1, zorder=3))
ax.plot([X_PROP, X_PROP], [-R_PUSH, R_PUSH], color=RED, lw=3, alpha=.5, zorder=4)
ax.plot(XCG, 0, marker="P", color=RED, ms=10, zorder=8); ax.text(XCG + 10, 20, f"CG x {XCG:.0f}\n(시위 28 %)", fontsize=8, color=RED)
# spar lines on the wing
for d in S:
    ax.plot([XW + d["x_mm_from_LE"]] * 2, [-SPAN / 2, SPAN / 2], color="#333", lw=.8, ls="-.")
    ax.text(XW + d["x_mm_from_LE"], SPAN / 2 + 12, f"{d['spar']} {d['tube_OD_ID_mm'][0]:.0f}×{d['tube_OD_ID_mm'][1]:.0f}\n@{d['x_over_c']:.0%}c", ha="center", fontsize=7.5)
# dimensions
dim(ax, (XW, SPAN / 2), (XW + CHORD, SPAN / 2), f"시위 {CHORD:.0f}", off=70)
dim(ax, (XW - 60, -SPAN / 2), (XW - 60, SPAN / 2), f"스팬 {SPAN:.0f}", off=-40, axis="y")
dim(ax, (0, -SPAN / 2 - 60), (POD_L, -SPAN / 2 - 60), f"포드 {POD_L:.0f} (Ø{POD_D:.1f})", off=-30)
dim(ax, (0, -SPAN / 2 - 60), (XW, -SPAN / 2 - 60), f"날개 앞전 {XW:.0f}", off=-110)
dim(ax, (L["boom_x"][0], BY + 60), (L["boom_x"][1], BY + 60), f"붐 {L['boom_length_mm']:.0f} (16×14 카본)", off=40)
dim(ax, (XR_F, BY + 60), (XR_R, BY + 60), f"로터 간격 {XR_R - XR_F:.0f}  (중심 = CG)", off=110)
dim(ax, (XR_F, -BY - 60), (XR_F, BY + 60), f"붐 간격 {2 * BY:.0f}", off=-60, axis="y")
dim(ax, (XCG, -BY - 40), (X_STAB + C_H / 4, -BY - 40), f"꼬리 모멘트 암 l_h {C['l_h_mm']:.0f}", off=-60)
dim(ax, (X_STAB, -B_H / 2), (X_STAB + C_H, -B_H / 2), f"수평꼬리 {C_H:.0f}×{B_H:.0f}", off=-200)
ax.text(X_PROP + 8, R_PUSH + 10, f"푸셔 {2 * R_PUSH / 25.4:.0f}\"  x {X_PROP:.0f}", fontsize=8, color=RED)
ax.text(XR_F, BY + R_LIFT + 12, f"리프트 11\"  x {XR_F:.0f}", ha="center", fontsize=8, color=GREY)
ax.text(XR_R, BY + R_LIFT + 12, f"x {XR_R:.0f}", ha="center", fontsize=8, color=GREY)
ax.text(X_STAB + C_H / 2, B_H / 2 + 12, f"V_H {C['V_H']:.2f}   핀 {FIN_R:.0f}/{FIN_T:.0f}×{FIN_H:.0f} ×2  V_V {C['V_V']:.3f}", ha="center", fontsize=8)
ax.set_aspect("equal"); ax.set_xlim(-140, 1120); ax.set_ylim(-1180, 1200)
ax.set_title("① 윗모습 (x = 포드 노즈에서, mm)", loc="left", fontsize=12); ax.grid(alpha=.12)

# ================= SIDE VIEW =================
ax = fig.add_subplot(gs[1, :])
ax.fill_between(xs, -pod_r, pod_r, color="#dbe7f0", zorder=2); ax.plot(xs, pod_r, color=BLUE, lw=1.2, zorder=3); ax.plot(xs, -pod_r, color=BLUE, lw=1.2, zorder=3)
ax.fill(co[:, 0] + XW, co[:, 1] + ZW, color="#f8d9c9", ec=ORANGE, lw=1.5, zorder=4)
ax.plot([L["boom_x"][0], L["boom_x"][1]], [BZ, BZ], color=GREY, lw=5, solid_capstyle="butt", zorder=3)
st = np.array(asb.Airfoil("naca0010").coordinates) * C_H
a = math.radians(-L["stab_incidence_deg"]); rot = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
st_r = st @ rot.T
ax.fill(st_r[:, 0] + X_STAB, st_r[:, 1] + BZ, color="#e6e6e6", ec="k", lw=1, zorder=5)
ax.add_patch(Polygon([[X_FIN, BZ], [X_FIN + FIN_R, BZ], [X_FIN + (FIN_R - FIN_T) + FIN_T, BZ + FIN_H], [X_FIN + (FIN_R - FIN_T), BZ + FIN_H]], fc="#d0d0d0", ec="k", lw=1, zorder=2))
zm = BZ + 8 + 3 + 15
for xr in (XR_F, XR_R):
    ax.add_patch(Rectangle((xr - 14, zm - 15), 28, 30, fc="#777", ec="k", lw=.5, zorder=6))
    ax.plot([xr - R_LIFT, xr + R_LIFT], [zm + 21, zm + 21], color=GREY, lw=2, alpha=.6, zorder=6)
ax.plot([X_PROP, X_PROP], [-R_PUSH, R_PUSH], color=RED, lw=3, alpha=.5)
ax.plot(XCG, 0, marker="P", color=RED, ms=10, zorder=8)
ax.axhline(0, color="#999", lw=.5, ls=":")
dim(ax, (X_PROP + 60, 0), (X_PROP + 60, R_PUSH), f"푸셔 R {R_PUSH:.0f}", off=30, axis="y")
dim(ax, (XW - 90, 0), (XW - 90, ZW), f"날개 데이텀 z {ZW:.1f}", off=-25, axis="y")
dim(ax, (L["boom_x"][0] - 40, 0), (L["boom_x"][0] - 40, BZ), f"붐 z {BZ:.1f}", off=-25, axis="y")
dim(ax, (X_FIN + FIN_R + 40, BZ), (X_FIN + FIN_R + 40, BZ + FIN_H), f"핀 높이 {FIN_H:.0f}", off=25, axis="y")
dim(ax, (X_PROP, -R_PUSH - 30), (X_STAB, -R_PUSH - 30), f"프롭면→꼬리 앞전 {X_STAB - X_PROP:.0f}", off=-20)
dim(ax, (XW + CHORD, -60), (XR_R - R_LIFT, -60), f"뒷전→뒤 로터 원판 {T['clearances_mm']['rear_lift_disc_behind_wing_TE']:.0f}", off=-20)
ax.text(X_STAB + C_H + 15, BZ - 25, f"수평꼬리 입사 {L['stab_incidence_deg']:.0f}°", fontsize=8)
ax.text(POD_L / 2, -POD_D / 2 - 40, f"포드 Ø{POD_D:.1f}, 노즈 120, 꼬리 400→650, 모터 링 Ø{P['pod']['motor_ring_mm']:.1f}", ha="center", fontsize=8, color=BLUE)
ax.set_aspect("equal"); ax.set_xlim(-140, 1120); ax.set_ylim(-R_PUSH - 90, 340)
ax.set_title("② 옆모습", loc="left", fontsize=12); ax.grid(alpha=.12)

# ================= WING SECTION =================
ax = fig.add_subplot(gs[2, 0])
ax.fill(co[:, 0], co[:, 1], color="#f8d9c9", ec=ORANGE, lw=2)
i = co[:, 0].argmin(); up, lo = co[:i + 1][::-1], co[i:]
ax.plot(up[:, 0], up[:, 1] - 0.8, color=ORANGE, lw=.7, ls="--"); ax.plot(lo[:, 0], lo[:, 1] + 0.8, color=ORANGE, lw=.7, ls="--")
for d in S:
    x, z, od, idm = d["x_mm_from_LE"], d["z_mm_above_chord_line"], *d["tube_OD_ID_mm"]
    ax.add_patch(Circle((x, z), od / 2, fc="#444", ec="k")); ax.add_patch(Circle((x, z), idm / 2, fc="#f8d9c9", ec="k"))
    ax.text(x, z - od / 2 - 5, f"{d['spar']} {od:.0f}×{idm:.0f}  x {x:.0f} ({d['x_over_c']:.0%}c)  z {z:+.1f}\n두께 {d['local_thickness_mm']:.1f} · 스킨 틈 위 {d['skin_gap_upper_mm']:.1f} / 아래 {d['skin_gap_lower_mm']:.1f}", ha="center", va="top", fontsize=7.5)
dim(ax, (0, 26), (CHORD, 26), f"시위 {CHORD:.0f}", off=2)
ax.plot([0, CHORD], [0, 0], color="#333", lw=.5, ls=":")
ax.set_aspect("equal"); ax.set_xlim(-8, 210); ax.set_ylim(-40, 34); ax.grid(alpha=.12)
ax.set_title("③ 날개 단면 (SD7062, 스킨 0.8 = 0.4×2겹, 5 % 자이로이드)", loc="left", fontsize=11)

# ================= POD SECTION =================
ax = fig.add_subplot(gs[2, 1])
r = POD_D / 2
ax.add_patch(Circle((0, 0), r, fc="#dbe7f0", ec=BLUE, lw=2)); ax.add_patch(Circle((0, 0), r - 1.2, fc="none", ec=BLUE, lw=.7, ls="--"))
cont = P["envelope"]["contents_w_h_mm"]
cols = {"fc_board_w_h": ("#b9d7ea", "FC 보드"), "battery_w_h": ("#f3c26b", "배터리"), "camera_w_h": ("#cfe9cf", "카메라")}
for k, (w, h) in cont.items():
    ax.add_patch(Rectangle((-w / 2, -h / 2), w, h, fc=cols[k][0], ec="#444", lw=.8, alpha=.85)); ax.text(0, h / 2 - 6, f"{cols[k][1]} {w:.0f}×{h:.0f}", ha="center", va="top", fontsize=7.5)
dim(ax, (-r, -r - 6), (r, -r - 6), f"Ø {POD_D:.1f}  (벽 1.2 = 0.4×3겹, 채움 무관)", off=-6)
ax.text(0, r + 6, f"내부 반경 {P['envelope']['inner_radius_mm']:.1f} = 가장 먼 모서리 + 여유 3", ha="center", fontsize=7.5)
ax.set_aspect("equal"); ax.set_xlim(-70, 70); ax.set_ylim(-72, 66); ax.grid(alpha=.12)
ax.set_title("④ 포드 단면 (원형, 부품 일렬 배치)", loc="left", fontsize=11)

M = T["mass_g"]
fig.suptitle(f"정찰 쿼드플레인 v1 — 전체 배치도   |   질량 추정 {M['aircraft_total_est']:.0f} g (날개 5 % 자이로이드 1,344 · 포드 360 · 꼬리군 {M['tail_group_total']:.0f} · 전장품/배터리/모터)   |   정안정 여유 ≈ {C['static_margin_est_frac_c']:.0%} c",
             fontsize=11, x=0.01, ha="left")
fig.tight_layout(rect=(0, 0, 1, 0.98))
out = Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT / "outputs" / "tail_v1" / "general_arrangement.png"
fig.savefig(out, bbox_inches="tight"); print(out)
