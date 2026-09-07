# -*- coding: utf-8 -*-
"""Three-view comparison of the old placeholder tail (Fusion v33, measured) and tail v2 (v38, from gen_fusion_tail_v2).
Writes outputs/tail_v2_views.png. Frame: Y aft, x span, z up (mm)."""
import math, sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import gen_fusion_tail_v2 as G  # noqa: E402

plt.rcParams["font.family"] = "Malgun Gothic"; plt.rcParams["axes.unicode_minus"] = False
INK, OLD, NEW, POD, CTRL = "#3a3a3a", "#b04a3a", "#2f6f8f", "#8aa9b8", "#d98c3a"


def naca_outline(chord, xle, zc, t=0.12, te=2.5, n=60, vertical=False, x0=0.0):
    xs = 0.5 * (1 - np.cos(np.linspace(0, math.pi, n)))
    th = 5 * t * (0.2969 * np.sqrt(xs) - 0.1260 * xs - 0.3516 * xs**2 + 0.2843 * xs**3 - 0.1015 * xs**4) * chord
    th = np.maximum(th, te / 2 * xs**3)
    up = np.column_stack([xle + xs * chord, zc + th]); lo = np.column_stack([xle + xs * chord, zc - th])[::-1]
    return np.vstack([up, lo])


def fillet_corner(P, d1, d2, R, n=12):
    T1, M, T2 = G.corner_cut(P, d1, d2, R)
    d1 = np.asarray(d1, float); d1 /= np.linalg.norm(d1); d2 = np.asarray(d2, float); d2 /= np.linalg.norm(d2)
    th = math.acos(float(d1 @ d2)); b = d1 + d2; b /= np.linalg.norm(b); C = np.asarray(P, float) + b * R / math.sin(th / 2)
    a1 = math.atan2(T1[1] - C[1], T1[0] - C[0]); a2 = math.atan2(T2[1] - C[1], T2[0] - C[0])
    if a2 - a1 > math.pi: a2 -= 2 * math.pi
    if a1 - a2 > math.pi: a1 -= 2 * math.pi
    return [(C[0] + R * math.cos(a), C[1] + R * math.sin(a)) for a in np.linspace(a1, a2, n)]


def superellipse(cx, cz, a, b, n=2.5, k=64):
    return G.superellipse(cx, cz, a, b, n, k)


def side_old(ax):
    ax.add_patch(Rectangle((65, -8.7), 955, 18, fc="#d9d9d9", ec=INK, lw=0.8))                         # boom
    fin = [(950.3, 15), (976.3, 240), (978.6, 258), (985.4, 265), (992.7, 270), (1000, 272.3), (1031.7, 270), (1045.2, 265), (1058.5, 258), (1058.5, 0.3), (950.3, 0.3)]
    ax.add_patch(Polygon(fin, closed=True, fc="#f2dcd7", ec=OLD, lw=1.2))
    ax.add_patch(Rectangle((1025.9, 11.3), 32.6, 243.9, fc="none", ec=CTRL, lw=1.0, ls="--"))         # rudder
    ax.add_patch(Rectangle((935, -26), 91, 61, fc="#e6e6e6", ec=OLD, lw=1.0))                          # servo pod box
    ax.add_patch(Rectangle((948.5, -11.7), 71.5, 24, fc="none", ec=OLD, lw=0.8))                       # boom sleeve
    ax.add_patch(Polygon(naca_outline(100, 958.5, 262, t=0.10, te=0.3), closed=True, fc="#f2dcd7", ec=OLD, lw=1.2))
    ax.add_patch(Rectangle((988.8, 273.3), 22.4, 12, fc="#ffd6d6", ec=OLD, lw=1.0))                     # stale servo box on the stab
    ax.add_patch(Rectangle((1030.6, 262.8), 12.7, 12.6, fc="none", ec=CTRL, lw=0.8))                    # horn above the stab
    ax.annotate("서보 박스가 수평꼬리 위에", (1000, 285), (860, 305), fontsize=8, color=OLD, arrowprops=dict(arrowstyle="-", color=OLD, lw=0.6))
    ax.annotate("핀 캡 5 mm 돌출", (1000, 272), (1062, 235), fontsize=8, color=OLD, arrowprops=dict(arrowstyle="-", color=OLD, lw=0.6))
    ax.annotate("각진 서보 박스 26×61×91", (980, -26), (880, -55), fontsize=8, color=OLD, arrowprops=dict(arrowstyle="-", color=OLD, lw=0.6))
    ax.annotate("뒷전 0.2 mm\n칼날", (1058.5, 130), (1066, 140), fontsize=8, color=OLD, arrowprops=dict(arrowstyle="-", color=OLD, lw=0.6))


def side_new(ax):
    ax.add_patch(Rectangle((65, -8.7), 955, 18, fc="#d9d9d9", ec=INK, lw=0.8))
    top = [(y, zc + h / 2) for (y, w, h, zc) in G.POD] + [G.POD_END]
    bot = [(y, zc - h / 2) for (y, w, h, zc) in G.POD][::-1]
    ax.add_patch(Polygon(top + bot, closed=True, fc=POD, ec=NEW, lw=1.0, alpha=0.6))
    corner = fillet_corner((G.FIN_LE_B, G.FIN_ZB), (1.0, 0.0), (G.FIN_LE_T - G.FIN_LE_B, G.FIN_ZT - G.FIN_ZB), G.FIN_CORNER_R)
    fin = corner + [(G.FIN_LE_T, G.FIN_ZT), (G.TE, G.FIN_ZT - (G.TE - G.SPAR_Y) * math.tan(math.radians(1))), (G.TE, G.FIN_ZB)]
    ax.add_patch(Polygon(fin, closed=True, fc="#dbe7ee", ec=NEW, lw=1.2))
    ax.add_patch(Rectangle((G.HINGE - 3.1, G.RUD_Z0), G.TE - G.HINGE + 3.1, G.RUD_Z1 - G.RUD_Z0, fc="none", ec=CTRL, lw=1.0, ls="--"))
    ax.add_patch(Polygon(naca_outline(100, 958.5, 262.2, t=0.12, te=2.5), closed=True, fc="#dbe7ee", ec=NEW, lw=1.2))
    ax.plot([G.SPAR_Y, G.SPAR_Y], [G.FIN_SPAR_Z0, G.FIN_SPAR_Z1], color=INK, lw=2.0, alpha=0.5)
    ax.plot([G.CH_Y, G.CH_Y], [30, 250], color=CTRL, lw=0.8, ls=":")
    ax.annotate("유선형 붐 끝 포드 30×52, Y 893~1088\n(엘리베이터 서보 위·러더 서보 뒤)", (1000, -18), (858, -62), fontsize=8, color=NEW, arrowprops=dict(arrowstyle="-", color=NEW, lw=0.6))
    ax.annotate("LE 스윕 9.7°\n복부 35 mm\n모서리 R20", (945, -20), (858, 90), fontsize=8, color=NEW, arrowprops=dict(arrowstyle="-", color=NEW, lw=0.6))
    ax.annotate("핀 상단은 수평꼬리\n아래 포켓 속", (1000, 259), (1062, 285), fontsize=8, color=NEW, arrowprops=dict(arrowstyle="-", color=NEW, lw=0.6))
    ax.annotate("러더 z 32~244\n(엘리베이터 하강 경로 아래)", (1040, 244), (1066, 205), fontsize=8, color=CTRL, arrowprops=dict(arrowstyle="-", color=CTRL, lw=0.6))
    ax.annotate("뒷전 2.5 mm\n라운드 R1.15", (1058.5, 120), (1066, 130), fontsize=8, color=NEW, arrowprops=dict(arrowstyle="-", color=NEW, lw=0.6))


def top_old(ax):
    for s in (1, -1):
        ax.add_patch(Rectangle((935, s * 420 - 13), 91, 26, fc="#e6e6e6", ec=OLD, lw=0.8))
        ax.add_patch(Rectangle((948.5, s * 420 - 5), 110, 10, fc="#f2dcd7", ec=OLD, lw=0.8))
    stab = [(958.5, 0), (978.5, 425), (1058.5, 425), (1058.5, -425), (978.5, -425)]
    ax.add_patch(Polygon(stab, closed=True, fc="#f2dcd7", ec=OLD, lw=1.2))
    for s in (1, -1): ax.add_patch(Rectangle((1025.9, s * 10.5 if s > 0 else -415.5), 32.6, 405, fc="none", ec=CTRL, lw=0.8, ls="--"))
    ax.annotate("각진 팁, 핀 면과 같은 폭", (1058.5, 425), (1075, 470), fontsize=8, color=OLD, arrowprops=dict(arrowstyle="-", color=OLD, lw=0.6))


def top_new(ax):
    le_t = G.STAB_LE0 + G.STAB_LE_SLOPE * G.STAB_XT
    for s in (1, -1):
        pts = [(y, s * 420 + w / 2 * s) for (y, w, h, zc) in G.POD] + [(G.POD_END[0], s * 420)] + [(y, s * 420 - w / 2 * s) for (y, w, h, zc) in G.POD][::-1]
        ax.add_patch(Polygon(pts, closed=True, fc=POD, ec=NEW, lw=0.8, alpha=0.6))
    right = fillet_corner((le_t, G.STAB_XT), (1.0, 0.0), (G.STAB_LE0 - le_t, -G.STAB_XT), G.STAB_TIP_R)      # (Y, x) plane: corner at (le_t, 440)
    left = [(y, -x) for (y, x) in right][::-1]
    stab = right + [(G.TE, G.STAB_XT), (G.TE, -G.STAB_XT)] + left + [(G.STAB_LE0, 0.0)]
    ax.add_patch(Polygon(stab, closed=True, fc="#dbe7ee", ec=NEW, lw=1.2))
    for s in (1, -1):
        ax.add_patch(Rectangle((G.HINGE - 3.2, min(s * G.ELEV_X0, s * G.ELEV_X1)), G.TE - G.HINGE + 3.2, G.ELEV_X1 - G.ELEV_X0, fc="none", ec=CTRL, lw=0.8, ls="--"))
        ax.plot([G.FIN_LE_B, G.TE], [s * 420, s * 420], color=NEW, lw=0.6, ls=":")
    ax.plot([G.SPAR_Y, G.SPAR_Y], [-425, 425], color=INK, lw=2.0, alpha=0.5)
    ax.annotate("팁이 핀 밖으로 15 mm, 앞 모서리 R25", (le_t + 10, 440), (1075, 480), fontsize=8, color=NEW, arrowprops=dict(arrowstyle="-", color=NEW, lw=0.6))
    ax.annotate("Ø5 카본 스파 (x ±425)", (1002.5, -300), (960, -520), fontsize=8, color=INK, arrowprops=dict(arrowstyle="-", color=INK, lw=0.6))


def rear_old(ax):
    for s in (1, -1):
        ax.add_patch(Rectangle((s * 420 - 13, -26), 26, 61, fc="#e6e6e6", ec=OLD, lw=0.8))
        ax.add_patch(Rectangle((s * 420 - 5, 0.3), 10, 272, fc="#f2dcd7", ec=OLD, lw=0.8))
        ax.add_patch(Rectangle((s * 420 - 11.4, 273.3), 22.8, 12, fc="#ffd6d6", ec=OLD, lw=0.8))
    ax.add_patch(Rectangle((-425, 257), 850, 10, fc="#f2dcd7", ec=OLD, lw=1.2))
    ax.add_patch(Rectangle((-429, -8.7), 18, 18, fc="#d9d9d9", ec=INK, lw=0.6)); ax.add_patch(Rectangle((411, -8.7), 18, 18, fc="#d9d9d9", ec=INK, lw=0.6))


def rear_new(ax):
    for s in (1, -1):
        w, h, zc = 30, 52, 10
        ax.add_patch(Polygon(superellipse(s * 420, zc, w / 2, h / 2), closed=True, fc=POD, ec=NEW, lw=0.8, alpha=0.6))
        fin = [(s * 420 - 7.2, -35), (s * 420 + 7.2, -35), (s * 420 + 4.5, 259), (s * 420 - 4.5, 259)]
        ax.add_patch(Polygon(fin, closed=True, fc="#dbe7ee", ec=NEW, lw=0.8))
        ax.add_patch(Rectangle((s * 420 - 9, -8.7), 18, 18, fc="#d9d9d9", ec=INK, lw=0.6))
    ax.add_patch(Rectangle((-440, 256), 880, 12, fc="#dbe7ee", ec=NEW, lw=1.2))


def main():
    fig, axs = plt.subplots(2, 3, figsize=(15, 8.2), gridspec_kw=dict(width_ratios=[1.15, 1.6, 1.25]))
    for r, (name, fs) in enumerate((("구 꼬리 (v33, 측정)", (side_old, top_old, rear_old)), ("꼬리 v2 (v38)", (side_new, top_new, rear_new)))):
        for cax, f, lims, labels, title in zip(axs[r], fs, ((850, 1110, -80, 320), (850, 1110, -560, 560), (-520, 520, -80, 320)),
                                               (("Y (뒤로) mm", "z mm"), ("Y mm", "x (스팬) mm"), ("x mm", "z mm")), ("측면", "평면", "후면")):
            f(cax); cax.set_xlim(lims[0], lims[1]); cax.set_ylim(lims[2], lims[3]); cax.set_aspect("equal")
            cax.set_xlabel(labels[0], fontsize=8); cax.set_ylabel(labels[1], fontsize=8); cax.tick_params(labelsize=7); cax.grid(True, lw=0.3, alpha=0.5)
            cax.set_title("%s — %s" % (name, title), fontsize=10, color=OLD if r == 0 else NEW)
    fig.suptitle("Π-테일 v2: 상용 쌍붐기 관례로 다시 그린 꼬리 (스팬 방향 x, 뒤로 Y, 위 z)", fontsize=12)
    fig.tight_layout()
    out = ROOT / "outputs" / "tail_v2_views.png"; fig.savefig(out, dpi=140); print("wrote", out)


if __name__ == "__main__":
    main()
