# -*- coding: utf-8 -*-
"""Three-view comparison of the old placeholder tail (Fusion v33, measured) and tail v3 slim (v45, gen_fusion_tail_v3).
Writes outputs/tail_v3_views.png. Frame: Y aft, x span, z up (mm)."""
import math, sys
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle, Circle
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import draw_tail_v2 as D  # noqa: E402  (old-tail panels + helpers)
import gen_fusion_tail_v3 as G3  # noqa: E402

plt.rcParams["font.family"] = "Malgun Gothic"; plt.rcParams["axes.unicode_minus"] = False
INK, NEW, CTRL, SV = D.INK, D.NEW, D.CTRL, "#f4e2c8"


def side_v3(ax):
    ax.add_patch(Rectangle((65, -8.7), G3.BOOM_Y1 - 65, 18, fc="#d9d9d9", ec=INK, lw=0.8))
    ax.add_patch(Polygon([(G3.BOOM_Y1, -8.7), (G3.BOOM_Y1, 9.3), (G3.CONE_END, 0.3)], closed=True, fc="#d9d9d9", ec=INK, lw=0.8))
    fin = [(G3.FIN_LE_B, G3.FIN_ZB), (G3.FIN_LE_T, G3.FIN_ZT), (G3.TE, G3.FIN_ZT - (G3.TE - G3.SPAR_Y) * math.tan(math.radians(1))), (G3.TE, G3.FIN_ZB)]
    ax.add_patch(Polygon(fin, closed=True, fc="#dbe7ee", ec=NEW, lw=1.2))
    ax.add_patch(Rectangle((G3.HINGE - 3.05, G3.RUD_Z0), G3.TE - G3.HINGE + 3.05, G3.RUD_Z1 - G3.RUD_Z0, fc="none", ec=CTRL, lw=1.0, ls="--"))
    ax.add_patch(Polygon(D.naca_outline(100, 958.5, 262.2, t=0.12, te=2.5), closed=True, fc="#dbe7ee", ec=NEW, lw=1.2))
    (sy0, sz0), (sy1, sz1) = [(G3.line_pt(f, z), z) for f, z in G3.FIN_SPAR]
    ax.plot([sy0, sy1], [sz0, sz1], color=INK, lw=2.0, alpha=0.5)
    (cy0, cz0), (cy1, cz1) = [(G3.line_pt(f, z), z) for f, z in G3.ELEV_CH]
    ax.plot([cy0, cy1], [cz0, cz1], color=CTRL, lw=0.8, ls=":")
    ax.plot([G3.RUD_SV["y"] + 12, G3.HINGE - 4], [G3.RUD_CH_Z, G3.RUD_CH_Z], color=CTRL, lw=0.8, ls=":")
    e, r = G3.ELEV_SV, G3.RUD_SV
    ax.add_patch(Rectangle((e["y"] - G3.SVH / 2, e["z"] - G3.SVL / 2), G3.SVH, G3.SVL, fc=SV, ec=CTRL, lw=0.8))
    ax.add_patch(Rectangle((r["y"] - G3.SVL / 2, r["z"] - G3.SVH / 2), G3.SVL, G3.SVH, fc=SV, ec=CTRL, lw=0.8))
    ax.annotate("5 g 서보 2개, 핀 뿌리 속 (안쪽 해치)", (r["y"], r["z"] + 12), (900, 70), fontsize=8, color=CTRL, arrowprops=dict(arrowstyle="-", color=CTRL, lw=0.6))
    ax.annotate("Ø18 붐 연장 → 원뿔 캡", (G3.BOOM_Y1 + 20, 6), (1040, -45), fontsize=8, color=NEW, arrowprops=dict(arrowstyle="-", color=NEW, lw=0.6))
    ax.annotate("LE 스윕 17.8°, 뿌리 150 / 끝 70", (940, 150), (858, 190), fontsize=8, color=NEW, arrowprops=dict(arrowstyle="-", color=NEW, lw=0.6))
    ax.annotate("Ø5 스파 33 % 선(기울임)", (sy1 - 5, 200), (1062, 150), fontsize=8, color=INK, arrowprops=dict(arrowstyle="-", color=INK, lw=0.6))
    ax.annotate("러더 z 22~244", (1040, 244), (1066, 205), fontsize=8, color=CTRL, arrowprops=dict(arrowstyle="-", color=CTRL, lw=0.6))


def rear_v3(ax):
    for s in (1, -1):
        ax.add_patch(Circle((s * 420, 0.3), 9, fc="#d9d9d9", ec=INK, lw=0.6))
        fin = [(s * 420 - 9.0, 2.0), (s * 420 + 9.0, 2.0), (s * 420 + 4.2, 259), (s * 420 - 4.2, 259)]
        ax.add_patch(Polygon(fin, closed=True, fc="#dbe7ee", ec=NEW, lw=0.8))
    ax.add_patch(Rectangle((-440, 256), 880, 12, fc="#dbe7ee", ec=NEW, lw=1.2))


def top_v3(ax):
    for s in (1, -1):
        ax.add_patch(Rectangle((65, s * 420 - 9), G3.BOOM_Y1 - 65, 18, fc="#d9d9d9", ec=INK, lw=0.6))
        ax.add_patch(Polygon([(G3.BOOM_Y1, s * 420 - 9), (G3.BOOM_Y1, s * 420 + 9), (G3.CONE_END, s * 420)], closed=True, fc="#d9d9d9", ec=INK, lw=0.6))
        ax.add_patch(Rectangle((G3.FIN_LE_B, s * 420 - 9), G3.FIN_C_R, 18, fc="#dbe7ee", ec=NEW, lw=0.6, alpha=0.7))
    D.top_new(ax)


def main():
    fig, axs = plt.subplots(2, 3, figsize=(15, 8.2), gridspec_kw=dict(width_ratios=[1.15, 1.6, 1.25]))
    rows = (("구 꼬리 (v33, 측정)", (D.side_old, D.top_old, D.rear_old), D.OLD), ("꼬리 v3 슬림 (v45)", (side_v3, top_v3, rear_v3), NEW))
    for r, (name, fs, col) in enumerate(rows):
        for cax, f, lims, labels, title in zip(axs[r], fs, ((850, 1130, -80, 320), (850, 1130, -560, 560), (-520, 520, -80, 320)),
                                               (("Y (뒤로) mm", "z mm"), ("Y mm", "x (스팬) mm"), ("x mm", "z mm")), ("측면", "평면", "후면")):
            f(cax); cax.set_xlim(lims[0], lims[1]); cax.set_ylim(lims[2], lims[3]); cax.set_aspect("equal")
            cax.set_xlabel(labels[0], fontsize=8); cax.set_ylabel(labels[1], fontsize=8); cax.tick_params(labelsize=7); cax.grid(True, lw=0.3, alpha=0.5)
            cax.set_title("%s — %s" % (name, title), fontsize=10, color=col)
    fig.suptitle("Π-테일 v3 슬림: 포드 없이 서보를 핀 뿌리에, 붐이 핀 밑을 지나 원뿔로 끝남 (스팬 x, 뒤로 Y, 위 z)", fontsize=12)
    fig.tight_layout(); out = ROOT / "outputs" / "tail_v3_views.png"; fig.savefig(out, dpi=140); print("wrote", out)


if __name__ == "__main__":
    main()
