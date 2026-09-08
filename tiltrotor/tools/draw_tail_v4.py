# -*- coding: utf-8 -*-
"""Three-view comparison of the old placeholder tail (Fusion v33, measured) and tail v4 loop (v46, gen_fusion_tail_v4).
Writes outputs/tail_v4_views.png. Frame: Y aft, x span, z up (mm)."""
import math, sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle, Circle
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import draw_tail_v2 as D  # noqa: E402
import gen_fusion_tail_v4 as G4  # noqa: E402

plt.rcParams["font.family"] = "Malgun Gothic"; plt.rcParams["axes.unicode_minus"] = False
INK, NEW, CTRL, SV = D.INK, D.NEW, D.CTRL, "#f4e2c8"
X, R, ZR, ZS, C = G4.FIN_X, G4.R_CORNER, G4.Z_ROOT, G4.Z_STAB, G4.CHORD


def loop_outline(half_t):
    """outer and inner outlines of the loop in the x-z plane (path offset by +-half_t)."""
    def path(off):
        pts = [(X + off, ZR)]
        for a in np.linspace(0, math.pi / 2, 16): pts.append((X - R + (R + off) * math.cos(a), ZS - R + (R + off) * math.sin(a)))
        for a in np.linspace(math.pi / 2, math.pi, 16): pts.append((-X + R + (R + off) * math.cos(a), ZS - R + (R + off) * math.sin(a)))
        pts.append((-X - off, ZR)); return pts
    return path(half_t) + path(-half_t)[::-1]


def side_v4(ax):
    ax.add_patch(Rectangle((65, -8.7), 1075 - 65, 18, fc="#d9d9d9", ec=INK, lw=0.8))
    ax.add_patch(Polygon([(1075, -8.7), (1075, 9.3), (1120, 0.3)], closed=True, fc="#d9d9d9", ec=INK, lw=0.8))
    tilt = math.tan(math.radians(1.0))
    fin = [(G4.LE, ZR), (G4.LE + (ZS - ZR) * tilt, ZS), (G4.TE + (ZS - ZR) * tilt, ZS), (G4.TE, ZR)]
    ax.add_patch(Polygon(fin, closed=True, fc="#dbe7ee", ec=NEW, lw=1.2))
    ax.add_patch(Rectangle((G4.HINGE - 4.0, G4.RUD_Z0), G4.TE - G4.HINGE + 4.0, G4.RUD_Z1 - G4.RUD_Z0, fc="none", ec=CTRL, lw=1.0, ls="--"))
    ax.add_patch(Polygon(D.naca_outline(100, 958.5, 262.0, t=0.14, te=2.5), closed=True, fc="#dbe7ee", ec=NEW, lw=1.2))
    ax.plot([G4.FIN_SPAR[0], G4.FIN_SPAR[0]], [G4.FIN_SPAR[1], G4.FIN_SPAR[2]], color=INK, lw=2.0, alpha=0.5)
    ax.plot([G4.RUD_SV["y"] + 12, G4.HINGE - 4], [G4.RUD_CH_Z, G4.RUD_CH_Z], color=CTRL, lw=0.8, ls=":")
    r = G4.RUD_SV; ax.add_patch(Rectangle((r["y"] - G4.SVL / 2, r["z"] - G4.SVH / 2), G4.SVL, G4.SVH, fc=SV, ec=CTRL, lw=0.8))
    e = G4.ELEV_SV; ax.add_patch(Rectangle((e["y"] - G4.SVL / 2, ZS - G4.SVW / 2), G4.SVL, G4.SVW, fc=SV, ec=CTRL, lw=0.8))
    ax.annotate("러더 서보 (핀 뿌리, 안쪽 해치)", (r["y"], r["z"] + 11), (870, 80), fontsize=8, color=CTRL, arrowprops=dict(arrowstyle="-", color=CTRL, lw=0.6))
    ax.annotate("엘리베이터 서보 (수평꼬리 속, 아랫면 해치)", (e["y"], ZS - 5), (860, 215), fontsize=8, color=CTRL, arrowprops=dict(arrowstyle="-", color=CTRL, lw=0.6))
    ax.annotate("시위 100 일정, NACA 0014", (1000, 150), (1066, 150), fontsize=8, color=NEW, arrowprops=dict(arrowstyle="-", color=NEW, lw=0.6))
    ax.annotate("Ø18 붐 → 원뿔 캡", (1095, 5), (1040, -45), fontsize=8, color=NEW, arrowprops=dict(arrowstyle="-", color=NEW, lw=0.6))
    ax.annotate("러더 z 22~185", (1040, 185), (1066, 200), fontsize=8, color=CTRL, arrowprops=dict(arrowstyle="-", color=CTRL, lw=0.6))


def rear_v4(ax):
    ax.add_patch(Polygon(loop_outline(7.0), closed=True, fc="#dbe7ee", ec=NEW, lw=1.0))
    for s in (1, -1): ax.add_patch(Circle((s * 420, 0.3), 9, fc="#d9d9d9", ec=INK, lw=0.6))
    ax.plot([-350, 350], [ZS, ZS], color=INK, lw=2.0, alpha=0.5)
    ax.annotate("모서리 R70, 한 몸체 스윕", (X - R * 0.3, ZS - R * 0.3), (150, 150), fontsize=8, color=NEW, arrowprops=dict(arrowstyle="-", color=NEW, lw=0.6))
    ax.annotate("엘리베이터 x ±10.5~340", (200, ZS), (-120, 100), fontsize=8, color=CTRL, arrowprops=dict(arrowstyle="-", color=CTRL, lw=0.6))


def top_v4(ax):
    for s in (1, -1):
        ax.add_patch(Rectangle((65, s * 420 - 9), 1075 - 65, 18, fc="#d9d9d9", ec=INK, lw=0.6))
        ax.add_patch(Polygon([(1075, s * 420 - 9), (1075, s * 420 + 9), (1120, s * 420)], closed=True, fc="#d9d9d9", ec=INK, lw=0.6))
    ax.add_patch(Rectangle((G4.LE, -427), C, 854, fc="#dbe7ee", ec=NEW, lw=1.2))
    for s in (1, -1):
        ax.add_patch(Rectangle((G4.HINGE - 4.0, min(s * G4.ELEV_X0, s * G4.ELEV_X1)), G4.TE - G4.HINGE + 4.0, G4.ELEV_X1 - G4.ELEV_X0, fc="none", ec=CTRL, lw=0.8, ls="--"))
        e = G4.ELEV_SV; ax.add_patch(Rectangle((e["y"] - G4.SVL / 2, s * e["x"] - G4.SVH / 2), G4.SVL, G4.SVH, fc=SV, ec=CTRL, lw=0.8))
    ax.plot([G4.Y_PATH, G4.Y_PATH], [-350, 350], color=INK, lw=2.0, alpha=0.5)
    ax.annotate("팁 돌출 없음 (고리)", (G4.TE, 427), (1075, 470), fontsize=8, color=NEW, arrowprops=dict(arrowstyle="-", color=NEW, lw=0.6))
    ax.annotate("Ø5 스파 x ±350 (모서리 앞까지)", (G4.Y_PATH, -300), (960, -520), fontsize=8, color=INK, arrowprops=dict(arrowstyle="-", color=INK, lw=0.6))


def main():
    fig, axs = plt.subplots(2, 3, figsize=(15, 8.2), gridspec_kw=dict(width_ratios=[1.15, 1.6, 1.25]))
    rows = (("구 꼬리 (v33, 측정)", (D.side_old, D.top_old, D.rear_old), D.OLD), ("꼬리 v4 고리 (v46)", (side_v4, top_v4, rear_v4), NEW))
    for r, (name, fs, col) in enumerate(rows):
        for cax, f, lims, labels, title in zip(axs[r], fs, ((850, 1130, -80, 320), (850, 1130, -560, 560), (-520, 520, -80, 320)),
                                               (("Y (뒤로) mm", "z mm"), ("Y mm", "x (스팬) mm"), ("x mm", "z mm")), ("측면", "평면", "후면")):
            f(cax); cax.set_xlim(lims[0], lims[1]); cax.set_ylim(lims[2], lims[3]); cax.set_aspect("equal")
            cax.set_xlabel(labels[0], fontsize=8); cax.set_ylabel(labels[1], fontsize=8); cax.tick_params(labelsize=7); cax.grid(True, lw=0.3, alpha=0.5)
            cax.set_title("%s — %s" % (name, title), fontsize=10, color=col)
    fig.suptitle("Π-테일 v4 고리: NACA0014 c100 단면 하나를 U자 경로(R70)로 스윕 — 테이퍼 없음, 붐이 핀 밑을 지나 원뿔로 끝남", fontsize=12)
    fig.tight_layout(); out = ROOT / "outputs" / "tail_v4_views.png"; fig.savefig(out, dpi=140); print("wrote", out)


if __name__ == "__main__":
    main()
