# -*- coding: utf-8 -*-
"""Dimensioned general arrangement of the v20 configuration (top + side), drawn from the decided numbers.
Frame: Y aft from the old pod nose (Fusion), x span, z up. Writes outputs/ga_v20.png (repo-root outputs, next to the report).
"""
import math, sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, Polygon, Ellipse
plt.rcParams["font.family"] = "Malgun Gothic"; plt.rcParams["axes.unicode_minus"] = False
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tiltrotor" / "tools"))
import build_pod_v5 as P5  # noqa: E402

CG, NP = 426.0, 462.0
def dim(ax, p0, p1, text, off=0.0, axis="x", color="#444"):
    (x0, y0), (x1, y1) = p0, p1
    if axis == "x":
        y = y0 + off; ax.annotate("", (x0, y), (x1, y), arrowprops=dict(arrowstyle="<->", color=color, lw=.8)); ax.text((x0 + x1) / 2, y + 4, text, ha="center", va="bottom", fontsize=8, color=color)
    else:
        x = x0 + off; ax.annotate("", (x, y0), (x, y1), arrowprops=dict(arrowstyle="<->", color=color, lw=.8)); ax.text(x + 4, (y0 + y1) / 2, text, ha="left", va="center", fontsize=8, color=color, rotation=90)

def main():
    fig, (top, side) = plt.subplots(2, 1, figsize=(14, 12.5))
    # ---------- TOP VIEW (x horizontal, Y vertical, nose down) ----------
    ax = top; ax.set_title("평면도 v20 — 스팬 2000, 시위 200, 붐 ±420, 리프트 13인치 @ Y 97/685, 푸셔 15인치, 꼬리 850/260", fontsize=11, loc="left")
    y = np.linspace(P5.Y_NOSE, P5.Y_END, 400); r = P5.r_of_y(y)
    ax.fill_betweenx(y, -r, r, color="#d7dde3", zorder=2); ax.plot(r, y, "k", lw=.8); ax.plot(-r, y, "k", lw=.8)
    ax.add_patch(Rectangle((-1000, 335), 2000, 200, fc="#c9d8ea", ec="k", lw=.8, zorder=1))
    for s in (1, -1):
        ax.add_patch(Rectangle((s * 420 - 9, 65), 18, 955, fc="#555", ec="k", lw=.5, zorder=3))
        for yy in (97, 685): ax.add_patch(Circle((s * 420, yy), 165.1, fc="none", ec="#b0192a", lw=1, ls="--", zorder=4))
        ax.add_patch(Rectangle((s * 420 - 4.5, 948.5), 9, 110, fc="#777", ec="k", lw=.5, zorder=4))
        ax.add_patch(Rectangle((s * 750, 484.8), s * 210, 51, fc="#e5b8b8", ec="k", lw=.6, zorder=3))
        ax.add_patch(Rectangle((s * 420 - 13, 935), 26, 91, fc="#999", ec="k", lw=.5, zorder=4))
    ax.add_patch(Polygon([[-425, 958.5 + 20], [-425, 1058.5], [425, 1058.5], [425, 978.5], [0, 958.5]], closed=True, fc="#c9d8ea", ec="k", lw=.8, zorder=3))
    ax.add_patch(Rectangle((-415.5, 1028.5), 831, 30, fc="#e5b8b8", ec="k", lw=.5, zorder=4))
    ax.add_patch(Circle((0, 804), 190.5, fc="none", ec="#b0192a", lw=1, ls="--", zorder=4))
    ax.plot([0], [CG], "o", color="#c62828", ms=7, zorder=6); ax.text(20, CG, "CG 426", color="#c62828", fontsize=9, va="center")
    ax.plot([0], [NP], "s", color="#1565c0", ms=6, zorder=6); ax.text(20, NP + 12, "중립점 462", color="#1565c0", fontsize=9)
    dim(ax, (-1000, 335), (1000, 335), "2000", off=-80); dim(ax, (1010, 335), (1010, 535), "시위 200", axis="y", off=40)
    dim(ax, (-420, 60), (420, 60), "붐 간격 840", off=-25); dim(ax, (-425, 1075), (425, 1075), "수평꼬리 850", off=10)
    dim(ax, (600, -130), (600, 770), "포드 900", axis="y", off=0); dim(ax, (-600, 335), (-600, 958.5), "날개 LE→꼬리 LE 624", axis="y", off=0)
    ax.set_aspect("equal"); ax.set_xlim(-1100, 1150); ax.set_ylim(-250, 1130); ax.invert_yaxis(); ax.grid(alpha=.2); ax.set_xlabel("x [mm]"); ax.set_ylabel("Y [mm] (기수 위)")
    # ---------- SIDE VIEW (Y horizontal, z vertical) ----------
    ax = side; ax.set_title("측면도 v20 — 날개 +3°, 꼬리 +1°, 추력선 z 0, CG z 34, 지면 z −230.5, 프롭 팁 지상고 40", fontsize=11, loc="left")
    ax.fill_between(y, -r, r, color="#d7dde3", zorder=2); ax.plot(y, r, "k", lw=.8); ax.plot(y, -r, "k", lw=.8)
    ax.add_patch(Rectangle((770, -28), 26, 56, fc="#90a4ae", ec="k", lw=.6, zorder=3)); ax.plot([804, 804], [-190.5, 190.5], color="#b0192a", lw=2, alpha=.5)
    ax.add_patch(Polygon([[335, 31.25 + 2], [335, 31.25 + 18], [536, 20.8 + 2.5], [536, 20.8 - 1.2]], closed=True, fc="#c9d8ea", ec="k", lw=.8, zorder=3))
    ax.add_patch(Rectangle((65, 6.3), 955, 18, fc="#555", ec="k", lw=.5, zorder=3))
    for yy in (97, 685):
        ax.add_patch(Rectangle((yy - 22, 27.3), 44, 27, fc="#90a4ae", ec="k", lw=.5, zorder=4)); ax.plot([yy - 165, yy + 165], [63, 63], color="#b0192a", lw=2, alpha=.5)
        ax.plot([yy, yy], [11, -230.5], color="#333", lw=2); ax.plot([yy - 14, yy + 14], [-230.5, -230.5], color="#333", lw=4)
    ax.add_patch(Polygon([[948.5, 15.3], [1058.5, 15.3], [1058.5, 275.3], [978.5, 275.3]], closed=True, fc="#c9d8ea", ec="k", lw=.8, zorder=3))
    ax.add_patch(Rectangle((1028.5, 26.3), 30, 244, fc="#e5b8b8", ec="k", lw=.5, zorder=4))
    ax.add_patch(Polygon([[958.5, 275.3 - 1.7], [1058.5, 275.3 - 1.7 + 1.75], [1058.5, 275.3 + 8.3 + 1.75], [958.5, 275.3 + 8.3]], closed=True, fc="#c9d8ea", ec="k", lw=.8, zorder=4))
    ax.add_patch(Rectangle((935, -11), 91, 61, fc="#999", ec="k", lw=.5, zorder=3))
    ax.add_patch(Rectangle((0, -21), 140, 42, fc="#f5d27a", ec="k", lw=.5, zorder=3)); ax.text(70, 0, "배터리", ha="center", va="center", fontsize=8)
    ax.add_patch(Rectangle((145, -35), 90, 60, fc="#f5d27a", ec="k", lw=.5, zorder=3)); ax.text(190, -5, "카메라", ha="center", va="center", fontsize=8)
    ax.add_patch(Rectangle((300, -10), 60, 20, fc="#f5d27a", ec="k", lw=.5, zorder=3)); ax.text(330, 0, "FC", ha="center", va="center", fontsize=8)
    ax.axhline(-230.5, color="#8d6e63", lw=2); ax.text(-120, -222, "지면", fontsize=8, color="#8d6e63")
    ax.plot([CG], [34], "o", color="#c62828", ms=7, zorder=6); ax.text(CG + 10, 45, "CG (426, 34)", color="#c62828", fontsize=9)
    dim(ax, (804, -190.5), (804, -230.5), "40", axis="y", off=30); dim(ax, (-130, -70), (770, -70), "포드 900", off=0)
    dim(ax, (1070, 15.3), (1070, 275.3), "핀 260", axis="y", off=0); dim(ax, (335, 70), (958.5, 70), "꼬리 팔 (LE→LE) 624", off=0)
    dim(ax, (97, -250), (685, -250), "다리 간격 588", off=0)
    ax.set_aspect("equal"); ax.set_xlim(-200, 1150); ax.set_ylim(-280, 320); ax.grid(alpha=.2); ax.set_xlabel("Y [mm]"); ax.set_ylabel("z [mm]")
    fig.tight_layout(); out = ROOT / "outputs" / "ga_v20.png"; fig.savefig(out, dpi=140); print("wrote", out)

if __name__ == "__main__":
    main()
