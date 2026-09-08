# -*- coding: utf-8 -*-
"""Side/rear sketches of three tail styling options for the Pi-tail (Y aft, z up, x span, mm). Writes outputs/tail_options.png."""
import math
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Rectangle, Ellipse
ROOT = Path(__file__).resolve().parents[1]
plt.rcParams["font.family"] = "Malgun Gothic"; plt.rcParams["axes.unicode_minus"] = False
INK, FIN, POD, CTRL, BOOM = "#3a3a3a", "#dbe7ee", "#8aa9b8", "#d98c3a", "#c9c9c9"
TE, HINGE = 1058.5, 1028.5


def stab_side(ax, z=262.0):
    xs = 0.5 * (1 - np.cos(np.linspace(0, math.pi, 50))); c = 100.0
    th = 5 * 0.12 * (0.2969 * np.sqrt(xs) - 0.126 * xs - 0.3516 * xs**2 + 0.2843 * xs**3 - 0.1015 * xs**4) * c
    th = np.maximum(th, 1.25 * xs**3)
    pts = np.vstack([np.column_stack([958.5 + xs * c, z + th]), np.column_stack([958.5 + xs * c, z - th])[::-1]])
    ax.add_patch(Polygon(pts, closed=True, fc=FIN, ec=INK, lw=1.0))


def arc(P, d1, d2, R, n=14):
    d1 = np.asarray(d1, float); d1 /= np.linalg.norm(d1); d2 = np.asarray(d2, float); d2 /= np.linalg.norm(d2)
    th = math.acos(float(d1 @ d2)); b = d1 + d2; b /= np.linalg.norm(b)
    C = np.asarray(P, float) + b * R / math.sin(th / 2); T1 = np.asarray(P) + d1 * R / math.tan(th / 2); T2 = np.asarray(P) + d2 * R / math.tan(th / 2)
    a1 = math.atan2(T1[1] - C[1], T1[0] - C[0]); a2 = math.atan2(T2[1] - C[1], T2[0] - C[0])
    if a2 - a1 > math.pi: a2 -= 2 * math.pi
    if a1 - a2 > math.pi: a1 -= 2 * math.pi
    return [(C[0] + R * math.cos(a), C[1] + R * math.sin(a)) for a in np.linspace(a1, a2, n)]


def boom(ax, y1=1020):
    ax.add_patch(Rectangle((840, -8.7), y1 - 840, 18, fc=BOOM, ec=INK, lw=0.8))


def cone(ax, y0, y1, h0=18.0):
    ax.add_patch(Polygon([(y0, -h0 / 2 + 0.3), (y0, h0 / 2 + 0.3), (y1, 0.3)], closed=True, fc=BOOM, ec=INK, lw=0.8))


def option_current(ax):
    """A: as built (v43)"""
    boom(ax)
    POD = [(893.0, 19.0, 17.0, 0.3), (915.0, 24.0, 30.0, 4.0), (940.0, 28.0, 46.0, 7.5), (965.0, 30.0, 52.0, 10.0), (990.0, 30.0, 52.0, 10.0), (1015.0, 29.0, 46.0, 8.0), (1040.0, 28.0, 36.0, 3.0), (1060.0, 24.0, 26.0, 0.3), (1075.0, 14.0, 15.0, 0.3)]
    top = [(y, zc + h / 2) for (y, w, h, zc) in POD] + [(1088, 0.3)]; bot = [(y, zc - h / 2) for (y, w, h, zc) in POD][::-1]
    ax.add_patch(Polygon(top + bot, closed=True, fc="#8aa9b8", ec=INK, lw=0.9, alpha=0.7))
    fin = arc((932.5, -35), (1, 0), (50.5, 294), 20) + [(983, 259), (TE, 258.5), (TE, -35)]
    ax.add_patch(Polygon(fin, closed=True, fc=FIN, ec=INK, lw=1.0))
    ax.add_patch(Rectangle((HINGE - 3.1, 32), TE - HINGE + 3.1, 212, fc="none", ec=CTRL, lw=1.0, ls="--"))
    stab_side(ax)
    ax.set_title("A. 지금 (v43): 9 g 서보 → 붐 끝 포드 30×52 + 복부 핀", fontsize=10, color="#a8402f")


def option_slim(ax):
    """B: 5 g servos inside the fin root, boom through the fin ending in a cone, LE sweep 20 deg, no ventral fin"""
    boom(ax, 1075); cone(ax, 1075, 1120)
    # fin: root chord 130 at the boom top (z 9.5), tip chord 70 at z 259, LE sweep 20 deg, big LE-tip round R45
    le_r, le_t = 918.0, 918.0 + (259 - 9.5) * math.tan(math.radians(20))   # 1008.8 -> tip chord 49.7 -> use tip TE at TE: chord 50
    fin = [(le_r, 9.5)] + [(le_r + (le_t - le_r) * t, 9.5 + (259 - 9.5) * t) for t in np.linspace(0, 1, 2)] + [(TE, 258.5), (TE, 9.5)]
    ax.add_patch(Polygon(fin, closed=True, fc=FIN, ec=INK, lw=1.0))
    ax.add_patch(Rectangle((HINGE - 3.1, 22), TE - HINGE + 3.1, 222, fc="none", ec=CTRL, lw=1.0, ls="--"))
    # servo pockets inside the fin root (5 g: 20 x 20, 8.5 thick) and hatch outline
    ax.add_patch(Rectangle((930, 14), 20, 20, fc="#f4e2c8", ec=CTRL, lw=0.8)); ax.add_patch(Rectangle((956, 14), 20, 20, fc="#f4e2c8", ec=CTRL, lw=0.8))
    ax.text(931, 37, "5 g 서보 2개 (핀 뿌리 속, 안쪽 해치)", fontsize=7.5, color=CTRL)
    # boom sleeve: the boom's 18 mm square runs through the fin root as a rounded ridge
    ax.add_patch(Rectangle((900, -9.5), 175, 20, fc="none", ec=INK, lw=0.6, ls=":"))
    stab_side(ax)
    ax.set_title("B. 슬림: 5 g 서보를 핀 뿌리 안에, 붐이 핀을 관통해 원뿔로 끝남, LE 20°", fontsize=10, color="#2f6f8f")


def option_shoe(ax):
    """C: keep 9 g servos, lay them flat in a low shoe under the boom end; same fin as B"""
    boom(ax, 1075); cone(ax, 1075, 1120)
    le_r, le_t = 918.0, 918.0 + (259 - 9.5) * math.tan(math.radians(20))
    fin = [(le_r, 9.5), (le_t, 259), (TE, 258.5), (TE, 9.5)]
    ax.add_patch(Polygon(fin, closed=True, fc=FIN, ec=INK, lw=1.0))
    ax.add_patch(Rectangle((HINGE - 3.1, 22), TE - HINGE + 3.1, 222, fc="none", ec=CTRL, lw=1.0, ls="--"))
    # shoe under the boom: 16 tall, 70 long, tapered ends; servos 9 g lying flat (12.2 tall)
    shoe = [(925, -9), (940, -25.5), (1010, -25.5), (1030, -9)]
    ax.add_patch(Polygon(shoe, closed=True, fc="#8aa9b8", ec=INK, lw=0.9, alpha=0.7))
    ax.add_patch(Rectangle((945, -23), 22.5, 12.2, fc="#f4e2c8", ec=CTRL, lw=0.8)); ax.add_patch(Rectangle((975, -23), 22.5, 12.2, fc="#f4e2c8", ec=CTRL, lw=0.8))
    ax.text(930, -40, "9 g 서보 2개 눕혀서 붐 밑 슈(높이 16) 속", fontsize=7.5, color=CTRL)
    stab_side(ax)
    ax.set_title("C. 슈: 9 g 서보 유지, 붐 밑 납작한 슈(30×16×105)에 눕힘, 핀은 B와 동일", fontsize=10, color="#2f6f8f")


def rear(ax, kind):
    for s in (1, -1):
        ax.add_patch(Rectangle((s * 420 - 9, -8.7), 18, 18, fc=BOOM, ec=INK, lw=0.6))
        if kind == "A":
            ax.add_patch(Ellipse((s * 420, 10), 30, 52, fc=POD, ec=INK, lw=0.7, alpha=0.7))
            ax.add_patch(Polygon([(s * 420 - 7.2, -35), (s * 420 + 7.2, -35), (s * 420 + 4.5, 259), (s * 420 - 4.5, 259)], closed=True, fc=FIN, ec=INK, lw=0.7))
        elif kind == "B":
            ax.add_patch(Polygon([(s * 420 - 7.8, 9.5), (s * 420 + 7.8, 9.5), (s * 420 + 3.0, 259), (s * 420 - 3.0, 259)], closed=True, fc=FIN, ec=INK, lw=0.7))
        else:
            ax.add_patch(Polygon([(s * 420 - 7.8, 9.5), (s * 420 + 7.8, 9.5), (s * 420 + 3.0, 259), (s * 420 - 3.0, 259)], closed=True, fc=FIN, ec=INK, lw=0.7))
            ax.add_patch(Rectangle((s * 420 - 15, -25.5), 30, 17, fc=POD, ec=INK, lw=0.7, alpha=0.7))
    ax.add_patch(Rectangle((-440, 256), 880, 12, fc=FIN, ec=INK, lw=0.9))


def main():
    fig, axs = plt.subplots(2, 3, figsize=(16, 7.6), gridspec_kw=dict(height_ratios=[1.35, 1]))
    for ax, f in zip(axs[0], (option_current, option_slim, option_shoe)):
        f(ax); ax.set_xlim(850, 1130); ax.set_ylim(-70, 300); ax.set_aspect("equal"); ax.grid(True, lw=0.3, alpha=0.5); ax.tick_params(labelsize=7)
        ax.set_xlabel("Y (뒤로) mm", fontsize=8); ax.set_ylabel("z mm", fontsize=8)
    for ax, k, t in zip(axs[1], ("A", "B", "C"), ("후면 A", "후면 B", "후면 C")):
        rear(ax, k); ax.set_xlim(-520, 520); ax.set_ylim(-70, 300); ax.set_aspect("equal"); ax.grid(True, lw=0.3, alpha=0.5); ax.tick_params(labelsize=7); ax.set_title(t, fontsize=9)
    fig.suptitle("꼬리 스타일 안 3개 (같은 꼬리 부피비, 힌지·스파·조인트 구성 유지)", fontsize=12)
    fig.tight_layout(); out = ROOT / "outputs" / "tail_options.png"; fig.savefig(out, dpi=140); print("wrote", out)


if __name__ == "__main__":
    main()
