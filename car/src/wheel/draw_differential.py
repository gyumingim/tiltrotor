"""차동기어 원리 도식을 PNG 이미지로 렌더링 (matplotlib). 웹 아님, 실제 이미지 파일."""
import math
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle

# 한글 폰트 (Windows)
for f in ["Malgun Gothic", "NanumGothic", "AppleGothic", "DejaVu Sans"]:
    try:
        matplotlib.rcParams["font.family"] = f
        break
    except Exception:
        pass
matplotlib.rcParams["axes.unicode_minus"] = False

PINION = "#9a8f3f"; RING = "#b0742f"; SPIDER = "#c0392b"; SIDE = "#2f6fa8"; SHAFT = "#4f8f46"
INK = "#1a2230"; MUTED = "#5c6773"


def gear(ax, cx, cy, r, n, color, tlen=None, hub=0.13, lw=2.0):
    tlen = tlen if tlen else r * 0.14
    ax.add_patch(Circle((cx, cy), r, fill=False, ec=color, lw=lw, zorder=3))
    for i in range(n):
        a = 2 * math.pi * i / n
        c, s = math.cos(a), math.sin(a)
        ax.plot([cx + r * c, cx + (r + tlen) * c], [cy + r * s, cy + (r + tlen) * s],
                color=color, lw=lw * 0.8, zorder=3, solid_capstyle="round")
    ax.add_patch(Circle((cx, cy), r * 0.9, color=color, alpha=0.12, zorder=2))
    if hub:
        ax.add_patch(Circle((cx, cy), r * hub, color=color, zorder=4))


fig = plt.figure(figsize=(12, 9), dpi=130)
fig.patch.set_facecolor("white")
gs = fig.add_gridspec(2, 2, height_ratios=[2.1, 1], hspace=0.22, wspace=0.15)

# ================= 메인 구조도 =================
ax = fig.add_subplot(gs[0, :]); ax.set_xlim(0, 12); ax.set_ylim(0, 9.2)
ax.set_aspect("equal"); ax.axis("off")
cx, cy = 6, 4.6

# 케이지 + 링기어
ax.add_patch(Circle((cx, cy), 3.15, fill=False, ec=MUTED, lw=1.2, ls=(0, (2, 4)), zorder=1))
gear(ax, cx, cy, 3.35, 49, RING, tlen=0.28, hub=0, lw=2.2)
ax.text(cx, cy + 4.15, "링기어 49T", color=RING, ha="center", fontsize=14, fontweight="bold")
ax.text(cx, cy + 3.8, "케이지에 고정 · 최종감속 출력", color=MUTED, ha="center", fontsize=9.5)

# 축 (green)
ax.plot([0.6, cx - 1.1], [cy, cy], color=SHAFT, lw=9, solid_capstyle="round", zorder=1)
ax.plot([cx + 1.1, 11.4], [cy, cy], color=SHAFT, lw=9, solid_capstyle="round", zorder=1)
ax.text(0.7, cy + 0.45, "← 왼쪽 축·바퀴", color=SHAFT, fontsize=9.5)
ax.text(11.3, cy + 0.45, "오른쪽 축·바퀴 →", color=SHAFT, fontsize=9.5, ha="right")

# 십자축
ax.plot([cx, cx], [cy - 2.1, cy + 2.1], color=MUTED, lw=6, solid_capstyle="round", zorder=1)

# 사이드기어 2 (blue) 좌우
gear(ax, cx - 1.35, cy, 1.05, 24, SIDE, tlen=0.16)
gear(ax, cx + 1.35, cy, 1.05, 24, SIDE, tlen=0.16)
ax.text(cx, cy - 3.55, "사이드기어 24T x2", color=SIDE, ha="center", fontsize=13, fontweight="bold")
ax.text(cx, cy - 3.9, "각 축에 하나씩 · 바퀴로 출력", color=MUTED, ha="center", fontsize=9.5)

# 스파이더기어 2 (red) 상하
gear(ax, cx, cy + 1.5, 0.82, 24, SPIDER, tlen=0.14)
gear(ax, cx, cy - 1.5, 0.82, 24, SPIDER, tlen=0.14)
ax.annotate("스파이더 24T x2\n십자축에 · 차동작용 담당", xy=(cx + 0.7, cy + 1.5),
            xytext=(cx + 2.4, cy + 2.3), color=SPIDER, fontsize=11, fontweight="bold",
            arrowprops=dict(arrowstyle="->", color=SPIDER), va="center")

# 드라이브 피니언 (khaki) 우하단, 링과 맞물림
px, py = cx + 4.2 * math.cos(math.radians(-42)), cy + 4.2 * math.sin(math.radians(-42))
gear(ax, px, py, 0.72, 15, PINION, tlen=0.14)
ax.plot([px + 0.5, px + 1.5], [py - 0.5, py - 1.1], color=SHAFT, lw=8, solid_capstyle="round", zorder=1)
ax.annotate("드라이브 피니언 15T\n모터 입력", xy=(px, py),
            xytext=(px + 1.3, py + 0.9), color=PINION, fontsize=11, fontweight="bold",
            arrowprops=dict(arrowstyle="->", color=PINION), va="center")

ax.text(cx, 8.9, "차동기어 구조 (앞에서 본 절개도)", ha="center", fontsize=15, fontweight="bold", color=INK)

# ================= 하단: 차동 작용 =================
for col, (title, spin, la, ra, lt, rt) in enumerate([
    ("직진", False, 0.8, 0.8, "같은 속도", "같은 속도"),
    ("회전 (코너)", True, 0.5, 1.15, "느림 (안쪽)", "빠름 (바깥)"),
]):
    a2 = fig.add_subplot(gs[1, col]); a2.set_xlim(0, 6); a2.set_ylim(0, 3.4)
    a2.set_aspect("equal"); a2.axis("off")
    a2.text(3, 3.15, title, ha="center", fontsize=13, fontweight="bold", color=INK)
    gear(a2, 1.7, 1.7, 0.72, 24, SIDE, tlen=0.12, hub=0.12)
    gear(a2, 4.3, 1.7, 0.72, 24, SIDE, tlen=0.12, hub=0.12)
    gear(a2, 3.0, 1.7, 0.5, 24, SPIDER, tlen=0.10, hub=0.14)
    if spin:
        a2.annotate("", xy=(3.0, 2.35), xytext=(3.0, 2.05),
                    arrowprops=dict(arrowstyle="->", color=SPIDER, lw=2,
                                    connectionstyle="arc3,rad=0.9"))
        a2.text(3.0, 1.05, "돎", color=SPIDER, ha="center", fontsize=10, fontweight="bold")
    else:
        a2.text(3.0, 1.05, "안돎", color=SPIDER, ha="center", fontsize=10, fontweight="bold")
    a2.annotate("", xy=(0.5 + la, 0.55), xytext=(0.5, 0.55),
                arrowprops=dict(arrowstyle="->", color=SHAFT, lw=3))
    a2.annotate("", xy=(4.2 + ra, 0.55), xytext=(4.2, 0.55),
                arrowprops=dict(arrowstyle="->", color=SHAFT, lw=3))
    a2.text(1.7, 0.1, lt, color=MUTED, ha="center", fontsize=9.5)
    a2.text(4.3, 0.1, rt, color=MUTED, ha="center", fontsize=9.5)

fig.suptitle("", y=0.995)
fig.text(0.5, 0.045, "힘의 흐름:  모터 -> 피니언 15T -> 링 49T -> 케이지 -> 스파이더 24T -> 사이드 24T -> 바퀴  |  "
                     "기어비 49/15 = 3.27:1 (서로소) · 모듈 6 · PLA+",
         ha="center", fontsize=10.5, color=MUTED)

out = "car/outputs/differential.png"
fig.savefig(out, bbox_inches="tight", facecolor="white", dpi=130)
print("saved", out)
