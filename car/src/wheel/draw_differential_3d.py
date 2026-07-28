"""차동기어 3D 투시 도식 -> PNG. 4개 베벨기어가 직각으로 만나는 걸 보여줌."""
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

for f in ["Malgun Gothic", "NanumGothic", "AppleGothic", "DejaVu Sans"]:
    try:
        matplotlib.rcParams["font.family"] = f; break
    except Exception:
        pass
matplotlib.rcParams["axes.unicode_minus"] = False

PINION = "#9a8f3f"; RING = "#b0742f"; SPIDER = "#c0392b"; SIDE = "#2f6fa8"; SHAFT = "#4f8f46"


def bevel(ax, axis, sign, apex, length, rmin, rmax, color, n_teeth=20, amp=0.05):
    """apex에서 시작해 axis(+/-)로 length만큼 뻗는 베벨(원뿔대). 큰끝에 이빨 스캘럽."""
    nu, nt = 24, 160
    u = np.linspace(0, length, nu)
    th = np.linspace(0, 2 * np.pi, nt)
    U, TH = np.meshgrid(u, th)
    R = rmin + (rmax - rmin) * (U / length)
    R = R * (1 + amp * np.sign(np.sin(n_teeth * TH)) * (U / length))  # 이빨은 큰끝만
    axpos = apex + sign * U
    if axis == "x":
        X, Y, Z = axpos, R * np.cos(TH), R * np.sin(TH)
    elif axis == "y":
        X, Y, Z = R * np.cos(TH), axpos, R * np.sin(TH)
    else:
        X, Y, Z = R * np.cos(TH), R * np.sin(TH), axpos
    ax.plot_surface(X, Y, Z, color=color, alpha=0.95, linewidth=0, antialiased=True,
                    shade=True, rstride=2, cstride=2)


def rod(ax, axis, a, b, r, color, n=24):
    th = np.linspace(0, 2 * np.pi, n)
    t = np.linspace(a, b, 2)
    T, TH = np.meshgrid(t, th)
    C, S = r * np.cos(TH), r * np.sin(TH)
    if axis == "x":
        X, Y, Z = T, C, S
    elif axis == "y":
        X, Y, Z = C, T, S
    else:
        X, Y, Z = C, S, T
    ax.plot_surface(X, Y, Z, color=color, alpha=1.0, linewidth=0)


def ring_hint(ax, x0, r, color, n_teeth=49, amp=0.05):
    """링기어를 얇은 반투명 이빨 링으로 힌트만 (내부가 보이게)."""
    nt = 340
    th = np.linspace(0, 2 * np.pi, nt)
    t = np.linspace(x0 - 0.25, x0 + 0.25, 2)
    T, TH = np.meshgrid(t, th)
    R = r * (1 + amp * np.sign(np.sin(n_teeth * TH)))
    X, Y, Z = T, R * np.cos(TH), R * np.sin(TH)
    ax.plot_surface(X, Y, Z, color=color, alpha=0.22, linewidth=0)


fig = plt.figure(figsize=(11, 9), dpi=130)
fig.patch.set_facecolor("white")
ax = fig.add_subplot(111, projection="3d")
ax.set_box_aspect((1, 1, 1))

# 축(green) X 방향 관통 (좌우 바퀴로)
rod(ax, "x", -3.8, 3.8, 0.13, SHAFT)
# 십자축(회색) Z 방향 (스파이더 지지)
rod(ax, "z", -1.9, 1.9, 0.11, "#5c6773")

# 4개 베벨기어 — 모두 중심을 향해 원뿔 (크게)
# 사이드기어(파랑): ±X 축 = 바퀴축
bevel(ax, "x", +1, 0.4, 1.6, 0.3, 1.35, SIDE, n_teeth=24)
bevel(ax, "x", -1, -0.4, 1.6, 0.3, 1.35, SIDE, n_teeth=24)
# 스파이더기어(빨강): ±Z 축 = 직각!
bevel(ax, "z", +1, 0.4, 1.3, 0.26, 1.0, SPIDER, n_teeth=24)
bevel(ax, "z", -1, -0.4, 1.3, 0.26, 1.0, SPIDER, n_teeth=24)

# 링기어 힌트 (얇은 반투명, 내부 보이게)
ring_hint(ax, 0.0, 2.5, RING, n_teeth=49)

# 라벨 (모델 밖으로 빼서 안 겹치게)
ax.text(3.4, 0, 1.7, "사이드기어 24T\n좌우 바퀴축", color=SIDE, fontsize=12, fontweight="bold")
ax.text(-3.9, 0, 1.7, "사이드기어 24T", color=SIDE, fontsize=11, fontweight="bold")
ax.text(0, 0, 2.7, "스파이더 24T — 90° 직각축!\n차동작용 담당", color=SPIDER,
        fontsize=12, fontweight="bold", ha="center")
ax.text(0, 3.0, -1.2, "링기어 49T\n(이 둘레를 감쌈, 반투명)", color=RING,
        fontsize=10.5, fontweight="bold", ha="center")

ax.set_title("차동기어 3D — 파랑(좌우축) + 빨강(직각축)이 중심에서 맞물린다",
             fontsize=14, fontweight="bold", pad=0)
ax.view_init(elev=16, azim=-52)
ax.set_xlim(-3.5, 3.5); ax.set_ylim(-3.5, 3.5); ax.set_zlim(-3.5, 3.5)
ax.axis("off")
fig.text(0.5, 0.06, "핵심: 스파이더기어(빨강)는 사이드기어(파랑)와 90도로 만난다 — "
                    "이게 2D로는 안 보이는 부분. 직진=스파이더 정지, 회전=스파이더 자전.",
         ha="center", fontsize=10.5, color="#5c6773")

out = "car/outputs/differential_3d.png"
fig.savefig(out, bbox_inches="tight", facecolor="white", dpi=130)
print("saved", out)
