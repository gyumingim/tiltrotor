"""벌집 휠(타이어) 3D를 PNG로 렌더링."""
import sys, io, contextlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

sys.path.insert(0, "car/src")
from wheel.wheel_model import build_wheel

COLORS = {"PLA_body": "#c9a24b", "TPU_honeycomb": "#2f6fa8", "TPU_tread": "#333a44"}

with contextlib.redirect_stdout(io.StringIO()):
    comp, info = build_wheel()

fig = plt.figure(figsize=(11, 9), dpi=130)
fig.patch.set_facecolor("white")
ax = fig.add_subplot(111, projection="3d")

for child in comp.children:
    verts, tris = child.tessellate(0.8)
    P = np.array([[v.X, v.Y, v.Z] for v in verts])
    faces = [P[list(t)] for t in tris]
    col = COLORS.get(child.label, "#888888")
    pc = Poly3DCollection(faces, facecolor=col, edgecolor="none", alpha=1.0)
    pc.set_zsort("average")
    ax.add_collection3d(pc)

R = info["od_mm"] / 2 + 5
ax.set_xlim(-R, R); ax.set_ylim(-R, R); ax.set_zlim(-R, R)
ax.set_box_aspect((1, 1, 1))
ax.view_init(elev=26, azim=-55)
ax.axis("off")
ax.set_title(f"벌집 비공기압 휠  Ø{info['od_mm']:.0f} x 폭{info['width_mm']:.0f}mm\n"
             f"TPU 벌집밴드(파랑) + TPU 트레드(검정) + PLA 바디(노랑)",
             fontsize=13, fontweight="bold")
fig.text(0.5, 0.05, f"벽 {info['wall_t_mm']}mm · 셀 {info['n_circ']}x{info['n_rad']} · "
                    f"V*/Vs {info['rel_density_VVs']} · 접지압 {info['contact_pressure_Nmm2']} N/mm2",
         ha="center", fontsize=10.5, color="#5c6773")

out = "car/outputs/wheel_render.png"
fig.savefig(out, bbox_inches="tight", facecolor="white", dpi=130)
print("saved", out)
