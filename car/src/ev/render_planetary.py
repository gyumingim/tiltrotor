"""유성기어 3D를 PNG로 렌더 — 형상 검증용."""
import sys, os, io, contextlib
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

sys.path.insert(0, "car/src")
from ev.gears3d import build_planetary

COL = {"PLA_sun": "#c0392b", "PLA_ring": "#b0742f"}
DEF = "#2f6fa8"

comp = build_planetary(sun_m=4.0, sun_z=15, planet_z=43, ring_z=101, n_planet=3, width=20.0)

fig = plt.figure(figsize=(9, 9), dpi=120)
ax = fig.add_subplot(111, projection="3d")
for c in comp.children:
    verts, tris = c.tessellate(0.5)
    P = np.array([[v.X, v.Y, v.Z] for v in verts])
    faces = [P[list(t)] for t in tris]
    col = COL.get(c.label, DEF)
    ax.add_collection3d(Poly3DCollection(faces, facecolor=col, edgecolor="none"))
R = 230
ax.set_xlim(-R, R); ax.set_ylim(-R, R); ax.set_zlim(-R, R)
ax.set_box_aspect((1, 1, 1)); ax.view_init(elev=75, azim=-90); ax.axis("off")
ax.set_title("유성 감속기 (sun15 / planet43x3 / ring101, m4)", fontsize=12)
os.makedirs("car/outputs", exist_ok=True)
fig.savefig("car/outputs/planetary_render.png", bbox_inches="tight", facecolor="white")
print("saved car/outputs/planetary_render.png ; bodies", len(comp.children))
