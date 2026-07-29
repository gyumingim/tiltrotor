"""전체 차량 다뷰 렌더(백그라운드용). P8: tessellation 1회 -> 3뷰 재사용(고속)."""
import sys, time, os
sys.path.insert(0, "car/src")
from ev.assembly import build_vehicle
from ev.render import tessellate_scene, render_view

os.makedirs("car/outputs", exist_ok=True)
t0 = time.time()
v = build_vehicle()
print("build", round(time.time() - t0, 1), "s", flush=True)

t = time.time()
scene = tessellate_scene(v, tol=1.2)             # 1회만
print("tessellate", round(time.time() - t, 1), "s  tris", len(scene["tris"]), flush=True)

for name, az, el in [("vehicle_render", 46, 19), ("vehicle_render_rear", 218, 16),
                     ("vehicle_render_top", 60, 62)]:
    t = time.time()
    render_view(scene, f"car/outputs/{name}.png", az=az, el=el,
                title="DIY electric microcar - full assembly")
    print(name, round(time.time() - t, 1), "s", flush=True)
print("DONE total", round(time.time() - t0, 1), "s", flush=True)
