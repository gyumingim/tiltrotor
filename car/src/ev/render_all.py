"""전체 차량 + 서브시스템 렌더 일괄 생성(백그라운드용)."""
import sys, time, os
sys.path.insert(0, "car/src")
from ev.assembly import build_vehicle
from ev.render import render

os.makedirs("car/outputs", exist_ok=True)
t0 = time.time()
v = build_vehicle()
print("build", round(time.time() - t0, 1), "s", flush=True)

for name, az, el in [("vehicle_render", 46, 19), ("vehicle_render_rear", 218, 16),
                     ("vehicle_render_top", 60, 62)]:
    t = time.time()
    render(v, f"car/outputs/{name}.png", az=az, el=el, tol=1.2,
           title="DIY electric microcar - full assembly")
    print(name, round(time.time() - t, 1), "s", flush=True)
print("DONE total", round(time.time() - t0, 1), "s", flush=True)
