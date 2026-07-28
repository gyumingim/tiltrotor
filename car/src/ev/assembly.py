"""차량 결합 어셈블리 3D (build123d) -> STEP. 실차 패키지 재현.

프레임(frame3d) + 4휠(플레이스홀더, 상세는 wheel_model 별도) + 구동계(planetary+diff, 후축)
+ 코너모듈(전축 2). vehicle 제원과 정합. 휠은 속도 위해 원판 플레이스홀더.
"""
from __future__ import annotations
import build123d as bd
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from ev.frame3d import build_frame
from ev.differential3d import build_differential
from ev.corner3d import corner_module


def wheel_disc(dia=450.0, width=40.0):
    w = bd.Rot(90, 0, 0) * bd.Cylinder(dia / 2, width)
    w -= bd.Rot(90, 0, 0) * bd.Cylinder(dia / 2 - 30, width * 1.2)   # 림 느낌
    w.label = "PLA_wheel"
    return w


def build_vehicle(length_m=3.0, width_m=1.5, wheel_dia=450.0):
    L, W = length_m * 1000, width_m * 1000
    yw = W / 2 + 25                       # 휠 바깥
    ax_f, ax_r = L / 2 - 400, -L / 2 + 400   # 전/후 축 X위치
    zc = wheel_dia / 2                     # 축 높이(바퀴중심)
    parts = []
    # 프레임 (바닥을 축높이로 올림)
    fr = bd.Pos(0, 0, zc - 60) * build_frame(length_m, width_m)
    for c in fr.children:
        parts.append(c)
    # 4 휠
    for x in (ax_f, ax_r):
        for s in (+1, -1):
            parts.append(bd.Pos(x, s * yw, zc) * wheel_disc(wheel_dia))
    # 후축 구동계 (차동)
    diff = bd.Pos(ax_r, 0, zc) * build_differential(m=3.0, z_side=20, z_spider=12, n_spider=2)
    for c in diff.children:
        parts.append(c)
    # 전축 코너모듈 2
    for s in (+1, -1):
        cm = bd.Pos(ax_f, s * (W / 2 - 40), zc) * corner_module(rotor_dia=220, front=True)
        for c in cm.children:
            parts.append(c)
    return bd.Compound(children=parts)


if __name__ == "__main__":
    import os
    comp = build_vehicle()
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/vehicle_assembly.step")
    n = len(comp.leaves) if hasattr(comp, "leaves") else len(comp.children)
    print("solids:", len(comp.solids()), "vols>0:", all(s.volume > 0 for s in comp.solids()))
    print("-> car/outputs/vehicle_assembly.step")
