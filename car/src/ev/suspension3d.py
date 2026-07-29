"""기능형 전륜 서스펜션+조향 코너 3D (build123d) -> STEP.

더블위시본: 상/하 A암(2피벗->볼조인트) + 너클/업라이트 + 코일오버(스프링+댐퍼)
+ 스핀들(허브축) + 브레이크 로터/캘리퍼 + 조향암/타이로드(애커먼). 지오메트리 실제 정렬.
정직: 하중·안전부(암/스핀들/타이로드/스프링/로터/캘리퍼)는 금속. 벌키 업라이트만 PLA 가능.
좌표: 전축 x, 트랙 ±half, 바퀴중심 z=axle_z. side=+1(우)/-1(좌).
"""
from __future__ import annotations
import math
import numpy as np
import build123d as bd


def _rod(p1, p2, r, label):
    a, b = np.array(p1, float), np.array(p2, float)
    L = float(np.linalg.norm(b - a))
    if L < 1e-6:
        return None
    rod = bd.Cylinder(r, L)                          # Z축
    d = (b - a) / L
    yaw = math.degrees(math.atan2(d[1], d[0]))
    pitch = math.degrees(math.asin(max(-1, min(1, d[2]))))
    rod = bd.Rot(0, 90 - pitch, yaw) * rod           # Z -> 방향 d
    rod = bd.Pos(*(a + (b - a) / 2)) * rod
    rod.label = label
    return rod


def _coilover(p_low, p_up, label_spring="STEEL_spring", label_damper="STEEL_damper"):
    parts = []
    a, b = np.array(p_low, float), np.array(p_up, float)
    L = float(np.linalg.norm(b - a))
    d = (b - a) / L
    # 댐퍼 로드
    dm = _rod(p_low, p_up, 8, label_damper)
    parts.append(dm)
    # 스프링(코일 근사: 나선 스윕 대신 링 6개)
    for k in range(7):
        c = a + d * (L * (0.15 + 0.7 * k / 6))
        ring = bd.Pos(*c) * (bd.Rot(0, 90 - math.degrees(math.asin(d[2])),
                                    math.degrees(math.atan2(d[1], d[0]))) *
                             (bd.Cylinder(22, 4) - bd.Cylinder(16, 6)))
        ring.label = label_spring
        parts.append(ring)
    return parts


def front_corner(side=1, x_axle=1050.0, track_mm=1250.0, axle_z=225.0, rotor_dia=220.0):
    y = side * track_mm / 2                          # 바퀴중심 Y
    yi = side * 120.0                                 # 인보드(척추측)
    parts = []

    # 너클/업라이트 (PLA 벌키)
    knuckle = bd.Pos(x_axle, y - side * 70, axle_z) * bd.Box(70, 60, 220)
    knuckle.label = "PLA_upright"
    parts.append(knuckle)

    # 하부 A암 (2 인보드 피벗 -> 하부 볼조인트)
    lo_bj = (x_axle, y - side * 80, axle_z - 75)
    for dx in (+130, -130):
        r = _rod((x_axle + dx, yi, axle_z - 70), lo_bj, 9, "STEEL_LCA")
        if r: parts.append(r)
    # 상부 A암
    up_bj = (x_axle, y - side * 95, axle_z + 95)
    for dx in (+110, -110):
        r = _rod((x_axle + dx, yi, axle_z + 90), up_bj, 8, "STEEL_UCA")
        if r: parts.append(r)

    # 코일오버 (하암 -> 상부 프레임 마운트)
    parts += _coilover((x_axle, y - side * 260, axle_z - 60),
                       (x_axle - 40, yi + side * 40, axle_z + 300))

    # 스핀들(허브축, Y방향) + 허브
    sp = _rod((x_axle, y - side * 40, axle_z), (x_axle, y + side * 60, axle_z), 16, "STEEL_spindle")
    if sp: parts.append(sp)
    hub = bd.Pos(x_axle, y, axle_z) * (bd.Rot(90, 0, 0) * (bd.Cylinder(38, 40) - bd.Cylinder(16, 44)))
    hub.label = "STEEL_hub"; parts.append(hub)

    # 브레이크 로터 + 캘리퍼
    rotor = bd.Pos(x_axle, y - side * 25, axle_z) * (bd.Rot(90, 0, 0) *
             (bd.Cylinder(rotor_dia / 2, 6) - bd.Cylinder(40, 8)))
    rotor.label = "STEEL_rotor"; parts.append(rotor)
    cal = bd.Pos(x_axle - rotor_dia / 2 + 10, y - side * 25, axle_z + 20) * bd.Box(50, 34, 70)
    cal.label = "METAL_caliper"; parts.append(cal)

    # 조향암 + 타이로드(너클 뒤 -> 랙쪽 중앙)
    steer_knuckle = (x_axle - 90, y - side * 70, axle_z)
    arm = _rod((x_axle, y - side * 70, axle_z), steer_knuckle, 10, "STEEL_steer_arm")
    if arm: parts.append(arm)
    tie = _rod(steer_knuckle, (x_axle - 110, side * 60, axle_z - 20), 7, "STEEL_tie_rod")
    if tie: parts.append(tie)

    g = bd.Compound(children=[p for p in parts if p is not None])
    g.label = f"front_corner_{'R' if side > 0 else 'L'}"
    return g


if __name__ == "__main__":
    import os, sys
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from ev.render import render
    comp = bd.Compound(children=[front_corner(+1), front_corner(-1)])
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/front_suspension.step")
    render(front_corner(+1), "car/outputs/suspension_render.png", az=52, el=18,
           title="Front double-wishbone corner (arms + coilover + knuckle + steering)")
    print("solids:", len(comp.solids()), "vols>0:", all(s.volume > 0 for s in comp.solids()))
    print("-> car/outputs/front_suspension.step, suspension_render.png")
