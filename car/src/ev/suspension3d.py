"""기능형 전륜 서스펜션+조향 코너 3D (build123d) -> STEP.

더블위시본을 '진짜 단조/판재 코너'처럼: 상/하 A암은 삼각 판재(부싱+볼조인트),
너클/업라이트는 챔퍼 가공체, 코일오버는 실제 나선 스프링+댐퍼(퍼치·아이렛),
스핀들/허브 + 브레이크 로터·캘리퍼 + 조향암/타이로드(양단 볼조인트). 지오메트리 실제 정렬.
정직: 하중·안전부(암/스핀들/타이로드/스프링/로터/캘리퍼)는 금속. 벌키 업라이트만 PLA.
좌표: 전축 x, 트랙 ±half, 바퀴중심 z=axle_z. side=+1(우)/-1(좌).
"""
from __future__ import annotations
import math
import numpy as np
import build123d as bd


def _orient_z_to(a, d):
    """원점에서 +Z로 만든 물체를, 점 a에서 방향 d를 향하도록 놓는 Location."""
    d = np.array(d, float)
    d = d / (np.linalg.norm(d) + 1e-12)
    yaw = math.degrees(math.atan2(d[1], d[0]))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, d[2]))))
    return bd.Pos(*a) * bd.Rot(0, 90 - pitch, yaw)


def _rod(p1, p2, r, label, cap=0.0):
    """p1->p2 원통 로드. cap>0 이면 양단에 작은 볼조인트 구."""
    a, b = np.array(p1, float), np.array(p2, float)
    L = float(np.linalg.norm(b - a))
    if L < 1e-6:
        return []
    d = (b - a) / L
    yaw = math.degrees(math.atan2(d[1], d[0]))
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, d[2]))))
    rot = bd.Rot(0, 90 - pitch, yaw)
    rod = bd.Pos(*(a + (b - a) / 2)) * (rot * bd.Cylinder(r, L))
    rod.label = label
    out = [rod]
    if cap > 0:
        for c in (a, b):
            s = bd.Pos(*c) * bd.Sphere(cap)
            s.label = label
            out.append(s)
    return out


def _tri_wishbone(p_in1, p_in2, p_out, thick, bush_r, bush_len, ball_r,
                  label="STEEL_arm"):
    """삼각 판재형 위시본: 두 인보드 피벗(부싱) -> 아웃보드 볼조인트(구)."""
    parts = []
    face = bd.Face(bd.Wire(bd.Polyline(p_in1, p_in2, p_out, close=True)))
    plate = bd.extrude(face, amount=thick / 2, both=True)
    plate.label = label
    parts.append(plate)
    # 인보드 부싱 (전후 X축)
    for p in (p_in1, p_in2):
        b = bd.Pos(*p) * (bd.Rot(0, 90, 0) *
                          (bd.Cylinder(bush_r, bush_len) -
                           bd.Cylinder(bush_r * 0.45, bush_len + 2)))
        b.label = label
        parts.append(b)
    # 아웃보드 볼조인트
    bj = bd.Pos(*p_out) * bd.Sphere(ball_r)
    bj.label = label
    parts.append(bj)
    return parts


def _coilover(p_low, p_up, label="STEEL_coilover"):
    """실제 나선 스프링 + 이단 댐퍼(바디/로드) + 상하 퍼치 + 마운트."""
    parts = []
    a, b = np.array(p_low, float), np.array(p_up, float)
    L = float(np.linalg.norm(b - a))
    u = (b - a) / L
    loc = _orient_z_to(p_low, u)                      # 로컬 +Z = 스프링 축

    def place(zc, obj):
        return loc * bd.Pos(0, 0, zc) * obj

    # 댐퍼: 하부 바디(굵음) + 상부 로드(가늘음, 상단 마운트까지 관통)
    body = place(0.28 * L, bd.Cylinder(15, 0.52 * L))
    body.label = "STEEL_damper"; parts.append(body)
    rod = place(0.75 * L, bd.Cylinder(10, 0.58 * L))
    rod.label = "STEEL_damper_rod"; parts.append(rod)

    # 나선 스프링 (원 스윕) — 퍼치 사이에 밀착
    h = 0.72 * L
    path = bd.Helix(pitch=h / 9.5, height=h, radius=24)
    prof = bd.Plane(origin=path @ 0, z_dir=path % 0) * bd.Circle(4.6)
    coil = bd.sweep(prof, path=path)
    coil = loc * bd.Pos(0, 0, 0.13 * L) * coil
    coil.label = "STEEL_spring"; parts.append(coil)

    # 스프링 퍼치 (상/하 원판)
    for zc in (0.11 * L, 0.87 * L):
        perch = place(zc, bd.Cylinder(30, 6))
        perch.label = "STEEL_perch"; parts.append(perch)

    # 하단 클레비스 아이렛(하암에 볼트) — 볼트축 X
    lo_eye = bd.Pos(*a) * (bd.Rot(0, 90, 0) *
                           (bd.Cylinder(14, 22) - bd.Cylinder(6, 24)))
    lo_eye.label = "STEEL_mount"; parts.append(lo_eye)
    # 상단 톱햇 마운트(프레임) — 로드가 꽂히는 캡
    top = place(0.99 * L, bd.Cylinder(30, 12))
    top.label = "STEEL_mount"; parts.append(top)
    return parts


def _upright(x, y, z_lo, z_hi, side, label="PLA_upright"):
    """가공체 느낌 너클/업라이트: 챔퍼 박스 + 허브 보스."""
    cx, cz = x, (z_lo + z_hi) / 2.0
    h = z_hi - z_lo
    body = bd.Pos(cx, y, cz) * bd.Box(64, 58, h)
    boss = bd.Pos(cx, y + side * 24, cz) * (bd.Rot(0, 90, 0) * bd.Cylinder(30, 60))
    solid = body + boss
    try:
        solid = bd.chamfer(solid.edges().filter_by(bd.Axis.Z), 7)
    except Exception:
        pass
    solid.label = label
    return solid


def front_corner(side=1, x_axle=1050.0, track_mm=1250.0, axle_z=225.0, rotor_dia=220.0):
    y = side * track_mm / 2                            # 바퀴중심 Y
    yi = side * 120.0                                  # 인보드(섀시측) Y
    parts = []

    # --- 볼조인트 위치(암<->너클) ---
    lo_bj = (x_axle, y - side * 80, axle_z - 78)       # 하부(바깥·아래)
    up_bj = (x_axle, y - side * 105, axle_z + 92)      # 상부(안쪽·위)

    # --- 하부 A암(큼): 전후 피벗 -> 하부 볼조인트 (P7 최적화: 피벗Z -72->-52) ---
    parts += _tri_wishbone((x_axle + 155, yi, axle_z - 52),
                           (x_axle - 155, yi, axle_z - 52),
                           lo_bj, thick=18, bush_r=15, bush_len=36, ball_r=16,
                           label="STEEL_LCA")
    # --- 상부 A암(작음) (P7 최적화: 피벗 Y +18->-22, Z +100->+90 -> 캠버게인 -0.022, RC 72mm) ---
    parts += _tri_wishbone((x_axle + 118, yi - side * 22, axle_z + 90),
                           (x_axle - 118, yi - side * 22, axle_z + 90),
                           up_bj, thick=14, bush_r=12, bush_len=30, ball_r=13,
                           label="STEEL_UCA")

    # --- 너클/업라이트 (하<->상 볼조인트를 잇는 가공체) ---
    parts.append(_upright(x_axle, y - side * 92, axle_z - 92, axle_z + 100, side))

    # --- 코일오버: 하암 판재 위 지점 -> 상부 프레임 마운트 ---
    parts += _coilover((x_axle - 10, y - side * 265, axle_z - 60),
                       (x_axle - 25, yi + side * 85, axle_z + 250))

    # --- 스핀들(허브축 Y) + 허브 ---
    parts += _rod((x_axle, y - side * 45, axle_z), (x_axle, y + side * 55, axle_z),
                  17, "STEEL_spindle")
    hub = bd.Pos(x_axle, y, axle_z) * (bd.Rot(90, 0, 0) *
          (bd.Cylinder(40, 42) - bd.Cylinder(17, 46)))
    hub.label = "STEEL_hub"; parts.append(hub)

    # --- 브레이크 로터 + 캘리퍼 ---
    rotor = bd.Pos(x_axle, y - side * 30, axle_z) * (bd.Rot(90, 0, 0) *
             (bd.Cylinder(rotor_dia / 2, 7) - bd.Cylinder(42, 9)))
    rotor.label = "STEEL_rotor"; parts.append(rotor)
    cal = bd.Pos(x_axle - rotor_dia / 2 + 14, y - side * 30, axle_z + rotor_dia / 2 - 16) * \
        bd.Box(48, 40, 62)
    cal.label = "METAL_caliper"; parts.append(cal)
    # X9 결함 구현: 캘리퍼-업라이트 사이 금속 브래킷(PLA 직결 금지 - 로터 열소킹 Tg57C 초과).
    brk = bd.Pos(x_axle - rotor_dia / 2 + 30, y - side * 66, axle_z + rotor_dia / 2 - 16) * \
        bd.Box(60, 22, 46)
    brk.label = "STEEL_caliper_bracket"; parts.append(brk)

    # --- 조향암 + 타이로드(양단 볼조인트) + 스티어링 랙 스터브 ---
    # 애커먼 개선: 볼 14.2도 인보드(킹핀->볼 선이 후축중심 지향) — X4 기구학 근거
    steer_knuckle = (x_axle - 93, y - side * 116, axle_z - 6)
    rack_pt = (x_axle - 110, side * 60, axle_z - 20)
    parts += _rod((x_axle, y - side * 92, axle_z - 6), steer_knuckle, 10, "STEEL_steer_arm")
    parts += _rod(steer_knuckle, rack_pt, 8, "STEEL_tie_rod", cap=11)
    # 랙 튜브(타이로드 인보드 볼이 붙는 곳) — Y축
    parts += _rod((x_axle - 110, side * 95, axle_z - 20),
                  (x_axle - 110, side * 5, axle_z - 20), 13, "STEEL_rack")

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
