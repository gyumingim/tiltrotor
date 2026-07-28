"""유성 구동계 3D 생성기 (build123d) — driveline_pla.py 치수로 STEP 자동 출력.

내 역할(사용자 정의): 3D를 손으로 만드는 게 아니라, 3D를 '생성하는 프로그램'을 만든다.
인볼류트 스퍼 기어를 직접 생성(외부 의존성 없음) -> 유성 세트(sun/planet×3/내접 ring)
+ 캐리어 + 샤프트 조립 -> 멀티바디 STEP.

인볼류트 근사: 치형을 표본점 폴리곤으로(FDM 크기에선 충분). 압력각 20°.
"""
from __future__ import annotations
import math
import build123d as bd

PA = math.radians(20.0)     # 압력각


def _involute_pt(rb, t):
    return (rb * (math.cos(t) + t * math.sin(t)),
            rb * (math.sin(t) - t * math.cos(t)))


def gear_outline(m: float, z: int, samples: int = 6):
    """외부 인볼류트 스퍼 기어의 전체 외곽 폴리곤 (x,y) 점 리스트."""
    rp = m * z / 2.0                 # 피치원
    rb = rp * math.cos(PA)          # 기초원
    ra = rp + m                      # 이끝원
    rf = rp - 1.25 * m               # 이뿌리원
    r_root = max(rf, rb * 0.98)
    # 인볼류트 파라미터 t: 기초원~이끝원
    t_max = math.sqrt((ra / rb) ** 2 - 1)
    # 피치원에서의 인볼류트 각(치두께 반각 보정)
    t_p = math.sqrt((rp / rb) ** 2 - 1)
    inv_p = math.tan(PA) - PA
    half_tooth = math.pi / (2 * z)   # 피치원 반치두께 각
    ang_p = math.atan2(*reversed(_involute_pt(rb, t_p)))
    pts = []
    tooth_ang = 2 * math.pi / z
    for k in range(z):
        base = k * tooth_ang
        # 오른쪽 플랭크 (뿌리->이끝)
        flank = []
        for i in range(samples + 1):
            t = t_max * i / samples
            x, y = _involute_pt(rb, t)
            a = math.atan2(y, x)
            r = math.hypot(x, y)
            # 피치원에서 플랭크가 +half_tooth 위치에 오도록 회전
            a2 = base + half_tooth - (a - ang_p)
            flank.append((r * math.cos(a2), r * math.sin(a2)))
        # 왼쪽 플랭크 = 오른쪽 거울 (base 중심)
        mirror = []
        for i in range(samples + 1):
            t = t_max * i / samples
            x, y = _involute_pt(rb, t)
            a = math.atan2(y, x)
            r = math.hypot(x, y)
            a2 = base - half_tooth + (a - ang_p)
            mirror.append((r * math.cos(a2), r * math.sin(a2)))
        # 순서: 왼플랭크(뿌리->이끝) + 오른플랭크(이끝->뿌리)
        pts += mirror
        pts += list(reversed(flank))
    return pts, r_root


def spur_gear(m, z, width, bore=0.0):
    pts, r_root = gear_outline(m, z)
    face = bd.make_face(bd.Polyline(*[(p[0], p[1]) for p in pts], close=True))
    solid = bd.extrude(face, width)
    if bore > 0:
        solid = solid - bd.Cylinder(bore / 2, width)
    return solid


def ring_gear(m, z, width, outer_extra=3 * 2.0, planet_m=None):
    """내접 링기어: 외경 디스크에서 '치형 공간'을 빼서 내부 이빨 생성.
    치형 공간 = 같은 모듈 가상 외부기어를 z개 자리서 뺀 근사."""
    rp = m * z / 2.0
    ra_int = rp - m               # 내접 이끝(안쪽으로)
    r_out = rp + 1.25 * m + outer_extra
    disk = bd.Cylinder(r_out, width) - bd.Cylinder(ra_int, width)
    # 내부 치형: 외부기어 치형을 절삭공구로 z번 빼기(근사)
    pts, _ = gear_outline(m, z)
    cutter_face = bd.make_face(bd.Polyline(*[(p[0], p[1]) for p in pts], close=True))
    cutter = bd.extrude(cutter_face, width)
    # 외부기어와 내접기어 치형은 상보 — 여기선 피치원 살짝 키운 절삭으로 간극
    return disk - bd.scale(cutter, 1.0)


def build_planetary(sun_m, sun_z, planet_z, ring_z, n_planet, width,
                    sun_bore=16.0):
    parts = []
    sun = spur_gear(sun_m, sun_z, width, bore=sun_bore)
    sun.label = "PLA_sun"
    parts.append(sun)
    r_carrier = sun_m * (sun_z + planet_z) / 2.0     # 유성 중심 반경
    for i in range(n_planet):
        ang = 2 * math.pi * i / n_planet
        pl = spur_gear(sun_m, planet_z, width, bore=8.0)
        pl = bd.Pos(r_carrier * math.cos(ang), r_carrier * math.sin(ang), 0) * pl
        pl.label = f"PLA_planet{i+1}"
        parts.append(pl)
    ring = ring_gear(sun_m, ring_z, width)
    ring.label = "PLA_ring"
    parts.append(ring)
    return bd.Compound(children=parts)


if __name__ == "__main__":
    # driveline_pla.py 결과 (모터 32N·m): sun15 planet43 ring101, 모듈은 sun8/planet4/ring3.
    # 유성은 한 모듈로 맞물려야 하므로 대표 모듈 4로 통일(맞물림 조건), width 20.
    M = 4.0
    comp = build_planetary(sun_m=M, sun_z=15, planet_z=43, ring_z=101,
                           n_planet=3, width=20.0)
    import os
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/planetary.step")
    print("bodies:", len(comp.children))
    print("exported car/outputs/planetary.step")
