"""차동(개방 베벨) 3D 생성기 (build123d) -> STEP.

Gleason 콘각 근거: 피치콘각 delta1=atan(Z1/Z2), delta2=90-delta1 (Sigma=90).
베벨기어는 콘 프러스텀 + 대단부 방사 슬롯(캐슬형 근사, 유효솔리드 보장).
사이드기어 2개(축 X) + 스파이더 N개(직각축) 중심에서 만남 + 십자핀 + 캐리어 링.
"""
from __future__ import annotations
import math
import build123d as bd


def bevel_gear(m, z, z_mate, width_frac=0.33, teeth=True):
    """직선베벨 근사 솔리드. 대단부 피치반경 R=m z/2, 콘각=atan(z/z_mate)."""
    R = m * z / 2
    delta = math.atan2(z, z_mate)          # 피치콘각
    Re = R / math.sin(delta) if math.sin(delta) > 1e-6 else R * 3
    b = Re * width_frac                     # 이폭(콘거리 따라)
    h = b * math.cos(delta)                 # 축방향 높이
    r_small = max(R - b * math.sin(delta), 1.0)
    body = bd.Cone(bottom_radius=R, top_radius=r_small, height=h)
    if teeth:
        slot_w = math.pi * m / 2 * 0.85
        with bd.BuildSketch(bd.Plane.XY) as sk:      # 대단부(z=0 아래) 근처 슬롯
            with bd.PolarLocations(R * 0.95, z):
                bd.Rectangle(m * 2.5, slot_w)
        slots = bd.Pos(0, 0, m) * bd.extrude(sk.sketch, m * 2.5, both=True)
        body = body - slots
    # 축 보어
    body = body - bd.Cylinder(max(m, 4), h * 3)
    return body


def _oriented(gear, rot, offset):
    """콘 기본축(+Z)을 rot로 돌리고 offset만큼 이동. 소단부(apex)가 중심을 향하도록
    먼저 z를 뒤집어(Rot(180,0,0)) 대단부가 바깥을 보게 한 뒤 배치."""
    g = bd.Rot(180, 0, 0) * gear          # 대단부를 -z(바깥)로
    g = rot * g
    return bd.Pos(*offset) * g


def build_differential(m=5.0, z_side=24, z_spider=16, n_spider=4):
    parts = []
    Rs = m * z_side / 2          # 사이드 대단부 반경
    Rp = m * z_spider / 2        # 스파이더 대단부 반경
    d_side = Rp + 4              # 사이드 apex를 중심서 살짝 띄움
    d_spider = Rs + 4
    # 사이드기어 2개: X축 (+z를 +-X로)
    parts.append(_oriented(bevel_gear(m, z_side, z_spider), bd.Rot(0, 90, 0), (d_side, 0, 0)))
    parts[-1].label = "PLA_side_R"
    parts.append(_oriented(bevel_gear(m, z_side, z_spider), bd.Rot(0, -90, 0), (-d_side, 0, 0)))
    parts[-1].label = "PLA_side_L"
    # 스파이더: Z축 2개 (+ Y축 2개 if n=4)
    specs = [(bd.Rot(-90, 0, 0), (0, 0, d_spider)), (bd.Rot(90, 0, 0), (0, 0, -d_spider))]
    if n_spider == 4:
        specs += [(bd.Rot(90, 0, 0) * bd.Rot(0, 90, 0), (0, d_spider, 0)),
                  (bd.Rot(-90, 0, 0) * bd.Rot(0, 90, 0), (0, -d_spider, 0))]
    for i, (rot, off) in enumerate(specs):
        parts.append(_oriented(bevel_gear(m, z_spider, z_side), rot, off))
        parts[-1].label = f"PLA_spider_{i+1}"
    # 십자핀 (Z + Y)
    pin = bd.Cylinder(m * 0.8, 2 * d_spider + Rp) + bd.Rot(90, 0, 0) * bd.Cylinder(m * 0.8, 2 * d_spider + Rp)
    pin.label = "PLA_crosspin"
    parts.append(pin)
    # 캐리어 링
    Rc = d_side + Rs + 6
    carrier = bd.Cylinder(Rc + 6, 2 * (d_side + Rs) * 0.6) - bd.Cylinder(Rc, 2 * (d_side + Rs))
    carrier.label = "PLA_carrier"
    parts.append(carrier)
    return bd.Compound(children=parts)


if __name__ == "__main__":
    import os
    comp = build_differential(m=5.0, z_side=24, z_spider=16, n_spider=4)
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/differential.step")
    print("bodies:", len(comp.children), "-> car/outputs/differential.step")
    print("vols>0:", all(c.volume > 0 for c in comp.children))
