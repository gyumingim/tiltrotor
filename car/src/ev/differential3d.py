"""차동(개방 베벨) 3D 생성기 (build123d) -> STEP.

Gleason 콘각 근거: 피치콘각 delta1=atan(Z1/Z2), delta2=90-delta1 (Sigma=90).
베벨기어는 콘 프러스텀 + 대단부 방사 슬롯(캐슬형 근사, 유효솔리드 보장).
사이드기어 2개(축 X) + 스파이더 N개(직각축) 중심에서 만남 + 십자핀 + 캐리어 링.
"""
from __future__ import annotations
import math
import build123d as bd


def bevel_gear(m, z, z_mate, width_frac=0.30, teeth=True):
    """직선베벨: apex(피치콘 꼭지)를 로컬 원점 z=0에, +Z축으로 대단부 바깥.
    Gleason: 피치콘각 delta=atan(z/z_mate), 콘거리 Re=R/sin(delta).
    프러스텀 = 콘거리 (Re-b)~Re 구간 로프트. 이렇게 하면 여러 기어 apex를 원점에
    모아 중심서 겹침없이 맞물린다."""
    R = m * z / 2
    delta = math.atan2(z, z_mate)
    Re = R / math.sin(delta) if math.sin(delta) > 1e-6 else R * 3
    b = Re * width_frac
    z2, r2 = Re * math.cos(delta), R                       # 대단부(heel)
    z1, r1 = (Re - b) * math.cos(delta), (Re - b) * math.sin(delta)  # 소단부(toe)
    body = bd.loft([bd.Pos(0, 0, z1) * bd.Circle(max(r1, 0.5)),
                    bd.Pos(0, 0, z2) * bd.Circle(r2)])
    if teeth:
        slot_w = math.pi * m / 2 * 0.8
        with bd.BuildSketch(bd.Plane.XY.offset(z2)) as sk:  # 대단부 평면서 절삭
            with bd.PolarLocations(R * 0.9, z):
                bd.Rectangle(m * 3, slot_w)
        body = body - bd.Pos(0, 0, z2) * bd.extrude(sk.sketch, -m * 4)
    return body


def build_differential(m=5.0, z_side=24, z_spider=16, n_spider=4):
    """4베벨을 apex 원점 공유로 배치 -> 중심서 겹침없이 맞물림(D5 개선).
    사이드기어 축=X, 스파이더 축=Z(+Y if n=4). 각 기어 apex가 원점."""
    parts = []
    # 축별 회전(+Z 로컬축을 목표축으로). apex가 원점이라 이동 불필요.
    side = [("PLA_side_R", bd.Rot(0, 90, 0)), ("PLA_side_L", bd.Rot(0, -90, 0))]
    for lab, rot in side:
        g = rot * bevel_gear(m, z_side, z_spider)
        g.label = lab
        parts.append(g)
    spider_rot = [bd.Rot(-90, 0, 0), bd.Rot(90, 0, 0)]
    if n_spider == 4:
        spider_rot += [bd.Rot(0, 0, 90) * bd.Rot(-90, 0, 0), bd.Rot(0, 0, 90) * bd.Rot(90, 0, 0)]
    for i, rot in enumerate(spider_rot):
        g = rot * bevel_gear(m, z_spider, z_side)
        g.label = f"PLA_spider_{i+1}"
        parts.append(g)
    Re = (m * z_side / 2) / math.sin(math.atan2(z_side, z_spider))
    # 십자핀
    pin = bd.Cylinder(m * 0.7, 1.8 * Re) + bd.Rot(90, 0, 0) * bd.Cylinder(m * 0.7, 1.8 * Re)
    pin.label = "PLA_crosspin"
    parts.append(pin)
    # 캐리어 링(기어 바깥 둘레)
    Rc = Re + m * 3
    carrier = bd.Cylinder(Rc + 8, Re * 1.3) - bd.Cylinder(Rc, Re * 1.5)
    carrier.label = "PLA_carrier"
    parts.append(carrier)
    return bd.Compound(children=parts)


if __name__ == "__main__":
    import os, sys
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    # D8 수정: 모듈을 driveline 사이징(연속강도)과 동기화 -> CAD와 강도치수 일치
    from ev import driveline_pla as D
    from ev.powertrain3d import _stage_params
    _stages, m_diff = _stage_params()
    comp = build_differential(m=m_diff, z_side=24, z_spider=16, n_spider=4)
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/differential.step")
    print(f"module m{m_diff} (driveline 동기화) bodies:", len(comp.children), "-> car/outputs/differential.step")
    print("vols>0:", all(c.volume > 0 for c in comp.children))
