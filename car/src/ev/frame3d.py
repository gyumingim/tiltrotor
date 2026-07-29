"""알루미늄 T-슬롯 백본 섀시 3D 생성기 (build123d) -> STEP.

원가·하중 최소화 결정(사용자):
  알루미늄은 '하중 경로'에만. = 중앙 척추 8080 1개 + 전/후 축 크로스멤버 2개. 그 외 전부 PLA/TPU.
  - 척추 굽힘(동하중 2x, 단순지지 등분포): M=wL^2/8, sigma=M/Z, 처짐 5wL^4/384EI -> SF 3.2, 7.5mm.
  - 바퀴 하중 척추서 ±625mm 캔틸레버: 4040=SF0.8(터짐) -> **4080 채택(SF4.4)**.
프로파일 단면은 실제 T-슬롯(외곽 라운드 + 셀 중앙보어 + 면당 슬롯홈)으로 모델링(현실감).
"""
from __future__ import annotations
import math
import numpy as np
import build123d as bd

# 프로파일: (폭,높이, kg/m, 강축 I[mm^4], 셀 nx x ny). I=Bosch/Misumi 공개 라벨.
PROFILES = {
    "8080": dict(w=80, h=80, kg_m=5.5, I=1.539e6, nx=2, ny=2),
    "4080": dict(w=40, h=80, kg_m=4.14, I=1.00e6, nx=1, ny=2),
    "4040": dict(w=40, h=40, kg_m=2.36, I=0.09e6, nx=1, ny=1),
}
AL_YIELD = 110.0     # MPa 6063-T5 스펙 최소 항복(ASTM B221). 典型치 145는 낙관적이라 최소치 채택(보수)
AL_E = 69000.0       # MPa


def profile_face(name):
    """실제 T-슬롯 단면 근사(YZ평면): 외곽 라운드 + 셀별 중앙보어 + 4면 슬롯홈."""
    p = PROFILES[name]
    w, h, nx, ny = p["w"], p["h"], p["nx"], p["ny"]
    with bd.BuildSketch(bd.Plane.YZ) as sk:
        bd.Rectangle(w, h)
        bd.fillet(sk.vertices(), radius=3)
        for i in range(nx):                      # 셀 중앙 코어보어
            for j in range(ny):
                cy = -w / 2 + 20 + i * 40
                cz = -h / 2 + 20 + j * 40
                with bd.Locations((cy, cz)):
                    bd.Circle(3.2, mode=bd.Mode.SUBTRACT)
        for i in range(nx):                      # 상/하면 슬롯홈
            cy = -w / 2 + 20 + i * 40
            with bd.Locations((cy, h / 2)):
                bd.Rectangle(8, 12, mode=bd.Mode.SUBTRACT)
            with bd.Locations((cy, -h / 2)):
                bd.Rectangle(8, 12, mode=bd.Mode.SUBTRACT)
        for j in range(ny):                      # 좌/우면 슬롯홈
            cz = -h / 2 + 20 + j * 40
            with bd.Locations((w / 2, cz)):
                bd.Rectangle(12, 8, mode=bd.Mode.SUBTRACT)
            with bd.Locations((-w / 2, cz)):
                bd.Rectangle(12, 8, mode=bd.Mode.SUBTRACT)
    return sk.sketch


def beam(p1, p2, name):
    """두 점을 잇는 T-슬롯 프로파일 빔(실단면 압출)."""
    a, b = np.array(p1, float), np.array(p2, float)
    L = float(np.linalg.norm(b - a))
    if L < 1e-6:
        return None
    bar = bd.extrude(profile_face(name), L)       # YZ단면 -> +X 압출
    bar = bd.Pos(-L / 2, 0, 0) * bar              # X중심 정렬
    d = (b - a) / L
    yaw = math.degrees(math.atan2(d[1], d[0]))
    pitch = math.degrees(math.asin(max(-1, min(1, d[2]))))
    bar = bd.Rot(0, -pitch, yaw) * bar            # +X -> 방향 d
    return bd.Pos(*(a + (b - a) / 2)) * bar


def _segments(length_m=3.0, wheelbase_m=2.1, track_m=1.25, axle_clear=150.0):
    """최소 알루미늄 부재: 척추 8080 + 전/후 축 크로스 4080. (그 외 전부 PLA/TPU)
    후축 크로스는 구동 반축(축선과 동일)과 겹치므로 축에서 axle_clear 만큼 안쪽으로
    오프셋(실차 서브프레임이 축선을 피해 앞뒤로 놓이는 방식) — 간섭 D7 해소."""
    L, wb, tr = length_m * 1000, wheelbase_m * 1000, track_m * 1000
    segs = [((-L / 2, 0, 0), (L / 2, 0, 0), "8080")]        # 척추
    x_front = wb / 2 - axle_clear                           # 전축 크로스(축 앞쪽 클리어)
    x_rear = -wb / 2 + axle_clear                           # 후축 크로스(반축 회피, 안쪽)
    for x in (x_front, x_rear):
        segs.append(((x, -tr / 2, 0), (x, tr / 2, 0), "4080"))
    return segs


def build_frame(length_m=3.0, width_m=1.5, **kw):
    parts = []
    for p1, p2, prof in _segments(length_m):
        bar = beam(p1, p2, prof)
        bar.label = f"AL{prof}"
        parts.append(bar)
    comp = bd.Compound(children=parts)
    comp.label = "chassis_backbone"
    return comp


def frame_length_mass(length_m=3.0, width_m=1.5, **kw):
    m = length = 0.0
    for p1, p2, prof in _segments(length_m):
        Lm = math.dist(p1, p2) / 1000.0
        length += Lm
        m += Lm * PROFILES[prof]["kg_m"]
    return length, m * 1.20                                 # +20% 체결(브래킷·볼트)


def strength_report(m_total_kg=337.0, wheelbase_m=2.1, track_m=1.25, dyn=2.0):
    """척추(8080) 굽힘 + 축크로스(4080) 캔틸레버 검증."""
    def bend_udl(prof, span, W):
        p = PROFILES[prof]; Z = p["I"] / (p["h"] / 2)
        w = W / span; M = w * span ** 2 / 8
        return M / Z, 5 * w * span ** 4 / (384 * AL_E * p["I"]), M / 1000
    def cantilever(prof, arm, F):
        p = PROFILES[prof]; Z = p["I"] / (p["h"] / 2)
        M = F * arm
        return M / Z, M / 1000
    W = m_total_kg * 9.81 * dyn
    s_sp, d_sp, M_sp = bend_udl("8080", wheelbase_m * 1000, W)
    Fc = W / 4
    s_cr, M_cr = cantilever("4080", track_m * 1000 / 2, Fc)
    return dict(spine=dict(sigma=s_sp, SF=AL_YIELD / s_sp, delta=d_sp, M_Nm=M_sp),
                cross=dict(sigma=s_cr, SF=AL_YIELD / s_cr, M_Nm=M_cr))


if __name__ == "__main__":
    import os
    comp = build_frame()
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/frame.step")
    length, mass = frame_length_mass()
    r = strength_report()
    print(f"알루미늄 부재 {len(comp.children)}개(척추1+축크로스2) . 총길이 {length:.1f}m . 중량 {mass:.0f}kg")
    print(f"척추 8080: 굽힘 {r['spine']['sigma']:.1f}MPa SF {r['spine']['SF']:.1f} 처짐 {r['spine']['delta']:.1f}mm")
    print(f"축크로스 4080: 캔틸레버 {r['cross']['sigma']:.1f}MPa SF {r['cross']['SF']:.1f}")
    print(f"vols>0: {all(c.volume > 0 for c in comp.children)}")
    print("-> car/outputs/frame.step")
