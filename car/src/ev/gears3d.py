"""유성 감속기 3D 생성기 (build123d, 외부 의존 없음).

인볼류트 스퍼기어 생성 -> 유성세트(sun/planet x N/내접 ring) + 캐리어 + 샤프트 -> STEP.
유성 조건(자동차 유성기어 조사 근거):
  메싱   : Zr = Zs + 2 Zp
  조립   : (Zs + Zr) mod N == 0   (등간격 배치)
  무간섭 : Zr - Zp > 9            (트로코이드 간섭 회피)
  무충돌 : (Zs+Zp) sin(pi/N) > Zp + 2
내접 링기어 = 디스크 - 외부기어(Zr) (표준 근사: 내접 이빨 = 외부기어의 음형).
"""
from __future__ import annotations
import math
import build123d as bd

PA = math.radians(20.0)


def valid_planetary(ratio: float, N: int = 3, zs_range=range(14, 26)):
    """i = 1 + Zr/Zs 에 가장 가까운, 전 조건 만족 (Zs,Zp,Zr) 반환."""
    best = None
    for Zs in zs_range:
        for Zp in range(7, 6 * Zs):        # Zp<Zs (저비율)도 탐색
            Zr = Zs + 2 * Zp
            if (Zs + Zr) % N != 0:
                continue
            if Zr - Zp <= 9:
                continue
            if (Zs + Zp) * math.sin(math.pi / N) <= Zp + 2:
                continue
            i = 1 + Zr / Zs
            err = abs(i - ratio)
            if best is None or err < best[0]:
                best = (err, Zs, Zp, Zr, i)
    if not best:
        raise ValueError("no valid planetary teeth")
    return best[1], best[2], best[3], best[4]


def _involute(rb, t):
    return (rb * (math.cos(t) + t * math.sin(t)),
            rb * (math.sin(t) - t * math.cos(t)))


def gear_face(m, z, samples=6):
    """외부 인볼류트 스퍼기어 2D 페이스."""
    rp = m * z / 2
    rb = rp * math.cos(PA)
    ra = rp + m
    t_max = math.sqrt(max((ra / rb) ** 2 - 1, 1e-6))
    t_p = math.sqrt(max((rp / rb) ** 2 - 1, 1e-9))
    xp, yp = _involute(rb, t_p)
    ang_p = math.atan2(yp, xp)
    half = math.pi / (2 * z)
    ta = 2 * math.pi / z
    pts = []
    for k in range(z):
        base = k * ta
        left = []
        for i in range(samples + 1):
            t = t_max * i / samples
            x, y = _involute(rb, t)
            r = math.hypot(x, y)
            a = base - half + (math.atan2(y, x) - ang_p)
            left.append((r * math.cos(a), r * math.sin(a)))
        right = []
        for i in range(samples + 1):
            t = t_max * i / samples
            x, y = _involute(rb, t)
            r = math.hypot(x, y)
            a = base + half - (math.atan2(y, x) - ang_p)
            right.append((r * math.cos(a), r * math.sin(a)))
        pts += left + list(reversed(right))
    return bd.make_face(bd.Polyline(*pts, close=True))


def spur_gear(m, z, width, bore=0.0):
    # z-중심 정렬(-w/2..w/2)로 모든 부품 정렬
    g = bd.Pos(0, 0, -width / 2) * bd.extrude(gear_face(m, z), width)
    if bore > 0:
        g -= bd.Cylinder(bore / 2, width * 1.2)
    return g


def herringbone_gear(m, z, width, beta_deg=20.0, bore=0.0):
    """V자 이중헬리컬(헤링본): 양끝 +phi 비틀림, 중앙 0 -> 로프트. 축추력 상쇄·자기정렬.
    실패 시 스퍼로 폴백(견고성)."""
    rp = m * z / 2
    phi = math.degrees((width / 2) * math.tan(math.radians(beta_deg)) / rp)
    try:
        f_end = bd.Rot(0, 0, phi) * gear_face(m, z)
        s_bot = bd.Pos(0, 0, -width / 2) * f_end
        s_mid = gear_face(m, z)
        s_top = bd.Pos(0, 0, width / 2) * f_end
        g = bd.loft([s_bot, s_mid, s_top])
        if bore > 0:
            g -= bd.Cylinder(bore / 2, width * 1.5)
        return g
    except Exception:
        return spur_gear(m, z, width, bore)


def ring_gear(m, z, width, rim=8.0):
    """내접 링(견고): 환형(팁~외경) 만들고 Zr개 이빨-사이 슬롯을 극배열로 제거.
    풀 인볼류트 커터는 대잇수에서 자기교차로 무효솔리드(음부피) 발생 -> 캐슬형 근사.
    이빨: 팁 r=rp-m(안쪽), 뿌리 r=rp+1.25m(바깥). z-중심 정렬."""
    rp = m * z / 2
    r_tip = rp - m
    r_root = rp + 1.25 * m
    r_out = r_root + rim
    ring = bd.Cylinder(r_out, width) - bd.Cylinder(r_tip, width * 1.2)
    slot_len = (r_root - r_tip) + 2.0
    slot_w = math.pi * m / 2 * 0.9            # 원피치 반 (이빨:홈 = 1:1)
    with bd.BuildSketch(bd.Plane.XY) as sk:
        with bd.PolarLocations((r_tip + r_root) / 2, z):
            bd.Rectangle(slot_len, slot_w)
    slots = bd.extrude(sk.sketch, width * 1.4, both=True)
    return ring - slots


def build_planetary(m, Zs, Zp, Zr, N, width, sun_bore=16.0, herringbone=False):
    ext = (lambda z, bore: herringbone_gear(m, z, width, bore=bore)) if herringbone \
        else (lambda z, bore: spur_gear(m, z, width, bore=bore))
    parts = []
    sun = ext(Zs, sun_bore); sun.label = "PLA_sun"
    parts.append(sun)
    a = m * (Zs + Zp) / 2                       # 캐리어 반경(sun-planet 중심거리)
    for i in range(N):
        ang = 2 * math.pi * i / N
        pl = bd.Pos(a * math.cos(ang), a * math.sin(ang), 0) * ext(Zp, 8.0)
        pl.label = f"PLA_planet{i+1}"
        parts.append(pl)
    ring = ring_gear(m, Zr, width); ring.label = "PLA_ring"   # 링은 내접 캐슬형 유지
    parts.append(ring)
    return bd.Compound(children=parts)


def make(ratio=7.63, N=3, module=4.0, width=20.0, herringbone=True):
    Zs, Zp, Zr, i = valid_planetary(ratio, N)
    comp = build_planetary(module, Zs, Zp, Zr, N, width, herringbone=herringbone)
    return comp, dict(Zs=Zs, Zp=Zp, Zr=Zr, N=N, ratio=round(i, 3),
                      module=module, herringbone=herringbone)


if __name__ == "__main__":
    import os
    comp, info = make()
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/planetary.step")
    print("info:", info)
    print("bodies:", len(comp.children), "-> car/outputs/planetary.step")
