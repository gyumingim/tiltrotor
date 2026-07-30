"""3D 기하 어서션 스위트 - 조립체를 '사진'이 아니라 '숫자'로 검증 (HARNESS 규칙).

build_vehicle() Compound과 build_powertrain() 정보를 받아
접지(z_min), 네바퀴 코너 배치, 솔리드 유효성(부피>0), 유성 맞물림 중심거리,
서브어셈블리 최장축/풋프린트, 핵심 쌍의 비간섭을 전부 수치로 확인한다.
렌더 이미지는 일절 보지 않는다.

Run: PYTHONIOENCODING=utf-8 .venv/Scripts/python.exe car/tests/test_geom3d.py
"""
import math, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import build123d as bd
from ev.assembly import build_vehicle, AXLE_Z, WHEEL_DIA
from ev.powertrain3d import build_powertrain
from ev.gears3d import build_planetary
from ev import driveline_pla as D

FAIL = []


def chk(cond, msg):
    print(("PASS " if cond else "FAIL ") + msg)
    if not cond:
        FAIL.append(msg)


def _leaves(node, acc):
    """리프 솔리드 수집 (전역변환 없음: 부피는 강체변환 불변)."""
    if getattr(node, "children", None):
        for ch in node.children:
            _leaves(ch, acc)
    else:
        acc.append(node)


def _bbox(node):
    return node.bounding_box()


def _radial(node):
    """Z축에서 무게중심까지 반경 (유성 배치반경 정밀 측정)."""
    c = node.center(bd.CenterOf.MASS)
    return math.hypot(c.X, c.Y)


# 조립체는 한 번만 만든다 (build_vehicle ~3.4s).
VEH = build_vehicle()
SUBS = {c.label: c for c in VEH.children}


# ---------- 1. 접지: 조립체 최저점 z ~ 0 ----------
def test_ground_contact():
    z_min = VEH.bounding_box().min.Z
    chk(abs(z_min) <= 3.0,
        f"접지: 조립체 최저 z={z_min:.2f}mm ~ 0 (바퀴가 바닥에, 뜨거나 잠기지 않음)")


# ---------- 2. 네 바퀴가 네 코너에 ----------
def test_four_wheels_corners():
    r = WHEEL_DIA / 2.0                      # 225: 바퀴 반경(=z_max 기대)
    ax = 1050.0                              # 전/후축 |x|
    for lbl, xsign in (("front_axle", +1), ("powertrain_rear", -1)):
        b = _bbox(SUBS[lbl])
        # 좌우 양쪽 바퀴 (트랙 y=+-625, 타이어폭으로 +-700까지)
        chk(b.min.Y <= -620 and b.max.Y >= 620,
            f"{lbl}: 좌우 바퀴 존재 Y[{b.min.Y:.0f},{b.max.Y:.0f}] (트랙 +-625 커버)")
        # 접지~바퀴상단
        chk(abs(b.min.Z) <= 3.0 and b.max.Z >= 2 * r - 10,
            f"{lbl}: 바퀴 높이 Z[{b.min.Z:.0f},{b.max.Z:.0f}] (접지~직경 {2*r:.0f})")
        # 전/후 위치: 바깥 타이어 가장자리가 축+-반경 도달
        outer = b.max.X if xsign > 0 else b.min.X
        chk(abs(abs(outer) - (ax + r)) <= 15,
            f"{lbl}: 축 x={xsign*ax:.0f} 바깥날 |x|={abs(outer):.0f} ~ {ax+r:.0f}")


# ---------- 3. 모든 리프 솔리드 부피>0 ----------
def test_all_solids_valid():
    acc = []
    _leaves(VEH, acc)
    bad = [s for s in acc if not (s.volume > 0)]
    chk(len(bad) == 0,
        f"유효 솔리드: {len(acc)}개 중 부피<=0 인 것 {len(bad)}개 (0 이어야 함)")


# ---------- 4. 유성 맞물림 중심거리 + 조립조건 ----------
def test_planetary_mesh():
    _pt, info = build_powertrain(wheel_dia=WHEEL_DIA)
    N = info["n_planet"]                     # 설계값 재선언 금지(B5): 유도결과에서 받는다
    for si, (m, Zs, Zp, Zr) in enumerate(info["stages"]):
        tag = f"stage{si+1}(m{m} Zs{Zs} Zp{Zp} Zr{Zr})"
        # 맞물림 조건 (정확)
        chk(Zr == Zs + 2 * Zp, f"유성 메싱 Zr=Zs+2Zp {tag}")
        chk((Zs + Zr) % N == 0, f"유성 조립 (Zs+Zr)%{N}==0 {tag}")
        # 배치반경 a = m(Zs+Zp)/2 가 실제 기하에 반영됐는지 (무게중심으로 측정)
        a = m * (Zs + Zp) / 2.0
        w = D.K_FACE * m
        pl = build_planetary(m, Zs, Zp, Zr, N, w, sun_bore=60.0, herringbone=False)
        planet = next(c for c in pl.children if c.label == "PLA_planet1")
        r_meas = _radial(planet)
        chk(abs(r_meas - a) <= 1e-3,
            f"유성 배치반경 실측 {r_meas:.3f} = a=m(Zs+Zp)/2 {a:.3f} {tag}")


# ---------- 4b. 기어/차동 sanity ----------
def test_gear_sanity():
    _pt, info = build_powertrain(wheel_dia=WHEEL_DIA)
    for si, (m, Zs, Zp, Zr) in enumerate(info["stages"]):
        tag = f"stage{si+1}"
        chk(Zr - Zp > 9, f"유성 무간섭 Zr-Zp>9 ({Zr-Zp}) {tag}")
        d_ring = m * Zr
        chk(d_ring > 0 and Zr > Zp,
            f"링 피치경 m*Zr={d_ring:.0f}>0, Zr>Zp {tag}")
    md = info["m_diff"]
    chk(md in D.STD_MODULES, f"차동 모듈 표준값 m_diff={md}")


# ---------- 5. 서브어셈블리 최장축/풋프린트 ----------
def _longest_axis(b):
    return max((("X", b.size.X), ("Y", b.size.Y), ("Z", b.size.Z)),
               key=lambda t: t[1])[0]


def test_subassembly_extents():
    bc = _bbox(SUBS["chassis"])
    chk(_longest_axis(bc) == "X",
        f"섀시 최장축=X (길이) size=({bc.size.X:.0f},{bc.size.Y:.0f},{bc.size.Z:.0f})")
    for lbl in ("powertrain_rear", "front_axle"):
        b = _bbox(SUBS[lbl])
        chk(_longest_axis(b) == "Y",
            f"{lbl} 최장축=Y (횡배치) size=({b.size.X:.0f},{b.size.Y:.0f},{b.size.Z:.0f})")
    # 배터리는 섀시(플로어) 풋프린트 안
    bb = _bbox(SUBS["battery"])
    chk(bb.min.X >= bc.min.X and bb.max.X <= bc.max.X and
        bb.min.Y >= bc.min.Y and bb.max.Y <= bc.max.Y,
        f"배터리 X[{bb.min.X:.0f},{bb.max.X:.0f}] Y[{bb.min.Y:.0f},{bb.max.Y:.0f}] "
        f"가 섀시 풋프린트 X[{bc.min.X:.0f},{bc.max.X:.0f}] Y[{bc.min.Y:.0f},{bc.max.Y:.0f}] 안")


# ---------- 6. 핵심 쌍 비간섭 (앞바퀴 vs 뒷바퀴, X 미겹침) ----------
def test_key_pair_no_overlap():
    bf = _bbox(SUBS["front_axle"])
    br = _bbox(SUBS["powertrain_rear"])
    gap = bf.min.X - br.max.X
    chk(gap > 0,
        f"전축(X>={bf.min.X:.0f}) vs 후축(X<={br.max.X:.0f}) X 미겹침 gap={gap:.0f}mm")


if __name__ == "__main__":
    for fn in [test_ground_contact, test_four_wheels_corners, test_all_solids_valid,
               test_planetary_mesh, test_gear_sanity, test_subassembly_extents,
               test_key_pair_no_overlap]:
        fn()
    print("\n" + ("=" * 50))
    if FAIL:
        print(f"실패 {len(FAIL)}건:")
        for f in FAIL:
            print("  -", f)
        sys.exit(1)
    print("전체 통과.")
