"""무게중심(CG)·전후/좌우 무게배분을 3D 기하에서 산출 (X10).

brakes()가 가정하는 h_cg=0.5m·무게배분을 실제 부품 질량×전역위치로 검증/대체.
각 리프의 질량(부피×밀도×폼팩터) × 전역중심(조상 Location 누적 적용) -> CG.
전역중심은 로컬 bbox중심을 Vertex로 만들어 누적 Location 곱(점 변환, 저비용).
운전자 70kg를 시트 위치에 추가. 사진 아님, 숫자.
"""
from __future__ import annotations
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np
import build123d as bd
from ev.assembly import build_vehicle
from ev import vehicle as V

# 재료 밀도(g/mm^3) + CG용 단순 폼팩터(프린트=채움/셸 평균, 금속=solid)
DENS = V.DENSITY
FORM = {"aluminum": 0.48, "steel": 1.0, "pla": 0.28, "tpu": 0.30}  # AL=T슬롯중공~48%, 강=solid, 프린트=채움근사(mass_budget과 정합)


def _leaf_mass_center(comp):
    """(리프 질량[kg], 전역중심[np3]) 리스트. 모터·배터리는 고정질량 별도 처리."""
    out = []
    def walk(node, acc):
        if getattr(node, "children", None):
            a2 = acc * node.location
            for ch in node.children:
                walk(ch, a2)
        else:
            lab = node.label or ""
            mat = V._classify_material(lab)
            if mat in ("motor", "battery"):          # 고정질량으로 별도 배치
                c = node.bounding_box().center()
                g = acc * bd.Vertex(c.X, c.Y, c.Z)
                out.append((mat, 0.0, np.array([g.X, g.Y, g.Z])))
                return
            try:
                vol = node.volume
            except Exception:
                return
            m = vol * DENS[mat] * FORM[mat] / 1000.0  # kg
            c = node.bounding_box().center()
            g = acc * bd.Vertex(c.X, c.Y, c.Z)
            out.append((mat, m, np.array([g.X, g.Y, g.Z])))
    walk(comp, bd.Location())
    return out


def cg_report(motor_kg=15.0, battery_kg=30.3, driver_kg=70.0,
              wheelbase_mm=2100.0, axle_z=225.0):
    comp = build_vehicle()
    leaves = _leaf_mass_center(comp)
    # 모터·배터리 중심(고정질량 배치용): 해당 라벨들의 평균 위치
    def mean_pos(matname):
        ps = [p for (mt, _m, p) in leaves if mt == matname]
        return np.mean(ps, axis=0) if ps else np.array([0, 0, axle_z])
    items = [(m, p) for (mt, m, p) in leaves if mt not in ("motor", "battery") and m > 0]
    items.append((motor_kg, mean_pos("motor")))
    items.append((battery_kg, mean_pos("battery")))
    # 운전자: 시트 근방(x~+50 앞쪽, z~시트착좌 ~ axle_z+320)
    items.append((driver_kg, np.array([50.0, -180.0, axle_z + 300.0])))

    M = sum(m for m, _ in items)
    cg = sum(m * p for m, p in items) / M

    # 전후 무게배분: CG_x 기준(전축 x=+wb/2, 후축 x=-wb/2)
    xf, xr = wheelbase_mm / 2, -wheelbase_mm / 2
    front_frac = (cg[0] - xr) / (xf - xr)         # 전축 반력 분율
    rear_frac = 1 - front_frac
    h_cg_m = cg[2] / 1000.0

    print("=" * 62)
    print("무게중심(CG) / 무게배분 — 3D 기하 산출 (X10)")
    print("=" * 62)
    print(f"총질량(운전자포함) {M:.0f} kg  (부품 {M-driver_kg:.0f} + 운전자 {driver_kg:.0f})")
    print(f"CG: x {cg[0]:+.0f}mm (0=휠베이스중앙, +전방)  y {cg[1]:+.0f}mm  z {cg[2]:.0f}mm")
    print(f"무게배분 전축 {front_frac*100:.0f}% / 후축 {rear_frac*100:.0f}%")
    print(f"CG 높이 h_cg = {h_cg_m:.3f} m")
    print(f"\n[brakes() 가정 검증]")
    print(f"  가정 h_cg = 0.500 m,  산출 {h_cg_m:.3f} m -> "
          f"{'가정 보수적(실제 낮음, 하중이동 과대추정=안전측)' if h_cg_m < 0.5 else '가정보다 높음 -> 하중이동 과소, 재검토'}")
    print(f"  가정 전후 50/50,  산출 {front_frac*100:.0f}/{rear_frac*100:.0f}")
    findings = []
    if abs(cg[1]) > 60:
        findings.append(f"좌우 CG y {cg[1]:+.0f}mm 편중(모터 오프셋 등) -> 좌우 하중 불균형.")
    if front_frac < 0.35 or front_frac > 0.65:
        findings.append(f"전후 배분 {front_frac*100:.0f}/{rear_frac*100:.0f} 편중 -> 조향/제동 밸런스 영향.")
    if findings:
        print("\n설계 소견(정직):")
        for f in findings:
            print("  [!]", f)
    return dict(M=M, cg=cg, front_frac=front_frac, h_cg_m=h_cg_m)


if __name__ == "__main__":
    cg_report()
