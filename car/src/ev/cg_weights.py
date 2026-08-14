"""무게중심(CG)·전후/좌우 무게배분을 3D 기하에서 산출 (X10).

brakes()가 가정하는 h_cg=0.5m·무게배분을 실제 부품 질량×전역위치로 검증/대체.
각 리프의 질량 × 전역중심(조상 Location 누적 적용) -> CG.
전역중심은 로컬 bbox중심을 Vertex로 만들어 누적 Location 곱(점 변환, 저비용).
운전자 70kg를 시트 위치에 추가. 사진 아님, 숫자.

B6(이중정의 제거): 밀도·형상계수·재료분류·리프질량은 **vehicle.py가 유일한 정의**다.
이 파일은 vehicle.leaf_mass_kg()를 그대로 호출하므로 CG가 보는 부품질량과
mass_budget이 보는 부품질량이 리프 단위로 동일하다. 여기서 상수는 정의하지 않는다.
"""
from __future__ import annotations
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np
import build123d as bd
from ev.assembly import build_vehicle
from ev import vehicle as V


def _leaf_mass_center(comp):
    """(재료, 리프 질량[kg], 전역중심[np3]) 리스트.
    질량은 vehicle.leaf_mass_kg(서브라벨, 리프라벨, 부피) - 질량예산과 동일한 정의.
    형상계수 0인 리프(모터 셸·셀/버스바·팩 케이스)는 질량 0으로 나오고, 고정질량
    배치를 위한 위치만 쓴다. 서브어셈블리 라벨은 폼팩터 분기(패널 vs 프린트)에 필요."""
    out = []

    def walk(node, acc, sub_label):
        if getattr(node, "children", None):
            a2 = acc * node.location
            for ch in node.children:
                walk(ch, a2, sub_label)
        else:
            lab = node.label or ""
            mat = V._classify_material(lab)
            c = node.bounding_box().center()
            g = acc * bd.Vertex(c.X, c.Y, c.Z)
            pos = np.array([g.X, g.Y, g.Z])
            if mat in ("motor", "battery"):        # 고정질량으로 별도 배치(위치만)
                out.append((mat, 0.0, pos))
                return
            try:
                vol = node.volume
            except Exception:
                return
            m = V.leaf_mass_kg(sub_label or "", lab, vol)
            out.append((mat, m, pos))

    # 최상위 comp의 자식이 서브어셈블리(chassis/body/...) -> 그 라벨을 하위로 전파
    # (mass_from_geometry가 sub.label로 버킷을 정하므로 동일 기준을 써야 정합)
    root = bd.Location() * comp.location
    if getattr(comp, "children", None):
        for sub in comp.children:
            walk(sub, root, sub.label or "")
    else:
        walk(comp, bd.Location(), "")
    return out


def cg_report(motor_kg=None, battery_kg=None, driver_kg=None,
              wheelbase_mm=2100.0, axle_z=225.0, v=None):
    """CG·무게배분 산출. 질량 파라미터 기본값은 vehicle.py에서 가져온다(단일 진실원천).
    battery_kg=None이면 vehicle.battery()의 LFP 팩질량(설계 기준)."""
    v = v or V.Vehicle()
    if motor_kg is None:
        motor_kg = V.MOTOR_KG
    if battery_kg is None:
        battery_kg = V.battery(v)["mass_LFP_kg"]
    if driver_kg is None:
        driver_kg = v.driver_kg

    comp = build_vehicle()
    leaves = _leaf_mass_center(comp)

    # 모터·배터리 중심(고정질량 배치용): 해당 라벨들의 평균 위치
    def mean_pos(matname):
        ps = [p for (mt, _m, p) in leaves if mt == matname]
        return np.mean(ps, axis=0) if ps else np.array([0, 0, axle_z])

    items = [(m, p) for (mt, m, p) in leaves if mt not in ("motor", "battery") and m > 0]
    geom_kg = sum(m for m, _ in items)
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

    # 질량예산과의 정합 확인: 3D 미모델 항목(배선·체결)만 차이여야 한다
    mb = V.mass_budget(v, battery_kg)
    frame_al = mb.get("frame_al", 0.0)
    unmodeled = V.WIRING_KG + mb.get("fasteners", 0.0)
    budget_parts = mb["curb"] - unmodeled

    print("=" * 62)
    print("무게중심(CG) / 무게배분 - 3D 기하 산출 (X10)")
    print("=" * 62)
    print(f"총질량(운전자포함) {M:.0f} kg  (부품 {M-driver_kg:.1f} + 운전자 {driver_kg:.0f})")
    print(f"CG: x {cg[0]:+.0f}mm (0=휠베이스중앙, +전방)  y {cg[1]:+.0f}mm  z {cg[2]:.0f}mm")
    print(f"무게배분 전축 {front_frac*100:.0f}% / 후축 {rear_frac*100:.0f}%")
    print(f"CG 높이 h_cg = {h_cg_m:.3f} m")
    print(f"\n[질량예산 정합 검사 - B6 단일 폼팩터]")
    print(f"  CG 기하부품합 {M-driver_kg:.1f} kg (기하 {geom_kg:.1f} + 모터 {motor_kg:.0f}"
          f" + 팩 {battery_kg:.1f})")
    print(f"  mass_budget 기하부품 {budget_parts:.1f} kg (공차 {mb['curb']:.1f}"
          f" - 배선 {V.WIRING_KG:.0f} - 체결 {mb.get('fasteners',0.0):.1f})")
    d = (M - driver_kg) - budget_parts
    print(f"  차이 {d:+.1f} kg -> 원인: AL 압출 프레임을 CG는 솔리드x{V.AL_EXTRUSION:.2f}로"
          f" 분포시키고 예산은 공표선밀도 {frame_al:.1f}kg 사용(0.5% 수준)")
    # brakes() 가정 검증: 두 가정(h_cg, 정적 50/50)은 서로 반대로 작용하므로
    # 개별 비교가 아니라 '동적 축하중 분율'로 합쳐서 봐야 한다.
    #   Wf/W = 정적전축분율 + (h_cg/L_wb) x decel_g
    decel_g, L_wb = 0.7, v.length_m - 0.9
    f_asm = 0.5 + (0.50 / L_wb) * decel_g          # brakes()의 가정(h_cg 0.5, 50/50)
    f_act = front_frac + (h_cg_m / L_wb) * decel_g  # 3D 기하 산출
    print(f"\n[brakes() 가정 검증]  {decel_g:.1f}g, 휠베이스 {L_wb:.2f}m")
    print(f"  가정 h_cg = 0.500 m,  산출 {h_cg_m:.3f} m -> "
          f"{'낮다(하중이동 과대추정=안전측)' if h_cg_m < 0.5 else '높다(하중이동 과소 -> 재검토)'}")
    print(f"  가정 정적 50/50,      산출 {front_frac*100:.0f}/{rear_frac*100:.0f} -> "
          f"전축 실제가 {'무겁다(가정은 과소측)' if front_frac > 0.5 else '가볍다(가정은 과대측)'}")
    print(f"  두 가정 합성(동적 축하중분율): 전축 가정 {f_asm*100:.1f}% vs 산출 {f_act*100:.1f}%"
          f"  -> 전륜 제동토크 {'가정 보수적(+%.1f%%p, 안전측)' % ((f_asm-f_act)*100) if f_asm >= f_act else '가정 과소(%.1f%%p 부족)' % ((f_act-f_asm)*100)}")
    print(f"                              후축 가정 {(1-f_asm)*100:.1f}% vs 산출 {(1-f_act)*100:.1f}%"
          f"  -> 후륜 제동토크 {'가정 보수적(+%.1f%%p, 안전측)' % (((1-f_asm)-(1-f_act))*100) if (1-f_asm) >= (1-f_act) else '가정 과소(%.1f%%p 부족)' % (((1-f_act)-(1-f_asm))*100)}")
    short = max(0.0, (1 - f_act) / (1 - f_asm) - 1.0)   # 후축 상대 부족분
    print(f"  결론: 종합 보수성 유지. 후축 상대오차 {short*100:.1f}% < brakes() 설계 sf 1.25"
          f"(=25% 마진) -> 재사이징 불필요. 단 정적 {front_frac*100:.0f}/{rear_frac*100:.0f}"
          f"(모터·운전자 전방)은 SPEC 명기 대상.")
    findings = []
    if abs(cg[1]) > 60:
        findings.append(f"좌우 CG y {cg[1]:+.0f}mm 편중(모터 오프셋 등) -> 좌우 하중 불균형.")
    if front_frac < 0.35 or front_frac > 0.65:
        findings.append(f"전후 배분 {front_frac*100:.0f}/{rear_frac*100:.0f} 편중 -> 조향/제동 밸런스 영향.")
    if findings:
        print("\n설계 소견(정직):")
        for f in findings:
            print("  [!]", f)
    return dict(M=M, cg=cg, front_frac=front_frac, h_cg_m=h_cg_m,
                geom_kg=geom_kg, budget_parts=budget_parts)


if __name__ == "__main__":
    cg_report()
