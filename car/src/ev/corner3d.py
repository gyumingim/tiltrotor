"""코너모듈 3D 생성기 (build123d) -> STEP.

EV통합 조사(코너모듈): 업라이트(너클)에 허브베어링+브레이크로터+캘리퍼+조향암+컨트롤암.
스프렁/언스프렁 경계 물리 유닛. 재료: 업라이트 PLA(금속인서트), 로터/베어링/캘리퍼는
실측상 금속(정직 라벨). 여기선 형상 3D 생성(치수는 vehicle/brakes와 정합 가능).

브레이크 로터 지름은 조사 근거: 앞 Ø220 / 뒤 Ø180 (하중이동).
"""
from __future__ import annotations
import build123d as bd


def corner_module(rotor_dia=220.0, hub_bore=25.0, front=True):
    parts = []
    # 업라이트(너클): 중앙 블록
    up = bd.Box(70, 40, 120)
    up -= bd.Rot(0, 90, 0) * bd.Cylinder(hub_bore / 2 + 8, 80)   # 허브 보어 관통(Y축)
    up.label = "PLA_upright"
    parts.append(up)
    # 허브(축): Y방향 실린더
    hub = bd.Rot(90, 0, 0) * bd.Cylinder(hub_bore / 2 + 6, 90)
    hub -= bd.Rot(90, 0, 0) * bd.Cylinder(hub_bore / 2, 100)
    hub.label = "METAL_hub_bearing"
    parts.append(hub)
    # 브레이크 로터(디스크): 허브 바깥쪽에
    rot = bd.Pos(0, 55, 0) * (bd.Rot(90, 0, 0) * bd.Cylinder(rotor_dia / 2, 6))
    rot -= bd.Pos(0, 55, 0) * (bd.Rot(90, 0, 0) * bd.Cylinder(hub_bore / 2 + 10, 8))
    rot.label = "METAL_brake_rotor"
    parts.append(rot)
    # 캘리퍼: 로터 림을 걸침(상단)
    cal = bd.Pos(0, 55, rotor_dia / 2 - 10) * bd.Box(30, 40, 40)
    cal -= bd.Pos(0, 55, rotor_dia / 2 - 10) * bd.Box(32, 10, 20)   # 로터 슬롯
    cal.label = "METAL_caliper"
    parts.append(cal)
    # 조향암: 업라이트에서 앞/뒤로 돌출, 끝에 타이로드 구멍
    arm_x = 90 if front else -90
    arm = bd.Pos(arm_x / 2, -30, -40) * bd.Box(abs(arm_x), 20, 25)
    arm -= bd.Pos(arm_x, -30, -40) * bd.Cylinder(6, 40)
    arm.label = "PLA_steering_arm"
    parts.append(arm)
    # 컨트롤암 마운트(상/하 탭)
    for z in (55, -55):
        tab = bd.Pos(0, -30, z) * bd.Box(30, 20, 15)
        tab -= bd.Pos(0, -40, z) * (bd.Rot(90, 0, 0) * bd.Cylinder(5, 30))
        tab.label = f"PLA_arm_mount_{'U' if z>0 else 'L'}"
        parts.append(tab)
    return bd.Compound(children=parts)


if __name__ == "__main__":
    import os
    comp = corner_module(rotor_dia=220.0, front=True)
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/corner_module.step")
    print("bodies:", len(comp.children), "vols>0:", all(c.volume > 0 for c in comp.children))
    print("-> car/outputs/corner_module.step")
