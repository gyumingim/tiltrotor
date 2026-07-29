"""전체 차량 결합 어셈블리 3D (build123d) -> STEP. 구조화된 서브어셈블리 트리.

Vehicle
  ├ chassis        : 알루미늄 T-슬롯 백본(척추 8080 + 축크로스 4080)
  ├ powertrain_rear: 코액셜 e-axle(모터-유성2단-차동-반축-후륜2)  ← 실제 기능 배치
  ├ front_axle     : 전륜2 + 업라이트 + 조향암
  ├ battery        : 언더플로어 팩
  ├ seats          : 2인 시트(PLA)
  └ steering       : 랙&피니언
치수는 vehicle/driveline/frame 산출과 정합. 드라이브축 로컬 Z -> 차량 Y(횡배치).
"""
from __future__ import annotations
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import build123d as bd
from ev.frame3d import build_frame
from ev.powertrain3d import build_powertrain, wheel
from ev.subsystems3d import steering_rack, battery_pack

WHEEL_DIA = 450.0
AXLE_Z = WHEEL_DIA / 2                    # 축 높이 = 바퀴 반경


def _front_axle(x, track_mm=1250.0):
    """전륜 2 + 업라이트 + 조향암 (조향륜)."""
    parts = []
    half = track_mm / 2
    for s in (+1, -1):
        wl = bd.Pos(x, s * half, AXLE_Z) * (bd.Rot(90, 0, 0) * wheel(WHEEL_DIA, bore=30))
        wl.label = f"wheel_F{'R' if s>0 else 'L'}"
        parts.append(wl)
        up = bd.Pos(x, s * (half - 90), AXLE_Z) * bd.Box(60, 40, 180)   # 업라이트
        up.label = "PLA_upright"
        parts.append(up)
        arm = bd.Pos(x - 70, s * (half - 90), AXLE_Z) * bd.Box(140, 24, 24)  # 조향암
        arm.label = "PLA_steer_arm"
        parts.append(arm)
    g = bd.Compound(children=parts); g.label = "front_axle"
    return g


def _seats():
    parts = []
    for s in (+1, -1):
        base = bd.Pos(50, s * 360, AXLE_Z + 70) * bd.Box(420, 460, 90)
        back = bd.Pos(-180, s * 360, AXLE_Z + 320) * bd.Box(80, 460, 520)
        seat = bd.Compound(children=[base, back])
        for c in seat.children:
            c.label = "TPU_seat"
        seat.label = f"seat_{'R' if s>0 else 'L'}"
        parts.append(seat)
    g = bd.Compound(children=parts); g.label = "seats"
    return g


def build_vehicle(length_m=3.0, width_m=1.5, wheelbase_m=2.1):
    ax_f, ax_r = wheelbase_m * 1000 / 2, -wheelbase_m * 1000 / 2
    subs = []

    frame = build_frame(length_m, width_m)
    frame = bd.Pos(0, 0, AXLE_Z) * frame          # 백본을 축높이로
    frame.label = "chassis"
    subs.append(frame)

    pt, _info = build_powertrain(wheel_dia=WHEEL_DIA)
    pt = bd.Pos(ax_r, 0, AXLE_Z) * (bd.Rot(90, 0, 0) * pt)   # 드라이브축 Z->Y, 후축
    pt.label = "powertrain_rear"
    subs.append(pt)

    subs.append(_front_axle(ax_f))

    bat = bd.Pos(0, 0, AXLE_Z + 30) * battery_pack()
    bat.label = "battery"
    subs.append(bat)

    subs.append(_seats())

    st = bd.Pos(ax_f - 120, 0, AXLE_Z - 40) * steering_rack()
    st.label = "steering"
    subs.append(st)

    comp = bd.Compound(children=subs); comp.label = "vehicle"
    return comp


if __name__ == "__main__":
    import os
    comp = build_vehicle()
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/vehicle_assembly.step")
    print("subassemblies:", [c.label for c in comp.children])
    print("solids:", len(comp.solids()), "vols>0:", all(s.volume > 0 for s in comp.solids()))
    print("-> car/outputs/vehicle_assembly.step")
