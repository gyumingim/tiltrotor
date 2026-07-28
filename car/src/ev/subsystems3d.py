"""부가 서브시스템 3D (조향랙·배터리팩) -> STEP. 실차 재현 완성.

조향: 랙&피니언(조사) - 랙바 + 피니언하우징 + 타이로드 2. 재료 PLA(기어치는 금속 라벨).
배터리: 72V 팩 박스(조사 3.5kWh/30kg LFP) - 셀 그리드 표현. 재료 PLA 케이스.
치수는 vehicle/steering/battery와 정합 가능.
"""
from __future__ import annotations
import build123d as bd
import math


def steering_rack(track_mm=1250.0):
    parts = []
    rack_len = track_mm * 0.6
    rack = bd.Rot(0, 90, 0) * bd.Cylinder(12, rack_len)     # 랙 바(Y? -> X축)
    rack = bd.Rot(0, 0, 90) * rack                          # X축 정렬
    rack.label = "METAL_rack_bar"
    parts.append(rack)
    house = bd.Box(60, 50, 50)                              # 피니언 하우징
    house -= bd.Cylinder(10, 60)                            # 피니언축 보어
    house.label = "PLA_pinion_housing"
    parts.append(house)
    for s in (+1, -1):                                      # 타이로드 2
        tr = bd.Pos(s * rack_len / 2, 0, 0) * (bd.Rot(0, 90, 0) * bd.Cylinder(6, 180))
        tr = bd.Pos(s * 90, 0, 0) * tr
        tr.label = f"METAL_tie_rod_{'R' if s>0 else 'L'}"
        parts.append(tr)
    return bd.Compound(children=parts)


def battery_pack(kWh=3.5, v_sys=72, cell_ah=50):
    # 24S1P LiFePO4 각형 근사: 24셀 그리드
    n_cell = 24
    cols, rows = 8, 3
    cw, ch, cd = 50, 100, 27                                # 셀 대략(LF50K급)
    box_w = cols * (cw + 3) + 20
    box_h = rows * (cd + 3) + 20
    box_d = ch + 20
    parts = []
    case = bd.Box(box_w, box_h, box_d)
    case -= bd.Box(box_w - 8, box_h - 8, box_d - 4)         # 벽만
    case.label = "PLA_pack_case"
    parts.append(case)
    for i in range(cols):
        for j in range(rows):
            x = -box_w / 2 + 13 + i * (cw + 3) + cw / 2
            y = -box_h / 2 + 13 + j * (cd + 3) + cd / 2
            cell = bd.Pos(x, y, 0) * bd.Box(cw, cd, ch)
            cell.label = "CELL_lfp"
            parts.append(cell)
    return bd.Compound(children=parts)


if __name__ == "__main__":
    import os
    os.makedirs("car/outputs", exist_ok=True)
    sr = steering_rack()
    bd.export_step(sr, "car/outputs/steering_rack.step")
    bp = battery_pack()
    bd.export_step(bp, "car/outputs/battery_pack.step")
    print("steering solids", len(sr.solids()), "vols>0", all(c.volume > 0 for c in sr.solids()))
    print("battery solids", len(bp.solids()), "vols>0", all(c.volume > 0 for c in bp.solids()))
    print("-> car/outputs/steering_rack.step, battery_pack.step")
