"""부가 서브시스템 3D (조향랙·배터리팩) -> STEP. 실차 재현 완성.

조향: 랙&피니언 - 랙하우징 튜브 안에서 랙바가 슬라이드, 한쪽 끝 피니언하우징+입력축
      스텁(조향컬럼 연결부), 양끝 부츠(TPU), 바깥으로 뻗는 타이로드 2(너클 연결),
      마운팅 이어. 랙 축은 차량 횡방향(Y). 총폭 ~ track*0.6.
배터리: 24S LFP 각형 모듈 - PLA 케이스+림 리드, 각형 셀 그리드(green) + 단자포스트
      (COPPER) + 버스바(COPPER), 상단 BMS 박스. 외형 ~444x110x120mm.
치수는 vehicle/steering/battery와 정합 가능.
"""
from __future__ import annotations
import build123d as bd


# --- 축 정렬 헬퍼: 기본 실린더는 Z축 ---
def _cyl_x(r, h):   # X축 실린더
    return bd.Rot(0, 90, 0) * bd.Cylinder(r, h)


def _cyl_y(r, h):   # Y축 실린더
    return bd.Rot(90, 0, 0) * bd.Cylinder(r, h)


def steering_rack(track_mm=1250.0):
    """랙&피니언 스티어링. 로컬 프레임: 랙 축 = Y(차량 횡). 타이로드 ±Y로 뻗음."""
    parts = []
    span = track_mm * 0.6          # 총 랙 폭 ~ track*0.6
    housing_len = span * 0.80      # 하우징 튜브 길이
    bar_len = span * 0.985         # 랙 바(양끝 하우징 밖으로 돌출)
    hy = housing_len / 2.0
    by = bar_len / 2.0

    # 랙 하우징 튜브(METAL) — 속 빈 실린더, 랙바가 슬라이드
    house = _cyl_y(16, housing_len) - _cyl_y(12.5, housing_len + 2)
    house.label = "METAL_rack_housing"
    parts.append(house)

    # 랙 바(METAL) — 하우징 내부에서 슬라이드, 양끝 돌출
    bar = _cyl_y(8, bar_len)
    bar.label = "METAL_rack_bar"
    parts.append(bar)

    # 부츠(TPU) — 양끝 벨로우즈 근사(랙바 감싸는 속 빈 짧은 실린더)
    for s in (+1, -1):
        boot = bd.Pos(0, s * (hy + 22), 0) * (_cyl_y(13, 40) - _cyl_y(8.5, 42))
        boot.label = f"TPU_boot_{'R' if s > 0 else 'L'}"
        parts.append(boot)

    # 타이로드 스텁(METAL) + 로드엔드 볼(METAL) — 바 끝에서 바깥으로(너클 방향)
    tie_len = 130.0
    for s in (+1, -1):
        yc = s * (by + tie_len / 2.0)
        tr = bd.Pos(0, yc, 0) * _cyl_y(6, tie_len)
        tr.label = f"METAL_tie_rod_{'R' if s > 0 else 'L'}"
        parts.append(tr)
        ball = bd.Pos(0, s * (by + tie_len), 0) * bd.Sphere(11)
        ball.label = f"METAL_rod_end_{'R' if s > 0 else 'L'}"
        parts.append(ball)

    # 피니언 하우징(METAL) — 한쪽 끝, 조향컬럼 연결부
    py = hy * 0.72
    pin_house = bd.Pos(24, py, 6) * (bd.Box(52, 54, 62) - bd.Cylinder(11, 72))
    pin_house.label = "METAL_pinion_housing"
    parts.append(pin_house)

    # 입력축 스텁(METAL) — 피니언에서 위+뒤로 기울여 뻗음(스티어링 컬럼)
    shaft = bd.Pos(24, py, 6) * (bd.Rot(0, 22, 0) * bd.Pos(0, 0, 55) * bd.Cylinder(9, 95))
    shaft.label = "METAL_input_shaft"
    parts.append(shaft)
    ujoint = bd.Pos(24, py, 6) * (bd.Rot(0, 22, 0) * bd.Pos(0, 0, 100) * bd.Box(22, 22, 26))
    ujoint.label = "METAL_u_joint"
    parts.append(ujoint)

    # 마운팅 이어(METAL) — 하우징에서 앞으로 뻗는 볼트 탭 2
    for s in (+1, -1):
        ear = bd.Pos(-20, s * 165, 0) * (bd.Box(46, 34, 10) - bd.Pos(-12, 0, 0) * bd.Cylinder(6, 14))
        ear.label = f"METAL_mount_ear_{'R' if s > 0 else 'L'}"
        parts.append(ear)

    return bd.Compound(children=parts)


def battery_pack(kWh=3.5, v_sys=72, cell_ah=50):
    """24S LFP 각형 모듈. 외형 ~444x110x120mm(스파인 정합)."""
    parts = []
    BX, BY, BZ = 444.0, 110.0, 120.0
    wall, floor_t = 6.0, 8.0
    tray_h = 50.0                        # 하부 트레이(낮게 -> 셀 노출)
    z_bot = -BZ / 2.0                    # 팩 최하단

    # 케이스 트레이(PLA) — 바닥+4벽, 상부 개방
    tray = bd.Box(BX, BY, tray_h) - (bd.Pos(0, 0, floor_t) * bd.Box(BX - 2 * wall, BY - 2 * wall, tray_h))
    tray = bd.Pos(0, 0, z_bot + tray_h / 2.0) * tray
    tray.label = "PLA_pack_tray"
    parts.append(tray)

    # 각형 셀 그리드(CELL) — 24셀 = 12열 x 2행
    cols, rows = 12, 2
    ix, iy = BX - 2 * wall, BY - 2 * wall
    px, py = ix / cols, iy / rows
    cw, cd, cz = px - 6, py - 5, 84.0
    z_floor_top = z_bot + floor_t
    cell_cz = z_floor_top + cz / 2.0
    cell_top = z_floor_top + cz
    post_r, post_h = 3.5, 11.0
    cell_xy = []
    for i in range(cols):
        cx = -ix / 2.0 + px / 2.0 + i * px
        for j in range(rows):
            cy = -iy / 2.0 + py / 2.0 + j * py
            cell_xy.append((cx, cy))
            cell = bd.Pos(cx, cy, cell_cz) * bd.Box(cw, cd, cz)
            cell.label = "CELL_lfp"
            parts.append(cell)
            # 단자 포스트(COPPER) 2개(+/-)
            for sx in (+1, -1):
                post = bd.Pos(cx + sx * cw * 0.28, cy, cell_top + post_h / 2.0) * bd.Cylinder(post_r, post_h)
                post.label = "COPPER_terminal"
                parts.append(post)

    # 버스바(COPPER) — 행 내 인접 셀 직렬 연결
    bus_z = cell_top + post_h - 2.0
    for j in range(rows):
        cy = -iy / 2.0 + py / 2.0 + j * py
        for i in range(cols - 1):
            cxa = -ix / 2.0 + px / 2.0 + i * px
            bus = bd.Pos(cxa + px / 2.0, cy, bus_z) * bd.Box(px * 0.5, 9, 5)
            bus.label = "COPPER_busbar"
            parts.append(bus)

    # 림 리드(PLA) — 셀 상단에 얹히는 둘레 커버(중앙 개방 -> 셀/버스바 노출)
    lid_z = cell_top + 4.0
    lid = bd.Pos(0, 0, lid_z) * (bd.Box(BX, BY, 10) - bd.Box(BX - 2 * wall - 20, BY - 2 * wall - 18, 12))
    lid.label = "PLA_lid_rim"
    parts.append(lid)

    # BMS 박스(PLA) — 리드 위 상단 중앙
    bms = bd.Pos(0, 0, BZ / 2.0 - 13.0) * bd.Box(130, 62, 26)
    bms.label = "PLA_bms_box"
    parts.append(bms)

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
