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


STEEL_YIELD = 250.0        # MPa 구조용강 항복 하한(문헌라벨)

# --- B4 랙 마운트 지오메트리(랙 로컬: 원점=랙축 중심, +X=차량 전방, Z상) ------
# 랙은 전축 크로스멤버 뒤·위에 놓이고 이어->브래킷->크로스멤버 후면 T슬롯으로 하중이
# 간다. 브래킷 웹 앞면(로컬 x = web_x+web_w/2 = +25)이 크로스 후면과 '면접촉'하도록
# assembly.STEER_DX 가 맞춰져 있다(랙 x855, 크로스 후면 x880). 이 정합은
# assembly.verify_mounts()의 '랙마운트 -> AL4080 거리 0.000mm' 항목이 회귀 감시한다.
# 브래킷은 랙 하우징(Ø32)을 위로 우회한다(플랜지 하면 z=+25 > 하우징 상면 +16).
RACK_MOUNT = dict(ear_x=-30.0, ear_z=20.0, ear=(46.0, 34.0, 10.0),
                  web_x=21.0, web=(8.0, 56.0, 130.0),
                  flange_z=25.0, flange=(78.0, 56.0, 8.0),   # flange_z = 이어 상면(ear_z+5)
                  ear_y=175.0, pinion_y=250.0)


def rack_mounts(ear_y=None):
    """랙 하우징 이어 -> 전축 크로스멤버 후면으로 가는 L 브래킷(강판) 2개.

    조향력 추정: 전륜 1개 횡력 1653N(337kg x 1g 횡, 전축 50%) x 트레일 40mm
    = 66Nm 킹핀모멘트 / 조향암 95mm = 타이로드 695N. 양측 동상(주차/연석) 최악
    1390N -> 브래킷 1개당 695N. PLA(항복 50MPa)로도 SF 8 나오지만 조향은 단일
    고장점(제어상실)이라 강재 채택 + 열/크리프 회피."""
    m = RACK_MOUNT
    y0 = m["ear_y"] if ear_y is None else ear_y
    parts = []
    for s in (+1, -1):
        web = bd.Pos(m["web_x"], s * y0, m["flange_z"] + m["flange"][2] / 2
                     - m["web"][2] / 2) * bd.Box(*m["web"])
        # 플랜지: 이어 상면(ear_z+ear_h/2)에 앉고 웹 앞면(web_x+web_w/2)까지 뻗음
        fx1 = m["web_x"] + m["web"][0] / 2
        fx0 = fx1 - m["flange"][0]
        fl = bd.Pos((fx0 + fx1) / 2, s * y0, m["flange_z"] + m["flange"][2] / 2) * \
            bd.Box(*m["flange"])
        br = web + fl
        br.label = f"STEEL_rack_mount_{'R' if s > 0 else 'L'}"
        parts.append(br)
    return parts


def rack_mount_report(F_tie=695.0):
    """랙 마운트 강도(공식): 플랜지 캔틸레버 굽힘 + 볼트군 요구하중."""
    m = RACK_MOUNT
    fw, fy, ft = m["flange"]
    arm = fw - m["ear"][0] / 2                       # 웹->이어 중심 캔틸레버 팔
    M = F_tie * arm
    Z = fy * ft ** 2 / 6.0
    sig = M / Z
    Mz = F_tie * arm                                 # 슬롯 길이방향 볼트 이격 50mm로 반력
    return dict(F_tie=F_tie, arm=arm, M_Nm=M / 1000, sigma=sig,
                SF=STEEL_YIELD / sig, bolt=Mz / 50.0)


def pack_cradle(pack=(444.0, 110.0, 120.0), spine_top_dz=-70.0, spine_half_w=40.0,
                lid_top_dz=41.0, strap_x=140.0, tray=(460.0, 130.0, 10.0)):
    """배터리 팩 크래들(팩 로컬 좌표: 원점=팩 중심). 팩을 척추 상면에 고정.

      PLA_pack_cradle : 척추 상면(dz=spine_top_dz) <-> 팩 하면 사이 트레이 + 측면 립
      STEEL_pack_strap: 팩 상면(리드 림)을 넘어 척추 측면 T슬롯으로 내려가는 스트랩 2

    압축 하중은 트레이가(3g에서 0.03MPa, 무의미), 인발(리바운드 3g=883N)은 스트랩
    4각 = 221N/각, 단면 30x3 -> 2.5MPa (SF 100). 즉 기하가 지배, 응력 무해."""
    bx, by, bz = pack
    parts = []
    tw, td, tt = tray
    z_bot = -bz / 2.0
    tr = bd.Pos(0, 0, spine_top_dz + tt / 2) * bd.Box(tw, td, tt)
    for s in (+1, -1):                                # 팩 측면 위치잡이 립
        tr = tr + bd.Pos(0, s * (by / 2 + 4), z_bot + 13) * bd.Box(tw, 8, 26)
    tr.label = "PLA_pack_cradle"
    parts.append(tr)

    z_link = spine_top_dz - 9.0                       # 링크 상면(트레이 하면 아래 4mm)
    for sx in (+1, -1):
        st = bd.Pos(sx * strap_x, 0, lid_top_dz + 2.0) * bd.Box(30, by + 30, 4)
        for s in (+1, -1):
            leg_z0, leg_z1 = z_link - 4.0, lid_top_dz + 4.0
            st = st + bd.Pos(sx * strap_x, s * (by / 2 + 12.5),
                             (leg_z0 + leg_z1) / 2) * bd.Box(30, 3, leg_z1 - leg_z0)
            st = st + bd.Pos(sx * strap_x, s * (spine_half_w + 14), z_link - 4.0) * \
                bd.Box(30, 28, 8)                     # 링크(레그 -> 척추 측면 발)
            st = st + bd.Pos(sx * strap_x, s * (spine_half_w + 1.5), z_link - 27.0) * \
                bd.Box(30, 3, 46)                     # 척추 측면 발판(슬롯 체결)
        st.label = "STEEL_pack_strap"
        parts.append(st)
    return parts


def steering_rack(track_mm=1250.0, mounts=True):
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

    # 피니언 하우징(METAL) — 한쪽 끝, 조향컬럼 연결부.
    # 위치 변경(B4): 로컬 x -20 / z +20 / y 250. 종전 (24, hy*0.72, 6) 은 하암 판재
    # (z 158~182)와 36287mm^3 관통, 컬럼도 차량 '전방'으로 기울어 있었다(운전자 반대).
    py = RACK_MOUNT["pinion_y"]
    pin_house = bd.Pos(-20, py, 20) * (bd.Box(52, 54, 62) - bd.Cylinder(11, 72))
    pin_house.label = "METAL_pinion_housing"
    parts.append(pin_house)

    # 입력축 스텁(METAL) — 피니언에서 위+뒤(-X, 운전자 쪽)로 기울여 뻗음
    shaft = bd.Pos(-20, py, 20) * (bd.Rot(0, -25, 0) * bd.Pos(0, 0, 55) * bd.Cylinder(9, 95))
    shaft.label = "METAL_input_shaft"
    parts.append(shaft)
    ujoint = bd.Pos(-20, py, 20) * (bd.Rot(0, -25, 0) * bd.Pos(0, 0, 100) * bd.Box(22, 22, 26))
    ujoint.label = "METAL_u_joint"
    parts.append(ujoint)

    # 마운팅 이어(METAL) — 하우징 상면에 얹힌 볼트 탭 2 (브래킷 플랜지가 위에 앉음)
    m = RACK_MOUNT
    for s in (+1, -1):
        ear = bd.Pos(m["ear_x"], s * m["ear_y"], m["ear_z"]) * \
            (bd.Box(*m["ear"]) - bd.Pos(-12, 0, 0) * bd.Cylinder(6, 14))
        ear.label = f"METAL_mount_ear_{'R' if s > 0 else 'L'}"
        parts.append(ear)

    if mounts:                                  # B4: 프레임(전축 크로스) 체결 브래킷
        parts += rack_mounts()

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
    bp = bd.Compound(children=list(battery_pack().children) + pack_cradle())
    bd.export_step(bp, "car/outputs/battery_pack.step")
    print("steering solids", len(sr.solids()), "vols>0", all(c.volume > 0 for c in sr.solids()))
    print("battery+cradle solids", len(bp.solids()), "vols>0",
          all(c.volume > 0 for c in bp.solids()))
    # --- B4 마운트 강도(공식) ---
    r = rack_mount_report()
    print(f"[B4 랙마운트] 타이로드력 {r['F_tie']:.0f}N (킹핀모멘트 66Nm / 조향암 95mm) "
          f"팔 {r['arm']:.0f}mm M {r['M_Nm']:.1f}Nm")
    print(f"  플랜지 56x8t 강판: 굽힘 {r['sigma']:.1f}MPa SF {r['SF']:.2f} "
          f"(볼트군 요구 {r['bolt']:.0f}N, 크로스 후면 슬롯 2열)")
    W = 30.0 * 9.81 * 3.0
    print(f"[B4 배터리 크래들] 팩 30kg x3g = {W:.0f}N -> 스트랩 4각 {W/4:.0f}N/각, "
          f"단면 30x3=90mm2 -> {W/4/90:.2f}MPa SF {STEEL_YIELD/(W/4/90):.0f}")
    print(f"  PLA 트레이 압축: {W:.0f}N / (460x72 접촉) = {W/(460*72):.3f}MPa "
          f"(PLA 항복 50MPa 대비 SF>1000, 기하가 지배)")
    print("-> car/outputs/steering_rack.step, battery_pack.step")
