"""부가 서브시스템 3D (조향랙·배터리팩) -> STEP. 실차 재현 완성.

조향: 랙&피니언 - 랙하우징 튜브 안에서 랙바가 슬라이드, 한쪽 끝 피니언하우징+입력축
      스텁(조향컬럼 연결부), 양끝 부츠(TPU), 바깥으로 뻗는 타이로드 2(너클 연결),
      마운팅 이어. 랙 축은 차량 횡방향(Y). 총폭 ~ track*0.6.
배터리: 24S LFP 각형 모듈 - PLA 케이스+림 리드, 각형 셀 그리드(green) + 단자포스트
      (COPPER) + 버스바(COPPER), 상단 BMS 박스. 외형 ~444x110x120mm.
치수는 vehicle/steering/battery와 정합 가능.
"""
from __future__ import annotations
import os
import sys
import build123d as bd

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from ev.suspension3d import STEER_GEOM, steer_hardpoints   # 조향 하드포인트 단일 진실원천
from ev.bodyshell3d import segment_panel                   # 베드핏 분할 헬퍼(단일 소스)


# --- 축 정렬 헬퍼: 기본 실린더는 Z축 ---
def _cyl_x(r, h):   # X축 실린더
    return bd.Rot(0, 90, 0) * bd.Cylinder(r, h)


def _cyl_y(r, h):   # Y축 실린더
    return bd.Rot(90, 0, 0) * bd.Cylinder(r, h)


STEEL_YIELD = 250.0        # MPa 구조용강 항복 하한(문헌라벨)

def rack_layout():
    """랙 하드웨어 치수를 STEER_GEOM(조향 하드포인트 진실원천)에서 유도. 랙 로컬 Y.

    by  : 랙바 반길이 = 로드엔드 볼 중심 |Y| (타이로드 인보드 볼이 곧 바 끝단)
    hy  : 하우징 반길이. 풀록에서 '안쪽으로 후퇴하는' 로드엔드가 하우징 안으로
          들어갈 수 없다 -> 돌출량(by-hy) >= 스토퍼 병진 + 볼반경 여유(14mm).
    ear_y / pinion_y : 이어(마운트)와 피니언 하우징은 둘 다 하우징 위에 앉아야 하고
          서로 겹칠 수 없다. 피니언을 하우징 끝(실차 관례), 이어를 그 안쪽에 둔다.
    종전 span=track*0.6(=랙+스터브 총폭 1000mm, 트랙의 80%)은 로드엔드를 y±499로
    밀어내 타이로드가 사실상 전후방향(123mm)이 되게 만든 값이었다. 폐기.
    """
    g = STEER_GEOM
    by = g["rod_end_y"]
    hy = by - g["rack_travel"] - 14.0
    return dict(by=by, hy=hy, bar_len=2.0 * by, housing_len=2.0 * hy,
                ear_y=hy - 65.0, pinion_y=hy - 24.0)


# --- B4 랙 마운트 지오메트리(랙 로컬: 원점=랙축 중심, +X=차량 전방, Z상) ------
# 랙은 전축 크로스멤버 뒤·위에 놓이고 이어->브래킷->크로스멤버 후면 T슬롯으로 하중이
# 간다. 브래킷 웹 앞면(로컬 x = web_x+web_w/2 = +25)이 크로스 후면과 '면접촉'하도록
# assembly.STEER_DX 가 맞춰져 있다(랙 x855, 크로스 후면 x880). 이 정합은
# assembly.verify_mounts()의 '랙마운트 -> AL4080 거리 0.000mm' 항목이 회귀 감시한다.
# 브래킷은 랙 하우징(Ø32)을 위로 우회한다(플랜지 하면 z=+25 > 하우징 상면 +16).
# ear_y/pinion_y 는 rack_layout()이 유도(하우징 길이가 STEER_GEOM에 종속되므로 상수 금지).
# 웹(y=±ear_y, 두께 8)이 척추(y±40)를 피해야 한다: ear_y >= 48.
_RL = rack_layout()
RACK_MOUNT = dict(ear_x=-30.0, ear_z=20.0, ear=(46.0, 34.0, 10.0),
                  web_x=21.0, web=(8.0, 56.0, 130.0),
                  flange_z=25.0, flange=(78.0, 56.0, 8.0),   # flange_z = 이어 상면(ear_z+5)
                  ear_y=_RL["ear_y"], pinion_y=_RL["pinion_y"],
                  pinion=(52.0, 44.0, 62.0))   # 짧아진 하우징에 앉도록 Y깊이 54->44


def rack_mounts(ear_y=None):
    """랙 하우징 이어 -> 전축 크로스멤버 후면으로 가는 L 브래킷(강판) 2개.

    조향력 추정: 전륜 1개 횡력 1653N(337kg x 1g 횡, 전축 50%) x 트레일 40mm
    = 66Nm 킹핀모멘트 / 조향암 길이 = 타이로드력. 양측 동상(주차/연석) 최악에서
    브래킷 1개당 그 값. PLA(항복 50MPa)로도 SF 8 나오지만 조향은 단일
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


def rack_mount_report(kingpin_Nm=66.0, F_tie=None):
    """랙 마운트 강도(공식): 플랜지 캔틸레버 굽힘 + 볼트군 요구하중.
    타이로드력은 킹핀모멘트 / 조향암 길이(STEER_GEOM) — 상수 재선언 금지."""
    if F_tie is None:
        F_tie = kingpin_Nm * 1000.0 / STEER_GEOM["arm_len"]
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


def steering_rack(mounts=True):
    """랙&피니언 스티어링. 로컬 프레임: 랙 축 = Y(차량 횡), 원점 = 랙축 중심.

    치수는 rack_layout()/STEER_GEOM 유도 — 로드엔드 볼 중심이 곧 타이로드 인보드
    하드포인트이고, 서스펜션(front_corner)의 타이로드가 같은 점에 물린다(폐합).
    타이로드 본체는 서스펜션 쪽이 단독 소유(종전엔 여기 130mm 스터브 + 저쪽 타이로드
    로 같은 링크가 두 번 있었고 서로 어긋나 있었다)."""
    parts = []
    L = rack_layout()
    housing_len, bar_len = L["housing_len"], L["bar_len"]
    hy, by = L["hy"], L["by"]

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

    # 로드엔드 볼(METAL) — 랙바 끝단 = 타이로드 인보드 볼조인트(하드포인트).
    # 이 구 하나가 그 볼조인트의 유일한 모델이다(서스펜션 타이로드는 구를 안 만든다).
    for s in (+1, -1):
        ball = bd.Pos(0, s * by, 0) * bd.Sphere(STEER_GEOM["ball_r"])
        ball.label = f"METAL_rod_end_{'R' if s > 0 else 'L'}"
        parts.append(ball)

    # 피니언 하우징(METAL) — 하우징 끝단, 조향컬럼 연결부.
    # 위치 변경(B4): 로컬 x -20 / z +20. 종전 (24, hy*0.72, 6) 은 하암 판재
    # (z 158~182)와 36287mm^3 관통, 컬럼도 차량 '전방'으로 기울어 있었다(운전자 반대).
    # y는 rack_layout()이 유도(짧아진 하우징 안, 이어와 비겹침).
    py = RACK_MOUNT["pinion_y"]
    pin_house = bd.Pos(-20, py, 20) * (bd.Box(*RACK_MOUNT["pinion"]) - bd.Cylinder(11, 72))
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


def battery_pack(kWh=3.5, v_sys=72, cell_ah=50, segment=True):
    """24S LFP 각형 모듈. 외형 ~444x110x120mm(스파인 정합).

    [2026-07-31] 케이스 트레이(444)와 리드 림(444)이 베드(256)를 초과했다 ->
    segment_panel() 로 X 2분할 + 스텝 랩 15mm + 히트인서트. 분할 조각의 합집합은
    원 형상과 같으므로(부피 검증) 팩 외형·셀 배치·스트랩 접촉은 그대로다."""
    parts = []
    BX, BY, BZ = 444.0, 110.0, 120.0
    wall, floor_t = 6.0, 8.0
    tray_h = 50.0                        # 하부 트레이(낮게 -> 셀 노출)
    z_bot = -BZ / 2.0                    # 팩 최하단

    # 케이스 트레이(PLA) — 바닥+4벽, 상부 개방
    tray = bd.Box(BX, BY, tray_h) - (bd.Pos(0, 0, floor_t) * bd.Box(BX - 2 * wall, BY - 2 * wall, tray_h))
    tray = bd.Pos(0, 0, z_bot + tray_h / 2.0) * tray
    tray.label = "PLA_pack_tray"
    seg_info = []
    if segment:
        # 트레이 이음매 살 = 측벽 6mm 뿐이라 M4(Ø4.4)는 살 0.8mm -> M3 명시.
        t, i = segment_panel(tray, "PLA_pack_tray", bolt="M3")
        parts += t
        seg_info.append(i)
    else:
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
    if segment:
        t, i = segment_panel(lid, "PLA_lid_rim")
        parts += t
        seg_info.append(i)
    else:
        parts.append(lid)

    # BMS 박스(PLA) — 리드 위 상단 중앙
    bms = bd.Pos(0, 0, BZ / 2.0 - 13.0) * bd.Box(130, 62, 26)
    bms.label = "PLA_bms_box"
    parts.append(bms)

    comp = bd.Compound(children=parts)
    comp.seg_info = seg_info
    return comp


def pack_split_report(verbose=True):
    """팩 케이스 분할 검증: 분할 전후 부피 보존 + 베드핏 + 랩 볼트 수(수치)."""
    from ev.gearbox_spur3d import BED, bed_fit
    raw = {c.label: c for c in battery_pack(segment=False).children}
    seg = battery_pack(segment=True)
    info = {i["label"]: i for i in getattr(seg, "seg_info", [])}
    rows, ok = [], True
    for lbl in ("PLA_pack_tray", "PLA_lid_rim"):
        v0 = raw[lbl].volume
        tiles = [c for c in seg.children if (c.label or "").startswith(lbl)]
        v1 = sum(t.volume for t in tiles)
        fits = [bed_fit(t, BED) for t in tiles]
        good = all(f["fits"] for f in fits) and 0 <= v0 - v1 <= 0.02 * v0
        ok &= good
        rows.append((lbl, v0, v1, tiles, fits, info.get(lbl, {})))
        if verbose:
            i = info.get(lbl, {})
            b = i.get("bolt", (0, 0, 0))
            print(f"  {'OK ' if good else 'NG '}{lbl:14s} {v0/1000:8.1f} -> "
                  f"{v1/1000:8.1f} cm3 / {len(tiles)}조각 "
                  f"(스텝축 {i.get('step','-')} @{i.get('mid',0):.1f}, 랩 15mm, "
                  f"볼트 {i.get('n_bolt',0)}x 관통Ø{b[0]:.1f}/인서트Ø{b[1]:.1f}x{b[2]:.1f}) "
                  + " ".join(f"[{f['dx']:.0f}x{f['dy']:.0f}x{f['dz']:.0f}"
                             f"{'' if f['fits'] else ' 초과!'}]" for f in fits))
    if verbose:
        print(f"  베드 {BED[0]:.0f}^3 기준 팩 케이스 OVERSIZE "
              f"{sum(1 for _l,_a,_b,_t,fs,_i in rows for f in fs if not f['fits'])}건")
    return ok, rows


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
    # --- 조향 링크 폐합: 랙 로드엔드 구(솔리드 실측) == 서스펜션 타이로드 인보드 볼 ---
    L = rack_layout()
    h = steer_hardpoints(+1)
    off = (1050.0 + STEER_GEOM["rack_dx"], 0.0, 225.0 + STEER_GEOM["rack_dz"])
    ctr = None
    for ch in sr.children:
        if ch.label == "METAL_rod_end_R":
            b = (bd.Pos(*off) * ch).bounding_box().center()
            ctr = (b.X, b.Y, b.Z)
    d = sum((a - b) ** 2 for a, b in zip(ctr, h["rod_end"])) ** 0.5
    print(f"[조향 폐합] 랙 로드엔드 실측 ({ctr[0]:.1f}, {ctr[1]:.1f}, {ctr[2]:.1f}) vs "
          f"서스펜션 타이로드 인보드 ({h['rod_end'][0]:.1f}, {h['rod_end'][1]:.1f}, "
          f"{h['rod_end'][2]:.1f}) -> {d:.3f} mm "
          f"({'OK <1mm' if d < 1.0 else '[!] 1mm 초과'})")
    print(f"  랙 유도치: 바 {L['bar_len']:.0f} / 하우징 {L['housing_len']:.0f} / "
          f"로드엔드 y±{L['by']:.0f} / 돌출 {L['by']-L['hy']:.0f}mm "
          f">= 스토퍼 {STEER_GEOM['rack_travel']:.0f}+볼 {STEER_GEOM['ball_r']:.0f} / "
          f"이어 y±{L['ear_y']:.0f} / 피니언 y{L['pinion_y']:.0f}")

    # --- B4 마운트 강도(공식) ---
    r = rack_mount_report()
    print(f"[B4 랙마운트] 타이로드력 {r['F_tie']:.0f}N (킹핀모멘트 66Nm / 조향암 "
          f"{STEER_GEOM['arm_len']:.0f}mm) 팔 {r['arm']:.0f}mm M {r['M_Nm']:.1f}Nm")
    print(f"  플랜지 56x8t 강판: 굽힘 {r['sigma']:.1f}MPa SF {r['SF']:.2f} "
          f"(볼트군 요구 {r['bolt']:.0f}N, 크로스 후면 슬롯 2열)")
    W = 30.0 * 9.81 * 3.0
    print(f"[B4 배터리 크래들] 팩 30kg x3g = {W:.0f}N -> 스트랩 4각 {W/4:.0f}N/각, "
          f"단면 30x3=90mm2 -> {W/4/90:.2f}MPa SF {STEEL_YIELD/(W/4/90):.0f}")
    print(f"  PLA 트레이 압축: {W:.0f}N / (460x72 접촉) = {W/(460*72):.3f}MPa "
          f"(PLA 항복 50MPa 대비 SF>1000, 기하가 지배)")
    print("-" * 74)
    print("[베드핏] 팩 케이스 2분할 + 스텝 랩(합집합=원형상, 부피로 검증)")
    print("-" * 74)
    ok_pack, _rows = pack_split_report()
    print("-> car/outputs/steering_rack.step, battery_pack.step")
    sys.exit(0 if ok_pack else 1)
