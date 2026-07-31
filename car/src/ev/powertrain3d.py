"""동작하는 코액셜 e-axle 파워트레인 3D (build123d) -> STEP.

실차 소형 EV 코액셜 전기구동축 재현:
  모터 → 유성 2단 감속(실제 sun-planet-ring 맞물림) → 차동(베벨 맞물림)
  → 좌/우 반축 → 바퀴.  드라이브축 = Z(유성 네이티브축). 모든 축 동심 정렬 = 기능.
  좌측 반축은 중공 기어박스·모터 보어를 관통(코액셜 e-axle 정석).
치수는 driveline_pla(연속주행 안전강도) 산출과 정합 → 뇌피셜 없음.

기본 = N=5 유성 (2026-07-30 사용자 승인): stage1 m4 27/13/53 . stage2 m6 31/9/49,
최대 링 D294. 유성 5개를 360/5=72deg 등간격 배치(build_planetary 가 자전위상까지 계산).
헤링본 정합(B2 해소): 사이징이 HERRINGBONE=1.15 강도보너스를 쓰므로 차량 3D도
herringbone=True 로 조립한다(구버전은 스퍼여서 사이징과 불일치했다). 헬릭스 hand 는
gears3d 가 sun=-beta / planet,ring=+beta 로 잡는다. 전위는 derive()의 stages[i]['shift_p'].
맞물림 검증: python car/src/ev/powertrain3d.py --mesh-check (조립 배치 그대로 간섭부피 출력).
축방향 패키징(2026-07-30 교정): 차동 케이지 반폭을 상수 90mm 로 '추정'하던 것을 실측
(bbox 147.4mm)으로 바꿨다 - 구버전은 케이지가 유성 1단을, 커플링이 sun 보어를 관통했다.
회귀 방지: test_geom3d.test_eaxle_axial_packaging (차동/커플링/각 단 z구간 미겹침).
"""
from __future__ import annotations
import math, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import build123d as bd
from ev.gears3d import build_planetary, valid_planetary
from ev import driveline_pla as D


def motor(dia=150.0, length=160.0, bore=55.0):
    """실물형 모터: 냉각핀 본체 + 엔드벨 2 + 단자함 + 중공보어(반축 관통)."""
    parts = []
    body = bd.Cylinder(dia / 2, length) - bd.Cylinder(bore / 2, length * 1.2)
    body.label = "MOTOR_body"
    parts.append(body)
    for k in range(7):                                  # 냉각핀
        z = -length / 2 + 12 + k * (length - 24) / 6
        fin = bd.Pos(0, 0, z) * (bd.Cylinder(dia / 2 + 6, 3) - bd.Cylinder(bore / 2, 4))
        fin.label = "MOTOR_fin"
        parts.append(fin)
    for s in (1, -1):                                   # 엔드벨
        eb = bd.Pos(0, 0, s * length / 2) * (bd.Cylinder(dia / 2 * 0.82, 14) - bd.Cylinder(bore / 2, 16))
        eb.label = "STEEL_endbell"
        parts.append(eb)
    tb = bd.Pos(0, dia / 2 + 5, 0) * bd.Box(46, 34, 70)  # 단자함
    tb.label = "STEEL_terminal"
    parts.append(tb)
    g = bd.Compound(children=parts); g.label = "motor"
    return g


def wheel(dia=450.0, width=150.0, bore=55.0, n_spoke=6):
    """실물형 비공기압 휠: 타이어 + 림 + 허니컴 스포크 + 허브."""
    R = dia / 2
    parts = []
    tire = bd.Cylinder(R, width) - bd.Cylinder(R - 42, width + 2)
    tire.label = "TIRE"
    parts.append(tire)
    rim = bd.Cylinder(R - 42, width * 0.72) - bd.Cylinder(R - 42 - 26, width)
    rim.label = "RIM_alloy"
    parts.append(rim)
    hub = bd.Cylinder(46, width * 0.72) - bd.Cylinder(bore / 2, width)
    hub.label = "PLA_hub"
    parts.append(hub)
    for i in range(n_spoke):                            # 스포크(허니컴 느낌 격벽)
        ang = math.radians(360 * i / n_spoke)
        r_mid = (R - 42 - 26 + 46) / 2
        sp = bd.Pos(r_mid * math.cos(ang), r_mid * math.sin(ang), 0) * \
            (bd.Rot(0, 0, math.degrees(ang)) * bd.Box(R - 42 - 26 - 46, 16, width * 0.5))
        sp.label = "PLA_spoke"
        parts.append(sp)
    g = bd.Compound(children=parts); g.label = "wheel"
    return g


HERRINGBONE_3D = True    # B2: 사이징(1.15 보너스)과 기하를 일치시킨다. False=스퍼(구거동)


def _stage_params(motor_torque=32.0, motor_rpm=3600.0, top_kmh=40.0, wheel_dia=450.0,
                  n_planet=5, n_stages=2):
    """[호환 래퍼] 유도는 driveline_pla.derive() 단일진실원천(B1)이 전담.
    연속주행 안전강도로 각 단 (Zs,Zp,Zr,m,width,shift_p) + 차동 모듈."""
    d = D.derive(motor_torque, motor_rpm, top_kmh, wheel_dia, reducer="planetary",
                 n_planet=n_planet, n_stages=n_stages, duty="continuous")
    return d["stages"], d["m_diff"]


def build_powertrain(motor_torque=32.0, wheel_dia=450.0, track_mm=1250.0, n_planet=5,
                     herringbone=HERRINGBONE_3D):
    des = D.derive(motor_torque, wheel_dia=wheel_dia, n_planet=n_planet,
                   n_stages=2, duty="continuous", reducer="planetary")
    stages, m_df = des["stages"], des["m_diff"]
    n_planet = des["n_planet"]                           # 유도결과가 진실원천(B1)
    parts = []
    z = 0.0                                              # 차동 중심 z=0

    # --- 차동(베벨 맞물림). sides(X) -> Z축으로 회전 = 반축이 드라이브축 ---
    from ev.differential3d import build_differential
    diff = bd.Rot(0, 90, 0) * build_differential(m=m_df, z_side=des["Z_side"],
                                                 z_spider=des["Z_spider"],
                                                 n_spider=des["n_spider"])
    diff.label = "differential"
    parts.append(diff)
    # 차동 축방향 반폭은 '실측'한다(추정 금지). 구버전 상수 90.0 은 실제 값을 과소평가해서
    # 케이지(PLA_carrier: 외경 r147.4 튜브)가 유성 1단을 관통했다 -> 축방향 겹침 0 으로 교정.
    diff_half = diff.bounding_box().max.Z + 6.0          # 실측 반폭 + 클리어런스 6mm

    # --- 유성 2단 (음의 Z쪽 적층, 실제 맞물림) ---
    zc = -diff_half
    stage_z = []
    for si, s in enumerate(stages):
        w = s["width"]
        zc -= (w / 2 + 12)
        pl = bd.Rot(0, 0, 0) * build_planetary(s["m"], s["Zs"], s["Zp"], s["Zr"],
                                               n_planet, w, sun_bore=60.0,
                                               herringbone=herringbone,
                                               shift_p=s["shift_p"])
        pl = bd.Pos(0, 0, zc) * pl
        pl.label = f"planetary_stage{si+1}"
        parts.append(pl)
        stage_z.append(zc)
        zc -= (w / 2 + 12)
    # 기어박스 출력 -> 차동 케이지 커플링. 기어박스 출력면(1단 상면)과 케이지 좌측면 사이만
    # 채운다. 구버전은 1단 '중심'에서 z=0 까지 뻗어 sun 보어(r30)를 r34 로 관통했다:
    # 겹침 = 환형 r30..34 x 축방향 8mm = pi(34^2-30^2)*8 = 6434mm3 (해석·boolean 일치).
    # 케이지 내부(측면기어 영역)까지 침범 -> 기어·케이지 밖에만 존재하게 교정.
    z_gb_out = stage_z[0] + stages[0]["width"] / 2        # 1단 상면(차동측)
    z_cage = -diff_half + 6.0                            # 케이지 좌측 실측면
    coupl = bd.Pos(0, 0, (z_gb_out + z_cage) / 2) * \
        bd.Cylinder(34, max(abs(z_cage - z_gb_out), 4.0))
    coupl.label = "STEEL_coupling"
    parts.append(coupl)

    # --- 모터 (기어박스 뒤, 중공 코액셜) ---
    zc -= (160 / 2 + 12)
    motor_z = zc
    mot = bd.Pos(0, 0, zc) * motor(bore=60.0)
    parts.append(mot)

    # --- 기어박스 하우징 (개방형: 스테이지 경계 엔드플레이트 + 둘레 타이로드) ---
    #  최대 링기어 외경보다 약간 큰 지름. 옆면은 열려 있어 기어가 렌더에 보임.
    # 링 외반경: 피치 + 뿌리 1.25m + 전위 x*m + 림 8 (ring_gear 와 동일 공식)
    ring_ro = [s["m"] * s["Zr"] / 2 + 1.25 * s["m"] + s["shift_p"] * s["m"] + 8
               for s in stages]
    r_house = max(ring_ro) + 12.0                        # 하우징 외반경(약간 여유)
    r_hole = 70.0                                        # 중앙 보어(샤프트/커플링 통과)
    t_plate = 8.0
    # 각 스테이지 경계의 z (플레이트 위치): 앞(차동측), 스테이지 사이, 뒤(모터측)
    tops = [stage_z[i] + stages[i]["width"] / 2 for i in range(len(stages))]
    bots = [stage_z[i] - stages[i]["width"] / 2 for i in range(len(stages))]
    plate_z = [tops[0] + 7.0]                            # 앞 엔드플레이트
    for i in range(len(stages) - 1):                     # 스테이지 사이 격벽
        plate_z.append((bots[i] + tops[i + 1]) / 2)
    plate_z.append(bots[-1] - 7.0)                       # 뒤 엔드플레이트
    for pz in plate_z:
        pl = bd.Pos(0, 0, pz) * (bd.Cylinder(r_house, t_plate) - bd.Cylinder(r_hole, t_plate * 1.4))
        pl.label = "AL_gearbox_housing"
        parts.append(pl)
    strut_span = plate_z[0] - plate_z[-1]                # 앞~뒤 길이(양수)
    strut_cz = (plate_z[0] + plate_z[-1]) / 2
    for a_deg in (45, 135, 225, 315):                    # 4개 둘레 타이로드(옆면 개방 유지)
        a = math.radians(a_deg)
        st = bd.Pos(r_house * math.cos(a), r_house * math.sin(a), strut_cz) * \
            bd.Cylinder(9.0, strut_span)
        st.label = "AL_gearbox_housing"
        parts.append(st)

    # --- 모터 마운트 브래킷 (기어박스+모터를 프레임 레일로 연결, +X가 프레임측) ---
    x_rail = r_house + 52.0                              # 프레임 부착면 x
    for foot_z, r_start in ((strut_cz, r_house - 6.0), (motor_z, 150 / 2 - 4.0)):
        arm_len = x_rail - r_start
        arm = bd.Pos((r_start + x_rail) / 2, 0, foot_z) * bd.Box(arm_len, 28, 16)
        arm.label = "AL_motor_mount"
        parts.append(arm)
        pad = bd.Pos(x_rail, 0, foot_z) * bd.Box(16, 66, 46)   # 프레임 볼트 풋패드
        pad.label = "AL_motor_mount"
        parts.append(pad)

    # --- 베어링 캐리어 (각 반축 출구의 소형 링) ---
    bc_r = bd.Pos(0, 0, diff_half) * (bd.Cylinder(44, 12) - bd.Cylinder(28, 14))
    bc_r.label = "STEEL_bearing"; parts.append(bc_r)
    bc_l = bd.Pos(0, 0, motor_z - 80) * (bd.Cylinder(40, 12) - bd.Cylinder(24, 14))
    bc_l.label = "STEEL_bearing"; parts.append(bc_l)

    # --- 좌/우 반축 (우=차동서 바퀴, 좌=기어박스·모터 관통 코액셜) ---
    half = track_mm / 2
    rs = bd.Pos(0, 0, (diff_half + half) / 2) * bd.Cylinder(26, half - diff_half)
    rs.label = "STEEL_halfshaft_R"; parts.append(rs)
    ls = bd.Pos(0, 0, -half / 2) * bd.Cylinder(22, half)      # 좌측 반축(코액셜 관통)
    ls.label = "STEEL_halfshaft_L"; parts.append(ls)

    # --- 후륜 디스크 브레이크 2 (X12: BOM 발견 - 후륜 제동 누락 해소. 아웃보드 로터+캘리퍼+금속브래킷) ---
    rear_rotor_dia = 200.0                                # 후륜 로터(스펙: 전220/후200)
    for s in (+1, -1):
        zc = s * (half - 95)                             # 바퀴 안쪽
        rotor = bd.Pos(0, 0, zc) * (bd.Cylinder(rear_rotor_dia / 2, 4) - bd.Cylinder(35, 6))
        rotor.label = "STEEL_rear_rotor"; parts.append(rotor)
        cal = bd.Pos(rear_rotor_dia / 2 - 16, 0, zc) * bd.Box(44, 60, 36)   # 캘리퍼(로터 가장자리)
        cal.label = "METAL_rear_caliper"; parts.append(cal)
        brk = bd.Pos(rear_rotor_dia / 2 - 34, -22, zc) * bd.Box(50, 20, 44)  # 금속 마운트브래킷
        brk.label = "STEEL_rear_caliper_bracket"; parts.append(brk)

    # --- 바퀴 2 (반축 끝) ---
    for s in (+1, -1):
        wl = bd.Pos(0, 0, s * half) * (bd.Rot(0, 0, 0) * wheel(wheel_dia, bore=60))
        wl.label = f"wheel_{'R' if s>0 else 'L'}"
        parts.append(wl)

    comp = bd.Compound(children=parts); comp.label = "powertrain_eaxle"
    return comp, dict(stages=[(s["m"], s["Zs"], s["Zp"], s["Zr"]) for s in stages],
                      m_diff=m_df, n_planet=n_planet, n_spider=des["n_spider"],
                      herringbone=herringbone,
                      shift_p=[s["shift_p"] for s in stages],
                      i_act=des["i_act"], max_ring_dia=des["max_ring_dia"],
                      select_mode=des["select_mode"])


def mesh_report(motor_torque=32.0, wheel_dia=450.0, herringbone=HERRINGBONE_3D):
    """조립된 파워트레인의 각 단을 '숫자'로 검사 (사진 금지).
    build_powertrain 과 같은 인자(모듈·잇수·폭·전위·헤링본)로 유성세트를 만들어
    gears3d.mesh_check 로 링-유성 / 태양-유성 간섭부피[mm3]를 출력한다."""
    from ev.gears3d import mesh_check
    des = D.derive(motor_torque, wheel_dia=wheel_dia, n_stages=2, duty="continuous",
                   reducer="planetary")
    rows = []
    for si, s in enumerate(des["stages"]):
        r = mesh_check(s["m"], s["Zs"], s["Zp"], s["Zr"], des["n_planet"], s["width"],
                       herringbone=herringbone, shift_p=s["shift_p"])
        r["stage"] = si + 1
        rows.append(r)
    return des, rows


if __name__ == "__main__":
    import os, sys
    if "--mesh-check" in sys.argv:
        des, rows = mesh_report()
        print(f"[맞물림 간섭검사] N={des['n_planet']} 헤링본={HERRINGBONE_3D}"
              f" 선정={des['select_mode']} i_act={des['i_act']:.2f}")
        for r in rows:
            rp = [r[f"ring_planet{i}"] for i in range(1, r["N"] + 1)]
            sp = [r[f"sun_planet{i}"] for i in range(1, r["N"] + 1)]
            print(f"  stage{r['stage']} m{r['m']} {r['Zs']}/{r['Zp']}/{r['Zr']} x={r['x']}"
                  f" {r['build_s']}s | 링부피 {r['ring_vol']:.0f}mm3"
                  f" | 링-유성 max {max(rp):.3f} | 태양-유성 max {max(sp):.3f} mm3")
            print(f"          overlap {r['overlap_mm']}mm root_clear {r['root_clear_mm']}mm"
                  f"  링-유성 {rp}  태양-유성 {sp}")
        sys.exit(0)
    comp, info = build_powertrain()
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/powertrain.step")
    print("info:", info)
    print("solids:", len(comp.solids()), "vols>0:", all(x.volume > 0 for x in comp.solids()))
    print("-> car/outputs/powertrain.step")
