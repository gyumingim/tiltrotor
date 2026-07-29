"""동작하는 코액셜 e-axle 파워트레인 3D (build123d) -> STEP.

실차 소형 EV 코액셜 전기구동축 재현:
  모터 → 유성 2단 감속(실제 sun-planet-ring 맞물림) → 차동(베벨 맞물림)
  → 좌/우 반축 → 바퀴.  드라이브축 = Z(유성 네이티브축). 모든 축 동심 정렬 = 기능.
  좌측 반축은 중공 기어박스·모터 보어를 관통(코액셜 e-axle 정석).
치수는 driveline_pla(연속주행 안전강도) 산출과 정합 → 뇌피셜 없음.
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


def _stage_params(motor_torque=32.0, motor_rpm=3600.0, top_kmh=40.0, wheel_dia=450.0,
                  n_planet=3, n_stages=2):
    """연속주행 안전강도로 각 단 (Zs,Zp,Zr,m,width) + 차동 모듈 산출."""
    r = wheel_dia / 2000.0
    wheel_rpm = (top_kmh / 3.6) / (2 * math.pi * r) * 60
    i_target = motor_rpm / wheel_rpm
    T_in = motor_torque * D.KS
    sig, tau, _ = D.pla_allowable("PLA", 1.0, duty="continuous")
    lim = sig * D.HERRINGBONE
    stages = D.planetary_stages(T_in, i_target, n_planet, n_stages, sigma=lim)
    T_out = T_in
    for s in stages:
        T_out *= s["i"] * D.ETA
    _, m_df, _ = D.mesh_module(T_out / 2, 24, 16, 2, sigma=lim)   # 차동 스파이더4 -> 2메시
    for s in stages:
        s["width"] = D.K_FACE * s["m"]
    return stages, m_df


def build_powertrain(motor_torque=32.0, wheel_dia=450.0, track_mm=1250.0, n_planet=3):
    stages, m_df = _stage_params(motor_torque, wheel_dia=wheel_dia, n_planet=n_planet)
    axle_r = wheel_dia / 2000.0
    parts = []
    z = 0.0                                              # 차동 중심 z=0

    # --- 차동(베벨 맞물림). sides(X) -> Z축으로 회전 = 반축이 드라이브축 ---
    from ev.differential3d import build_differential
    diff = bd.Rot(0, 90, 0) * build_differential(m=m_df, z_side=24, z_spider=16, n_spider=4)
    diff.label = "differential"
    parts.append(diff)
    diff_half = 90.0                                     # 차동 케이지 반폭(근사)

    # --- 유성 2단 (음의 Z쪽 적층, 실제 맞물림) ---
    zc = -diff_half
    stage_z = []
    for si, s in enumerate(stages):
        w = s["width"]
        zc -= (w / 2 + 12)
        pl = bd.Rot(0, 0, 0) * build_planetary(s["m"], s["Zs"], s["Zp"], s["Zr"],
                                               n_planet, w, sun_bore=60.0, herringbone=False)
        pl = bd.Pos(0, 0, zc) * pl
        pl.label = f"planetary_stage{si+1}"
        parts.append(pl)
        stage_z.append(zc)
        zc -= (w / 2 + 12)
    # 기어박스 출력 -> 차동 케이지 커플링
    coupl = bd.Pos(0, 0, (stage_z[0] + 0) / 2) * bd.Cylinder(34, abs(stage_z[0]))
    coupl.label = "STEEL_coupling"
    parts.append(coupl)

    # --- 모터 (기어박스 뒤, 중공 코액셜) ---
    zc -= (160 / 2 + 12)
    motor_z = zc
    mot = bd.Pos(0, 0, zc) * motor(bore=60.0)
    parts.append(mot)

    # --- 기어박스 하우징 (개방형: 스테이지 경계 엔드플레이트 + 둘레 타이로드) ---
    #  최대 링기어 외경보다 약간 큰 지름. 옆면은 열려 있어 기어가 렌더에 보임.
    ring_ro = [s["m"] * s["Zr"] / 2 + 1.25 * s["m"] + 8 for s in stages]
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
    return comp, dict(stages=[(s["m"], s["Zs"], s["Zp"], s["Zr"]) for s in stages], m_diff=m_df)


if __name__ == "__main__":
    import os
    comp, info = build_powertrain()
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/powertrain.step")
    print("info:", info)
    print("solids:", len(comp.solids()), "vols>0:", all(x.volume > 0 for x in comp.solids()))
    print("-> car/outputs/powertrain.step")
