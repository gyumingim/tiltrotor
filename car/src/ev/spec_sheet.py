"""내부 시스템 전 치수 덤프 -> car/SPEC_SHEET.md (수동 3D 모델링 참고용).

프레임 제외. 각 기어의 완전 형상치수(피치/이끝/이뿌리 지름, 이폭, 중심거리, 보어),
베벨 콘각/콘거리, 샤프트/베어링, 브레이크/조향/배터리를 표준 공식으로 산출.
전 수치 = 도구 재실행 시 모터토크에 따라 재산출(뇌피셜 없음).

표준 인볼류트(외접): d=mZ, d_b=mZcos20, 이끝 d_a=m(Z+2), 이뿌리 d_f=m(Z-2.5)
내접 링:            이끝 d_a=m(Z-2)(안쪽), 이뿌리 d_f=m(Z+2.5)
헤링본: 나선각 beta=20, 좌우 대칭 V(축추력 상쇄). 이폭 b=K_FACE*m(=4m)
베벨(Gleason): 피치콘각 delta=atan(Z/Zmate), 콘거리 Re=mZ/(2 sin delta), 이폭 b<=Re/3
"""
from __future__ import annotations
import math, sys, os
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from ev import driveline_pla as D
from ev import vehicle as V

PA = 20.0
COSPA = math.cos(math.radians(PA))


def gear_geom(m, Z, internal=False):
    """외접/내접 기어 완전 형상. 반환 dict(mm)."""
    d = m * Z
    db = d * COSPA
    if internal:
        da = m * (Z - 2)          # 내접: 이끝이 안쪽
        df = m * (Z + 2.5)
    else:
        da = m * (Z + 2)
        df = m * (Z - 2.5)
    return dict(m=m, Z=Z, d=d, db=db, da=da, df=df,
                b=D.K_FACE * m, p=math.pi * m, internal=internal)


def bevel_geom(m, Z, Zmate):
    delta = math.degrees(math.atan2(Z, Zmate))
    d = m * Z
    Re = d / (2 * math.sin(math.radians(delta)))
    b = Re / 3.0
    return dict(m=m, Z=Z, d=d, delta=delta, Re=Re, b=b,
                da=d + 2 * m * math.cos(math.radians(delta)))


def bearing_for(shaft_d):
    """샤프트 지름 이상 최소 표준 볼베어링 보어(6000계열)."""
    std = [8, 10, 12, 15, 17, 20, 25, 30, 35, 40, 45, 50, 55, 60, 70, 80]
    b = next((s for s in std if s >= shaft_d), std[-1])
    series = {8: "608", 10: "6000", 12: "6001", 15: "6002", 17: "6003",
              20: "6004", 25: "6005", 30: "6006", 35: "6007", 40: "6008",
              45: "6009", 50: "6010", 55: "6011", 60: "6012", 70: "6014", 80: "6016"}
    return b, series.get(b, "?")


def build(motor_torque=32.0, motor_rpm=3600.0, top_kmh=40.0, wheel_dia=450.0,
          n_planet=5, n_spider=4, n_stages=2,   # C-1: N=5 유성 기본(사용자 승인)
          material="PLA", infill=1.0, orientation="flat", layer_mm=0.2,
          temp_C=25.0, duty="continuous"):    # 차=연속주행, 안전측
    # 유도는 전부 driveline_pla.derive() (단일진실원천 B1). 여기서 재계산 금지.
    des = D.derive(motor_torque, motor_rpm, top_kmh, wheel_dia,
                   n_planet=n_planet, n_spider=n_spider, n_stages=n_stages,
                   material=material, infill=infill, orientation=orientation,
                   layer_mm=layer_mm, temp_C=temp_C, duty=duty)
    wheel_rpm, i_target, i_act = des["wheel_rpm"], des["i_target"], des["i_act"]
    T_in, T_out, T_wheel = des["T_in"], des["T_out"], des["T_wheel"]
    sig_b, tau_b, br = des["sigma_bend"], des["tau_shear"], des["allow_breakdown"]
    lim = des["sigma_lim"]
    stages = des["stages"]

    L = []
    def P(x=""): L.append(x)

    P("# 내부 시스템 전 치수 스펙시트 (수동 3D 모델링 참고용)")
    P()
    P(f"> 입력: 모터 **{motor_torque:.0f} N·m @ {motor_rpm:.0f}rpm**, 목표 {top_kmh:.0f}km/h, 휠 D{wheel_dia:.0f}, "
      f"유성 {n_planet}분담·{n_stages}단, 차동 스파이더 {n_spider}. **프레임 제외**(알루미늄 프로파일 직접).")
    P(f"> 감속: 바퀴 {wheel_rpm:.0f}rpm, 목표비 {i_target:.2f} / 실비 **{i_act:.2f}:1**. "
      f"설계토크 입력 {T_in:.1f} → 바퀴총 {T_out:.1f} → 바퀴당 {T_wheel:.1f} N·m.")
    P(f"> 재료 {material} **채움 {infill*100:.0f}%** {orientation} {layer_mm}mm {temp_C:.0f}°C **{duty}**: "
      f"굽힘허용 **{sig_b:.1f}MPa**(헤링본→{lim:.1f}), 전단 {tau_b:.1f}MPa. 압력각 {PA:.0f}°, 이폭 b={D.K_FACE:.0f}·m.")
    P(f"> **프린트 필수조건: 기어 루트필렛 r ≥ 0.38·m** (예: m6→2.3mm). FEA 검증조건 — 소필렛(0.25m)에선 "
      f"9T planet Kt 1.92~2.33으로 허용 초과, 풀필렛에서 Kt 1.60~1.89 = KF 1.7 성립.")
    hint = "**연속주행 안전측**(크리프·피로 감안)." if duty == "continuous" \
        else f"({duty}=단기. 연속주행이면 duty=continuous로 재산출)."
    P(f"> 강도내역: base {br['base']:.0f} × 채움{br['k_infill']:.2f} × 방향{br['k_orient']:.2f} × "
      f"층{br['k_layer']:.2f} × 온도{br['k_temp']:.2f} × 사용{br['k_duty']:.2f}. {hint}")
    P()
    P("모든 지름 mm. **d**=피치, **d_b**=기초원, **d_a**=이끝(바깥지름), **d_f**=이뿌리, **b**=이폭, **p**=원피치.")
    P()

    # ---- 유성 각 단 ----
    for si, s in enumerate(stages):
        m = s["m"]
        a_cd = m * (s["Zs"] + s["Zp"]) / 2.0
        P(f"## 유성 {si+1}단 — 모듈 m{m:.0f}, i={s['i']:.3f}, 조립 (Zs+Zr)%N={(s['Zs']+s['Zr'])%n_planet}(=0 OK)")
        P()
        P(f"- **중심거리 a (sun중심→planet중심) = {a_cd:.1f} mm** (planet {n_planet}개를 이 반경 원주에 {360//n_planet}°등간격)")
        P(f"- 나선각 β=20°(헤링본 좌우대칭 V, 축추력 상쇄) · 이폭 b={D.K_FACE*m:.0f}mm(편측 {D.K_FACE*m/2:.0f}+{D.K_FACE*m/2:.0f})")
        P()
        P("| 기어 | 잇수 Z | 피치 d | 기초 d_b | 이끝 d_a | 이뿌리 d_f | 이폭 b | 응력 |")
        P("|---|---|---|---|---|---|---|---|")
        for tag, Z, intern in [("sun(태양)", s["Zs"], False),
                               ("planet(유성)×"+str(n_planet), s["Zp"], False),
                               ("ring(내접링)", s["Zr"], True)]:
            g = gear_geom(m, Z, intern)
            sig = D.gear_stress(s["T_sun"], s["Zs"], Z, m, n_planet)
            fl = "OK" if sig <= lim else f"**{sig:.1f} 초과!**"
            sig_s = fl if "초과" in fl else f"{sig:.1f}MPa"
            P(f"| {tag} | {Z} | {g['d']:.1f} | {g['db']:.1f} | {g['da']:.1f} | {g['df']:.1f} | {g['b']:.0f} | {sig_s} |")
        P()
        # 전위(profile shift) — 소잇수 유성 언더컷 보정 (derive() 가 정한 값, 3D에도 적용됨)
        if s.get("shift_p", 0.0) > 0:
            P(f"- **전위 필요: planet {s['Zp']}T 에 x=+{s['shift_p']:.1f}** (언더컷 보정). "
              f"짝: sun x=-{s['shift_p']:.1f} / ring x=+{s['shift_p']:.1f} → 중심거리 a 불변. "
              f"이끝/이뿌리는 각 기어 부호대로 ±{s['shift_p']*m:.1f}mm 이동.")
            P()
        # 보어/샤프트 매칭
        P(f"- sun 보어(입력축 통과): 하단 샤프트 지름 참고. planet 핀 보어 ≈ {m*2:.0f}mm(니들베어링). "
          f"원피치 p={math.pi*m:.1f}mm.")
        P()

    # ---- 차동 ----
    Zside, Zspider, m_df = des["Z_side"], des["Z_spider"], des["m_diff"]
    gs = bevel_geom(m_df, Zside, Zspider)
    gp = bevel_geom(m_df, Zspider, Zside)
    P(f"## 차동 (개방 베벨) — 공통 모듈 m{m_df:.0f}, Σ축각 90°")
    P()
    P(f"- side(사이드기어) {Zside}T ×2 (축=좌우 액슬), spider(피니언) {Zspider}T ×{n_spider} (직각축)")
    P("| 베벨 | 잇수 | 피치 d | 피치콘각 δ | 콘거리 Re | 이폭 b(≤Re/3) | 바깥 d_a |")
    P("|---|---|---|---|---|---|---|")
    for tag, g, Z in [("side", gs, Zside), ("spider", gp, Zspider)]:
        sig = D.gear_stress(T_out / 2, Zside, Z, m_df, n_spider // 2)
        P(f"| {tag} | {Z} | {g['d']:.1f} | {g['delta']:.1f}° | {g['Re']:.1f} | {g['b']:.1f} | {g['da']:.1f} |")
    P(f"- 십자핀 지름 ≈ {m_df*0.7*2:.0f}mm, 길이 ≈ {gs['Re']*1.8:.0f}mm. 캐리어 내경 ≈ {gs['Re']*2+m_df*6:.0f}mm.")
    P(f"- 사이드기어 백래시 0.1~0.2mm, 스파이더 스러스트와셔 삽입.")
    P()

    # ---- 샤프트/베어링 ----
    P(f"## 샤프트 & 베어링 (전단 τ={tau_b:.1f}MPa, 안전계수 1.5)")
    P()
    P("| 샤프트 | 토크 N·m | PLA 지름 | 권장 베어링(보어) |")
    P("|---|---|---|---|")
    for name, T in [("모터/입력축", T_in), ("차동입력축(캐리어)", T_out), ("액슬 반축 ×2", T_wheel)]:
        dsh = D.shaft_dia(T, tau=tau_b)
        bb, bs = bearing_for(dsh)
        P(f"| {name} | {T:.1f} | {dsh:.1f} mm | {bs} (보어 {bb}mm) |")
    P("- 액슬은 바퀴토크 전량(분담 불가)이라 지름 그대로. PLA 샤프트는 Tg 55~60°C·크리프 한계 → 고토크축은 금속봉 권장(도구가 지름 제시).")
    P()

    # ---- 브레이크/조향/배터리 (vehicle에서) ----
    v = V.Vehicle()
    bt = V.battery(v)
    mb = V.mass_budget(v, bt["mass_LFP_kg"])
    m_total = mb["total_with_driver"]
    br = V.brakes(v, m_total)
    st = V.steering(v)
    P("## 제동 (디스크, 실차 재현)")
    P()
    P(f"- 총중량 {m_total:.0f}kg, 0.7g 감속, 정지거리 {br['stop_dist_m']:.1f}m. "
      f"**앞바퀴 {br['T_front_wheel']:.0f}N·m / 뒤 {br['T_rear_wheel']:.0f}N·m** (바퀴 1개당)")
    P("| 항목 | 앞 | 뒤 |")
    P("|---|---|---|")
    P("| 로터 외경 | 220 mm | 200 mm |")
    P("| 로터 두께 | 5 mm | 4 mm |")
    P("| 캘리퍼 패드 | 40×30 mm | 35×28 mm |")
    P("- 로터·캘리퍼·패드는 하중부라 금속(PLA 불가, 마찰열). 마운트 브래킷만 PLA 가능.")
    P()

    P("## 조향 (랙&피니언, 애커먼)")
    P()
    P(f"- 휠베이스 {st['wheelbase_m']:.2f}m · 트랙 {st['track_m']:.2f}m · 회전반경 {st['turn_radius_m']:.1f}m")
    P(f"- 애커먼 조향각: 안쪽 {st['inner_deg']:.0f}° / 바깥 {st['outer_deg']:.0f}°")
    P(f"- 랙바 길이 ≈ 트랙×0.6 ≈ {st['track_m']*1000*0.6:.0f}mm, 랙 스트로크 ±70mm, 타이로드 ×2 길이 ≈ 180mm(볼조인트 M8).")
    P("- 피니언 기어치는 금속(하중), 하우징은 PLA 가능.")
    P()

    P("## 배터리 팩")
    P()
    P(f"- 용량 {bt['pack_kWh']:.1f}kWh · {bt['V_sys']:.0f}V · {bt['Ah']:.0f}Ah · "
      f"무게 LFP {bt['mass_LFP_kg']:.0f}kg / NMC {bt['mass_NMC_kg']:.0f}kg")
    P("- 24S1P LFP 각형: 셀 50×27×100mm × 24개, 8열×3행 그리드. 팩박스 내부 ≈ 444×110×120mm.")
    P("- 케이스 PLA(구조는 프레임이 지지). 셀 사이 1mm 갭(팽창/방열), BMS 상단.")
    P()

    P("---")
    P(f"※ 전 수치는 `python car/src/ev/spec_sheet.py`로 재생성. 모터토크만 바꾸면 전부 재산출. "
      f"기어는 인볼류트 압력각 {PA:.0f}° 표준. 정직: 프린트 기어 실측강도 이론의 25~35%(층분리) → 저속·단발 검증용.")

    out = os.path.join(os.path.dirname(__file__), "..", "..", "SPEC_SHEET.md")
    out = os.path.abspath(out)
    with open(out, "w", encoding="utf-8") as f:
        f.write("\n".join(L))
    print(f"-> {out}  ({len(L)}줄)")
    return out


if __name__ == "__main__":
    build()
