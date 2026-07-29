"""브레이크 열·사이징 검증 — 로터가 정지에너지를 흡수·냉각할 수 있는지 숫자로 검증.

vehicle.py의 brakes()/mass_budget()를 진실원천으로 받아서:
  1. 단발정지 에너지 KE=0.5 m v^2 -> 앞/뒤 하중이동 비율로 로터 배분
  2. 로터 온도상승 dT = E_rotor / (m_rotor c_p)  (로터=주철, c_p 460)
  3. 반복정지 페이드: 냉각 없는 단열 누적 -> 페이드/PLA 마운트 한계까지 몇 정지
  4. 대류냉각 평형온도: 내리막 연속제동 q_gen = h A dT 균형
  5. 사이징 검토: Ø220 로터 + 패드면적이 요구토크를 낼 수 있나(패드압/유효반경)
정직: 최대 열 제약은 '뜨거운 금속 로터 옆 PLA 캘리퍼 마운트(Tg 55-60C)'.
사진 아님, 숫자. cp949 안전(특수문자 회피: -> deg x . 만 사용).
"""
from __future__ import annotations
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parent.parent))          # car/src -> ev 패키지 임포트
from ev import vehicle as V

G = 9.81
RHO_AIR = 1.225
T_AMB = 25.0                                          # 주위온도 [C]

# ---- 로터 재료: 주철(실제 브레이크 로터 재료) ----
# 이유: 알루미늄(c_p 900)이 열용량은 크나 융점 660C/페이드 취약, 실차 로터는 회주철.
CP_IRON = 460.0                                       # 비열 [J/kgK]
RHO_IRON = 7200.0                                     # 밀도 [kg/m^3]
T_FADE_IRON = 400.0                                   # 회주철 마찰재 페이드 임계 [C]
T_MELT_IRON = 1150.0                                  # 회주철 융점(상한 참고) [C]

# ---- PLA 캘리퍼 마운트 브래킷 열 한계 ----
TG_PLA = 57.0                                         # PLA 유리전이 Tg 55-60C 중앙값 [C]

# ---- 마찰/대류 계수(라벨) ----
MU_PAD = 0.40                                         # 유기·세미메탈 패드-주철 마찰계수
H_CONV = 60.0                                         # 로터 강제대류 계수(rough) [W/m^2K] @ ~11 m/s
PAD_SOAK_FRAC = 0.85                                  # 열소킹 후 브래킷이 도달하는 로터온도 분율(정성)


class Rotor:
    """마찰밴드 환형(annulus) 로터 모델. 열질량=마찰링(보수적, 빠르게 데워지는 부분)."""
    def __init__(self, name, outer_d_mm, thick_mm, pad_w_mm, pad_h_mm):
        self.name = name
        self.Ro = outer_d_mm / 2000.0                 # 외반경 [m]
        self.t = thick_mm / 1000.0                    # 두께 [m]
        self.Ri = self.Ro - pad_h_mm / 1000.0         # 마찰밴드 내반경(패드 반경높이만큼)
        self.pad_area = (pad_w_mm * pad_h_mm) / 1e6   # 패드 1개 면적 [m^2]
        self.R_eff = 0.5 * (self.Ro + self.Ri)        # 유효 마찰반경 [m]
        # 마찰링 부피·질량(열질량). 실제 로터엔 허브 햇이 더 있으나 급열은 이 링이 흡수.
        self.vol = math.pi * (self.Ro ** 2 - self.Ri ** 2) * self.t
        self.mass = self.vol * RHO_IRON               # [kg]
        self.heat_cap = self.mass * CP_IRON           # [J/K]
        # 대류 면적: 양면 + 외주 엣지
        self.A_conv = 2 * math.pi * (self.Ro ** 2 - self.Ri ** 2) + 2 * math.pi * self.Ro * self.t


def weight_split(v, m, decel_g):
    """brakes()와 동일한 하중이동 -> 앞/뒤 축 제동력 분율(=에너지 분율)."""
    L_wb = v.length_m - 0.9
    h_cg = 0.50
    a = decel_g * G
    F_brake = m * a
    dW = (h_cg / L_wb) * F_brake
    W = m * G
    Wf, Wr = W * 0.5 + dW, W * 0.5 - dW
    return Wf / W, Wr / W, F_brake                     # front_frac, rear_frac, F_brake


def single_stop(rotor, E_axle_J):
    """축 에너지 -> 로터 1개(축당 2개) 온도상승."""
    E_rotor = E_axle_J / 2.0                            # 축당 로터 2개
    dT = E_rotor / rotor.heat_cap
    return E_rotor, dT


def clamp_and_pressure(rotor, T_wheel):
    """요구 바퀴토크 -> 필요 클램프력·패드압. T = 2 mu R_eff F_clamp."""
    F_clamp = T_wheel / (2 * MU_PAD * rotor.R_eff)     # 양면 마찰
    p_pad = F_clamp / rotor.pad_area                    # 패드압 [Pa]
    return F_clamp, p_pad


def cooling_equilibrium(rotor, P_rotor_W):
    """연속제동 발열 P를 대류로만 버릴 때 평형 초과온도 dT_eq = P/(h A)."""
    return P_rotor_W / (H_CONV * rotor.A_conv)


def descent_power(v, m, grade_pct, spd_ms):
    """내리막 정속강하 시 브레이크가 흡수해야 하는 총 발열(중력-저항)."""
    th = math.atan(grade_pct / 100.0)
    F_grade = m * G * math.sin(th)
    F_roll = v.Crr * m * G * math.cos(th)
    F_aero = 0.5 * RHO_AIR * v.CdA * spd_ms ** 2
    F_net = F_grade - F_roll - F_aero                  # 브레이크가 상쇄해야 할 힘
    return max(F_net, 0.0) * spd_ms, F_net             # 총 브레이크파워 [W]


def report():
    P = print
    v = V.Vehicle()
    bat = V.battery(v)
    mb = V.mass_budget(v, bat["mass_LFP_kg"])
    m = mb["total_with_driver"]
    src = mb.get("source", "geometry")
    vt = v.top_kmh / 3.6
    decel_g = 0.7
    br = V.brakes(v, m, decel_g)

    front = Rotor("front", 220.0, 5.0, 40.0, 30.0)
    rear = Rotor("rear", 200.0, 4.0, 35.0, 28.0)

    KE = 0.5 * m * vt ** 2
    ff, rf, F_brake = weight_split(v, m, decel_g)
    E_front_axle = ff * KE
    E_rear_axle = rf * KE
    Ef, dTf = single_stop(front, E_front_axle)
    Er, dTr = single_stop(rear, E_rear_axle)

    P("=" * 68)
    P("브레이크 열·사이징 검증 (숫자, 소프트웨어 정밀도)")
    P("=" * 68)
    P(f"차량 총중량 {m:.0f}kg (운전자 포함, 출처:{src}) . 최고속 {v.top_kmh:.0f}km/h={vt:.2f}m/s")
    P(f"로터 재료 = 회주철 (c_p {CP_IRON:.0f} J/kgK, rho {RHO_IRON:.0f}, 페이드 {T_FADE_IRON:.0f}C, 융점 {T_MELT_IRON:.0f}C)")
    P(f"감속 {decel_g:.1f}g . 정지거리 {br['stop_dist_m']:.1f}m . 하중이동 앞{ff*100:.0f}%/뒤{rf*100:.0f}%")
    P("")

    # ---- 1) & 2) 단발정지 에너지 + 온도상승 ----
    P("[1] 단발정지 에너지 & 로터 온도상승 (40km/h -> 0)")
    P(f"    총 운동에너지 KE = 0.5 x {m:.0f} x {vt:.2f}^2 = {KE/1000:.1f} kJ")
    P("  %-6s %7s %7s %8s %9s %9s %9s" % ("로터", "외경mm", "질량kg", "열용량J/K",
                                          "축E_kJ", "로터E_kJ", "dT_1정지"))
    for rot, E_axle, E_rot, dT in ((front, E_front_axle, Ef, dTf),
                                    (rear, E_rear_axle, Er, dTr)):
        d_out = rot.Ro * 2000
        flag = " [!] dT>150 마진부족" if dT > 150 else ""
        P("  %-6s %7.0f %7.3f %8.0f %9.1f %9.2f %8.1fC%s" % (
            rot.name, d_out, rot.mass, rot.heat_cap, E_axle / 1000, E_rot / 1000, dT, flag))
    P(f"    -> 단발정지 온도상승은 앞 {dTf:.0f}C / 뒤 {dTr:.0f}C. 수십도, 정상 범위.")
    P("")

    # ---- 3) 반복정지 / 페이드 ----
    P("[3] 반복정지 누적온도 (냉각無 단열 상한 = 최악)")
    P("    T_n = T_amb + n x dT_1  (연속 급정지, 신호등 러시/긴 내리막 근사)")
    for rot, dT in ((front, dTf), (rear, dTr)):
        n_fade = (T_FADE_IRON - T_AMB) / dT
        # PLA 브래킷: 열소킹 후 브래킷 온도 ~ 로터온도 x soak. Tg 도달까지 정지수.
        n_pla = (TG_PLA - T_AMB) / (dT * PAD_SOAK_FRAC)
        P("  %-6s dT/정지 %5.1fC . 주철페이드(400C)까지 %4.1f정지 . "
          "PLA브래킷 Tg(57C)까지 %4.1f정지" % (rot.name, dT, n_fade, n_pla))
    P("    [!] 실제론 정지 사이 냉각으로 페이드 정지수는 늘지만, 연속 급정지/긴 내리막은")
    P("        단열에 근접. 회주철 열용량 자체는 마이크로카엔 충분(페이드 여유 15+정지).")
    P(f"    [!] 진짜 벽은 PLA 캘리퍼 마운트: 로터가 {TG_PLA:.0f}C만 넘겨 열소킹돼도 브래킷 연화.")
    P("        앞 로터 기준 단 %.1f정지 만에 PLA Tg 도달 -> 이것이 결속 열제약." % (
        (TG_PLA - T_AMB) / (dTf * PAD_SOAK_FRAC)))
    P("")

    # ---- 4) 대류냉각 평형 (내리막 연속제동) ----
    P("[4] 대류냉각 평형온도 (내리막 연속제동, q_gen = h A dT)")
    P(f"    h ~ {H_CONV:.0f} W/m^2K(강제대류 rough) . 앞로터 대류면적 {front.A_conv*1e4:.0f} cm^2")
    front_share = 0.60                                 # 내리막 전방 하중편중 근사
    scenarios = [("완만: 4% @ 20km/h", 4.0, 20 / 3.6),
                 ("급경사: 8% @ 40km/h", 8.0, vt)]
    P("  %-22s %9s %10s %10s %s" % ("시나리오", "총발열W", "앞로터W", "평형dT", "평형T"))
    for label, grade, spd in scenarios:
        P_tot, F_net = descent_power(v, m, grade, spd)
        P_front_rotor = front_share * P_tot / 2.0      # 앞 2로터로 분배
        dT_eq = cooling_equilibrium(front, P_front_rotor)
        T_eq = T_AMB + dT_eq
        note = ""
        if T_eq > T_MELT_IRON:
            note = " [!] 융점초과=냉각불가(연속강하 불가)"
        elif T_eq > T_FADE_IRON:
            note = " [!] 페이드초과"
        elif T_eq > TG_PLA:
            note = " [!] PLA브래킷 연화"
        P("  %-22s %9.0f %10.0f %9.0fC %8.0fC%s" % (
            label, P_tot, P_front_rotor, dT_eq, T_eq, note))
    P("    [!] 급경사 연속강하 평형온도가 수백도(페이드 임계 접근) -> 엔진/회생제동으로 오프로드 필수.")
    P("    [!] 완만한 강하조차 평형온도가 PLA Tg를 넘음 -> 마운트가 금속 로터열의 인질.")
    P("")

    # ---- 5) 사이징 검토 ----
    P("[5] 사이징 검토: Ø220 로터 + 패드가 요구토크를 낼 수 있나")
    P("    T_wheel = 2 mu_pad R_eff F_clamp  ->  F_clamp, 패드압 역산 (mu_pad %.2f)" % MU_PAD)
    P("  %-6s %9s %9s %10s %10s %s" % ("로터", "요구Nm", "R_eff mm", "클램프N", "패드압MPa", "판정"))
    for rot, T_w in ((front, br["T_front_wheel"]), (rear, br["T_rear_wheel"])):
        F_clamp, p_pad = clamp_and_pressure(rot, T_w)
        # 유압 캘리퍼 실용 패드압 상한 ~ 3-4 MPa(면압), 그 이하면 여유
        verdict = "OK(여유)" if p_pad < 3e6 else "[!] 패드압 높음"
        P("  %-6s %9.0f %9.0f %10.0f %10.2f  %s" % (
            rot.name, T_w, rot.R_eff * 1000, F_clamp, p_pad / 1e6, verdict))
    P("    참고: 카트/마이크로카 로터 통상 Ø180-220. Ø220 앞/Ø200 뒤는 40km/h 322kg급에 충분.")
    P("    스웹면적·유효반경 모두 요구토크를 낮은 패드압으로 소화 -> 기계적 사이징은 합격.")
    P("")

    # ---- 회생제동 오프로드 ----
    P("[회생제동 오프로드] 이 차는 EV -> 모터가 단발정지 에너지 대부분 흡수 가능")
    wheel_rpm_top = vt / (2 * math.pi * v.wheel_r()) * 60
    P(f"    단발정지 KE {KE/1000:.1f}kJ. 모터 {v.motor_torque_Nm:.0f}Nm를 회생토크로 쓰면")
    P("    저속 마지막 몇 km/h·비상정지만 마찰에 남기고 대부분 배터리로 환수 가능.")
    P("    -> 로터 열부하(dT/정지)는 위 값의 일부로 감소. 단, 회생은 상시 가정 불가")
    P("       (배터리 만충/저온/고장 시 마찰 단독). 열설계는 마찰 단독 최악으로 유지.")
    P("")

    # ---- 종합 findings ----
    P("=" * 68)
    P("종합 findings")
    P("=" * 68)
    P(f"[!] 결속 열제약 = PLA 캘리퍼 마운트 브래킷 (Tg {TG_PLA:.0f}C). 로터 자체(주철)는")
    P(f"    단발 {dTf:.0f}C/뒤 {dTr:.0f}C로 넉넉하나, 브래킷은 로터가 {TG_PLA:.0f}C만 넘겨도 연화.")
    P("    -> 마운트/캘리퍼 브래킷은 반드시 금속(Al/강). 이 부품만은 PLA 절대 불가.")
    P("[!] 로터 열용량·기계 사이징은 합격: 단발정지 온도상승 수십도, 패드압 여유.")
    P("[!] 연속 내리막 제동은 작은 로터의 대류로 못 버팀(수백도 평형) -> 회생/엔진제동 오프로드 필수.")
    P("[i] EV 회생제동이 단발 에너지 대부분을 환수하나, 열설계는 마찰 단독 최악 기준 유지.")
    return {"m": m, "KE": KE, "dTf": dTf, "dTr": dTr,
            "front": front, "rear": rear}


if __name__ == "__main__":
    report()
