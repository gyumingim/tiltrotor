"""DIY 전기 마이크로카 통합 설계도구 — 입력 -> 전 서브시스템 공식 산출.

북극성: 입력(모터·목표) 넣으면 도로부하->파워트레인->구동계->브레이크->조향->배터리
->중량까지 공식으로 한 번에. 납품 수준. 재료: Al8080 프레임 제외 전부 PLA/TPU.

모든 계수 라벨(EV_SUBSYSTEMS.md 근거). 실측 나오면 교체. cp949 안전(특수문자 없음).
"""
from __future__ import annotations
import math
import sys
from pathlib import Path
from dataclasses import dataclass, field
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

G = 9.81
RHO = 1.225


@dataclass
class Vehicle:
    # ---- 사용자 입력 ----
    length_m: float = 3.0
    width_m: float = 1.5
    wheel_dia_mm: float = 450.0
    top_kmh: float = 40.0
    motor_torque_Nm: float = 32.0     # 모터 피크토크(입력)
    motor_rpm: float = 3600.0
    n_seat: int = 2
    range_km: float = 40.0
    grade_pct: float = 15.0           # 등판 목표
    accel_0_to_top_s: float = 10.0
    # ---- 계수 (라벨) ----
    Crr: float = 0.012                # 구름저항(경질타이어 아스팔트)
    CdA: float = 0.70                 # 항력면적(박스형 DIY)
    eta_drive: float = 0.88
    mu_road: float = 0.75
    rear_frac: float = 0.55           # 후륜 하중분율(RWD)
    driver_kg: float = 70.0
    consumption_Wh_km: float = 70.0   # 트위지 63 실측+마진
    dod: float = 0.80

    def wheel_r(self):
        return self.wheel_dia_mm / 2000.0


# ---------------- 중량 (바텀업) ----------------
def mass_budget(v: Vehicle, battery_kg: float) -> dict:
    # 프레임: 실제 생성 프레임(frame3d)에서 길이x(kg/m) 산출 -> 3D와 단일 진실원천
    from ev.frame3d import frame_length_mass
    _, frame = frame_length_mass(v.length_m, v.width_m)
    wheels = 4 * 3.0                               # 프린트 벌집휠 ~3kg
    motor = 15.0
    driveline = 8.0                                # PLA 유성+차동(가벼움)
    susp_steer_brake = 40.0
    seats_body_wiring = 20.0 + 12.0 * v.n_seat + 15.0
    curb = frame + wheels + motor + driveline + battery_kg + susp_steer_brake + seats_body_wiring
    return {"frame": frame, "wheels": wheels, "motor": motor, "driveline": driveline,
            "battery": battery_kg, "susp_steer_brake": susp_steer_brake,
            "seats_body_wiring": seats_body_wiring, "curb": curb,
            "total_with_driver": curb + v.driver_kg}


# ---------------- 도로부하 / 파워트레인 ----------------
def roadload(v: Vehicle, m_total: float) -> dict:
    r = v.wheel_r()
    vmax = v.top_kmh / 3.6
    theta = math.atan(v.grade_pct / 100.0)
    a = vmax / v.accel_0_to_top_s
    F_rr = v.Crr * m_total * G
    F_aero = 0.5 * RHO * v.CdA * vmax ** 2
    F_grade = m_total * G * math.sin(theta)
    F_accel = m_total * a * 1.05
    F_cruise = F_rr + F_aero
    F_grade_tot = F_rr * math.cos(theta) + F_aero + F_grade
    F_launch = F_rr + F_accel
    P_cruise = F_cruise * vmax / v.eta_drive
    P_grade = F_grade_tot * vmax / v.eta_drive
    T_wheel_cruise = F_cruise * r
    T_wheel_grade = F_grade_tot * r          # 바퀴 총토크(수요)
    T_wheel_launch = F_launch * r
    T_demand = max(T_wheel_grade, T_wheel_launch)
    wheel_rpm = vmax / (2 * math.pi * r) * 60
    i_total = v.motor_rpm / wheel_rpm
    # 트랙션 한계
    T_traction = v.mu_road * (m_total * G * v.rear_frac) * r
    return {"F_cruise": F_cruise, "F_grade": F_grade_tot, "P_cruise_kW": P_cruise / 1000,
            "P_grade_kW": P_grade / 1000, "T_demand_axle": T_demand,
            "T_traction_axle": T_traction, "wheel_rpm": wheel_rpm, "i_total": i_total,
            "vmax_ms": vmax}


# ---------------- 브레이크 ----------------
def brakes(v: Vehicle, m_total: float, decel_g: float = 0.7) -> dict:
    r = v.wheel_r()
    L_wb = v.length_m - 0.9                       # 휠베이스 추정
    h_cg = 0.50
    a = decel_g * G
    F_brake = m_total * a
    dW = (h_cg / L_wb) * F_brake
    W = m_total * G
    Wf = W * 0.5 + dW
    Wr = W * 0.5 - dW
    Tf = (F_brake * Wf / W) / 2 * r               # 앞바퀴 1개 토크
    Tr = (F_brake * Wr / W) / 2 * r
    sf = 1.25
    return {"decel_g": decel_g, "stop_dist_m": (v.top_kmh / 3.6) ** 2 / (2 * a),
            "T_front_wheel": Tf * sf, "T_rear_wheel": Tr * sf, "L_wb": L_wb}


# ---------------- 조향 (애커먼) ----------------
def steering(v: Vehicle) -> dict:
    L = v.length_m - 0.9
    w = v.width_m - 0.25
    d_avg = math.radians(35.0)
    R_bicycle = L / math.tan(d_avg)
    di = math.atan(L / (R_bicycle - w / 2))
    do = math.atan(L / (R_bicycle + w / 2))
    return {"wheelbase_m": L, "track_m": w, "inner_deg": math.degrees(di),
            "outer_deg": math.degrees(do), "turn_radius_m": L / math.sin(do)}


# ---------------- 배터리 ----------------
def battery(v: Vehicle) -> dict:
    trip = v.range_km * v.consumption_Wh_km / 1000.0
    pack_kWh = trip / v.dod
    v_sys = 72.0
    Ah = pack_kWh * 1000 / v_sys
    mass_nmc = pack_kWh * 1000 / (230 * 0.70)     # NMC 팩 161Wh/kg
    mass_lfp = pack_kWh * 1000 / (165 * 0.70)     # 현대 LFP 팩 115Wh/kg
    return {"pack_kWh": pack_kWh, "V_sys": v_sys, "Ah": Ah,
            "mass_NMC_kg": mass_nmc, "mass_LFP_kg": mass_lfp}


# ---------------- 성능 시뮬 (점질량 종방향) ----------------
def performance(v: Vehicle, m_total: float, i_ratio: float, pack_kWh: float) -> dict:
    r = v.wheel_r()
    peak_factor = 2.5                              # 모터 피크=연속의 2.5배(짧은시간)
    F_res = lambda spd: v.Crr * m_total * G + 0.5 * RHO * v.CdA * spd ** 2
    F_trac = v.mu_road * m_total * G * v.rear_frac
    # 바퀴 구동력(모터 피크토크*비/r, 트랙션·모터 한계)
    F_wheel = min(v.motor_torque_Nm * peak_factor * i_ratio * v.eta_drive / r, F_trac)
    # 최고속: 모터 rpm 한계 + 저항 균형 중 작은 값
    v_motor = (v.motor_rpm / i_ratio) * (2 * math.pi * r) / 60
    v_res = math.sqrt(max((F_wheel - v.Crr * m_total * G) / (0.5 * RHO * v.CdA), 0))
    v_top = min(v_motor, v_res)
    # 0->목표속 시간 (오일러 적분)
    dt, spd, t = 0.05, 0.0, 0.0
    vt = v.top_kmh / 3.6
    while spd < vt and t < 60:
        a = (F_wheel - F_res(spd)) / m_total / 1.05
        if a <= 0:
            t = float("inf"); break
        spd += a * dt; t += dt
    # 등판능력: 저속서 F_wheel = Crr*mg*cos + mg*sin
    grade_max = 0.0
    for g_pct in range(0, 60):
        th = math.atan(g_pct / 100)
        if F_wheel >= v.Crr * m_total * G * math.cos(th) + m_total * G * math.sin(th):
            grade_max = g_pct
    # 항속: 순항파워 기반
    P_cruise = (v.Crr * m_total * G + 0.5 * RHO * v.CdA * vt ** 2) * vt / v.eta_drive
    wh_ideal = P_cruise / v.top_kmh * 1000 / 1000        # 이론 평지순항 소비(하한)
    usable = pack_kWh * v.dod * 1000
    rng = usable / v.consumption_Wh_km                    # 설계 소비율로 통일(배터리와 정합)
    return {"v_top_kmh": v_top * 3.6, "accel_0_top_s": t, "grade_max_pct": grade_max,
            "cruise_ideal_Wh_km": wh_ideal, "range_km": rng, "F_wheel_N": F_wheel}


# ---------------- 통합 리포트 ----------------
def design_report(v: Vehicle):
    bat = battery(v)
    mb = mass_budget(v, bat["mass_LFP_kg"])       # LFP(안전) 기준
    m = mb["total_with_driver"]
    rl = roadload(v, m)
    br = brakes(v, m)
    st = steering(v)

    P = print
    P("=" * 66)
    P("DIY 전기 마이크로카 통합 설계 (공식 산출)")
    P("=" * 66)
    P(f"제원 L{v.length_m}xW{v.width_m}m . 휠 D{v.wheel_dia_mm:.0f} . {v.n_seat}인 . 목표 {v.top_kmh:.0f}km/h")
    P(f"입력 모터 {v.motor_torque_Nm:.0f}Nm@{v.motor_rpm:.0f}rpm . 항속 {v.range_km:.0f}km . 등판 {v.grade_pct:.0f}%\n")

    P(f"[중량 바텀업]  공차 {mb['curb']:.0f}kg + 운전자 {v.driver_kg:.0f} = 총 {m:.0f}kg")
    P(f"   프레임{mb['frame']:.0f} 배터리{mb['battery']:.0f} 휠{mb['wheels']:.0f} "
      f"모터{mb['motor']:.0f} 구동{mb['driveline']:.0f} 서스/조향/제동{mb['susp_steer_brake']:.0f} "
      f"시트/바디/배선{mb['seats_body_wiring']:.0f}\n")

    P(f"[파워트레인]  순항 {rl['P_cruise_kW']:.2f}kW . {v.grade_pct:.0f}%등판 {rl['P_grade_kW']:.2f}kW")
    P(f"   바퀴수요토크 {rl['T_demand_axle']:.0f}Nm . 트랙션한계 {rl['T_traction_axle']:.0f}Nm "
      f". 총감속 {rl['i_total']:.2f}:1 (바퀴 {rl['wheel_rpm']:.0f}rpm)\n")

    P(f"[브레이크]  {br['decel_g']:.1f}g . 정지 {br['stop_dist_m']:.1f}m . "
      f"앞바퀴 {br['T_front_wheel']:.0f}Nm 뒤 {br['T_rear_wheel']:.0f}Nm . 4륜디스크")
    pf = performance(v, m, rl["i_total"], bat["pack_kWh"])
    P(f"[성능]  최고속 {pf['v_top_kmh']:.0f}km/h . 0-{v.top_kmh:.0f} {pf['accel_0_top_s']:.1f}s . "
      f"등판 {pf['grade_max_pct']:.0f}% . 항속 {pf['range_km']:.0f}km "
      f"(설계 {v.consumption_Wh_km:.0f}Wh/km, 이론순항 {pf['cruise_ideal_Wh_km']:.0f})")
    P(f"[조향]  휠베이스 {st['wheelbase_m']:.2f}m 트랙 {st['track_m']:.2f}m . "
      f"애커먼 안{st['inner_deg']:.0f}/밖{st['outer_deg']:.0f}deg . 회전반경 {st['turn_radius_m']:.1f}m")
    P(f"[배터리]  {bat['pack_kWh']:.1f}kWh 72V {bat['Ah']:.0f}Ah . "
      f"LFP {bat['mass_LFP_kg']:.0f}kg / NMC {bat['mass_NMC_kg']:.0f}kg\n")

    P("[재료]  Al8080 프레임 제외 전부 PLA/TPU. 구동계=유성(부하분담)+헤링본.")
    P("[정직]  프린트 벌집휠은 저속 검증용. 구동토크는 전류제한으로 수요근처 제한 권장.")
    return {"vehicle": v, "mass": mb, "roadload": rl, "brakes": br,
            "steering": st, "battery": bat, "performance": pf}


if __name__ == "__main__":
    design_report(Vehicle())
