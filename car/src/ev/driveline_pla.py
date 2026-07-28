"""DIY 전기차 구동계 - PLA 기어·샤프트 치수 산출 (파라미터).

북극성(2026-07-28): 모터 토크를 입력하면 그대로, PLA로 뽑을 각 기어·샤프트 치수가 나온다.
    python car/src/ev/driveline_pla.py --motor-torque 32 --motor-rpm 3600 --top-kmh 40

전제 (사용자 확정):
- 알루미늄 8080 프레임이 차 무게 지탱 -> 기어·샤프트는 구동 토크만 받음.
- 구동계 전부 PLA (치수 커도 감수).  감속비·단수는 도구가 결정.

수식 근거 (전부 유도식):
- 감속: 총비 i = 모터rpm / 바퀴rpm,  바퀴rpm = v /(2 pi r) * 60.  (구동계 조사)
- 기어 굽힘 (Lewis):  sigma = 2 T Kf /(N k Y m^2),  m^3 = 2 T Kf /(N k Y sigma).
- 샤프트 비틀림:  tau = 16 T /(pi d^3),  d = (16 T sf /(pi tau))^(1/3).
- 설계토크: 모터 피크토크에 충격계수 Ks 곱하고 감속단마다 반영.
재료 계수는 아래 상수(전부 라벨). 실측 나오면 교체.
"""
from __future__ import annotations
import argparse
import math
from dataclasses import dataclass, field

# ---------- 재료: PLA (라벨된 계수) ----------
PLA_SIGMA_BEND = 10.0   # MPa  기어 굽힘 허용 (크리프 상한, tiltrotor §3-12 계승)
PLA_TAU_SHEAR = 6.0     # MPa  샤프트 전단 허용 (~0.577*sigma, 왜곡에너지)
KF = 1.5                # 이뿌리 응력집중 (AGMA J 근사)
KS = 1.5                # 충격계수 (AGMA Class II, 전기구동 노면충격)
ETA_STAGE = 0.95        # 단당 효율
STD_MODULES = [1, 1.25, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 10, 12, 16, 20]


def lewis_Y(n: int) -> float:
    t = {10: .201, 12: .245, 14: .277, 16: .295, 18: .309, 20: .322,
         24: .337, 30: .358, 40: .389, 50: .408, 60: .421}
    ks = sorted(t)
    if n <= ks[0]:
        return t[ks[0]]
    if n >= ks[-1]:
        return t[ks[-1]]
    for a, b in zip(ks, ks[1:]):
        if a <= n <= b:
            return t[a] + (t[b] - t[a]) * (n - a) / (b - a)
    return .32


def gear_dims(T_Nm: float, teeth: int, face_over_m: float = 4.0,
              sigma: float = PLA_SIGMA_BEND):
    """Lewis 굽힘 -> (계산모듈, 표준모듈, 피치Ø mm, 이폭 mm, 실응력 MPa)."""
    T = T_Nm * 1000.0
    Y = lewis_Y(teeth)
    m = (2 * T * KF / (teeth * face_over_m * Y * sigma)) ** (1 / 3)
    ms = next((s for s in STD_MODULES if s >= m), STD_MODULES[-1])
    face = face_over_m * ms
    sigma_act = 2 * T * KF / (teeth * face * ms ** 2)
    return m, ms, ms * teeth, face, sigma_act


def shaft_dia(T_Nm: float, tau: float = PLA_TAU_SHEAR, sf: float = 1.5) -> float:
    T = T_Nm * 1000.0 * sf
    return (16 * T / (math.pi * tau)) ** (1 / 3)


@dataclass
class Design:
    motor_torque_Nm: float          # 모터 피크토크 (사용자 입력)
    motor_rpm: float = 3600.0       # 모터 정격 rpm
    top_kmh: float = 40.0
    wheel_dia_mm: float = 450.0
    # 감속 설계 (도구 결정): 스퍼 1단 + 차동 베벨 1단
    stageA_ratio: float = field(default=0.0)   # 0이면 자동
    stageB_ratio: float = field(default=0.0)


def design_driveline(d: Design):
    r = d.wheel_dia_mm / 2000.0                      # m
    v = d.top_kmh / 3.6
    wheel_rpm = v / (2 * math.pi * r) * 60
    i_total = d.motor_rpm / wheel_rpm
    # 감속 분배: 스퍼단 iA, 베벨단 iB (각 <=4 유지, 곱=총비)
    iA = d.stageA_ratio or min(4.0, math.sqrt(i_total))
    iB = d.stageB_ratio or (i_total / iA)
    Ks = KS

    T_motor = d.motor_torque_Nm * Ks                 # 설계토크(충격 포함)
    T_jack = T_motor * iA * ETA_STAGE                # 스퍼단 출력축
    T_axle_total = T_jack * iB * ETA_STAGE           # 차동 입력(바퀴 총)
    T_wheel = T_axle_total / 2.0                     # 바퀴 1개

    print("=" * 70)
    print("DIY 전기차 - PLA 구동계 치수 (모터 입력 기반)")
    print("=" * 70)
    print(f"입력  모터 피크토크 {d.motor_torque_Nm:.1f} N·m @ {d.motor_rpm:.0f} rpm · "
          f"목표 {d.top_kmh:.0f} km/h · 휠 Ø{d.wheel_dia_mm:.0f}")
    print(f"감속  바퀴 {wheel_rpm:.0f} rpm -> 총 {i_total:.2f}:1  "
          f"(스퍼 {iA:.2f} × 베벨 {iB:.2f}) · 충격계수 Ks={Ks}")
    print(f"설계토크  모터 {T_motor:.1f} · 잭샤프트 {T_jack:.1f} · "
          f"바퀴총 {T_axle_total:.1f} · 바퀴당 {T_wheel:.1f} N·m\n")

    # ---- 기어 (맞물리는 쌍은 공통 표준모듈=둘 중 큰 값) ----
    # (이름, 토크, 잇수, 짝)
    gset = [
        ("모터 피니언(스퍼入)", T_motor, 16, "감속기어"),
        ("감속 기어(스퍼出)",   T_jack,  round(16 * iA), "모터피니언"),
        ("베벨 피니언(차동入)", T_jack,  15, "링기어"),
        ("링기어(차동/케이지)", T_axle_total, round(15 * iB), "베벨피니언"),
        ("사이드기어(축出)",    T_wheel, 24, "스파이더"),
        ("스파이더기어",        T_wheel, 24, "사이드기어"),
    ]
    raw = {n: gear_dims(T, N) for (n, T, N, _) in gset}
    std = {n: raw[n][1] for (n, *_ ) in gset}
    for a, b in [("모터 피니언(스퍼入)", "감속 기어(스퍼出)"),
                 ("베벨 피니언(차동入)", "링기어(차동/케이지)"),
                 ("사이드기어(축出)", "스파이더기어")]:
        m = max(std[a], std[b]); std[a] = std[b] = m
    print(f"{'기어':<20}{'토크':>7}{'잇수':>5}{'모듈':>6}{'피치Ø':>8}{'이폭':>6}{'응력':>7}")
    for (n, T, N, _) in gset:
        mc, _, _, _, _ = raw[n]
        m = std[n]; face = 4 * m
        sig = 2 * (T * 1000) * KF / (N * face * m ** 2)
        flag = "" if sig <= PLA_SIGMA_BEND else "  [!]응력초과"
        print(f"{n:<20}{T:>6.1f}{N:>5}{m:>6.0f}{m*N:>7.0f}mm{face:>5.0f}mm{sig:>6.1f}{flag}")

    # ---- 샤프트 ----
    print(f"\n{'샤프트':<20}{'토크':>7}{'필요Ø(PLA)':>12}")
    for name, T in [("모터 출력축", T_motor), ("잭샤프트(스퍼~베벨)", T_jack),
                    ("차동 입력축", T_axle_total), ("액슬 반축 ×2", T_wheel)]:
        print(f"{name:<20}{T:>6.1f}{shaft_dia(T):>10.1f}mm")

    print("\n" + "-" * 70)
    print("정직: PLA는 차량 구동토크엔 마진 얇음 -> 모듈·샤프트가 크게 나옴.")
    print("응력초과([!]) 나오면 모터토크↓ 또는 감속비↑(바퀴쪽 토크는 그대로라 한계 있음).")
    print("마모·피로는 굽힘 외 별도 한계 -> 저속·단발 검증 우선.")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--motor-torque", type=float, default=32.0, help="모터 피크토크 N·m")
    ap.add_argument("--motor-rpm", type=float, default=3600.0)
    ap.add_argument("--top-kmh", type=float, default=40.0)
    ap.add_argument("--wheel-dia", type=float, default=450.0)
    a = ap.parse_args()
    design_driveline(Design(a.motor_torque, a.motor_rpm, a.top_kmh, a.wheel_dia))


if __name__ == "__main__":
    main()
