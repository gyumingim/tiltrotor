"""DIY 전기차 구동계 - PLA 유성기어 치수 산출 (파라미터).

북극성(2026-07-28): 모터 토크 입력 -> PLA로 뽑을 각 기어·샤프트 치수.
    python car/src/ev/driveline_pla.py --motor-torque 32 --motor-rpm 3600 --top-kmh 40

사용자 확정 아키텍처:
  모터 -> [유성 감속(3유성, 헤링본, 전부 PLA)] -> [차동(베벨 4스파이더)] -> 액슬 -> 바퀴
전제:
- 전부 PLA. 알루미늄 8080 프레임이 차 무게 지탱 -> 기어·샤프트는 구동토크만.
- 유성 3개가 토크를 1/3 분담 -> 감속기어 모듈 (1/3)^(1/3)=0.69배 축소.
- 헤링본(이중헬리컬): 접촉비로 강도 ~+15%, 축추력 상쇄(자기정렬), 프린트 적합.
- 차동 스파이더 4개 -> 차동기어 부하 분담. 단 액슬 반축은 바퀴토크 그대로(축소 불가).

수식(유도식):
- 기어 굽힘(Lewis): m^3 = 2 T Kf /(N k Y sigma_eff),  sigma_eff = sigma * 헤링본계수.
- 유성 감속비: i = 1 + N_ring/N_sun.  기어당 유효토크 = 단토크 / 분담수.
- 샤프트 비틀림: d = (16 T sf /(pi tau))^(1/3).
계수 라벨. 실측 나오면 교체.
"""
from __future__ import annotations
import argparse
import math

# ---- 재료: PLA ----
PLA_SIGMA_BEND = 10.0    # MPa 굽힘 허용(크리프 상한)
PLA_TAU_SHEAR = 6.0      # MPa 전단 허용
KF = 1.5                 # 응력집중
KS = 1.5                 # 충격계수
HERRINGBONE = 1.15       # 헤링본 강도계수(접촉비)
ETA = 0.95
N_PLANET = 3             # 유성 개수(부하 분담)
N_SPIDER = 4             # 차동 스파이더 개수(부하 분담)
STD_MODULES = [1, 1.25, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 10, 12, 16, 20]


def lewis_Y(n):
    t = {10: .201, 12: .245, 14: .277, 16: .295, 18: .309, 20: .322,
         24: .337, 30: .358, 40: .389, 50: .408, 60: .421, 80: .43}
    ks = sorted(t)
    if n <= ks[0]:
        return t[ks[0]]
    if n >= ks[-1]:
        return t[ks[-1]]
    for a, b in zip(ks, ks[1:]):
        if a <= n <= b:
            return t[a] + (t[b] - t[a]) * (n - a) / (b - a)
    return .32


def gear_module(T_Nm, teeth, share=1, face_over_m=4.0):
    """부하분담 share개로 나눈 유효토크로 표준모듈 산출 -> (모듈, 피치Ø, 이폭, 응력)."""
    T = T_Nm / share * 1000.0
    Y = lewis_Y(teeth)
    sig = PLA_SIGMA_BEND * HERRINGBONE
    m = (2 * T * KF / (teeth * face_over_m * Y * sig)) ** (1 / 3)
    ms = next((s for s in STD_MODULES if s >= m), STD_MODULES[-1])
    face = face_over_m * ms
    sig_act = 2 * T * KF / (teeth * face * ms ** 2)
    return ms, ms * teeth, face, sig_act


def shaft_dia(T_Nm, sf=1.5):
    return (16 * T_Nm * 1000 * sf / (math.pi * PLA_TAU_SHEAR)) ** (1 / 3)


def design(motor_torque, motor_rpm=3600.0, top_kmh=40.0, wheel_dia=450.0):
    r = wheel_dia / 2000.0
    wheel_rpm = (top_kmh / 3.6) / (2 * math.pi * r) * 60
    i_total = motor_rpm / wheel_rpm

    T_in = motor_torque * KS                 # 설계토크(충격)
    T_out = T_in * i_total * ETA             # 감속 출력(=차동 입력, 바퀴 총토크)
    T_wheel = T_out / 2.0                    # 바퀴 1개(=액슬 반축)

    # 유성 잇수: i = 1 + Nr/Ns
    Ns = 15
    Nr = round(Ns * (i_total - 1))
    if (Nr - Ns) % 2:                        # 조립조건: (Nr-Ns) 짝수
        Nr += 1
    Np = (Nr - Ns) // 2
    i_act = 1 + Nr / Ns

    print("=" * 70)
    print("DIY 전기차 - PLA 유성 구동계 치수 (모터 입력)")
    print("=" * 70)
    print(f"입력  모터 {motor_torque:.1f} N.m @ {motor_rpm:.0f}rpm . 목표 {top_kmh:.0f}km/h . 휠 D{wheel_dia:.0f}")
    print(f"감속  바퀴 {wheel_rpm:.0f}rpm -> 총 {i_total:.2f}:1 (유성 {i_act:.2f})")
    print(f"      유성 잇수 sun{Ns} planet{Np}x{N_PLANET} ring{Nr} . 헤링본 . Ks={KS}")
    print(f"설계토크  입력 {T_in:.1f} -> 감속출력(바퀴총) {T_out:.1f} -> 바퀴당 {T_wheel:.1f} N.m\n")

    print(f"{'기어':<22}{'토크':>7}{'분담':>4}{'잇수':>5}{'모듈':>5}{'피치D':>7}{'이폭':>6}{'응력':>6}")
    rows = [
        ("유성 sun(입력)",  T_in, N_PLANET, Ns),
        ("유성 planet x3",  T_in, N_PLANET, Np),
        ("유성 ring(고정)",  T_in, N_PLANET, Nr),
        ("차동 사이드기어",  T_out / 2, N_SPIDER // 2, 24),
        ("차동 스파이더 x4", T_out / 2, N_SPIDER // 2, 16),
    ]
    for name, T, share, N in rows:
        m, d, face, sig = gear_module(T, N, share)
        flag = "" if sig <= PLA_SIGMA_BEND * HERRINGBONE else " [!]"
        print(f"{name:<22}{T:>6.1f}{share:>4}{N:>5}{m:>5.0f}{d:>6.0f}mm{face:>5.0f}mm{sig:>5.1f}{flag}")

    print(f"\n{'샤프트':<22}{'토크':>7}{'PLA D':>9}")
    for name, T in [("모터/유성 입력축", T_in), ("차동 입력축", T_out),
                    ("액슬 반축 x2", T_wheel)]:
        print(f"{name:<22}{T:>6.1f}{shaft_dia(T):>7.1f}mm")

    print("\n" + "-" * 70)
    print("유성 3분담+헤링본으로 감속기어는 확 작아짐. 차동은 4스파이더로 분담.")
    print("남는 한계: 액슬 반축은 바퀴토크(분담 불가) -> 지름 그대로. 마모·피로 별도.")
    print("더 줄이려면: 모터토크 낮추기(전류제한) 또는 바퀴반경/성능 낮추기.")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--motor-torque", type=float, default=32.0)
    ap.add_argument("--motor-rpm", type=float, default=3600.0)
    ap.add_argument("--top-kmh", type=float, default=40.0)
    ap.add_argument("--wheel-dia", type=float, default=450.0)
    a = ap.parse_args()
    design(a.motor_torque, a.motor_rpm, a.top_kmh, a.wheel_dia)


if __name__ == "__main__":
    main()
