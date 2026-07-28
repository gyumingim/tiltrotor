"""DIY 전기차 구동계 - PLA 유성 치수 산출 (파라미터). [비판검토 반영 재작성]

북극성: 모터 토크 입력 -> PLA 각 기어·샤프트 치수.
    python car/src/ev/driveline_pla.py --motor-torque 32 --motor-rpm 3600 --top-kmh 40

아키텍처: 모터 -> [유성 감속(N유성, 헤링본, PLA)] -> [차동(베벨 4스파이더, PLA)] -> 액슬 -> 바퀴.
전제: Al8080 프레임이 차 무게 지탱. 기어·샤프트는 구동토크만. 전부 PLA.

★ 핵심 원리 (비판검토 S1~S3 반영): 맞물리는 한 메시는 '단일 공통 모듈'.
  모듈은 그 메시의 접선력 Ft로 '최약(잇수 최소) 기어'가 버티게 사이징.
  sigma = Ft/(b m Y),  b=k m,  Ft=2 T_ref/(m Z_ref)/n_share
  -> m^3 = 2 T_ref Kf /(Z_ref n_share k Y_crit sigma)
  힘은 메시 전체에 보존되므로 sun 기준 사이징이 planet·ring에 자동 정합(내접 ring은 더 강함).

계수 라벨. 실측 나오면 교체. cp949 안전(특수문자 없음).
"""
from __future__ import annotations
import argparse
import math
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from ev.gears3d import valid_planetary

# ---- 재료: PLA ----
PLA_SIGMA_BEND = 10.0
PLA_TAU_SHEAR = 6.0
KF = 1.5
KS = 1.5
HERRINGBONE = 1.15
ETA = 0.95
K_FACE = 4.0
STD_MODULES = [1, 1.25, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 10, 12, 16, 20]


def lewis_Y(n):
    t = {10: .201, 12: .245, 14: .277, 16: .295, 17: .303, 18: .309, 20: .322,
         24: .337, 30: .358, 40: .389, 50: .408, 60: .421, 80: .43, 100: .44}
    ks = sorted(t)
    n = max(ks[0], min(ks[-1], n))
    for a, b in zip(ks, ks[1:]):
        if a <= n <= b:
            return t[a] + (t[b] - t[a]) * (n - a) / (b - a)
    return .32


def mesh_module(T_ref_Nm, Z_ref, Z_crit, n_share, sigma=None):
    """한 메시의 단일 공통 모듈. T_ref=구동기어 토크, Z_ref=그 잇수,
    Z_crit=최약(잇수최소) 기어, n_share=분담 접점 수. 헤링본 강도 반영."""
    sig = sigma or (PLA_SIGMA_BEND * HERRINGBONE)
    T = T_ref_Nm * 1000.0
    Yc = lewis_Y(Z_crit)
    m = (2 * T * KF / (Z_ref * n_share * K_FACE * Yc * sig)) ** (1 / 3)
    over = m > STD_MODULES[-1]
    ms = next((s for s in STD_MODULES if s >= m), STD_MODULES[-1])
    return m, ms, over


def gear_stress(T_ref_Nm, Z_ref, Z_gear, m, n_share):
    """주어진 모듈에서 특정 기어(Z_gear)의 실 이뿌리 응력 (Y 포함, S4 수정)."""
    T = T_ref_Nm * 1000.0
    Ft = 2 * T / (m * Z_ref) / n_share
    b = K_FACE * m
    return Ft * KF / (b * m * lewis_Y(Z_gear))


def shaft_dia(T_Nm, sf=1.5):
    return (16 * T_Nm * 1000 * sf / (math.pi * PLA_TAU_SHEAR)) ** (1 / 3)


def design(motor_torque, motor_rpm=3600.0, top_kmh=40.0, wheel_dia=450.0,
           n_planet=3, n_spider=4):
    r = wheel_dia / 2000.0
    wheel_rpm = (top_kmh / 3.6) / (2 * math.pi * r) * 60
    i_target = motor_rpm / wheel_rpm
    Zs, Zp, Zr, i_act = valid_planetary(i_target, n_planet)   # S5 조립조건 만족

    T_in = motor_torque * KS
    T_out = T_in * i_act * ETA                                # S7 i_act 사용
    T_wheel = T_out / 2.0

    # 유성: 단일 모듈 (sun 기준, sun이 최약)
    _, m_pl, over_pl = mesh_module(T_in, Zs, Zs, n_planet)
    # 차동 베벨: side/spider, spider(잇수최소)가 최약
    Zside, Zspider = 24, 16
    _, m_df, over_df = mesh_module(T_out / 2, Zside, Zspider, n_spider // 2)

    print("=" * 70)
    print("DIY 전기차 - PLA 유성 구동계 치수 [검증판]")
    print("=" * 70)
    print(f"입력  모터 {motor_torque:.1f} N.m @ {motor_rpm:.0f}rpm . 목표 {top_kmh:.0f}km/h . 휠 D{wheel_dia:.0f}")
    print(f"감속  바퀴 {wheel_rpm:.0f}rpm -> 목표 {i_target:.2f} / 실비 {i_act:.2f}:1")
    print(f"      유성 sun{Zs} planet{Zp}x{n_planet} ring{Zr} (조립 (Zs+Zr)%N={ (Zs+Zr)%n_planet })")
    print(f"설계토크  입력 {T_in:.1f} -> 출력(바퀴총) {T_out:.1f} -> 바퀴당 {T_wheel:.1f} N.m\n")

    print(f"유성 공통모듈 m{m_pl:.0f} (헤링본) . 차동 공통모듈 m{m_df:.0f}")
    print(f"{'기어':<18}{'잇수':>5}{'모듈':>5}{'피치D':>8}{'응력MPa':>8}{'':>4}")
    rows = [
        ("sun(입력)", Zs, m_pl, T_in, Zs, n_planet),
        (f"planet x{n_planet}", Zp, m_pl, T_in, Zp, n_planet),
        ("ring(고정,내접)", Zr, m_pl, T_in, Zr, n_planet),
        ("side(축출력)", Zside, m_df, T_out / 2, Zside, n_spider // 2),
        (f"spider x{n_spider}", Zspider, m_df, T_out / 2, Zspider, n_spider // 2),
    ]
    lim = PLA_SIGMA_BEND * HERRINGBONE
    for name, Z, m, Tref, Zg, sh in rows:
        Zref = Zs if "sun" in name or "planet" in name or "ring" in name else Zside
        sig = gear_stress(Tref, Zref, Zg, m, sh)
        flag = "" if sig <= lim else " [!]초과"
        print(f"{name:<18}{Z:>5}{m:>5.0f}{m*Z:>7.0f}mm{sig:>7.1f}{flag}")
    if over_pl or over_df:
        print("  [!] 모듈이 표준상한(20) 초과 -> 토크 낮추거나 유성 다단 필요")
    if Zs < 17:
        print(f"  [!] sun 잇수 {Zs} < 17 -> 언더컷 위험(전위 또는 25도 압력각 권장)")

    print(f"\n{'샤프트':<18}{'토크':>7}{'PLA D':>9}")
    for name, T in [("모터/입력축", T_in), ("차동입력축(캐리어)", T_out), ("액슬반축 x2", T_wheel)]:
        print(f"{name:<18}{T:>6.1f}{shaft_dia(T):>7.1f}mm")

    print("\n" + "-" * 70)
    print("맞물림 메시는 단일모듈(조립가능). 링은 내접이라 같은모듈서 더 강함.")
    print("액슬은 바퀴토크(분담불가)라 지름 그대로. 마모·피로·PLA온도(Tg 55-60) 별도한계.")
    return dict(Zs=Zs, Zp=Zp, Zr=Zr, m_planet=m_pl, m_diff=m_df, i_act=i_act,
                T_out=T_out, T_wheel=T_wheel)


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
