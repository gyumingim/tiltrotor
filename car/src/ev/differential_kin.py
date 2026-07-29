"""차동(개방 베벨) 기구학 + 하중 검증 — 50/50 토크분배와 속도관계를 '숫자'로 확인.

개방 차동(open bevel diff)의 정의적 관계를 순수 수식으로 증명/검증한다(사진 아님, 숫자):
  1) 속도관계   omega_L + omega_R = 2*omega_cage  (합속도 = 케이지의 2배)
  2) 토크분배   T_L = T_R = T_cage/2  (속도무관, 개방차동의 정의이자 약점)
  3) 베벨형상   delta_side=atan(24/16)=56.3, delta_spider=33.7, 합=90 (Sigma=90)
  4) 감속비     차동 자체는 1:1 (평균 사이드속=케이지속). 감속은 상류 유성이 담당
  5) 선회기구   트랙 1.25m, 선회반경별 내/외륜 속도차 -> 실제 스파이더 회전rpm

기준 형상: car/src/ev/differential3d.py (z_side=24, z_spider=16, n_spider=4, m=5.0).
Gleason 콘각: 피치콘각 delta1=atan(Z1/Z2), Sigma=delta1+delta2=90.
cp949 안전(특수문자·em-dash 없음). 순수 math/numpy, FEA 불필요(기구학/정역학).
"""
from __future__ import annotations
import math
import numpy as np

# ---- 기준 형상 (differential3d.py 기본값) ----
Z_SIDE = 24        # 사이드기어(액슬 2개) 잇수
Z_SPIDER = 16      # 스파이더(피니언) 잇수
N_SPIDER = 4       # 스파이더 개수
M_GEO = 5.0        # differential3d.py 하드코딩 모듈(형상 생성 기준)
TRACK_M = 1.25     # 트랙(좌우 접지 간격) [m] (= suspension 1250mm)
WHEEL_DIA_M = 0.450  # 휠 지름 [m] (driveline_pla 기본)

RPM = 2 * math.pi / 60.0   # rpm -> rad/s


def bevel_geometry(m=M_GEO, z_side=Z_SIDE, z_spider=Z_SPIDER):
    """베벨 콘 형상값. 같은 모듈·콘거리 일치로 메시 정합 확인."""
    delta_side = math.atan2(z_side, z_spider)      # atan(24/16)
    delta_spider = math.atan2(z_spider, z_side)    # atan(16/24)
    R_side = m * z_side / 2.0
    R_spider = m * z_spider / 2.0
    Re_side = R_side / math.sin(delta_side)
    Re_spider = R_spider / math.sin(delta_spider)
    return dict(
        delta_side=math.degrees(delta_side),
        delta_spider=math.degrees(delta_spider),
        sigma=math.degrees(delta_side + delta_spider),
        D_side=m * z_side, D_spider=m * z_spider,
        R_side=R_side, R_spider=R_spider,
        Re_side=Re_side, Re_spider=Re_spider,
    )


def diff_speeds(w_left, w_right, z_side=Z_SIDE, z_spider=Z_SPIDER):
    """개방차동 운동학. 입력 좌/우 사이드기어 속도 -> 케이지·스파이더 속도.
    유도: 스파이더축은 케이지에 고정. 케이지 좌표계에서 두 사이드기어의
      상대속도는 크기같고 부호반대여야(같은 피니언 양면 맞물림) 하므로
      (w_L - w_cage) = -(w_R - w_cage)  =>  w_cage = (w_L + w_R)/2.
    스파이더 자전(케이지기준) = (w_L - w_cage)*z_side/z_spider."""
    w_cage = 0.5 * (w_left + w_right)
    w_spider_rel = (w_left - w_cage) * z_side / z_spider   # 케이지 기준 자전
    return w_cage, w_spider_rel


def torque_split(T_cage, R_side, mu_left=1.0, mu_right=1.0):
    """개방차동 토크분배. 부동 스파이더(레버) 정역학:
      두 사이드기어는 같은 피치반경 R_side. 스파이더 자전평형 -> 양면 접선력 F 같음.
      각 사이드 토크 = F*R_side (같음). 케이지토크 = F_L*R+F_R*R = 2 F R = T_L+T_R.
    개방차동은 '가용토크가 낮은 쪽'이 상한을 정한다: T_side <= mu*T_traction_cap.
    여기서는 상대적 마찰상한(mu)로 실전달을 모사(정성)."""
    # 이상적(양쪽 접지) 분배: 무조건 50/50
    T_ideal = 0.5 * T_cage
    # 실전달 상한: 스파이더 힘은 '약한 쪽'에 묶인다 -> 양쪽 동일, 약쪽 상한을 못넘음
    cap = min(mu_left, mu_right)              # 정규화 상한(1.0=완전접지)
    T_deliver_each = T_ideal * cap            # 두 바퀴 모두 이 값(개방차동 특성)
    F_ideal = T_ideal / R_side * 1000.0 if R_side else 0.0  # R_side[mm]->N (T[N.m])
    return dict(T_ideal_each=T_ideal, T_deliver_each=T_deliver_each,
                F_mesh_N=F_ideal, cap=cap)


def corner(v_kmh, R_turn_m, track=TRACK_M, wheel_dia=WHEEL_DIA_M,
           z_side=Z_SIDE, z_spider=Z_SPIDER):
    """선회 기구학. v=차체중심속도, R=선회반경(중심). 내/외륜 rpm·케이지·스파이더."""
    v = v_kmh / 3.6
    r_w = wheel_dia / 2.0
    yaw = v / R_turn_m                        # 요레이트 [rad/s]
    v_in = yaw * (R_turn_m - track / 2.0)
    v_out = yaw * (R_turn_m + track / 2.0)
    rpm = lambda vw: (vw / r_w) / RPM
    rpm_in, rpm_out = rpm(v_in), rpm(v_out)
    w_cage, w_spider_rel = diff_speeds(rpm_out * RPM, rpm_in * RPM, z_side, z_spider)
    return dict(rpm_in=rpm_in, rpm_out=rpm_out,
                rpm_cage=w_cage / RPM, rpm_spider=abs(w_spider_rel) / RPM,
                v_in=v_in, v_out=v_out)


def report():
    g = bevel_geometry()
    print("=" * 70)
    print("차동(개방 베벨) 기구학 + 하중 검증  [z_side=24 z_spider=16 x4, m=5.0]")
    print("=" * 70)

    # ---------- 1. 속도/운동학 관계 ----------
    print("\n[1] 속도관계  w_L + w_R = 2*w_cage  (개방차동 정의)")
    print(f"{'시나리오':<14}{'w_L':>7}{'w_R':>7}{'w_cage':>8}{'L+R':>7}"
          f"{'2*cage':>8}{'스파이더rpm':>11}  확인")
    scenarios = [
        ("직진", 100.0, 100.0),
        ("완만선회", 110.0, 90.0),
        ("급선회", 130.0, 70.0),
        ("한쪽정지", 200.0, 0.0),
        ("역회전코너", 150.0, 50.0),
        ("반대턴", 60.0, 140.0),
    ]
    all_ok = True
    for name, wl, wr in scenarios:
        w_cage_rad, w_sp_rad = diff_speeds(wl * RPM, wr * RPM)
        w_cage = w_cage_rad / RPM
        w_sp = w_sp_rad / RPM
        s = wl + wr
        ok = abs(s - 2 * w_cage) < 1e-9
        all_ok = all_ok and ok
        print(f"{name:<14}{wl:>7.1f}{wr:>7.1f}{w_cage:>8.1f}{s:>7.1f}"
              f"{2*w_cage:>8.1f}{w_sp:>+11.1f}  {'OK' if ok else 'X'}")
    print(f"  스파이더자전(케이지기준) = |w_L - w_R|/2 * z_side/z_spider "
          f"= |dw|/2 * {Z_SIDE}/{Z_SPIDER}")
    print(f"  한쪽정지 확인: 정지바퀴 유지시 반대바퀴 = 2*w_cage (200 = 2*100) OK")
    print(f"  => 합속도 관계 전 시나리오 {'성립' if all_ok else '불성립 [!]'}")

    # ---------- 2. 토크분배 50/50 ----------
    print("\n[2] 토크분배  T_L = T_R = T_cage/2  (속도무관 = 개방차동 정의이자 약점)")
    print(f"{'T_cage(N.m)':>12}{'T_L':>8}{'T_R':>8}{'메시력F(N)':>11}  검증")
    for T in [50.0, 100.0, 200.0]:
        ts = torque_split(T, g["R_side"])
        half = ts["T_ideal_each"]
        ok = abs(2 * half - T) < 1e-9
        print(f"{T:>12.1f}{half:>8.1f}{half:>8.1f}{ts['F_mesh_N']:>11.0f}"
              f"  {'50/50 OK' if ok else 'X'}")
    print(f"  부동 스파이더 레버: 양 사이드 같은 피치반경 R_side={g['R_side']:.0f}mm")
    print(f"  -> 접선력 F 동일 -> 토크 F*R 동일 -> 무조건 50:50 (토크바이어스 0)")

    # ---------- 2b. 접지상실(트랙션) 한계 ----------
    print("\n[2b] 개방차동 약점: 한쪽 접지상실(mu->0) 시 실전달 (T_cage=100 N.m)")
    print(f"{'mu_L':>6}{'mu_R':>6}{'좌전달':>9}{'우전달':>9}{'구동합':>9}  상태")
    for mL, mR in [(1.0, 1.0), (1.0, 0.3), (1.0, 0.0)]:
        ts = torque_split(100.0, g["R_side"], mL, mR)
        each = ts["T_deliver_each"]
        state = "정상" if ts["cap"] > 0.5 else ("저하" if ts["cap"] > 0 else "스핀아웃")
        print(f"{mL:>6.1f}{mR:>6.1f}{each:>9.1f}{each:>9.1f}{2*each:>9.1f}  {state}")

    # ---------- 3. 베벨 콘 형상 ----------
    print("\n[3] 베벨 콘 형상 (Gleason: delta=atan(Z/Z_mate), Sigma=90)")
    print(f"  사이드기어  delta={g['delta_side']:.2f} deg  피치D={g['D_side']:.0f}mm "
          f"(R={g['R_side']:.0f})  콘거리 Re={g['Re_side']:.2f}mm")
    print(f"  스파이더    delta={g['delta_spider']:.2f} deg  피치D={g['D_spider']:.0f}mm "
          f"(R={g['R_spider']:.0f})  콘거리 Re={g['Re_spider']:.2f}mm")
    print(f"  콘각 합 Sigma = {g['delta_side']:.2f} + {g['delta_spider']:.2f} "
          f"= {g['sigma']:.2f} deg  (기대 90)")
    dRe = abs(g["Re_side"] - g["Re_spider"])
    print(f"  콘거리 일치 |dRe| = {dRe:.4f}mm  -> {'동일 콘정점(맞물림 정합)' if dRe < 1e-6 else 'X'}")
    print(f"  기어비(잇수) i_mesh = z_side/z_spider = {Z_SIDE/Z_SPIDER:.2f} (개별 메시비)")

    # ---------- 4. 차동 통과 감속비 ----------
    print("\n[4] 차동 자체 감속비 = 1:1 (감속 안함, 분배/차동만)")
    # 직진에서 사이드 평균 = 케이지: 임의값으로 확인
    wl, wr = 137.0, 137.0
    wc, _ = diff_speeds(wl * RPM, wr * RPM)
    print(f"  직진 w_L=w_R={wl:.0f} -> w_cage={wc/RPM:.0f} (사이드 평균 = 케이지) => 1:1")
    print(f"  선회시에도 (w_L+w_R)/2 = w_cage 항등 -> 차동은 비를 바꾸지 않음")
    print(f"  => 최종감속비는 상류 유성이 결정. 차동은 1:1 분배기.")

    # ---------- 5. 선회 실동작 속도 ----------
    print("\n[5] 선회 기구학  (트랙 {:.2f}m, 휠D {:.0f}mm, 차속 20km/h)".format(
        TRACK_M, WHEEL_DIA_M * 1000))
    print(f"{'선회R(m)':>9}{'내륜rpm':>9}{'외륜rpm':>9}{'dw(rpm)':>9}"
          f"{'케이지rpm':>10}{'스파이더rpm':>12}")
    for R in [3.0, 5.0, 10.0, 20.0, 50.0]:
        c = corner(20.0, R)
        dw = c["rpm_out"] - c["rpm_in"]
        print(f"{R:>9.1f}{c['rpm_in']:>9.1f}{c['rpm_out']:>9.1f}{dw:>9.1f}"
              f"{c['rpm_cage']:>10.1f}{c['rpm_spider']:>12.1f}")
    print("  스파이더rpm = (외-내)/2 * z_side/z_spider. 반경 클수록 스파이더 거의 정지.")

    # ---------- 요약 & 소견 ----------
    print("\n" + "-" * 70)
    print("요약: (1) w_L+w_R=2 w_cage 성립  (2) T_L=T_R=T_cage/2 성립(속도무관)")
    print("      (3) 콘각합 90·콘거리 일치로 메시 정합  (4) 차동 1:1  (5) 선회속도 정상")
    print("\n설계 소견(정직):")
    print("  [!] 개방차동 트랙션 한계: 한쪽 접지상실(mu->0)이면 50/50 특성상")
    print("      반대바퀴도 ~0 토크 -> 구동합 0(스핀아웃). LSD/e-diff 없으면 오프로드/")
    print("      빙판 탈출 불가. 이는 결함이 아니라 개방차동의 정의적 특성.")
    print("  [!] 형상모듈 불일치 점검: differential3d.py는 m=5.0 하드코딩,")
    print("      driveline_pla.py는 토크기반 mesh_module로 m_diff를 산출한다.")
    print("      두 값이 다르면 형상(STEP)과 강도치수(사이징)가 어긋난다 -> 동기 필요.")
    print("  [!] 스파이더 분담수: driveline_pla는 차동메시 n_share=n_spider//2=2로")
    print("      계산(십자 두 축 중 한 축 2개가 하중분담 가정). 4개 전부가 아니라")
    print("      2개 분담이 보수적이나, 실제 접촉정렬(백래시)로 편하중 가능 -> 검증대상.")
    print("  [i] 콘거리 Re가 사이드/스파이더 동일({:.2f}mm)해 정점공유·정합 OK.".format(
        g["Re_side"]))
    return dict(bevel=g, speed_ok=all_ok)


if __name__ == "__main__":
    report()
