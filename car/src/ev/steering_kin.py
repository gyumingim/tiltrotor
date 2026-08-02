# -*- coding: utf-8 -*-
"""조향 기구학 검증 — 애커만(탑뷰 X-Y) + 범프스티어(프론트뷰 연동). 사진 아님, 숫자.

하드포인트는 여기서 선언하지 않는다. suspension3d.STEER_GEOM / steer_hardpoints()가
유일한 선언이고(3D 부재·랙·이 솔버가 같은 좌표를 쓴다) 이 모듈은 그것을 '푼다'.
  킹핀축     = bj_points()의 하/상 볼조인트 (너클 조향축)
  조향암 뿌리 = 조향축 위, 조향암 평면 높이의 점
  조향암 볼   = 너클측 타이로드 볼
  랙 로드엔드 = 타이로드 인보드 볼 (= subsystems3d 랙바 끝단 구)
랙은 강체로 Y 병진 -> 각 너클 볼은 (조향축 원: 반지름=조향암) & (랙점 원: 반지름=
타이로드) 두 원 교점 -> 너클 조향각.

[1] 폐합: 서스펜션 타이로드 인보드 == 랙 로드엔드 (거리)
[2] 애커만: cot(do)-cot(di)=t/L 대비 실측 %
[3] 범프스티어: suspension_kin(±50mm 4절링크 해)에서 너클 강체자세를 얻어, 타이로드
    길이를 중립값으로 복원하는 조향축 회전량 = 토각 변화. 조향암 높이의 실제 게이트.
차량: 휠베이스 L=2.10m, 트랙 t=1.25m (vehicle.steering()과 동일).
"""
from __future__ import annotations
import math
import os
import sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from ev.suspension3d import STEER_GEOM, steer_hardpoints, bj_points   # 단일 진실원천
from ev import suspension_kin as SK                                   # 읽기전용(4절링크 해)

# ---- 차량 상수 (vehicle.py steering(): L=length-0.9, t=width-0.25) ----
L_M = 2.10          # 휠베이스 [m]
T_M = 1.25          # 트랙(공칭) [m]
R_STATED_M = 4.2    # vehicle.py 명시 회전반경 [m] (설계 목표)

X_AXLE, TRACK_MM, AXLE_Z = 1050.0, 1250.0, 225.0
LOCK = 40.0         # 실사용 최대 조향각 상한(리포트 범위)


def geom(s=1):
    """탑뷰 고정점과 링크 길이 — steer_hardpoints()를 X-Y로 투영."""
    h = steer_hardpoints(s, X_AXLE, TRACK_MM, AXLE_Z)
    KP = h["kp"][:2].copy()                       # 조향축(조향암 평면 높이)
    ball0 = h["ball"][:2].copy()                  # 조향암 볼(중립)
    rack0 = h["rod_end"][:2].copy()               # 타이로드 인보드(중립)
    La = float(np.linalg.norm(ball0 - KP))        # 조향암 길이(탑뷰)
    Lt = h["tie_len_top"]                         # 타이로드 길이(탑뷰 투영)
    theta0 = math.atan2(ball0[1] - KP[1], ball0[0] - KP[0])
    return dict(KP=KP, ball0=ball0, rack0=rack0, La=La, Lt=Lt, theta0=theta0, s=s, hp=h)


def _circle_intersect(c0, r0, c1, r1):
    d = np.linalg.norm(c1 - c0)
    if d > r0 + r1 or d < abs(r0 - r1) or d < 1e-9:
        return None
    a = (r0 ** 2 - r1 ** 2 + d ** 2) / (2 * d)
    h2 = r0 ** 2 - a ** 2
    if h2 < 0:
        return None
    h = math.sqrt(h2)
    p2 = c0 + a * (c1 - c0) / d
    ex, ey = (c1 - c0) / d
    return (np.array([p2[0] - h * ey, p2[1] + h * ex]),
            np.array([p2[0] + h * ey, p2[1] - h * ex]))


def solve_wheel(g, rack_disp, ball_prev=None):
    """랙이 Y로 rack_disp만큼 병진했을 때 이 바퀴의 조향각[deg](CCW+).
    반환: (steer_deg, ball_xy) 또는 None."""
    KP, La, Lt, theta0 = g["KP"], g["La"], g["Lt"], g["theta0"]
    rack = g["rack0"] + np.array([0.0, rack_disp])   # 랙은 강체로 Y병진
    sol = _circle_intersect(KP, La, rack, Lt)
    if sol is None:
        return None
    # 연속성: 이전 볼에 가까운 해, 없으면 중립볼(후방=작은 X)에 가까운 해
    ref = ball_prev if ball_prev is not None else g["ball0"]
    ball = min(sol, key=lambda p: np.linalg.norm(p - ref))
    theta = math.atan2(ball[1] - KP[1], ball[0] - KP[0])
    dth = theta - theta0
    # -pi..pi 정규화
    dth = (dth + math.pi) % (2 * math.pi) - math.pi
    return math.degrees(dth), ball


def ideal_outer_deg(inner_deg):
    """이상 애커만: cot(do)-cot(di)=t/L 로 di에 대한 do."""
    di = math.radians(inner_deg)
    if di < 1e-6:
        return 0.0
    cot_o = 1.0 / math.tan(di) + T_M / L_M
    return math.degrees(math.atan(1.0 / cot_o))


def sweep(max_disp=None):
    """랙 병진을 쓸어, 좌/우 바퀴 조향각 쌍을 수집.
    좌회전으로 정규화: 안쪽=각 큰 바퀴, 바깥=각 작은 바퀴."""
    if max_disp is None:
        max_disp = int(STEER_GEOM["rack_travel"] * 2)   # 스토퍼 밖(물리한계)까지 탐색
    gR, gL = geom(+1), geom(-1)
    rows = []                      # (rack_disp, inner_deg, outer_deg)
    # 랙 병진 방향 자동판별: 한쪽 부호로 조향각이 커지는 방향을 씀
    for sign in (+1.0, -1.0):
        ballR = ballL = None
        tmp = []
        for step in range(0, max_disp + 1):    # 1mm 스텝
            disp = sign * step
            rR = solve_wheel(gR, disp, ballR)
            rL = solve_wheel(gL, disp, ballL)
            if rR is None or rL is None:
                break
            aR, ballR = rR
            aL, ballL = rL
            if step == 0:
                continue
            if aR == 0 and aL == 0:
                continue
            tmp.append((disp, max(abs(aR), abs(aL)), min(abs(aR), abs(aL))))
        # 유효 방향: 안쪽각이 단조증가하며 15deg 이상 도달
        if tmp and tmp[-1][1] >= tmp[0][1]:
            rows = tmp
            if tmp[-1][1] > 15:
                break
    return rows


# ===================== 범프스티어 (조향암 높이의 실제 게이트) =====================
def _rot_x(th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _rot_axis(v, k, th):
    """로드리게스: 축 k(단위) 중심 th 회전."""
    c, s = math.cos(th), math.sin(th)
    return v * c + np.cross(k, v) * s + k * np.dot(k, v) * (1 - c)


def bump_steer(side=1, bumps=(-50, -25, 25, 50)):
    """휠 상하 트래블에서의 토각 변화(범프스티어).

    방법: suspension_kin.solve()로 하/상 볼조인트의 (Y,Z)를 얻는다(피벗축이 전후 X라
    너클 운동은 Y-Z 평면). 너클은 강체이므로 자세 = 하부볼 병진 + X축 회전(캠버변화).
    조향암 볼을 그 강체변환으로 옮기고, 타이로드 길이를 중립값으로 되돌리는 '조향축
    중심 회전량'을 이분법으로 구한다. 그 회전의 수직성분이 토각 변화.
    (랙은 고정 = 운전자가 핸들을 잡고 있는 상태 = 범프스티어 정의)"""
    h = steer_hardpoints(side, X_AXLE, TRACK_MM, AXLE_Z)
    hp = SK.hardpoints(side, X_AXLE, TRACK_MM, AXLE_Z)
    b0 = SK.solve(hp, 0.0)
    if b0 is None:
        return None, float("nan")
    # suspension_kin은 부호정규화(바깥=+Y) -> side를 곱해 차량좌표로 복원
    def p3(yz):
        return np.array([X_AXLE, yz[0] * side, yz[1]])
    lo0, up0 = p3(b0["lo"]), p3(b0["up"])
    # 두 선언(bj_points vs suspension_kin.hardpoints)의 일치 감시
    dchk = max(float(np.linalg.norm(lo0 - h["lo_bj"])),
               float(np.linalg.norm(up0 - h["up_bj"])))
    rows = []
    for bm in bumps:
        s = SK.solve(hp, float(bm))
        if s is None:
            rows.append((bm, None, None))
            continue
        lo, up = p3(s["lo"]), p3(s["up"])
        # camber = atan2(y,z) 이고 X축 +th 회전은 그 각을 -th 시키므로 부호 반전
        R = _rot_x(-math.radians(s["camber"] - b0["camber"]) * side)
        err = float(np.linalg.norm(lo + R @ (up0 - lo0) - up))
        if err > 1e-6:                      # 강체 자기검사(원-원 해의 일관성)
            rows.append((bm, float("nan"), float("nan")))
            continue
        ball = lo + R @ (h["ball"] - lo0)   # 조향 전 조향암 볼
        k = (up - lo) / np.linalg.norm(up - lo)          # 범프 자세의 조향축
        def f(delta):
            v = _rot_axis(ball - lo, k, delta)
            return float(np.linalg.norm(lo + v - h["rod_end"])) - h["tie_len"]
        a, b = math.radians(-15.0), math.radians(15.0)
        if f(a) * f(b) > 0:
            rows.append((bm, float("nan"), f(0.0)))
            continue
        for _ in range(80):
            m = (a + b) / 2.0
            if f(a) * f(m) <= 0:
                b = m
            else:
                a = m
        delta = (a + b) / 2.0
        rows.append((bm, math.degrees(delta) * abs(k[2]), f(0.0)))
    return rows, dchk


# ===================== 비율 정합 (MECH-2) =====================
def ratio_check(rack_at_lock=None, lock_deg=LOCK):
    """랙행정 <-> 피니언회전 <-> 조향각 체인 정합 어서션.

    subsystems3d 가 치형을 '만들고' 여기가 그것을 '푼다'. 두 곳이 같은 비율을
    보는지(그리고 그 비율이 스토퍼/록각과 모순되지 않는지)를 숫자로 못박는다.
      [R1] 이송/회전 = pi m z 가 **실제 생성된 치형 피치**와 일치 (공식 <-> 기하)
      [R2] 치형 구간이 피니언 스윕(±rack_travel)을 전부 덮는가 (물림 유지)
      [R3] 실사용 록각에 필요한 랙변위 <= 스토퍼 행정
      [R4] 락투락 회전수 = 2*travel/(pi m z) (재유도 금지 - rack_design 값과 동일)
    rack_at_lock 를 주면 [R3] 과 조향비(휠 deg / 바퀴 deg)를 함께 낸다.
    """
    from ev.subsystems3d import rack_design, rack_layout, _space_centers
    d, L = rack_design(), rack_layout()
    rows, fails = [], []
    # [R1] 생성된 이빨공간 중심 간격 = 이론 피치
    cs = _space_centers(L)
    dp = [cs[i + 1] - cs[i] for i in range(len(cs) - 1)]
    p_geo = sum(dp) / len(dp)
    rows.append(("R1 치형피치(기하) vs pi*m", f"{p_geo:.6f} / {math.pi*d['m']:.6f} mm"))
    if abs(p_geo - math.pi * d["m"]) > 1e-9:
        fails.append(f"[R1] 생성 치형 피치 {p_geo:.6f} != pi m {math.pi*d['m']:.6f}")
    tpr = p_geo * d["z"]
    rows.append(("   -> 랙 이송/피니언 1회전", f"{tpr:.4f} mm (= z x pitch)"))
    if abs(tpr - d["travel_per_rev"]) > 1e-9:
        fails.append(f"[R1] 이송/회전 불일치 {tpr:.4f} vs {d['travel_per_rev']:.4f}")
    # [R2] 치형 구간이 스윕을 덮는가
    need = (L["pinion_y"] - d["travel"], L["pinion_y"] + d["travel"])
    marg = (need[0] - L["teeth"][0], L["teeth"][1] - need[1])
    rows.append(("R2 치형구간 여유(안/바깥)", f"{marg[0]:+.2f} / {marg[1]:+.2f} mm"))
    if min(marg) < 0:
        fails.append(f"[R2] 치형 구간이 스윕을 덜 덮는다 {marg}")
    # [R4] 락투락
    l2l = 2.0 * d["travel"] / tpr
    rows.append(("R4 락투락 회전수", f"{l2l:.4f} rev ({360*l2l:.1f} deg)"))
    if abs(l2l - d["turns_l2l"]) > 1e-9:
        fails.append(f"[R4] 락투락 불일치 {l2l:.4f} vs {d['turns_l2l']:.4f}")
    ratio = None
    if rack_at_lock is not None:
        turns = rack_at_lock / tpr
        ratio = 360.0 * turns / lock_deg
        rows.append((f"R3 inner {lock_deg:.0f}deg 소요 랙변위",
                     f"{rack_at_lock:.1f} mm <= 스토퍼 {d['travel']:.0f}"))
        rows.append(("   -> 휠 회전 / 조향비",
                     f"{360*turns:.0f} deg / {ratio:.1f}:1"))
        if rack_at_lock > d["travel"] + 1e-9:
            fails.append(f"[R3] 록각에 랙 {rack_at_lock:.1f}mm 필요 > 스토퍼 "
                         f"{d['travel']:.0f}mm")
    return dict(rows=rows, fails=fails, pitch=p_geo, travel_per_rev=tpr,
                turns_l2l=l2l, ratio=ratio, m=d["m"], z=d["z"])


def report():
    print("=" * 68)
    print("조향 기구학 검증 (하드포인트 = suspension3d.STEER_GEOM 단일 진실원천)")
    print("=" * 68)
    gR = geom(+1)
    h = gR["hp"]
    fmt = lambda p: "(" + ", ".join(f"{float(v):.1f}" for v in p) + ")"
    print(f"조향축@z{h['z_arm']:.0f} {fmt(h['kp'])} -> 너클볼 {fmt(h['ball'])} "
          f"-> 랙 로드엔드 {fmt(h['rod_end'])}")
    print(f"조향암 La = {gR['La']:.1f} mm, 타이로드 Lt = {h['tie_len']:.1f} mm "
          f"(탑뷰투영 {gR['Lt']:.1f}), 랙 스토퍼 ±{STEER_GEOM['rack_travel']:.0f} mm")
    print(f"조향암 인보드각 {h['arm_deg']:.2f} deg "
          f"(킹핀->후축중심 지향 = 100%애커만 기하각 {h['ack_deg']:.2f} deg, "
          f"디튠 {STEER_GEOM['arm_detune_deg']:+.1f})")
    kp_track = 2 * abs(h["kp"][1])
    print(f"킹핀 트랙(조향축간) = {kp_track:.0f} mm, 공칭 트랙 t = {T_M*1000:.0f} mm, "
          f"L = {L_M*1000:.0f} mm, 이상관계 cot(do)-cot(di) = {T_M/L_M:.4f}")

    findings, fails = [], []
    # ---- [1] 링크 폐합: 서스펜션이 타이로드를 물리는 점 vs 랙 하드웨어가 볼을 놓는 점 ----
    from ev.subsystems3d import rack_layout
    rl = rack_layout()
    rack_ball = np.array([X_AXLE + STEER_GEOM["rack_dx"], gR["s"] * rl["by"],
                          AXLE_Z + STEER_GEOM["rack_dz"]])
    d_close = float(np.linalg.norm(rack_ball - h["rod_end"]))
    print(f"\n[1] 링크 폐합: 랙 하드웨어 로드엔드 {fmt(rack_ball)} vs 서스펜션 타이로드 "
          f"인보드 {fmt(h['rod_end'])} -> {d_close:.3f} mm "
          f"({'OK <1mm' if d_close < 1.0 else '[!] 1mm 초과'})")
    if d_close >= 1.0:
        fails.append(f"타이로드 폐합거리 {d_close:.2f}mm >= 1mm")

    # ---- [2] 애커만 스윕 ----
    rows = sweep()
    print(f"\n[2] 실제 링크 스윕: 랙병진 -> (inner, outer) 실측 + 이상대비 오차")
    print(f"(리포트 범위 inner<= {LOCK:.0f} deg; 링크는 그 이상도 풀리나 범프스톱 밖으로 간주)")
    print(f"{'rack(mm)':>9}{'inner':>8}{'ideal_o':>9}{'actual_o':>10}{'err(deg)':>10}{'Ack%':>8}")
    if not rows:
        print("  링크가 풀려 유효 조향 구간 없음 [!]")
        fails.append("타이로드/랙 기하로 유효 조향해가 없음 -> 하드포인트 재검토 필요.")

    phys_in_max = rows[-1][1] if rows else 0.0
    phys_rack = rows[-1][0] if rows else 0.0
    rack_at_lock = None
    for i in range(1, len(rows)):
        if rows[i - 1][1] <= LOCK <= rows[i][1]:
            (d0, in0, _), (d1, in1, _) = rows[i - 1], rows[i]
            rack_at_lock = abs(d0 + (LOCK - in0) / (in1 - in0) * (d1 - d0))
            break

    max_err = 0.0
    samples = []
    last_in = -99
    usable = [r for r in rows if r[1] <= LOCK + 1e-6]
    usable_max = usable[-1][1] if usable else 0.0
    for disp, mag_in, mag_out in usable:
        if mag_in < 5.0:
            continue
        if mag_in - last_in < 4.5 and abs(mag_in - usable_max) > 1e-6:
            continue
        last_in = mag_in
        ideal_o = ideal_outer_deg(mag_in)
        err = mag_out - ideal_o
        # Ackermann %: 0% = 평행(outer=inner), 100% = 이상 애커만(outer=ideal).
        denom = mag_in - ideal_o
        ack = (mag_in - mag_out) / denom * 100.0 if abs(denom) > 1e-6 else 0.0
        print(f"{disp:>9.0f}{mag_in:>8.2f}{ideal_o:>9.2f}{mag_out:>10.2f}{err:>+10.2f}{ack:>8.1f}")
        samples.append((mag_in, mag_out, ideal_o, err, ack))
        if abs(err) > abs(max_err):
            max_err = err

    # ---- [3] 범프스티어 ----
    print(f"\n[3] 범프스티어: 랙 고정, 휠 트래블 -> 토각 변화 "
          f"(타이로드 z{h['rod_end'][2]:.0f} vs 너클볼 z{h['ball'][2]:.0f})")
    bs, dchk = bump_steer(+1, bumps=(-50, -25, -10, 10, 25, 50))
    print(f"  하드포인트 교차확인: suspension_kin 볼조인트 vs suspension3d.bj_points "
          f"불일치 {dchk:.4f} mm")
    print(f"{'bump(mm)':>9}{'toe(deg)':>11}{'dLt(mm)':>10}")
    toe_max = 0.0
    for bm, toe, dL in bs or []:
        if toe is None or toe != toe:
            print(f"{bm:>9}   해없음/링크풀림 [!]")
            fails.append(f"범프 {bm}mm 에서 타이로드 해 없음 -> 링크 잠김.")
            continue
        print(f"{bm:>9}{toe:>+11.3f}{dL:>+10.3f}")
        toe_max = max(toe_max, abs(toe))
    print(f"  최대 |토각변화| = {toe_max:.3f} deg @ ±50mm "
          f"({'OK <=1.5deg' if toe_max <= 1.5 else '[!] 1.5deg 초과'})")
    if toe_max > 1.5:
        fails.append(f"범프스티어 {toe_max:.2f} deg > 1.5 -> 조향암 z(STEER_GEOM.arm_dz) "
                     f"또는 로드엔드 y 재조정 필요.")
    if dchk > 1e-6:
        fails.append(f"볼조인트 선언 불일치 {dchk:.3f}mm (suspension_kin vs bj_points)")

    # ---- [4] 요약 + 회전반경 ----
    print("\n[4] 요약")
    if samples:
        mid = samples[len(samples) // 2]
        acks = [s[4] for s in samples]
        ack_mean = sum(acks) / len(acks)
        in_max, out_max, ideal_max, err_max, ack_max = samples[-1]
        print(f"물리 링크 한계: inner {phys_in_max:.0f} deg @ 랙 {abs(phys_rack):.0f}mm "
              f"(탐색 범위). 실사용 록 inner {LOCK:.0f} deg.")
        if rack_at_lock is not None:
            print(f"inner {LOCK:.0f} deg 도달 랙변위 = {rack_at_lock:.0f} mm "
                  f"(스토퍼 ±{STEER_GEOM['rack_travel']:.0f}mm 안)")
        print(f"실사용록 조향각: inner {in_max:.1f} / outer {out_max:.1f} deg")
        print(f"실사용역(inner 5..{LOCK:.0f}) Ackermann 평균 = {ack_mean:.1f} % "
              f"(중간각 {mid[4]:.1f} %, 록에서 {ack_max:.1f} %)")
        print(f"최대 애커만 오차(실사용역) = {max_err:+.2f} deg")

        # 회전반경(후축 중심선, 자전거모델): R = L / tan(delta_ave)
        d_ave = math.radians((in_max + out_max) / 2.0)
        R_center = L_M / math.tan(d_ave) if d_ave > 1e-6 else float('inf')
        R_out = R_center + T_M / 2.0               # 바깥 바퀴 궤적(연석 대응)
        R_veh = L_M / math.sin(math.radians(out_max)) if out_max > 1e-6 else float('inf')
        print(f"실사용록 회전반경: 중심선 R = {R_center:.2f} m, "
              f"바깥궤적 R = {R_out:.2f} m, (vehicle식 L/sin(do) = {R_veh:.2f} m)")
        print(f"vehicle.py 명시 회전반경 = {R_STATED_M:.2f} m")

        # ---- 정직한 소견 ----
        if 0 <= ack_mean < 30:
            findings.append(
                f"실사용역 평행조향에 근접(Ack 평균 {ack_mean:.0f}%). 실전 30-100% 대비 "
                f"부족 -> 저속 선회시 안/바깥 타이어 슬립각 불일치(스크럽/마모).")
        elif ack_mean < 0:
            findings.append(
                f"역(reverse) 애커만({ack_mean:.0f}%) -> 바깥바퀴가 더 꺾임. 저속 스크럽 증가.")
        elif ack_mean > 100:
            findings.append(
                f"과(over) 애커만({ack_mean:.0f}%) -> 안쪽바퀴 과다조향. "
                f"STEER_GEOM.arm_detune_deg 를 더 음(-)으로.")
        if max_err > 2.0:
            findings.append(
                f"바깥바퀴가 이상대비 최대 {max_err:+.1f} deg 과도조향 "
                f"(actual_o > ideal_o) -> 언더-애커만의 전형.")
        if rack_at_lock is not None and rack_at_lock < 45:
            findings.append(
                f"inner {LOCK:.0f} deg를 랙 {rack_at_lock:.0f}mm에 도달 -> 조향 게인이 과도(예민). "
                f"조향암 길이 확대(STEER_GEOM.arm_len)로 게인 완화 검토.")
        if rack_at_lock is not None and rack_at_lock > STEER_GEOM["rack_travel"]:
            findings.append(
                f"inner {LOCK:.0f} deg 에 랙 {rack_at_lock:.0f}mm 필요 > 스토퍼 "
                f"{STEER_GEOM['rack_travel']:.0f}mm -> 록각 미달.")
        if R_center != float('inf') and R_center <= R_STATED_M:
            print(f"회전반경 목표 달성: 중심선 R {R_center:.2f} m <= 명시 {R_STATED_M} m.")

    # ---- [5] 랙&피니언 비율 정합 (MECH-2) ----
    print("\n[5] 랙&피니언 비율 정합 (subsystems3d.rack_design 치형 <-> 이 솔버)")
    rc = ratio_check(rack_at_lock=rack_at_lock)
    print(f"  모듈 m{rc['m']:.2f} x {rc['z']}T (= 피치원 Ø{rc['m']*rc['z']:.2f})")
    for k, v in rc["rows"]:
        print(f"  {k:28s} {v}")
    fails += rc["fails"]
    if not rc["fails"]:
        print("  -> 랙행정 <-> 피니언회전 <-> 조향각 체인 정합 [OK]")

    if findings:
        print("\n설계 소견(정직):")
        for f in findings:
            print("  [!]", f)
    if fails:
        print("\n검증 실패:")
        for f in fails:
            print("  [!]", f)
    elif not findings:
        print("\n검증: 폐합·애커만(30-100%)·범프스티어(<=1.5deg) 전부 통과 [OK]")

    return dict(rows=rows, findings=findings, fails=fails, bump=bs, toe_max=toe_max,
                close=d_close)


if __name__ == "__main__":
    r = report()
    sys.exit(1 if r["fails"] else 0)
