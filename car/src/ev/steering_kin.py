# -*- coding: utf-8 -*-
"""조향 애커만 기구학(탑뷰 X-Y) — 랙&피니언 + 타이로드 + 조향암이
실제로 어느 정도 애커만을 만드는지 숫자로 검증. 사진 아님, 숫자.

기하(suspension3d.front_corner, x_axle=1050, y=side*625, axle_z=225):
  킹핀 피벗(조향암 뿌리)  = (x_axle,     y-side*92, ...) -> 탑뷰 (1050, s*533)
  조향암 볼(너클측 타이로드볼) = (x_axle-96,  y-side*92, ...) -> 탑뷰 (954,  s*533)
  타이로드 인보드(랙 스터브)  = (x_axle-110, side*60,  ...) -> 탑뷰 (940,  s*60)
탑뷰로 투영하면:
  - 조향암 길이 = 96mm, 방향 = 정후방(-X). 인보드 각도 0도(!) -> 애커만 예후 나쁨.
  - 타이로드 길이 ~473mm(크게 스윕).
  - 랙이 Y로 병진 -> 각 너클 볼은 (킹핀 원 반지름=암길이) & (랙점 원 반지름=타이로드)
    두 원 교점으로 결정 -> 너클 조향각.
차량: 휠베이스 L=2.10m, 트랙 t=1.25m (vehicle.steering()과 동일).
이상 애커만: cot(do) - cot(di) = t/L.
"""
from __future__ import annotations
import math
import numpy as np

# ---- 차량 상수 (vehicle.py steering(): L=length-0.9, t=width-0.25) ----
L_M = 2.10          # 휠베이스 [m]
T_M = 1.25          # 트랙(공칭) [m]
R_STATED_M = 4.2    # vehicle.py 명시 회전반경 [m] (설계 목표)

# ---- 탑뷰 하드포인트(mm), 부호 s = +1(우) / -1(좌) ----
X_AXLE = 1050.0
KP_Y   = 533.0      # y-side*92 = 625-92
ARM_X  = 954.0      # x_axle-96 (볼의 X)
RACK_X = 940.0      # x_axle-110
RACK_Y = 60.0       # 랙 스터브 Y (side*60)


def geom(s=1):
    """탑뷰 고정점과 링크 길이."""
    KP    = np.array([X_AXLE, s * KP_Y])          # 킹핀 피벗
    # 애커먼 개선: 조향암 볼을 14.2도 안쪽으로 (킹핀->볼 선이 후축중심 지향). 96mm 암.
    ball0 = np.array([X_AXLE - 93.0, s * (KP_Y - 24.0)])  # 조향암 볼(중립, 인보드 각)
    rack0 = np.array([RACK_X, s * RACK_Y])        # 타이로드 인보드(중립)
    La = np.linalg.norm(ball0 - KP)               # 조향암 길이
    Lt = np.linalg.norm(rack0 - ball0)            # 타이로드 길이
    theta0 = math.atan2(ball0[1] - KP[1], ball0[0] - KP[0])  # 중립 암 방향
    return dict(KP=KP, ball0=ball0, rack0=rack0, La=La, Lt=Lt, theta0=theta0, s=s)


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


def sweep():
    """랙 병진을 쓸어, 좌/우 바퀴 조향각 쌍을 수집.
    좌회전으로 정규화: 안쪽=각 큰 바퀴, 바깥=각 작은 바퀴."""
    gR, gL = geom(+1), geom(-1)
    ballR = ballL = None
    rows = []                      # (rack_disp, inner_deg, outer_deg)
    # 랙 병진 방향 자동판별: 한쪽 부호로 조향각이 커지는 방향을 씀
    # 두 방향 모두 시도해 유효(양쪽 풀림 없음, 각>0) 구간을 얻음
    for sign in (+1.0, -1.0):
        ballR = ballL = None
        tmp = []
        for step in range(0, 121):             # 0..120mm, 1mm
            disp = sign * step
            rR = solve_wheel(gR, disp, ballR)
            rL = solve_wheel(gL, disp, ballL)
            if rR is None or rL is None:
                break
            aR, ballR = rR
            aL, ballL = rL
            # 좌회전: 두 바퀴 같은 방향 회전(부호동일). 안쪽=|각| 큰 쪽
            if step == 0:
                continue
            if aR == 0 and aL == 0:
                continue
            # 방향 일치 확인(같은 부호)
            mag_in = max(abs(aR), abs(aL))
            mag_out = min(abs(aR), abs(aL))
            tmp.append((disp, mag_in, mag_out))
        # 유효 방향: 안쪽각이 단조증가하며 20deg 이상 도달
        if tmp and tmp[-1][1] >= tmp[0][1]:
            rows = tmp
            if tmp[-1][1] > 15:
                break
    return rows


def report():
    print("=" * 64)
    print("조향 애커만 기구학 검증 (탑뷰 X-Y, 랙&타이로드 링크)")
    print("=" * 64)
    gR = geom(+1)
    kp_track = 2 * KP_Y
    print(f"조향암 길이 La = {gR['La']:.1f} mm,  타이로드 길이 Lt = {gR['Lt']:.1f} mm")
    print(f"조향암 방향(중립) = {math.degrees(gR['theta0']):.1f} deg (정후방 -X = 180 -> 인보드각 0)")
    print(f"킹핀 트랙(조향축간) = {kp_track:.0f} mm,  공칭 트랙 t = {T_M*1000:.0f} mm,  L = {L_M*1000:.0f} mm")
    print(f"이상 애커만 관계: cot(do)-cot(di) = t/L = {T_M/L_M:.4f}")

    # 1) 이상 애커만 표(참고)
    print("\n[1] 이상 애커만 (참고): inner 0..40")
    print(f"{'inner':>7}{'ideal_out':>11}")
    for di in range(0, 41, 5):
        print(f"{di:>7}{ideal_outer_deg(di):>11.2f}")

    # 2) 실제 링크 스윕 (물리 한계까지 풀되, 리포트/통계는 실사용 록(inner<=LOCK)까지)
    LOCK = 40.0                # 실사용 최대 조향각 상한(리포트 범위)
    rows = sweep()
    print("\n[2] 실제 링크 스윕: 랙병진 -> (inner, outer) 실측 + 이상대비 오차")
    print(f"(리포트 범위 inner<= {LOCK:.0f} deg; 링크는 그 이상도 풀리나 범프스톱 밖으로 간주)")
    print(f"{'rack(mm)':>9}{'inner':>8}{'ideal_o':>9}{'actual_o':>10}{'err(deg)':>10}{'Ack%':>8}")
    findings = []
    if not rows:
        print("  링크가 풀려 유효 조향 구간 없음 [!]")
        findings.append("타이로드/랙 기하로 유효 조향해가 없음 -> 하드포인트 재검토 필요.")

    # 물리적으로 풀린 최대 inner 및 그 랙변위(정보용)
    phys_in_max = rows[-1][1] if rows else 0.0
    phys_rack = rows[-1][0] if rows else 0.0
    # inner=40 에 도달하는 랙변위(선형보간)
    rack_at_lock = None
    for i in range(1, len(rows)):
        if rows[i - 1][1] <= LOCK <= rows[i][1]:
            (d0, in0, _), (d1, in1, _) = rows[i - 1], rows[i]
            rack_at_lock = d0 + (LOCK - in0) / (in1 - in0) * (d1 - d0)
            break

    max_err = 0.0
    samples = []
    last_in = -99
    usable = [r for r in rows if r[1] <= LOCK + 1e-6]
    usable_max = usable[-1][1] if usable else 0.0
    for disp, mag_in, mag_out in usable:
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

    # 3) 요약 + 회전반경
    print("\n[3] 요약")
    if samples:
        mid = samples[len(samples) // 2]
        acks = [s[4] for s in samples]
        ack_mean = sum(acks) / len(acks)
        in_max, out_max, ideal_max, err_max, ack_max = samples[-1]
        print(f"물리 링크 한계: inner {phys_in_max:.0f} deg @ 랙 {phys_rack:.0f}mm "
              f"(범프스톱/토글 전). 실사용 록 inner {LOCK:.0f} deg.")
        if rack_at_lock is not None:
            print(f"inner {LOCK:.0f} deg 도달 랙변위 = {rack_at_lock:.0f} mm "
                  f"-> 조향비 매우 예민(짧은 96mm 암).")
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
        if 0 <= ack_mean < 20:
            findings.append(
                f"실사용역 평행조향에 근접(Ack 평균 {ack_mean:.0f}%, 소각 ~5%). "
                f"조향암이 정후방(인보드각 0)이라 킹핀-볼 선이 후축중심으로 수렴하지 않음. "
                f"실전 30-100% 대비 크게 부족 -> 저속 선회시 안/바깥 타이어 슬립각 불일치(스크럽/마모).")
        elif ack_mean < 0:
            findings.append(
                f"역(reverse) 애커만({ack_mean:.0f}%) -> 바깥바퀴가 더 꺾임. 저속 스크럽 증가.")
        if max_err > 2.0:
            findings.append(
                f"바깥바퀴가 이상대비 최대 {max_err:+.1f} deg 과도조향 "
                f"(actual_o > ideal_o) -> 언더-애커만의 전형.")
        if rack_at_lock is not None and rack_at_lock < 45:
            findings.append(
                f"inner {LOCK:.0f} deg를 랙 {rack_at_lock:.0f}mm에 도달 -> 조향 게인이 과도(예민). "
                f"조향암 96mm가 짧아 랙 소변위에 큰 각. 암길이 확대(~130-150mm)로 게인 완화 검토.")
        if R_center != float('inf') and R_center <= R_STATED_M:
            findings.append(
                f"회전반경은 목표 달성: 실사용록 중심선 R {R_center:.2f} m <= 명시 {R_STATED_M} m. "
                f"(즉 도달성이 아니라 '애커만 품질'이 약점.)")

        # 조향암 인보드 각: 현재값 vs 100% 애커만 이상값
        rear_c = np.array([X_AXLE - L_M * 1000, 0.0])   # 후축중심(mm)
        ideal_ang = math.degrees(math.atan2(KP_Y, L_M * 1000))  # 킹핀->후축중심 방위
        cur_ang = math.degrees(math.atan2(gR['KP'][1] - gR['ball0'][1] if gR['s'] > 0
                                          else gR['ball0'][1] - gR['KP'][1],
                                          gR['KP'][0] - gR['ball0'][0]))  # 후방(-X)대비 인보드각
        if abs(cur_ang - ideal_ang) < 3.0:
            findings.append(
                f"조향암 인보드각 {cur_ang:.1f} deg = 이상 {ideal_ang:.1f} deg 근접(100% 애커만 지향). 적용됨.")
        else:
            ball_inboard_mm = gR['La'] * math.tan(math.radians(ideal_ang))
            findings.append(
                f"최적화 힌트: 조향암 인보드각 현재 {cur_ang:.1f} deg -> 이상 {ideal_ang:.1f} deg로 "
                f"(킹핀->볼 선이 후축중심 X={rear_c[0]:.0f},Y=0 겨냥). 볼 Y ~{ball_inboard_mm:.0f}mm 인보드.")

    if findings:
        print("\n설계 소견(정직):")
        for f in findings:
            print("  [!]", f)
    else:
        print("\n검증: 기하가 실전 애커만 범위 내 [OK]")

    return dict(rows=rows, findings=findings)


if __name__ == "__main__":
    report()
