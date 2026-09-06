# -*- coding: utf-8 -*-
"""Geometric clearance checks on the v19 layout (numbers from the Fusion document / decisions).

Frame: Y aft from the old pod nose, x span, z up. Lift rotors 13 in (R 165.1) at (x +-420, Y 97 / 685), disc z ~63;
pusher 15 in (R 190.5) at Y ~807, axis z 0; wing 335..536 (root z 20..50, tip fairing up to 567 at |x| 60); pod Ø101.8
(-130..770); fins at x +-420 from Y 948.5; legs from (x +-420, Y 97/685, z 11) splayed 15 deg to z -230.5; ground z -230.5.
"""
import math
R_LIFT, LIFT_Y, LIFT_X, LIFT_Z = 165.1, (97.0, 685.0), 420.0, 63.0
R_PUSH, PUSH_Y = 190.5, 807.0
WING_LE, WING_TE, WING_TIP = 335.0, 536.0, 1000.0
POD_R, POD_Y0, POD_Y1 = 50.9, -130.0, 770.0
FIN_Y0 = 948.5
GROUND = -230.5
def main():
    rows = []
    # 1 lift discs vs each other
    gap = (LIFT_Y[1] - LIFT_Y[0]) - 2 * R_LIFT; rows.append(("앞·뒤 리프트 디스크 간격", gap, gap > 20))
    # 2 lift discs vs wing planform (overlap in plan), vertical gap
    front_over = (LIFT_Y[0] + R_LIFT) - WING_LE; rear_over = WING_TE - (LIFT_Y[1] - R_LIFT)
    rows.append(("앞 디스크가 날개 앞전 위로 겹침 (mm, 음수=안 겹침)", front_over, front_over <= 0))
    rows.append(("뒤 디스크가 날개 뒷전 위로 겹침 (mm)", rear_over, rear_over <= 20))
    rows.append(("디스크–날개 윗면 수직 간격 (팁 z 50)", LIFT_Z - 50.0, LIFT_Z - 50.0 >= 10))
    # 3 lift discs vs pod (x span of disc 255..585 vs pod |x| <= 51)
    rows.append(("리프트 디스크 안쪽 끝 – 포드 옆면", (LIFT_X - R_LIFT) - POD_R, (LIFT_X - R_LIFT) - POD_R > 20))
    # 4 pusher disc vs rear lift discs (pusher |x| <= 190 vs lift x >= 255) and vs fins (Y 948.5 vs 807 + 190?)
    rows.append(("푸셔 디스크 – 뒤 리프트 디스크 (x 방향)", (LIFT_X - R_LIFT) - R_PUSH, (LIFT_X - R_LIFT) - R_PUSH > 20))
    rows.append(("푸셔 디스크 – 핀 앞전 (Y 방향)", FIN_Y0 - PUSH_Y, FIN_Y0 - PUSH_Y > 50))
    rows.append(("푸셔 디스크 – 붐 (z: 붐 아래 7.3 vs 디스크 반경 190 at x 420?)", "붐 x 420 > R 190 -> 무관", True))
    # 5 pusher prop vs ground and legs
    rows.append(("푸셔 프롭 팁 지상고", -R_PUSH - GROUND, -R_PUSH - GROUND >= 40))
    leg_foot_x = LIFT_X + (11.0 - GROUND) * math.tan(math.radians(15.0))
    rows.append(("다리 발 x 위치 (프롭 반경 190 밖?)", leg_foot_x, leg_foot_x > R_PUSH + 50))
    # 6 lift prop tip vs legs (legs at the motor stations go DOWN from the boom; props ABOVE) -> vertical separation
    rows.append(("리프트 프롭면 – 다리 상단 (z)", LIFT_Z - 11.0, LIFT_Z - 11.0 > 30))
    # 7 stance / tip-over: track 840 + 2*63, wheelbase 588, CG height above ground 426? (CG z 34 -> 264 above ground)
    cg_h = 34.0 - GROUND; track = 2 * leg_foot_x
    rows.append(("전복 각 (좌우) = atan(track/2 / CG높이)", math.degrees(math.atan(track / 2 / cg_h)), math.degrees(math.atan(track / 2 / cg_h)) > 45))
    rows.append(("전복 각 (앞뒤), CG Y 426 vs 발 Y 97/685", math.degrees(math.atan(min(426 - 97, 685 - 426) / cg_h)), math.degrees(math.atan(min(426 - 97, 685 - 426) / cg_h)) > 35))
    # 8 hover download: rotor disc area over the wing
    rows.append(("뒤 로터 디스크 중 날개 위 면적 비율 (근사)", "%.0f %%" % (100 * max(rear_over, 0) / (2 * R_LIFT)), True))
    for name, val, ok in rows:
        v = ("%.1f" % val) if isinstance(val, float) else str(val)
        print("%-52s %10s  %s" % (name, v, "OK" if ok else "CHECK"))

if __name__ == "__main__":
    main()
