"""전륜 더블위시본 기구학(MBD-lite) — 서스펜션이 실제 링크로 작동하는지 검증.

suspension3d.front_corner의 하드포인트를 그대로 써서 프론트뷰(Y-Z 평면) 4절 링크를 푼다.
피벗축은 전후(X)라 운동은 Y-Z 평면. 휠 상하 트래블에 따라:
  - 하부 볼조인트 = LCA피벗 원호, 상부 볼조인트 = UCA피벗 원호, 너클길이 일정(원-원 교점)
  - 캠버각(너클선의 수직 대비), 캠버게인(deg/mm), 순간중심(IC)·롤센터 높이
정적 형상이 아니라 '움직이는 기구'로 검증. 사진 아님, 숫자.

[2026-07-31 수정] 종전 hardpoints() 는 좌표를 **리터럴로 재선언**하고 있었다
(LCA 피벗 Z = axle_z-52 등). 그런데 suspension3d.derive_sections() 가 크로스멤버
하면 간섭(a) 때문에 그 값을 -61 로 내린 뒤였다 -> 이 파일은 존재하지 않는 차의
기구학을 풀고 있었다(선언-구현 간극). 이제 **suspension3d 의 하드포인트 함수만
호출한다** - 리터럴 좌표는 이 파일에 하나도 남기지 않는다.
"""
from __future__ import annotations
import math
import os
import sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def hardpoints(side=1, x_axle=None, track_mm=None, axle_z=None):
    """suspension3d 하드포인트 **그대로** -> Y-Z 평면 점(부호 정규화: 바깥=+Y).

    출처(재선언 금지):
      P_L   = suspension3d.lca_pivots()   (Z = axle_z + LCA_PIVOT_DZ, 유도값)
      P_U   = suspension3d.uca_points()   (상암 인보드 피벗)
      볼조인트 = suspension3d.bj_points() (킹핀축 양단)"""
    from ev import suspension3d as S
    x_axle = S.X_AXLE_REF if x_axle is None else x_axle
    track_mm = S.TRACK_REF if track_mm is None else track_mm
    axle_z = S.AXLE_Z_REF if axle_z is None else axle_z
    pv1, _pv2 = S.lca_pivots(side, x_axle, axle_z)      # 두 피벗은 Y,Z 가 같다(축 = X)
    up_pv = S.uca_points(side, x_axle, track_mm, axle_z)[0]
    lo_bj, up_bj = S.bj_points(side, x_axle, track_mm, axle_z)

    def yz(p):
        return np.array([float(p[1]) * side, float(p[2])])
    y = track_mm / 2.0
    return dict(P_L=yz(pv1), P_U=yz(up_pv), lo_bj=yz(lo_bj), up_bj=yz(up_bj),
                contact=np.array([y, 0.0]), wheel_c=np.array([y, axle_z]),
                src=dict(pivot_dz=S.LCA_PIVOT_DZ, pivot_dz0=S.LCA_PIVOT_DZ0,
                         axle_z=axle_z, track_mm=track_mm, x_axle=x_axle,
                         y_in=S.LCA_HP["y_in"], bj_lo_dy=S.BJ_LO_DY,
                         bj_up_dy=S.BJ_UP_DY))


def _circle_intersect(c0, r0, c1, r1):
    """두 원 교점(2개) 또는 None."""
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


def solve(hp, bump_mm):
    """휠을 bump_mm 만큼 상하시켰을 때 링크 자세. 반환 camber_deg, rc_height 등.
    방법: 하부 볼조인트를 목표 z(원 위)로 이동시키는 LCA각을 찾고, 상부 볼조인트는
    UCA원 ∩ 너클원 교점. 원 자세→캠버·IC·롤센터."""
    P_L, P_U = hp["P_L"], hp["P_U"]
    lo0, up0 = hp["lo_bj"], hp["up_bj"]
    r_L = np.linalg.norm(lo0 - P_L)
    r_U = np.linalg.norm(up0 - P_U)
    d_k = np.linalg.norm(up0 - lo0)               # 너클 길이(일정)

    # 하부 볼조인트를 z 목표로: 원 P_L,r_L 위에서 z = lo0.z + bump 인 점(바깥 해)
    z_t = lo0[1] + bump_mm
    dz = z_t - P_L[1]
    if abs(dz) > r_L:
        return None
    dy = math.sqrt(r_L ** 2 - dz ** 2)
    # 바깥(원래 lo0가 P_L보다 +Y쪽) 선택
    sgn = 1.0 if (lo0[0] - P_L[0]) >= 0 else -1.0
    lo = np.array([P_L[0] + sgn * dy, z_t])

    sol = _circle_intersect(P_U, r_U, lo, d_k)
    if sol is None:
        return None
    up = min(sol, key=lambda p: np.linalg.norm(p - up0))  # 원래에 가까운 해

    # 캠버: 너클선(up-lo)의 수직(+Z) 대비 각. 바깥으로 눕으면 음(-)관례
    kn = up - lo
    camber = math.degrees(math.atan2(kn[0] - 0.0, kn[1]))  # Y성분/Z성분
    # 순간중심 IC: 상/하 암 선의 교점 (P_L->lo, P_U->up 연장)
    ic = _line_intersect(P_L, lo, P_U, up)
    rc = None
    if ic is not None:
        # 롤센터: IC-접지점 선과 차량중심선(Y=0)의 교점 z
        cp = hp["contact"].copy()
        rc = _line_y0(ic, cp)
    return dict(camber=camber, lo=lo, up=up, ic=ic, rc_height=rc, r_L=r_L, r_U=r_U, d_k=d_k)


def _line_intersect(a0, a1, b0, b1):
    d1 = a1 - a0; d2 = b1 - b0
    den = d1[0] * d2[1] - d1[1] * d2[0]
    if abs(den) < 1e-9:
        return None
    t = ((b0[0] - a0[0]) * d2[1] - (b0[1] - a0[1]) * d2[0]) / den
    return a0 + t * d1


def _line_y0(p, q):
    """점 p,q를 잇는 선이 Y=0(차량중심)과 만나는 z."""
    if abs(q[0] - p[0]) < 1e-9:
        return p[1]
    t = (0.0 - p[0]) / (q[0] - p[0])
    return p[1] + t * (q[1] - p[1])


def report(side=1):
    hp = hardpoints(side)
    s = hp["src"]
    print("=" * 60)
    print("전륜 더블위시본 기구학 검증 (Y-Z 프론트뷰)")
    print("=" * 60)
    print("하드포인트 출처: suspension3d (리터럴 재선언 없음)")
    print(f"  LCA 인보드 피벗  |Y| {abs(hp['P_L'][0]):.1f}  Z {hp['P_L'][1]:.1f}"
          f"  (= axle_z {s['axle_z']:.0f} {s['pivot_dz']:+.0f}"
          f" = derive_sections() 유도값. 종전 스테일 리터럴 {s['pivot_dz0']:+.0f}"
          f" -> {s['pivot_dz'] - s['pivot_dz0']:+.0f}mm 하강)")
    print(f"  UCA 인보드 피벗  |Y| {abs(hp['P_U'][0]):.1f}  Z {hp['P_U'][1]:.1f}")
    print(f"  하부 볼조인트    |Y| {abs(hp['lo_bj'][0]):.1f}  Z {hp['lo_bj'][1]:.1f}"
          f"   상부 볼조인트 |Y| {abs(hp['up_bj'][0]):.1f}  Z {hp['up_bj'][1]:.1f}")
    base = solve(hp, 0.0)
    kpi = base["camber"]                          # 볼조인트선 = 조향축 -> 킹핀경사(KPI)
    knuckle0 = kpi                                # 정적 너클각(캠버 0 기준)
    print(f"암 길이: LCA {base['r_L']:.0f}mm  UCA {base['r_U']:.0f}mm  너클 {base['d_k']:.0f}mm")
    print(f"킹핀 경사각(KPI) {abs(kpi):.1f} deg (조향축 기울기; 캠버 아님)")
    print(f"정적 롤센터 높이 {base['rc_height']:.0f} mm")
    print(f"\n{'bump(mm)':>9}{'캠버변화(deg)':>13}{'롤센터z(mm)':>13}")
    travels = list(range(-50, 51, 10))
    cambers = []
    ok = True
    for b in travels:
        s = solve(hp, float(b))
        if s is None:
            print(f"{b:>9}   링크 풀림(lock/한계)")
            ok = False
            continue
        cam = s["camber"] - knuckle0             # 너클 회전 = 실제 캠버 변화(정적=0)
        cambers.append((b, cam))
        rc = f"{s['rc_height']:.0f}" if s["rc_height"] is not None else "-"
        print(f"{b:>9}{cam:>+13.3f}{rc:>13}")
    findings = []
    if len(cambers) >= 2:
        (b0, c0), (b1, c1) = cambers[0], cambers[-1]
        gain = (c1 - c0) / (b1 - b0)
        print(f"\n캠버게인 {gain:+.4f} deg/mm")
        if abs(gain) < 0.005:
            findings.append(f"캠버게인 ~0({gain:+.4f}) -> 범프 시 캠버보상 거의 없음(약점). "
                            f"상암을 더 짧게/각 조정 필요(P7 최적화 대상).")
    rc0 = base["rc_height"]
    if rc0 is not None and (rc0 < 20 or rc0 > 120):
        findings.append(f"정적 롤센터 {rc0:.0f}mm -> 이상범위(보통 50~120mm) 밖 or 접지근처.")
    print("\n검증:", "링크 전 구간 solvable(기구 작동)" if ok else "일부 구간 링크 풀림 [!]")
    if findings:
        print("설계 소견(정직):")
        for f in findings:
            print("  [!]", f)
    return dict(ok=ok, kpi=abs(kpi), rc0=rc0, findings=findings)


if __name__ == "__main__":
    report(+1)
