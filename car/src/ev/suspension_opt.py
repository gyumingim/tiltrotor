"""전륜 위시본 하드포인트 최적화 (P7) — 기구학 솔버를 목적함수로.

현 기하 약점(캠버게인~0, 롤센터 5mm)을 목표치(캠버게인 ~-0.02 deg/mm, 롤센터 ~70mm)로.
변수: UCA 인보드 피벗 Y/Z, LCA 인보드 피벗 Z (프론트뷰). 제약: 전 트래블 solvable.
그리드 탐색(외부 최적화 의존 없음) -> 최적 하드포인트·달성치·현행 대비 델타 보고.
결과를 suspension3d에 적용할 권고값으로 제시.
"""
from __future__ import annotations
import sys, os
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np
from ev.suspension_kin import solve, _line_intersect, _line_y0


def make_hp(dPuy=0.0, dPuz=0.0, dPlz=0.0, side=1, x_axle=1050.0, track=1250.0, axle_z=225.0):
    """튜닝 델타 적용 하드포인트(Y-Z, 바깥=+Y). suspension_kin.hardpoints 기반 + 피벗 이동."""
    y = track / 2
    yi = 120.0
    def yz(Y, Z):
        return np.array([Y, Z])
    P_L = yz(yi, axle_z - 72 + dPlz)
    P_U = yz(yi + 18 + dPuy, axle_z + 100 + dPuz)
    lo_bj = yz(y - 80, axle_z - 78)
    up_bj = yz(y - 105, axle_z + 92)
    return dict(P_L=P_L, P_U=P_U, lo_bj=lo_bj, up_bj=up_bj,
                contact=yz(y, 0.0), wheel_c=yz(y, axle_z))


def metrics(hp):
    """캠버게인(deg/mm)·정적 롤센터·전구간 solvable."""
    base = solve(hp, 0.0)
    if base is None:
        return None
    kn0 = base["camber"]
    cs = []
    for b in range(-50, 51, 10):
        s = solve(hp, float(b))
        if s is None:
            return None
        cs.append((b, s["camber"] - kn0))
    gain = (cs[-1][1] - cs[0][1]) / (cs[-1][0] - cs[0][0])
    return dict(gain=gain, rc=base["rc_height"], kpi=abs(kn0))


def objective(m, gain_t=-0.02, rc_t=70.0):
    return (m["gain"] - gain_t) ** 2 * 1e4 + (m["rc"] - rc_t) ** 2 * 1e-2


def optimize():
    best = None
    grid = np.linspace(-40, 60, 11)      # dPuy: UCA 피벗 Y 이동(외+ -> UCA 단축)
    gz = np.linspace(-40, 40, 9)
    for dPuy in grid:
        for dPuz in gz:
            for dPlz in np.linspace(-30, 30, 7):
                hp = make_hp(dPuy, dPuz, dPlz)
                m = metrics(hp)
                if m is None:
                    continue
                obj = objective(m)
                if best is None or obj < best[0]:
                    best = (obj, dPuy, dPuz, dPlz, m)
    return best


def report():
    print("=" * 60)
    print("전륜 위시본 하드포인트 최적화 (P7)")
    print("=" * 60)
    cur = metrics(make_hp(0, 0, 0))
    print(f"현행: 캠버게인 {cur['gain']:+.4f} deg/mm . 롤센터 {cur['rc']:.0f}mm . KPI {cur['kpi']:.1f}deg")
    b = optimize()
    if not b:
        print("최적해 없음")
        return
    obj, dPuy, dPuz, dPlz, m = b
    print(f"\n목표: 캠버게인 -0.020 deg/mm . 롤센터 70mm")
    print(f"최적 델타: UCA피벗 dY {dPuy:+.0f} dZ {dPuz:+.0f} . LCA피벗 dZ {dPlz:+.0f} (mm)")
    print(f"달성: 캠버게인 {m['gain']:+.4f} deg/mm . 롤센터 {m['rc']:.0f}mm . KPI {m['kpi']:.1f}deg")
    print(f"\n[suspension3d 적용 권고]")
    print(f"  UCA 인보드 피벗 Y: 120+18 -> 120+{18+dPuy:.0f}  (yi+{18+dPuy:.0f})")
    print(f"  UCA 인보드 피벗 Z: axle_z+100 -> axle_z+{100+dPuz:.0f}")
    print(f"  LCA 인보드 피벗 Z: axle_z-72 -> axle_z-{72-dPlz:.0f}")
    improved = abs(m["gain"] - (-0.02)) < abs(cur["gain"] - (-0.02)) and 40 <= m["rc"] <= 120
    print("\n검증:", "개선됨(캠버게인 목표근접·롤센터 정상범위)" if improved else "개선 미미 [!]")
    return b


if __name__ == "__main__":
    import sys, os
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    report()
