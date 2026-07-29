"""3D 기하 인식 도구 — 사진 대신 '숫자'로 모델을 파악한다 (HARNESS 규칙).

렌더 PNG를 Read해 눈으로 판단하지 않는다. build123d Compound를 받아
서브어셈블리 트리 + 각 부품의 bbox·부피, 축방향(어느 축이 최장), 접지(z_min),
전역 좌표(조상 Location 누적)를 텍스트로 리포트한다. 이걸로 배치·방향·유효성을
정확히 검증. 간섭은 interference.py, 기어 맞물림은 어서션 테스트가 담당.
"""
from __future__ import annotations
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import build123d as bd


def _leaves(node, acc, parent_loc):
    """조상 Location 누적 -> 전역좌표 리프 수집 (render.py walk와 동일 원리)."""
    if getattr(node, "children", None):
        this = parent_loc * node.location
        for ch in node.children:
            _leaves(ch, acc, this)
    else:
        acc.append(parent_loc * node)


def part_report(obj, label=""):
    b = obj.bounding_box()
    dx, dy, dz = b.size.X, b.size.Y, b.size.Z
    axis = max((("X", dx), ("Y", dy), ("Z", dz)), key=lambda t: t[1])[0]
    try:
        vol = obj.volume
    except Exception:
        vol = float("nan")
    return dict(label=label, dx=dx, dy=dy, dz=dz, axis=axis, vol=vol,
                cx=b.center().X, cy=b.center().Y, cz=b.center().Z,
                zmin=b.min.Z, zmax=b.max.Z)


def inspect(comp, name="assembly", ground_tol=5.0):
    """서브어셈블리 트리 리포트 + 유효성 체크. 반환 dict(문제 리스트 포함)."""
    print("=" * 72)
    print(f"3D 기하 인식: {name}")
    print("=" * 72)
    issues = []
    subs = comp.children if getattr(comp, "children", None) else [comp]
    total_solids = 0
    gmin = 1e9
    for sub in subs:
        acc = []
        _leaves(sub, acc, bd.Location())
        total_solids += len(acc)
        # 서브어셈블리 전역 bbox
        b = sub.bounding_box()  # sub는 이미 자기 location 포함
        badvol = sum(1 for s in acc if not (s.volume > 0))
        axis = max((("X", b.size.X), ("Y", b.size.Y), ("Z", b.size.Z)),
                   key=lambda t: t[1])[0]
        gmin = min(gmin, b.min.Z)
        print(f"[{sub.label or '?':16s}] parts={len(acc):3d}  "
              f"X[{b.min.X:6.0f},{b.max.X:6.0f}] Y[{b.min.Y:6.0f},{b.max.Y:6.0f}] "
              f"Z[{b.min.Z:6.0f},{b.max.Z:6.0f}]  최장축={axis}  무효솔리드={badvol}")
        if badvol:
            issues.append(f"{sub.label}: 무효 솔리드 {badvol}개 (부피<=0)")
    print("-" * 72)
    print(f"총 솔리드 {total_solids} . 최저점 z={gmin:.0f} (접지 기대 ~0)")
    if abs(gmin) > ground_tol and gmin > ground_tol:
        issues.append(f"접지 안 됨: 최저 z={gmin:.0f} (바닥 떠 있음)")
    print("검증:", "문제 없음" if not issues else f"{len(issues)}건 지적")
    for i in issues:
        print("  [!]", i)
    return dict(total_solids=total_solids, z_min=gmin, issues=issues)


def check_mesh(center_distances):
    """기어 맞물림: 각 (name, a_expected, a_actual) 중심거리 일치 검증."""
    print("\n[기어 맞물림 중심거리]")
    ok = True
    for name, exp, act in center_distances:
        d = abs(exp - act)
        flag = "OK" if d < 1e-6 else f"불일치 {d:.3f}"
        if d >= 1e-6:
            ok = False
        print(f"  {name:20s} 기대 {exp:8.2f}  실제 {act:8.2f}  {flag}")
    return ok


if __name__ == "__main__":
    from ev.assembly import build_vehicle
    v = build_vehicle()
    inspect(v, "vehicle_assembly")
