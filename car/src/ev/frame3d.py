"""알루미늄 프로파일 공간프레임 3D 생성기 (build123d) -> STEP.

섀시 조사 근거: 메인 사이드레일 40x80, 나머지 40x40. 볼트체결(용접X).
차량 L x W에서 래더 플로어 + 전/후 롤후프 생성. 빔=박스(프로파일 외곽).
프레임 총길이·중량은 vehicle.mass_budget과 정합.
"""
from __future__ import annotations
import build123d as bd

# 프로파일 단면 (mm): (폭, 높이, kg/m)
P4080 = (40, 80, 4.14)
P4040 = (40, 40, 2.36)


def beam(p1, p2, prof):
    """두 점을 잇는 각재 빔. prof=(w,h,_). 긴축 방향으로 박스."""
    import numpy as np
    a, b = np.array(p1, float), np.array(p2, float)
    L = float(np.linalg.norm(b - a))
    w, h, _ = prof
    box = bd.Box(L, w, h)
    # +X를 (b-a) 방향으로 회전
    d = (b - a) / L
    import math
    yaw = math.degrees(math.atan2(d[1], d[0]))
    pitch = math.degrees(math.asin(max(-1, min(1, d[2]))))
    box = bd.Rot(0, -pitch, yaw) * box
    return bd.Pos(*(a + (b - a) / 2)) * box


def build_frame(length_m=3.0, width_m=1.5, height_m=1.2, n_cross=6):
    L = length_m * 1000
    W = width_m * 1000
    H = height_m * 1000
    y = W / 2 - 20
    parts = []
    # 플로어 메인 사이드레일 2 (40x80, X방향)
    for s in (+1, -1):
        parts.append(beam((-L/2, s*y, 0), (L/2, s*y, 0), P4080))
    # 플로어 크로스멤버 (40x40, Y방향)
    for i in range(n_cross + 1):
        x = -L/2 + i * L / n_cross
        parts.append(beam((x, -y, 0), (x, y, 0), P4040))
    # 중앙 세로 (배터리/시트 분할)
    parts.append(beam((-L/2, 0, 0), (L/2, 0, 0), P4040))
    # 전/후 롤후프 (업라이트 2 + 헤더, 40x40)
    for x in (-L/2 + 300, L/2 - 300):
        parts.append(beam((x, -y, 0), (x, -y, H), P4040))
        parts.append(beam((x, y, 0), (x, y, H), P4040))
        parts.append(beam((x, -y, H), (x, y, H), P4040))
    # 루프 사이드레일 (후프 상단 연결)
    for s in (+1, -1):
        parts.append(beam((-L/2 + 300, s*y, H), (L/2 - 300, s*y, H), P4040))
    comp = bd.Compound(children=parts)
    # 총길이/중량
    import numpy as np
    tot_len = sum(1 for _ in parts)  # placeholder
    return comp


def frame_length_mass(length_m=3.0, width_m=1.5, height_m=1.2, n_cross=6):
    import numpy as np
    L, W, H = length_m*1000, width_m*1000, height_m*1000
    y = W/2 - 20
    segs = []
    for s in (+1, -1):
        segs.append((((-L/2, s*y, 0), (L/2, s*y, 0)), P4080))
    for i in range(n_cross+1):
        x = -L/2 + i*L/n_cross
        segs.append((((x, -y, 0), (x, y, 0)), P4040))
    segs.append((((-L/2, 0, 0), (L/2, 0, 0)), P4040))
    for x in (-L/2+300, L/2-300):
        segs.append((((x, -y, 0), (x, -y, H)), P4040))
        segs.append((((x, y, 0), (x, y, H)), P4040))
        segs.append((((x, -y, H), (x, y, H)), P4040))
    for s in (+1, -1):
        segs.append((((-L/2+300, s*y, H), (L/2-300, s*y, H)), P4040))
    m = 0.0; length = 0.0
    for (p1, p2), prof in segs:
        Lm = np.linalg.norm(np.array(p2)-np.array(p1))/1000
        length += Lm; m += Lm*prof[2]
    return length, m*1.20   # 체결 +20%


if __name__ == "__main__":
    import os
    comp = build_frame()
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/frame.step")
    length, mass = frame_length_mass()
    print(f"bodies {len(comp.children)} . 프레임 총길이 {length:.1f}m . 중량 {mass:.0f}kg")
    print("-> car/outputs/frame.step")
