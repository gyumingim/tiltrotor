"""차체 셸 + 시트 3D (build123d) -> STEP/PNG. 롤링 섀시가 '차'로 읽히게 하는 최소 외피.

의도: 기계부(파워트레인·서스펜션·배터리)를 가리지 않는 '오픈 롤링 섀시' 룩.
따라서 사이드 실·노즈·리어는 낮고 얇게, 지붕/도어는 없음. 색은 라벨 접두사로 결정
(render.py): PLA_* 파란 패널, SEAT_* 진한 붉은 시트.

좌표(assembly.py 준수): 길이 X(±1500), 폭 Y(±750), 지면 z=0, 축중심 z=225(AXLE_Z),
전축 x=+1050 / 후축 x=-1050, 트랙 1250. 시트 2개 y=±360.
"""
from __future__ import annotations
import build123d as bd

AXLE_Z = 225.0        # 축 높이(바퀴 반경) — 어셈블리와 정합
TRACK_HALF = 625.0    # 트랙 1250 / 2 (바퀴 y=±625)


def _cbox(lx, ly, lz, ch=0.0, at=None, edges=None):
    """챔퍼 옵션 박스. 실패 시 평면 박스로 폴백(견고성)."""
    b = bd.Box(lx, ly, lz)
    if ch > 0:
        try:
            e = edges(b) if edges else b.edges()
            b = bd.chamfer(e, ch)
        except Exception:
            b = bd.Box(lx, ly, lz)
    if at is not None:
        b = at * b
    return b


def _floorpan():
    """캐빈 플로어 팬 + 중앙 터널(척추 위 융기). 단일 솔리드로 융합."""
    pan = bd.Pos(-50, 0, AXLE_Z - 20) * bd.Box(1600, 1000, 20)     # z 195~215
    tunnel = bd.Pos(-50, 0, AXLE_Z + 25) * bd.Box(1600, 170, 90)   # z 205~295, 척추(80mm) 덮음
    fp = pan + tunnel
    fp.label = "PLA_floorpan"
    return fp


def _seat(side):
    """제대로 된 시트 형상: 쿠션 베이스 + 리클라인 등받이 + 사이드 볼스터 + 헤드레스트.
    등받이 상단 ~z=750. 진한 붉은색(SEAT_*)."""
    y0 = side * 360.0
    tag = "R" if side > 0 else "L"
    parts = []

    # 쿠션 베이스(윗모서리 챔퍼로 쿠션감)
    base = _cbox(
        440, 470, 100, ch=22,
        at=bd.Pos(70, y0, AXLE_Z + 55),                 # z 230~330
        edges=lambda b: b.edges().group_by(bd.Axis.Z)[-1],
    )
    base.label = "SEAT_base"
    parts.append(base)

    # 리클라인 등받이(뒤로 기움) — 하단 z~330, 상단 z~750
    back = bd.Box(95, 470, 450)
    try:
        back = bd.chamfer(back.edges().group_by(bd.Axis.Z)[-1], 25)  # 상단 라운드
    except Exception:
        back = bd.Box(95, 470, 450)
    back = bd.Pos(-150, y0, 555) * (bd.Rot(0, -13, 0) * back)         # 13deg 리클라인
    back.label = "SEAT_back"
    parts.append(back)

    # 사이드 볼스터(쿠션 좌우 융기 — 지지감)
    for sb in (+1, -1):
        bol = _cbox(
            430, 65, 150, ch=20,
            at=bd.Pos(60, y0 + sb * 205, AXLE_Z + 70),  # z 220~370
        )
        bol.label = "SEAT_bolster"
        parts.append(bol)

    # 헤드레스트
    hr = _cbox(80, 190, 110, ch=22, at=bd.Pos(-205, y0, 735))
    hr.label = "SEAT_headrest"
    parts.append(hr)

    seat = bd.Compound(children=parts)
    seat.label = f"SEAT_{tag}"
    return seat


def _sills():
    """낮은 사이드 실/로커 — 바퀴(y=±625)보다 안쪽·낮게(기계부 시야 확보)."""
    parts = []
    for s in (+1, -1):
        sill = _cbox(
            1560, 75, 130, ch=25,
            at=bd.Pos(-40, s * 470, AXLE_Z - 5),        # z 155~285
        )
        sill.label = "PLA_sill"
        parts.append(sill)
    return parts


def _nose():
    """낮은 프런트 카울 — 앞으로 갈수록 낮아지는 슬로프(챔퍼)."""
    nose = _cbox(
        300, 940, 190, ch=95,
        at=bd.Pos(1290, 0, AXLE_Z + 55),                # z 185~375
        edges=lambda b: b.edges().filter_by(bd.Axis.Y).group_by(bd.Axis.Z)[-1]
        .group_by(bd.Axis.X)[-1],                        # 전방 상단 모서리만 슬로프
    )
    nose.label = "PLA_nose"
    return nose


def _rear():
    """낮은 리어 패널/데크 — 뒤 상단 슬로프."""
    rear = _cbox(
        260, 940, 240, ch=90,
        at=bd.Pos(-1300, 0, AXLE_Z + 75),               # z 180~420
        edges=lambda b: b.edges().filter_by(bd.Axis.Y).group_by(bd.Axis.Z)[-1]
        .group_by(bd.Axis.X)[0],                         # 후방 상단 모서리만 슬로프
    )
    rear.label = "PLA_rear"
    return rear


def _dash():
    """시트 앞 대시/격벽(선택) — 얇은 수직 패널."""
    dash = _cbox(
        45, 900, 240, ch=45,
        at=bd.Pos(355, 0, AXLE_Z + 140),                # z 245~485, 낮춰 오픈 룩 유지
        edges=lambda b: b.edges().group_by(bd.Axis.Z)[-1],
    )
    dash.label = "PLA_dash"
    return dash


def build_body(length_m=3.0, width_m=1.5):
    """차체 셸 Compound(label='bodyshell') — 플로어팬 + 시트2 + 실/노즈/리어 + 대시."""
    parts = [_floorpan()]
    parts += [_seat(+1), _seat(-1)]
    parts += _sills()
    parts += [_nose(), _rear(), _dash()]
    comp = bd.Compound(children=parts)
    comp.label = "bodyshell"
    return comp


if __name__ == "__main__":
    import sys, os
    sys.path.insert(0, "car/src")
    from ev.render import render

    body = build_body()
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(body, "car/outputs/bodyshell.step")

    sol = body.solids()
    print("parts:", [c.label for c in body.children])
    print("solids:", len(sol), "vols>0:", all(s.volume > 0 for s in sol))
    render(build_body(), "car/outputs/bodyshell_render.png", az=48, el=20,
           title="Body shell + seats")
    print("-> car/outputs/bodyshell.step, bodyshell_render.png")
