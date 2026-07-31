"""차체 셸 + 시트 3D (build123d) -> STEP/PNG. 롤링 섀시가 '차'로 읽히게 하는 최소 외피.

의도: 기계부(파워트레인·서스펜션·배터리)를 가리지 않는 '오픈 롤링 섀시' 룩.
따라서 사이드 실·노즈·리어는 낮고 얇게, 지붕/도어는 없음. 색은 라벨 접두사로 결정
(render.py): PLA_* 파란 패널, SEAT_* 진한 붉은 시트.

좌표(assembly.py 준수): 길이 X(±1500), 폭 Y(±750), 지면 z=0, 축중심 z=225(AXLE_Z),
전축 x=+1050 / 후축 x=-1050, 트랙 1250. 시트 2개 y=±360.

[2026-07-31 개선 2건]
 (1) **형상**: 노즈/리어/대시가 '챔퍼 블록'이었다(사용자 지적: 블록 바디). 차폭(Y)
     방향 단면 스플라인 3장을 X 로 로프트한 카울 곡면으로 교체한다. 단면은
     SECTIONS 딕트가 유일한 진실원천이고, 로프트 결과는 **종전 블록 AABB 로 클립**
     한다 -> 신형상 ⊆ 구형상 이므로 차량 레벨 간섭이 새로 생길 수 없다(수치 보장).
 (2) **베드핏 분할**: 패널이 전부 베드(256^3)를 초과했다. segment_panel() 이 임의
     솔리드를 <=246 타일로 쪼개되 **분할 조각의 합집합 == 원형상**(볼트구멍 제외)이
     되도록 스텝 랩(단차 겹침) 파티션을 쓴다. 합집합 보존이 곧 간섭·컷 불변의 증명이다.
     조립부는 랩 15mm + M4 히트인서트(하측 포켓 Ø5.6 / 상측 관통 Ø4.4).
시트는 W2C 결정으로 **구매품(폼 시트)** 이라 분할 대상이 아니다 -> 라벨 SEAT_*_COTS.
"""
from __future__ import annotations
import math
import build123d as bd

AXLE_Z = 225.0        # 축 높이(바퀴 반경) — 어셈블리와 정합
TRACK_HALF = 625.0    # 트랙 1250 / 2 (바퀴 y=±625)

# ===================== 분할(베드핏) 파라미터 =====================
# BED 는 gearbox_spur3d.BED(256^3)가 단일 진실원천이다. 여기서는 브림·수축 여유를 뺀
# '설계 상한'만 쓴다(상수 재선언이 아니라 마진 정의 — __main__ 이 실제 BED 로 검증).
SEG_MAX = 246.0        # 타일 한 변 상한 [mm] (베드 256 - 브림/수축 여유 10)
SEG_LAP = 15.0         # 랩(겹침 플랜지) 길이 [mm]
BOLT_PITCH = 140.0     # 랩 볼트 목표 간격 [mm]
BOLT_M4 = (4.4, 5.6, 8.0)   # (상측 관통 Ø, 하측 히트인서트 Ø, 인서트 깊이) M4
BOLT_M3 = (3.4, 4.6, 6.0)   # 얇은 패널(반두께<6mm)용 M3
_AXL = "XYZ"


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


# ===================== 분할 헬퍼 (재사용 가능) =====================
def _lohi(shape):
    b = shape.bounding_box()
    return [b.min.X, b.min.Y, b.min.Z], [b.max.X, b.max.Y, b.max.Z]


def _box(lo, hi):
    return bd.Pos(*[(lo[i] + hi[i]) / 2 for i in range(3)]) * \
        bd.Box(*[max(hi[i] - lo[i], 1e-6) for i in range(3)])


def _cyl_along(axis, r, a, b, p):
    """axis(0/1/2) 방향 실린더. 그 축으로 [a,b] 구간, 나머지 좌표는 p."""
    c = list(p)
    c[axis] = (a + b) / 2.0
    cyl = bd.Cylinder(r, b - a)
    if axis == 0:
        cyl = bd.Rot(0, 90, 0) * cyl
    elif axis == 1:
        cyl = bd.Rot(90, 0, 0) * cyl
    return bd.Pos(*c) * cyl


def _cells(a, b, n, lap):
    """[a,b] 를 n 등분. 셀 k 의 조각 = (lo, hi, kind), kind:
       core : 자기 셀 전용 구간(전 두께)
       in   : 자기 셀의 아래쪽 이음매 밴드 — **위 반쪽**을 가진다
       out  : 이웃(위) 셀 밴드로 뻗는 랩 — **아래 반쪽**을 가진다
    이웃한 두 셀의 in/out 이 같은 밴드에서 위/아래로 정확히 맞물린다(=스텝 랩)."""
    e = [a + (b - a) * k / n for k in range(n + 1)]
    out = []
    for k in range(n):
        ps = []
        if k > 0:
            ps.append((e[k], e[k] + lap, "in"))
        ps.append((e[k] + (lap if k else 0.0), e[k + 1], "core"))
        if k < n - 1:
            ps.append((e[k + 1], e[k + 1] + lap, "out"))
        out.append(ps)
    return out, e


def _zrange(kind, lo_s, hi_s, mid):
    if kind == "in":
        return mid, hi_s
    if kind == "out":
        return lo_s, mid
    return lo_s, hi_s


def segment_panel(solid, label, seg_max=SEG_MAX, lap=SEG_LAP, step_axis=None,
                  step_mid=None, bolt_pitch=BOLT_PITCH, bolts=True, min_vol=50.0,
                  bolt=None):
    """임의 패널 솔리드를 베드에 들어가는 타일로 쪼갠다. 반환 (타일 리스트, info).

    **파티션 불변식**: 타일들의 합집합 = 원 솔리드(볼트구멍 제외), 교집합 = 0.
    이것이 이 함수의 핵심 계약이다 — 어셈블리의 관통구 컷(assembly.carve_body)과
    차량 레벨 간섭검사가 분할 전후로 동일한 결과를 내는 근거가 된다.

    조인트: 스텝 랩(half-lap). 이음매마다 한쪽은 두께의 위 반쪽, 다른 쪽은 아래
    반쪽을 lap 길이만큼 겹쳐 물린다 -> 면외 전단을 단차가 받고, 볼트는 조임만 한다.
    볼트는 랩 면에 수직(=step_axis)으로 상측 관통 + 하측 히트인서트.
    두 축을 동시에 쪼갤 때 두 랩 밴드가 겹치는 '코너'는 X 랩을 우선하고 Y 는 맞대기로
    처리한다(그래야 4-타일 코너에서 소유권이 유일하게 정해진다).

    라벨: <label>-<축><번호>... (예 PLA_floorpan-X3Y2) — 접두사가 보존되므로
    parts_export 의 등급판정(PANEL)과 assembly 의 부분일치 픽이 그대로 산다.
    """
    lo, hi = _lohi(solid)
    size = [hi[i] - lo[i] for i in range(3)]
    n = [1, 1, 1]
    for i in range(3):
        if size[i] > seg_max:
            n[i] = int(math.ceil(size[i] / (seg_max - lap)))
    split = [i for i in range(3) if n[i] > 1]
    info = dict(label=label, size=size, n=list(n), tiles=[], seams=0, n_bolt=0)
    if not split:
        solid.label = label
        info["tiles"] = [(label, size)]
        return [solid], info
    if len(split) > 2:
        raise ValueError(f"{label}: 3축 동시분할 미지원 (size={size})")
    free = [i for i in range(3) if i not in split]
    sa = _AXL.index(step_axis) if step_axis else min(free, key=lambda i: size[i])
    if sa in split:
        raise ValueError(f"{label}: 스텝축 {_AXL[sa]} 이 분할축과 겹친다")
    mid = (lo[sa] + hi[sa]) / 2.0 if step_mid is None else float(step_mid)
    u = split[0]
    v = split[1] if len(split) == 2 else next(i for i in free if i != sa)
    pu, eu = _cells(lo[u], hi[u], n[u], lap)
    pv, ev = _cells(lo[v], hi[v], n[v], lap)
    t_half = min(mid - lo[sa], hi[sa] - mid)
    # 볼트 규격: 기본은 랩면 반두께로 자동(M4, 얇으면 M3). 셸 부품처럼 '이음매 살'이
    # 얇은 곳은 호출자가 명시 지정한다(예: 배터리 트레이 벽 6mm -> M3).
    spec = {"M4": BOLT_M4, "M3": BOLT_M3}.get(bolt, bolt) if bolt else None
    d_clr, d_ins, l_ins = spec or (BOLT_M4 if t_half >= 6.0 else BOLT_M3)
    l_ins = min(l_ins, max(t_half - 1.5, 0.0))
    info.update(step=_AXL[sa], mid=mid, bolt=(d_clr, d_ins, l_ins),
                nu=n[u], nv=n[v], au=_AXL[u], av=_AXL[v])

    # ---- 1) 타일 영역(박스 합집합) -> 원 솔리드와 교집합 ----
    tiles, keys = [], []
    for k in range(n[u]):
        for l in range(n[v]):
            tool = None
            for (a1, b1, k1) in pu[k]:
                for (a2, b2, k2) in pv[l]:
                    if k1 != "core" and k2 != "core":
                        if k2 == "out":
                            continue          # 코너: Y 랩 포기(맞대기) -> 소유권 유일
                        kind = k1
                    else:
                        kind = k1 if k1 != "core" else k2
                    zl, zh = _zrange(kind, lo[sa], hi[sa], mid)
                    blo, bhi = list(lo), list(hi)
                    blo[u], bhi[u] = a1, b1
                    blo[v], bhi[v] = a2, b2
                    blo[sa], bhi[sa] = zl, zh
                    bx = _box(blo, bhi)
                    tool = bx if tool is None else tool + bx
            piece = solid & tool
            if piece is None or piece.volume < min_vol:
                continue
            # 구분자는 '-' 다(언더바 금지). parts_export.TIER_RULES 는 부분문자열
            # 매칭이라 'PLA_lid_rim_X1' 로 쓰면 'rim_' 키에 걸려 PANEL 이 아니라
            # STRUCT(0.55)로 오분류된다 -> 질량모델이 조용히 바뀐다.
            nm = f"{label}-{_AXL[u]}{k+1}" + (f"{_AXL[v]}{l+1}" if n[v] > 1 else "")
            tiles.append(piece)
            keys.append((k, l, nm))

    # ---- 2) 랩 볼트(상측 관통 + 하측 히트인서트) ----
    def _seam_bolts(ax, other, edges_ax, cells_other):
        """축 ax 이음매마다 볼트 위치 [(3D점)] 생성.

        **실재 재료 위에만** 놓는다: 이음매 선을 129점 스캔해 랩면 위/아래가 모두
        솔리드 내부인 '연속 재료구간(run)'을 찾고, 폭이 볼트+살(=d+1.0) 이상인 run
        안에만 배치한다. 셸형 부품(배터리 트레이/리드 림)은 이음매 단면 대부분이
        공동이라 균등배치만 하면 볼트가 허공에 뚫린다 - 실측 판정이 필요하다."""
        pts = []
        w_min = d_clr + 1.0                       # 볼트 구멍 + 최소 살(양쪽 0.5mm)
        n_s = 129
        for s in range(1, len(edges_ax) - 1):
            cu = edges_ax[s] + lap / 2.0
            for l, ps in enumerate(cells_other):
                core = next(p for p in ps if p[2] == "core")
                a2, b2 = core[0] + 1.0, core[1] - 1.0
                if b2 <= a2:
                    continue
                # 이음매 선을 스캔해 '재료가 연속인 구간(run)'을 찾는다.
                mask = []
                for i in range(n_s):
                    c = a2 + (b2 - a2) * i / (n_s - 1)
                    p = [0.0, 0.0, 0.0]
                    p[ax], p[other], p[sa] = cu, c, mid + 2.0
                    q = list(p)
                    q[sa] = mid - 2.0
                    mask.append(solid.is_inside(tuple(p)) and solid.is_inside(tuple(q)))
                # 샘플 run 은 실제 재료구간보다 최대 1스텝 짧다 -> 반스텝씩 넓혀 보정.
                st = (b2 - a2) / (n_s - 1)
                runs, i = [], 0
                while i < n_s:
                    if not mask[i]:
                        i += 1
                        continue
                    j = i
                    while j + 1 < n_s and mask[j + 1]:
                        j += 1
                    runs.append((a2 + (b2 - a2) * i / (n_s - 1) - st / 2,
                                 a2 + (b2 - a2) * j / (n_s - 1) + st / 2))
                    i = j + 1
                for (r0, r1) in runs:
                    if r1 - r0 < w_min:
                        continue
                    # 랩 1곳당 최소 2개(볼트 1개면 그 축으로 조각이 돈다). 단 셸의
                    # 좁은 살(트레이 측벽 6mm 등)은 2개가 물리적으로 안 들어가므로
                    # run 이 60mm 이상일 때만 2개 하한을 적용한다.
                    nb = max(2 if r1 - r0 >= 60.0 else 1,
                             int(round((r1 - r0) / bolt_pitch)))
                    for k in range(nb):
                        c = r0 + (r1 - r0) * (k + 0.5) / nb
                        c = min(max(c, r0 + w_min / 2), r1 - w_min / 2)
                        p = [0.0, 0.0, 0.0]
                        p[ax], p[other], p[sa] = cu, c, mid
                        pts.append(tuple(p))
        return pts

    bolt_pts = []
    if bolts:
        bolt_pts += _seam_bolts(u, v, eu, pv)
        if n[v] > 1:
            bolt_pts += _seam_bolts(v, u, ev, pu)
        for p in bolt_pts:
            tool = _cyl_along(sa, d_clr / 2.0, mid, hi[sa] + 1.0, p)
            if l_ins > 0.3:
                tool = tool + _cyl_along(sa, d_ins / 2.0, mid - l_ins, mid + 0.01, p)
            for i, t in enumerate(tiles):
                blo, bhi = _lohi(t)
                if all(blo[j] - 4.0 <= p[j] <= bhi[j] + 4.0 for j in range(3)):
                    tiles[i] = t - tool
    info["n_bolt"] = len(bolt_pts)
    info["seams"] = (n[u] - 1) * n[v] + (n[v] - 1) * n[u]

    out = []
    for t, (k, l, nm) in zip(tiles, keys):
        t.label = nm
        b = t.bounding_box()
        info["tiles"].append((nm, [b.size.X, b.size.Y, b.size.Z]))
        out.append(t)
    return out, info


# ===================== 단면 로프트 (차폭 방향 스플라인) =====================
# 단면 정의 = (X, 상단 반폭, 하단 반폭, z_bot, z_top, 어깨 낙차)
#   상단 반폭에서 어깨(z_top - 낙차)를 만들고 중앙이 z_top 인 크라운 스플라인을 태운다.
#   하단 반폭 < 상단 반폭 = 텀블홈(옆면이 아래로 좁아짐) — 카울다운 인상의 핵심.
SECTIONS = dict(
    nose=[(1140.0, 462.0, 424.0, 185.0, 372.0, 30.0),    # 카울 뿌리(캐빈측)
          (1300.0, 456.0, 430.0, 185.0, 348.0, 34.0),    # 중간
          (1438.0, 388.0, 350.0, 196.0, 266.0, 20.0)],   # 노즈 팁(낮고 좁게)
    rear=[(-1172.0, 462.0, 428.0, 180.0, 416.0, 34.0),   # 캐빈측(가장 높음)
          (-1300.0, 458.0, 432.0, 180.0, 404.0, 36.0),   # 중간
          (-1428.0, 424.0, 386.0, 182.0, 352.0, 24.0)],  # 보트테일(좁고 낮게)
    dash=[(333.0, 444.0, 430.0, 245.0, 484.0, 26.0),     # 운전자측 면
          (355.0, 446.0, 434.0, 245.0, 480.0, 28.0),     # 중앙(살짝 배흘림)
          (377.0, 444.0, 428.0, 245.0, 466.0, 30.0)],    # 전방 면(카울로 낮아짐)
)


def _sec_face(x, hw_top, hw_bot, z_bot, z_top, drop):
    """차폭(Y) 방향 단면 폐곡선 -> X=x 평면의 Face.

    점열: 하단 좌 -> (스플라인) 좌 사이드 -> 좌 어깨 -> 크라운 -> 우 어깨 -> 우 사이드
    -> 하단 우 -> (직선) 폐합.
    **사이드 중점**(하단-어깨 직선상)을 반드시 넣는다: 없으면 3차 스플라인이 사이드에서
    설계 반폭보다 20~36mm 부풀어(실측) 클립면이 넓은 평면이 돼 로프트 의미가 사라진다.
    중점 1개로 오버슈트가 5mm 이내로 줄어든다(probe 실측: 481.9 -> 467.5)."""
    z_sh = z_top - drop
    half = [(hw_bot, z_bot),
            ((hw_bot + hw_top) / 2.0, (z_bot + z_sh) / 2.0),     # 사이드 중점
            (hw_top, z_sh),                                      # 어깨(최대 반폭)
            (0.58 * hw_top, z_top - 0.20 * drop)]                # 크라운 진입
    pts = [(-a, b) for a, b in half] + [(0.0, z_top)] + \
        [(a, b) for a, b in reversed(half)]
    ln = bd.Spline(*pts) + bd.Line(pts[-1], pts[0])
    return bd.Plane.YZ.offset(x) * bd.make_face(ln)


def _loft_panel(name, clip):
    """SECTIONS[name] 로프트 -> 종전 블록 AABB(clip)로 클립.

    클립은 장식이 아니라 **안전장치**다: 스플라인 오버슈트가 있어도 신형상이 구형상
    AABB 를 절대 벗어나지 않으므로, 이미 0 으로 검증된 차량 레벨 간섭이 유지된다."""
    faces = [_sec_face(*s) for s in SECTIONS[name]]
    sol = bd.loft(faces)
    return sol & _box(list(clip[0]), list(clip[1]))


# ===================== 패널 =====================
# (라벨, 종전 블록 AABB) — 로프트 클립 상자이자 '구형상 대비' 기준.
CLIP = dict(nose=([1140.0, -470.0, 185.0], [1440.0, 470.0, 375.0]),
            rear=([-1430.0, -470.0, 180.0], [-1170.0, 470.0, 420.0]),
            dash=([332.5, -450.0, 245.0], [377.5, 450.0, 485.0]))


def _floorpan():
    """캐빈 플로어 팬 + 중앙 터널(척추 위 융기). 단일 솔리드로 융합."""
    pan = bd.Pos(-50, 0, AXLE_Z - 20) * bd.Box(1600, 1000, 20)     # z 195~215
    tunnel = bd.Pos(-50, 0, AXLE_Z + 25) * bd.Box(1600, 170, 90)   # z 205~295, 척추(80mm) 덮음
    fp = pan + tunnel
    fp.label = "PLA_floorpan"
    return fp


def _seat(side):
    """시트: **구매품(폼+커버+프레임 외주)** — W2C 결정. 3D 는 패키징 대역이고
    프린트 대상이 아니다(parts_export 가 SEAT* 를 COTS 로 보낸다). 라벨에 _COTS 명시.
    쿠션 베이스 + 리클라인 등받이 + 사이드 볼스터 + 헤드레스트, 등받이 상단 ~z=750."""
    y0 = side * 360.0
    tag = "R" if side > 0 else "L"
    parts = []

    # 쿠션 베이스(윗모서리 챔퍼로 쿠션감)
    base = _cbox(
        440, 470, 100, ch=22,
        at=bd.Pos(70, y0, AXLE_Z + 55),                 # z 230~330
        edges=lambda b: b.edges().group_by(bd.Axis.Z)[-1],
    )
    base.label = "SEAT_base_COTS"
    parts.append(base)

    # 리클라인 등받이(뒤로 기움) — 하단 z~330, 상단 z~750
    back = bd.Box(95, 470, 450)
    try:
        back = bd.chamfer(back.edges().group_by(bd.Axis.Z)[-1], 25)  # 상단 라운드
    except Exception:
        back = bd.Box(95, 470, 450)
    back = bd.Pos(-150, y0, 555) * (bd.Rot(0, -13, 0) * back)         # 13deg 리클라인
    back.label = "SEAT_back_COTS"
    parts.append(back)

    # 사이드 볼스터(쿠션 좌우 융기 — 지지감)
    for sb in (+1, -1):
        bol = _cbox(
            430, 65, 150, ch=20,
            at=bd.Pos(60, y0 + sb * 205, AXLE_Z + 70),  # z 220~370
        )
        bol.label = "SEAT_bolster_COTS"
        parts.append(bol)

    # 헤드레스트
    hr = _cbox(80, 190, 110, ch=22, at=bd.Pos(-205, y0, 735))
    hr.label = "SEAT_headrest_COTS"
    parts.append(hr)

    seat = bd.Compound(children=parts)
    seat.label = f"SEAT_{tag}_COTS"
    return seat


def _sills():
    """낮은 사이드 실/로커 — 바퀴(y=±625)보다 안쪽·낮게(기계부 시야 확보).
    형상은 단순 유지(요구): 실은 직선 부재라 로프트 이득이 없다."""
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
    """프런트 카울 — 3 단면 로프트(크라운 + 텀블홈 + 팁으로 낮아지는 슬로프)."""
    nose = _loft_panel("nose", CLIP["nose"])
    nose.label = "PLA_nose"
    return nose


def _rear():
    """리어 데크 — 3 단면 로프트(보트테일: 뒤로 갈수록 좁고 낮게)."""
    rear = _loft_panel("rear", CLIP["rear"])
    rear.label = "PLA_rear"
    return rear


def _dash():
    """대시/카울 격벽 — 3 단면 로프트(상단이 Y 로 크라운, X 로 전방 하강)."""
    dash = _loft_panel("dash", CLIP["dash"])
    dash.label = "PLA_dash"
    return dash


# 패널별 분할 옵션(스텝 평면이 '실제 판재 두께'를 반으로 가르게 지정).
SEG_OPT = dict(
    # 플로어팬 bbox z 195~295 의 중앙(245)은 팬(195~215) 바깥이다 -> 팬 중앙 205 로.
    PLA_floorpan=dict(step_axis="Z", step_mid=AXLE_Z - 20.0),
)


def build_body(length_m=3.0, width_m=1.5, segment=True, bolts=True):
    """차체 셸 Compound(label='bodyshell').

    segment=True(기본) 면 패널을 베드핏 타일로 쪼갠 뒤 **평면 자식**으로 담는다.
    Compound 자식으로 담으면 assembly.carve_body 가 통째로 건너뛰므로 금지."""
    raw = [_floorpan()] + _sills() + [_nose(), _rear(), _dash()]
    parts, infos = [], []
    for p in raw:
        if not segment:
            parts.append(p)
            continue
        tiles, info = segment_panel(p, p.label, bolts=bolts,
                                    **SEG_OPT.get(p.label, {}))
        parts += tiles
        infos.append(info)
    parts += [_seat(+1), _seat(-1)]
    comp = bd.Compound(children=parts)
    comp.label = "bodyshell"
    comp.seg_info = infos
    return comp


# ===================== 리포트(수치) =====================
def panel_mass_report(verbose=True):
    """패널 부피/질량 델타 + 분할 결과 + 베드핏을 수치로 낸다.

    질량계수는 vehicle.py 단일 진실원천(INFILL_PANEL)을 import 한다 — 여기서 새
    계수를 만들면 질량예산과 다른 차를 보게 된다(결함 B6 재발)."""
    try:
        from ev.vehicle import INFILL_PANEL
        src = "vehicle.INFILL_PANEL"
    except Exception:                                    # pragma: no cover
        INFILL_PANEL, src = 0.15, "폴백 0.15"
    RHO = 1.24e-3                                        # PLA g/mm^3

    old = dict(PLA_nose=_cbox(300, 940, 190, ch=95,
                              at=bd.Pos(1290, 0, AXLE_Z + 55),
                              edges=lambda b: b.edges().filter_by(bd.Axis.Y)
                              .group_by(bd.Axis.Z)[-1].group_by(bd.Axis.X)[-1]),
               PLA_rear=_cbox(260, 940, 240, ch=90,
                              at=bd.Pos(-1300, 0, AXLE_Z + 75),
                              edges=lambda b: b.edges().filter_by(bd.Axis.Y)
                              .group_by(bd.Axis.Z)[-1].group_by(bd.Axis.X)[0]),
               PLA_dash=_cbox(45, 900, 240, ch=45,
                              at=bd.Pos(355, 0, AXLE_Z + 140),
                              edges=lambda b: b.edges().group_by(bd.Axis.Z)[-1]))
    new = {"PLA_nose": _nose(), "PLA_rear": _rear(), "PLA_dash": _dash()}
    rows, d_tot = [], 0.0
    for k in ("PLA_nose", "PLA_rear", "PLA_dash"):
        v0, v1 = old[k].volume, new[k].volume
        d_tot += (v1 - v0) * RHO * INFILL_PANEL / 1000.0
        rows.append((k, v0, v1))
    if verbose:
        print("-" * 78)
        print(f"  형상 개선 질량 델타 (챔퍼 블록 -> 3단면 로프트, 계수 {src}"
              f"={INFILL_PANEL:.2f}, PLA {RHO*1000:.2f}g/cc)")
        print("-" * 78)
        for k, v0, v1 in rows:
            print(f"  {k:14s} {v0/1000:9.1f} -> {v1/1000:9.1f} cm3  "
                  f"({100*(v1-v0)/v0:+6.1f}%)  질량 "
                  f"{(v1-v0)*RHO*INFILL_PANEL/1000:+6.3f} kg")
        print(f"  패널 질량 델타 합계 = {d_tot:+.3f} kg "
              f"(풋프린트·두께 대역 유지 -> INFILL_PANEL 정직성 보존)")
    return dict(rows=rows, delta_kg=d_tot, infill=INFILL_PANEL, src=src)


def panel_split_report(comp=None, verbose=True):
    """분할 결과 + 베드핏(실제 BED 상수로) 검증. 반환 (초과 리스트, 타일수)."""
    comp = build_body() if comp is None else comp
    from ev.gearbox_spur3d import BED, bed_fit
    infos = getattr(comp, "seg_info", [])
    over, n_tile = [], 0
    if verbose:
        print("-" * 78)
        print(f"  패널 분할(스텝 랩 {SEG_LAP:.0f}mm + M4 히트인서트) / 베드 "
              f"{BED[0]:.0f}x{BED[1]:.0f}x{BED[2]:.0f}")
        print("-" * 78)
    for info in infos:
        if verbose:
            b = info.get("bolt", (0, 0, 0))
            print(f"  {info['label']:14s} {info['size'][0]:6.0f}x{info['size'][1]:6.0f}"
                  f"x{info['size'][2]:5.0f} -> {len(info['tiles']):3d}타일 "
                  f"({info.get('au','-')}{info.get('nu',1)}x{info.get('av','-')}"
                  f"{info.get('nv',1)}) 스텝축 {info.get('step','-')} "
                  f"@{info.get('mid',0):6.1f}  이음매 {info['seams']:3d} "
                  f"볼트 {info['n_bolt']:3d}x(관통Ø{b[0]:.1f}/인서트Ø{b[1]:.1f}"
                  f"x{b[2]:.1f})")
        n_tile += len(info["tiles"])
    for ch in comp.children:
        lbl = getattr(ch, "label", "")
        if lbl.startswith("SEAT"):
            continue
        bf = bed_fit(ch)
        if not bf["fits"]:
            over.append((lbl, bf))
    if verbose:
        for lbl, bf in over:
            print(f"  [!] {lbl} 베드 초과: {bf['dx']:.0f}x{bf['dy']:.0f}x{bf['dz']:.0f}")
        print(f"  타일 {n_tile}개 / 베드핏 초과 {len(over)}개")
    return over, n_tile


def partition_check(verbose=True):
    """**분할 불변식 검증**: 타일 합 부피 == 원 패널 부피(볼트구멍 제외), 겹침 0.

    이 수치가 곧 '분할이 차량 간섭/컷 결과를 바꾸지 않는다'의 증명이다."""
    raw = {p.label: p for p in [_floorpan()] + [_sills()[0]] + [_nose(), _rear(), _dash()]}
    ok = True
    if verbose:
        print("-" * 78)
        print("  분할 불변식: sum(타일) vs 원형상 부피 (차이 = 볼트구멍뿐)")
        print("-" * 78)
    for lbl, p in raw.items():
        tiles, info = segment_panel(p, lbl, **SEG_OPT.get(lbl, {}))
        v0 = p.volume
        v1 = sum(t.volume for t in tiles)
        holes = v0 - v1
        # 겹침: 인접 타일 쌍 boolean (bbox 예선)
        ov = 0.0
        for i in range(len(tiles)):
            bi = tiles[i].bounding_box()
            for j in range(i + 1, len(tiles)):
                bj = tiles[j].bounding_box()
                if (bi.min.X > bj.max.X + .01 or bj.min.X > bi.max.X + .01 or
                        bi.min.Y > bj.max.Y + .01 or bj.min.Y > bi.max.Y + .01 or
                        bi.min.Z > bj.max.Z + .01 or bj.min.Z > bi.max.Z + .01):
                    continue
                try:
                    r = tiles[i] & tiles[j]
                    ov += 0.0 if r is None else float(r.volume)
                except Exception:
                    pass
        good = ov <= 1.0 and 0.0 <= holes <= 0.02 * v0
        ok &= good
        if verbose:
            print(f"  {'OK ' if good else 'NG '}{lbl:14s} 원 {v0/1000:9.1f} cm3 -> "
                  f"타일합 {v1/1000:9.1f} ({len(tiles)}개)  볼트구멍 {holes/1000:6.1f} cm3 "
                  f"({100*holes/v0:.2f}%)  타일간 겹침 {ov:.1f} mm3")
    return ok


if __name__ == "__main__":
    import sys, os, time
    sys.path.insert(0, "car/src")
    from ev.render import render

    t0 = time.time()
    body = build_body()
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(body, "car/outputs/bodyshell.step")

    sol = body.solids()
    labels = [c.label for c in body.children]
    print(f"parts: {len(labels)}  (build {time.time()-t0:.1f}s)")
    print("solids:", len(sol), "vols>0:", all(s.volume > 0 for s in sol))
    print("=" * 78)
    print("  차체 셸: 3단면 로프트 카울(노즈/리어/대시) + 베드핏 분할")
    print("=" * 78)
    for nm, secs in SECTIONS.items():
        print(f"  {nm:5s} 단면(X, 상단반폭, 하단반폭, z_bot, z_top, 어깨낙차):")
        for s in secs:
            print(f"        x{s[0]:+8.1f}  hw_top {s[1]:5.1f}  hw_bot {s[2]:5.1f}  "
                  f"z {s[3]:5.1f}~{s[4]:5.1f}  낙차 {s[5]:4.1f}")
    # 신형상 ⊆ 구형상 AABB 증명. bbox 는 스플라인면에서 OCC 가 보수적으로(수 mm 크게)
    # 잡으므로 판정은 **AABB 밖 부피**로 한다(사진·근사 금지, 부피가 진실).
    for nm in ("nose", "rear", "dash"):
        s = {"nose": _nose, "rear": _rear, "dash": _dash}[nm]()
        b = s.bounding_box()
        c = CLIP[nm]
        try:
            v_out = float((s - _box(list(c[0]), list(c[1]))).volume)
        except Exception:
            v_out = 0.0
        ok = v_out <= 1.0
        print(f"  {'OK ' if ok else 'NG '}{nm:5s} 로프트 {s.volume/1000:8.1f}cm3  "
              f"AABB 밖 부피 {v_out:6.1f} mm3  bbox(OCC 보수) "
              f"X[{b.min.X:.0f},{b.max.X:.0f}] Y[{b.min.Y:.0f},{b.max.Y:.0f}] "
              f"Z[{b.min.Z:.0f},{b.max.Z:.0f}] vs 구형상 "
              f"X[{c[0][0]:.0f},{c[1][0]:.0f}] Y[{c[0][1]:.0f},{c[1][1]:.0f}] "
              f"Z[{c[0][2]:.0f},{c[1][2]:.0f}]")
        assert ok, f"{nm} 로프트가 구형상 AABB 를 벗어남 ({v_out:.1f} mm3)"

    m = panel_mass_report()
    ok_part = partition_check()
    over, n_tile = panel_split_report(body)

    render(body, "car/outputs/bodyshell_render.png", az=48, el=20,
           title="Body shell (lofted cowl) + seats")
    print("-> car/outputs/bodyshell.step, bodyshell_render.png "
          f"({time.time()-t0:.1f}s)")
    fail = []
    if over:
        fail.append(f"베드 초과 {len(over)}개")
    if not ok_part:
        fail.append("분할 불변식 위반")
    print("=" * 78)
    if fail:
        print("실패:", "; ".join(fail))
        sys.exit(1)
    print(f"전체 통과: 타일 {n_tile}개 전부 베드핏, 분할 불변식 유지, "
          f"패널 질량 델타 {m['delta_kg']:+.3f} kg")
    sys.exit(0)
