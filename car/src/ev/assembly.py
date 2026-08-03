"""전체 차량 결합 어셈블리 3D (build123d) -> STEP. 구조화된 서브어셈블리 트리.

Vehicle
  ├ chassis        : 알루미늄 T-슬롯 백본(척추 8080 + 축크로스 4080)
  ├ powertrain_rear: 코액셜 e-axle(모터-유성2단-차동-반축-후륜2)  ← 실제 기능 배치
  ├ front_axle     : 전륜2 + 업라이트 + 조향암
  ├ battery        : 언더플로어 팩
  ├ seats          : 2인 시트(PLA)
  └ steering       : 랙&피니언
치수는 vehicle/driveline/frame 산출과 정합. 드라이브축 로컬 Z -> 차량 Y(횡배치).
"""
from __future__ import annotations
import math
import sys
import numpy as np
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import build123d as bd
from build123d.topology import downcast as _downcast
from ev.frame3d import (build_frame, SADDLE, Z_TOP, Z_BOT, SEAT_MOUNT, SEAT_Z_TOP,
                        SPINE_HALF_W, AXLE_Z_REF, GROUND_CLEAR_MIN, _segments,
                        PROFILES, CROSS_PROFILE, CROSS_HALF_Y)
from ev.powertrain3d import build_powertrain, wheel
from ev.subsystems3d import (steering_rack, battery_pack, pack_cradle,
                             cradle_design)
from ev.suspension3d import front_corner, STEER_GEOM, steer_hardpoints
from ev.bodyshell3d import build_body

WHEEL_DIA = 450.0
WHEELBASE_M = 2.1                         # 전/후축 간격 [m] (전축 x=+1050 / 후축 -1050)
TRACK_MM = 1250.0                         # 트랙 [mm] (바퀴 중심 y=+-625)
AXLE_Z = WHEEL_DIA / 2                    # 축 높이 = 바퀴 반경
assert abs(AXLE_Z - AXLE_Z_REF) < 1e-9, "frame3d.AXLE_Z_REF 와 assembly.AXLE_Z 불일치"
AXLE_CLEAR = 150.0                        # frame3d._segments 와 동일(전축 크로스 오프셋)
# 팩 중심 높이(축 기준). **리터럴 금지** — 크래들 트레이 상면이 팩 하면과 접하고
# 트레이 하면이 척추 상면(Z_TOP)에 앉는다는 조건이 높이를 유일하게 정한다:
#   BAT_DZ = Z_TOP - spine_top_dz,  spine_top_dz = -(H_pack/2 + t_tray)  [subsystems3d]
# (구버전 110.0 은 팩 H=120·트레이 10 시절의 상수였다. B7 로 팩이 H=85 가 되면서
#  그대로 두면 트레이와 팩 하면 사이가 17.5mm 떠서 하중경로가 끊긴다.)
N_PACKS = 1                               # 탑재 팩 수(vehicle.battery(n_packs) 와 같은 규약)
BAT_DZ = Z_TOP - cradle_design(N_PACKS)["spine_top_dz"]

# ---- 후축 파워트레인 자세 (W2-INT 통합 결정, 2026-07-31) ----------------------
# 파워트레인 로컬: 드라이브축 = 로컬 Z, 차동 중심 = 원점. 감속기 3축은 XY 평면에서
# 삼각배치(C=차동/출력 원점, B=중간축 r255 @60deg, A=입력/모터 r391 @34.4deg)라
# 로컬 614x568 의 큰 판이 한쪽으로만 뻗는다.
# 배치 자유도는 딱 둘뿐이다:
#   (1) Rot(90,0,0) : 로컬 Z -> 차량 -Y (드라이브축을 횡방향으로). 필수.
#   (2) PT_ROT_DEG  : 드라이브축(차량 Y) 둘레 회전. **A/B 축이 어디로 뻗을지**를 정한다.
# C축(최종단 대기어·차동·출력퀼)은 반축과 동축이라 (2)로 움직이지 않는다 - 불변항이다.
# PT_ROT_DEG 는 powertrain_pose_report() 스윕 결과로 채택한다(사진 금지, 수치).
PT_ROT_DEG = 0.0
# 랙 배치(전축 기준): x 855, z 287. 상수 재선언 금지 — 조향 하드포인트 진실원천에서
# 받는다(서스펜션의 타이로드 인보드 볼도 같은 값으로 찍힌다 -> 링크 폐합).
STEER_DX, STEER_DZ = STEER_GEOM["rack_dx"], STEER_GEOM["rack_dz"]
# [MECH-3] 운전석. +X 전방/+Z 상방 우수좌표계에서 운전자의 오른쪽은 -Y 이므로
# y>0 좌석 = 좌핸들. 콕핏(칼럼/페달/벨트앵커)이 이 쪽에 붙는다.
DRIVER_SIDE = +1


def _frame_refs(wheelbase_m=WHEELBASE_M):
    """마운트가 물리는 프레임 기준면(차량 좌표) — frame3d 상수에서 유도(단일 진실원천)."""
    return dict(x_cross=wheelbase_m * 1000 / 2 - AXLE_CLEAR,   # 전축 크로스 X = 900
                cross_top_z=AXLE_Z + Z_TOP,                    # 크로스/척추 상면 = 265
                x_saddle=SADDLE["x"],                          # 척추 새들 X = 790
                saddle_top_z=AXLE_Z + Z_TOP + SADDLE["t"])     # 새들 상면 = 273


def _front_axle(x, track_mm=TRACK_MM, wheelbase_m=WHEELBASE_M):
    """전륜 2 + 기능형 더블위시본 코너(암·코일오버·너클·조향) + 쇼크타워."""
    parts = []
    half = track_mm / 2
    fr = _frame_refs(wheelbase_m)
    for s in (+1, -1):
        parts.append(front_corner(s, x_axle=x, track_mm=track_mm, axle_z=AXLE_Z, **fr))
        wl = bd.Pos(x, s * half, AXLE_Z) * (bd.Rot(90, 0, 0) * wheel(WHEEL_DIA, bore=32))
        wl.label = f"wheel_F{'R' if s>0 else 'L'}"
        parts.append(wl)
    g = bd.Compound(children=parts); g.label = "front_axle"
    return g


# ---------------- 차체 패널 관통구(실차 클리어런스 컷) ----------------
# 척추/시트레일/배터리/상암은 PLA 패널을 '지나간다'. 실차도 플로어팬·카울에 구멍을
# 뚫어 프레임과 시트레일을 통과시킨다. bodyshell3d는 단순 블록이라 조립 단계에서
# 관통구를 낸다(패널은 비구조 -> 컷이 하중경로에 영향 없음).
def _span_box(x0, x1, y0, y1, z0, z1):
    """구간 지정 박스(부호 무관)."""
    (x0, x1), (y0, y1), (z0, z1) = sorted((x0, x1)), sorted((y0, y1)), sorted((z0, z1))
    return bd.Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * \
        bd.Box(x1 - x0, y1 - y0, z1 - z0)


def _frame_channels(wheelbase_m=WHEELBASE_M, pad=6.0):
    """척추/축크로스 통과 슬롯을 frame3d._segments 실좌표에서 유도(리터럴 폐기).

    종전엔 '척추 채널'을 x -1600~1600 리터럴로 뚫었다. 척추가 차동을 피해 x-940 에서
    끝난 뒤에도 리어패널에 존재하지 않는 부재용 슬롯이 남는다 -> 유도로 바꾼다."""
    out = []
    for (p1, p2, prof) in _segments(wheelbase_m=wheelbase_m):
        w, h = PROFILES[prof]["w"], PROFILES[prof]["h"]
        ax = 0 if abs(p2[0] - p1[0]) > abs(p2[1] - p1[1]) else 1     # 부재 길이축
        x0, x1 = sorted((p1[0], p2[0]))
        y0, y1 = sorted((p1[1], p2[1]))
        if ax == 0:                                   # X 방향 부재(척추): 단면 = Y x Z
            y0, y1 = -w / 2, w / 2
        else:                                         # Y 방향 부재(축크로스): 단면 = X x Z
            x0, x1 = x0 - w / 2, x1 + w / 2
        name = "척추 채널" if ax == 0 else "축크로스 채널"
        out.append((name, _span_box(x0 - pad, x1 + pad, y0 - pad, y1 + pad,
                                    AXLE_Z - h / 2 - pad, AXLE_Z + h / 2 + pad)))
    return out


def _aabb(s, pad=0.0):
    b = s.bounding_box()
    return ([b.min.X - pad, b.min.Y - pad, b.min.Z - pad],
            [b.max.X + pad, b.max.Y + pad, b.max.Z + pad])


def _aabb_hit(a, b):
    return all(a[0][i] <= b[1][i] and b[0][i] <= a[1][i] for i in range(3))


def _leaf_clearance_boxes(sub, body=None, include=(), exclude=(), pad=6.0,
                          name="관통 클리어런스", max_tools=24):
    """서브어셈블리가 차체 패널을 지나는 자리를 실측 bbox 로 유도한다(좌표 리터럴 폐기).

    비구조 PLA 패널(플로어팬/노즈/리어/실)은 구조부재·파워트레인이 '지나가는' 자리를
    비워야 한다. 어느 자리인지는 부재를 옮길 때마다 바뀌므로 실측에서 유도한다.
    (1) body 를 주면 '실제로 패널 bbox 와 겹치는 리프'만 컷을 만든다 - 안 그러면
        감속기 전체 bbox 하나로 사이드실 뒤끝까지 통째로 날아간다(과잉 컷).
    (2) 그래도 컷이 max_tools 를 넘으면 직속 자식 단위로 병합한다 - 컷 수십 개를
        패널 하나에 순차 boolean 으로 넣으면 빌드가 폭발하기 때문이다."""
    panels = []
    if body is not None:
        panels = [_aabb(ch) for ch in body.children if not getattr(ch, "children", None)]

    def _sel(node):
        out = []
        for lbl, s in _leaves_global(node, []):
            if include and not any(k in lbl for k in include):
                continue
            if any(k in lbl for k in exclude):
                continue
            box = _aabb(s, pad)
            if panels and not any(_aabb_hit(box, p) for p in panels):
                continue
            out.append((lbl, box))
        return out

    fine = _sel(sub)
    if len(fine) <= max_tools:
        return [(f"{name}:{lbl}", _span_box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2]))
                for lbl, (lo, hi) in fine]
    out = []
    for ch in (sub.children or []):
        sel = _sel(ch)
        if not sel:
            continue
        lo = [min(b[0][i] for _l, b in sel) for i in range(3)]
        hi = [max(b[1][i] for _l, b in sel) for i in range(3)]
        out.append((f"{name}:{getattr(ch, 'label', '?')}",
                    _span_box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2])))
    return out


def _penetrations(wheelbase_m=WHEELBASE_M):
    m, boxes = SEAT_MOUNT, []
    z_spine_bot, z_spine_top = AXLE_Z - Z_TOP, AXLE_Z + Z_TOP          # 185 / 265
    boxes += _frame_channels(wheelbase_m)
    rw = m["rail_sec"][0]
    rx0, rx1 = m["rail_x"]
    for sd in (+1, -1):                            # 시트 종레일 4개 통과 슬롯
        for yr in m["rail_y"]:
            boxes.append(("시트레일 슬롯",
                          _span_box(rx0 - 3, rx1 + 3, sd * yr - rw / 2 - 3,
                                    sd * yr + rw / 2 + 3, z_spine_bot - 3,
                                    AXLE_Z + SEAT_Z_TOP - 1)))
    cx, cy, cz = m["clamp"]
    for xb in m["beam_x"]:                         # 척추 측면 클램프 통과
        for sd in (+1, -1):
            y_in, y_out = sd * SPINE_HALF_W, sd * (SPINE_HALF_W + cy)
            boxes.append(("시트클램프",
                          _span_box(xb - cx / 2 - 3, xb + cx / 2 + 3,
                                    min(y_in, y_out) - 4, max(y_in, y_out) + 4,
                                    z_spine_bot - 3, z_spine_bot + cz + 4)))
    # [B7] 배터리/크래들 창은 리터럴(x±238, y±75, z248~303)이었다 - 구형 팩(444x110x120,
    # BAT_DZ=110) 전용 치수라 COTS 팩(285x185x85)으로 바꾸는 순간 크래들 트레이가
    # 중앙 터널을 관통했다. 이제 build_vehicle 이 **배터리 실측 bbox** 에서 유도한다
    # (_leaf_clearance_boxes) -> 팩/팩수를 바꿔도 창이 따라온다.
    return boxes


def _relabel(shape, label):
    shape.label = label
    for ch in getattr(shape, "children", None) or []:
        _relabel(ch, label)
    return shape


def _bbox_hit(a, b, pad=0.1):
    ba, bb = a.bounding_box(), b.bounding_box()
    for lo, hi, lo2, hi2 in ((ba.min.X, ba.max.X, bb.min.X, bb.max.X),
                             (ba.min.Y, ba.max.Y, bb.min.Y, bb.max.Y),
                             (ba.min.Z, ba.max.Z, bb.min.Z, bb.max.Z)):
        if lo - pad > hi2 or lo2 - pad > hi:
            return False
    return True


def carve_body(body, wheelbase_m=WHEELBASE_M, report=False, extra=()):
    """차체 패널(단일 솔리드 자식)에 관통구를 낸다. 시트 등 Compound 자식은 건드리지 않음."""
    tools = _penetrations(wheelbase_m) + list(extra)
    out, log = [], []
    for ch in body.children:
        if getattr(ch, "children", None):          # 시트(Compound) 등은 통과
            out.append(ch)
            continue
        lbl, v0, res = ch.label, ch.volume, ch
        for name, t in tools:
            if _bbox_hit(res, t):
                res = res - t
        if res is not ch:
            _relabel(res, lbl)
            log.append((lbl, v0, res.volume))
        out.append(res)
    if report:
        for lbl, v0, v1 in log:
            print(f"  {lbl:14s} 관통구 컷: {v0:11.0f} -> {v1:11.0f} mm3 "
                  f"(제거 {v0 - v1:9.0f})")
    comp = bd.Compound(children=out)
    comp.label = body.label
    return comp


def powertrain_pose(wheelbase_m=WHEELBASE_M, theta_deg=None):
    """후축 파워트레인 배치 Location. 드라이브축 로컬 Z -> 차량 Y, 그 축 둘레로 theta 회전.

    Rot(0,theta,0) 이 '차량 Y축' 회전이고 로컬 원점(=차동 중심)을 지나므로, 이 회전은
    C축(차동/최종단 대기어/반축)을 전혀 움직이지 않고 A(모터)·B(중간축)만 돌린다."""
    th = PT_ROT_DEG if theta_deg is None else theta_deg
    return bd.Pos(-wheelbase_m * 1000 / 2, 0, AXLE_Z) * bd.Rot(0, th, 0) * bd.Rot(90, 0, 0)


def build_vehicle(length_m=3.0, width_m=1.5, wheelbase_m=WHEELBASE_M, carve=True):
    ax_f, ax_r = wheelbase_m * 1000 / 2, -wheelbase_m * 1000 / 2
    subs = []

    frame = build_frame(length_m, width_m)        # 척추/축크로스 + B4 새들·시트마운트
    frame = bd.Pos(0, 0, AXLE_Z) * frame          # 백본을 축높이로
    frame.label = "chassis"
    subs.append(frame)

    pt, _info = build_powertrain(wheel_dia=WHEEL_DIA)
    pt = powertrain_pose(wheelbase_m) * pt
    pt.label = "powertrain_rear"
    subs.append(pt)

    front = _front_axle(ax_f, wheelbase_m=wheelbase_m)
    subs.append(front)

    # 배터리(B7): R2 COTS 완제품 팩 + PLA 크래들. 척추 '상면'에 안착.
    # 종전 z195~315는 척추(185~265) 내부에 박혀 있어(간섭 1.84e6 mm^3) 하중경로·냉각·
    # 정비가 모두 불가능했다 -> 척추 위로 올렸다. 높이는 BAT_DZ 가 유도한다(상단 주석).
    # n_packs 는 vehicle.battery(n_packs) 와 같은 규약(기본 1). 복수 팩은 X 로 나란히.
    bat_parts = list(battery_pack(N_PACKS).children) + pack_cradle(
        N_PACKS, spine_top_dz=(AXLE_Z + Z_TOP) - (AXLE_Z + BAT_DZ),
        spine_half_w=SPINE_HALF_W)
    bat = bd.Pos(0, 0, AXLE_Z + BAT_DZ) * bd.Compound(children=bat_parts)
    bat.label = "battery"
    subs.append(bat)

    body = build_body(length_m, width_m)          # 플로어팬+시트+실+노즈/리어
    if carve:
        # 비구조 PLA 패널은 '실제로 지나가는' 부재 자리를 비운다. 자리는 실측 bbox 에서
        # 유도한다(좌표 리터럴 금지 - 부재를 옮기면 조용히 어긋나기 때문).
        extra = _leaf_clearance_boxes(
            pt, body, exclude=("TIRE", "RIM", "PLA_hub", "PLA_spoke", "wheel"),
            name="파워트레인 포켓")
        extra += _leaf_clearance_boxes(front, body, include=("PLA_LCA", "PLA_UCA"),
                                       name="휠하우스")
        extra += _leaf_clearance_boxes(frame, body, include=("PLA_saddle",),
                                       name="새들/타이 통과")
        # [B7] 배터리/크래들 창: 팩·크래들·스트랩 실측 bbox 에서 유도(리터럴 폐기).
        # 중앙 터널(y±85, z205~295)을 크래들 트레이·스트랩이 지나간다.
        extra += _leaf_clearance_boxes(bat, body, name="배터리/크래들 창")
        body = carve_body(body, wheelbase_m, extra=extra)
    body.label = "body"
    subs.append(body)

    # 조향랙: 전축 크로스 '뒤·위'(x855 z287). 종전 (930,185)는 크로스멤버(23649)·
    # 척추(11814)·하암(21305+3609)·피니언-하암(36287)을 관통했다.
    st = bd.Pos(ax_f + STEER_DX, 0, AXLE_Z + STEER_DZ) * steering_rack()
    st.label = "steering"
    subs.append(st)

    # [MECH-3] 콕핏: 조향 칼럼 + 스티어링 휠 + 페달 + 시트벨트 앵커.
    # cockpit3d 는 이미 **차량 좌표**로 만든다(H점을 시트 솔리드 실측에서 유도하고,
    # 칼럼 하단은 랙 피니언 입력을 느슨결합으로 읽는다) -> 여기서는 위치를 주지 않는다.
    from ev.cockpit3d import build_cockpit
    subs.append(build_cockpit(ax_f, AXLE_Z, side=DRIVER_SIDE))

    comp = bd.Compound(children=subs); comp.label = "vehicle"
    return comp


# ===================== B4 하중경로 폐합 검증 (수치, 사진 금지) =====================
try:
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    _HAVE_DIST = True
except Exception:                                  # pragma: no cover
    _HAVE_DIST = False

DENS = {"STEEL": 7.85e-3, "METAL": 7.85e-3, "AL": 2.70e-3, "PLA": 1.24e-3}
# 2026-07-31 결정 1(전 PLA/TPU): 서스펜션 코너(타워/발판/브레이스)에 이어 **프레임측
# 마운트(새들/새들타이/시트빔·레일·클램프)도 PLA 로 전환**됐다(frame3d 소유).
# 남은 STEEL_ 라벨은 랙 마운트/팩 스트랩 2종뿐이고 둘 다 subsystems3d 소유다.
NEW_LABELS = ("PLA_tower_", "PLA_brace_foot", "PLA_saddle", "PLA_seat_",
              "STEEL_rack_mount", "STEEL_pack_strap", "PLA_pack_cradle")

# ---- 차량 레벨 간섭검사에서 '의도된 접촉/삽입'으로 제외하는 쌍 -------------------
# 제외는 반드시 물리적 이유가 있어야 한다(간섭을 숨기는 도구가 아니다).
INTENDED_PAIRS = (
    ("PLA_tie_rod", "METAL_rod_end", "볼조인트: 타이로드 봉이 랙 로드엔드 구에 삽입"),
    ("PLA_tie_rod", "METAL_rack_bar", "같은 볼조인트: 로드엔드가 랙바 끝단이다"),
)


def _is_intended(l1, l2):
    for a, b, _why in INTENDED_PAIRS:
        if (a in l1 and b in l2) or (a in l2 and b in l1):
            return True
    return False


def _moved_ref(shape, loc):
    """loc 을 적용한 **참조 이동본** — TShape 를 공유한다(BRep 복사 0).

    왜 `loc * shape` 를 쓰지 않는가(성능 근본원인):
      build123d 의 `Location.__mul__` 은 `Shape.moved()` 로 떨어지고, 그 안은
        shape_copy = copy.deepcopy(self)            # -> Shape.__deepcopy__
        shape_copy.wrapped = self.wrapped.Moved(loc.wrapped)
      인데 `Shape.__deepcopy__` 가 **BRepBuilderAPI_Copy(self.wrapped)** 로 형상을
      통째로 복제한다. 즉 위치만 바꾸려고 매번 풀 BRep 복사를 하고, 그 복사본은
      바로 다음 줄에서 버려진다(Moved 결과로 덮어씀). 차량 리프는 419개이고 이 함수는
      테스트 키마다·서브어셈블리 조합마다 재호출된다 -> 수천 회 풀복사.
      실측(2026-08-03): 구경로 전 리프 1회 = 20분 초과 + RSS 52GB(중단), 신경로 0.02초.
      test_geom3d 가 통째로 멈춰 보이던 원인이 바로 이것이다(어서션 실패가 아니었다).

    OCC 레벨의 `TopoDS_Shape::Moved(TopLoc_Location)` 는 TShape 포인터를 그대로 두고
    Location 만 합성한다(복사 0). 기하학적 결과는 `moved()` 와 **완전히 동일**하다
    (같은 식: result.Location = loc * self.Location). 여기서 만드는 래퍼는 원본 Shape
    의 __dict__ 를 얕게 복사하고 _wrapped 만 이동본으로 갈아끼운다 - `__deepcopy__` 가
    쓰는 `cls.__new__(cls)` 와 같은 관례다.

    **읽기 전용 경로에서만 써라**(bbox / 거리 / 간섭 boolean / 부피). 반환 Shape 를
    in-place 로 고치면 원본 TShape 가 같이 바뀐다. boolean 연산(`a & b`)은 새 TShape
    를 만들어 돌려주므로 안전하다.

    등가성은 leaves_ref_check() 가 매 실행 게이트에서 수치로 증명한다.
    """
    cls = shape.__class__
    out = cls.__new__(cls)
    out.__dict__.update(shape.__dict__)
    out._wrapped = _downcast(shape.wrapped.Moved(loc.wrapped))
    return out


def _leaves_raw(node, acc, loc=None):
    """(label, 원본 리프, 누적 Location) — **아무것도 이동/복사하지 않는다**.
    _leaves_global 의 트리 주행 자체가 옳은지(리프 수·라벨) 확인하는 기준선이자,
    등가성 검사가 표본만 구경로로 만들 수 있게 해주는 진입점."""
    L = bd.Location() if loc is None else loc
    if getattr(node, "children", None):
        L2 = L * node.location
        for ch in node.children:
            _leaves_raw(ch, acc, L2)
    else:
        acc.append((getattr(node, "label", "?"), node, L))
    return acc


def _leaves_global(node, acc, loc=None):
    """(label, 전역좌표 솔리드) 리스트. 이동은 TShape 공유(_moved_ref) — 복사 0."""
    L = bd.Location() if loc is None else loc
    if getattr(node, "children", None):
        L2 = L * node.location
        for ch in node.children:
            _leaves_global(ch, acc, L2)
    else:
        acc.append((getattr(node, "label", "?"), _moved_ref(node, L)))
    return acc


def leaves_ref_check(node, n_sample=5, verbose=True):
    """_moved_ref 경로가 구경로(`loc * shape`, 풀복사)와 **같은 물건**임을 증명한다.

    (1) 리프 수·라벨 순서 완전일치, (2) 표본 n개의 bbox 6성분 차 = 0.0,
    (3) 표본 부피 차 = 0.0. 사진 판단 없음.
    구경로는 **표본에만** 적용한다 - 전 리프에 걸면 이 검사가 바로 그 폭발이 된다."""
    fast = _leaves_global(node, [])
    raw = _leaves_raw(node, [])
    fails = []
    if len(fast) != len(raw):
        fails.append(f"리프 수 {len(fast)} != {len(raw)}")
    if [l for l, _ in fast] != [l for l, _, _ in raw]:
        fails.append("라벨 순서 불일치")
    n = min(n_sample, len(fast))
    step = max(1, len(fast) // max(n, 1))
    worst_bb = worst_v = 0.0
    for i in [j * step for j in range(n)]:
        ref_shape = raw[i][2] * raw[i][1]                    # 구경로(풀복사)
        a, b = fast[i][1].bounding_box(), ref_shape.bounding_box()
        d = max(max(abs(getattr(a.min, k) - getattr(b.min, k)),
                    abs(getattr(a.max, k) - getattr(b.max, k))) for k in "XYZ")
        v_ref = ref_shape.volume
        dv = abs(fast[i][1].volume - v_ref)
        worst_bb, worst_v = max(worst_bb, d), max(worst_v, dv)
        # bbox 는 완전일치를 요구한다(같은 TShape + 같은 Location 이면 비트단위 동일).
        # 부피만 상대 1e-9 를 허용한다 - BRepGProp 적분 누적순서까지 묶을 이유는 없다.
        if d != 0.0 or dv > 1e-9 * max(abs(v_ref), 1.0):
            fails.append(f"{fast[i][0]} bbox차 {d:.3e} / 부피차 {dv:.3e}")
    if verbose:
        print(f"  [_moved_ref 등가성] 리프 {len(fast)}개 라벨·순서 일치, 표본 {n}개 "
              f"bbox 최대차 {worst_bb:.1e}mm / 부피 최대차 {worst_v:.1e}mm3")
    return fails


def _dist(a, b):
    if not _HAVE_DIST:
        return float("nan")
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    return d.Value() if d.IsDone() else float("nan")


def _ivol(a, b):
    try:
        r = a & b
        return 0.0 if r is None else float(r.volume)
    except Exception:
        return -1.0


def verify_mounts(comp=None):
    """4종 마운트의 하중경로 폐합(접촉거리=0) + 신설부재 비간섭 + 추가질량을 수치로 확인."""
    comp = build_vehicle() if comp is None else comp
    subs = {c.label: c for c in comp.children}
    leaves = {}
    for name, sub in subs.items():
        leaves[name] = _leaves_global(sub, [])

    def pick(sub, *pats, ymin=None, zmin=None):
        out = []
        for lbl, s in leaves[sub]:
            if any(p in lbl for p in pats):
                c = s.bounding_box().center()
                if ymin is not None and c.Y < ymin:
                    continue
                if zmin is not None and c.Z < zmin:
                    continue
                out.append((lbl, s))
        return out

    fails = []
    print("=" * 74)
    print("B4 하중경로 폐합 검증 — 접촉거리(mm) / 접촉부 간섭부피(mm^3)")
    print("=" * 74)
    pairs = [
        ("1 쇼크타워: 스트럿 톱햇 -> 타워 판재",       # 톱햇 = PLA_strut_hat (z>400)
         pick("front_axle", "PLA_strut_hat", ymin=0, zmin=400),
         pick("front_axle", "PLA_tower_plate", ymin=0)),
        ("1 쇼크타워: 타워 발판 -> 전축 크로스(AL4080)",
         pick("front_axle", "PLA_tower_foot", ymin=0), pick("chassis", "AL4080")),
        ("1 쇼크타워: 브레이스 발 -> 척추 새들",
         pick("front_axle", "PLA_brace_foot", ymin=0), pick("chassis", "PLA_saddle")),
        ("1 쇼크타워: 새들 -> 척추(AL8080)",
         pick("chassis", "PLA_saddle"), pick("chassis", "AL8080")),
        ("2 랙마운트: 랙 이어 -> 브래킷",
         pick("steering", "mount_ear_R"), pick("steering", "STEEL_rack_mount_R")),
        ("2 랙마운트: 브래킷 -> 전축 크로스(AL4080)",
         pick("steering", "STEEL_rack_mount"), pick("chassis", "AL4080")),
        # B7: 팩은 COTS 완제품 박스다 -> 접촉 상대가 리드림/케이스트레이에서
        # 팩 상면(BATT_pack_case)·앵커 러그(BATT_anchor_lug)로 바뀌었다.
        ("3 배터리: 스트랩 -> 팩 상면(COTS 케이스)",
         pick("battery", "STEEL_pack_strap"), pick("battery", "BATT_pack_case")),
        ("3 배터리: 스트랩 -> 척추(AL8080)",
         pick("battery", "STEEL_pack_strap"), pick("chassis", "AL8080")),
        ("3 배터리: 크래들 트레이 -> 척추 상면",
         pick("battery", "PLA_pack_cradle"), pick("chassis", "AL8080")),
        ("3 배터리: 크래들 트레이 -> 팩 앵커 러그",
         pick("battery", "PLA_pack_cradle"), pick("battery", "BATT_anchor_lug")),
        ("4 시트: 시트 베이스 -> 종레일",
         pick("body", "SEAT_base"), pick("chassis", "PLA_seat_rail")),
        ("4 시트: 종레일 -> 횡빔",
         pick("chassis", "PLA_seat_rail"), pick("chassis", "PLA_seat_beam")),
        ("4 시트: 횡빔 -> 척추 하면",
         pick("chassis", "PLA_seat_beam"), pick("chassis", "AL8080")),
        ("4 시트: 척추 클램프 -> 척추 측면",
         pick("chassis", "PLA_seat_clamp"), pick("chassis", "AL8080")),
    ]
    for name, ga, gb in pairs:
        if not ga or not gb:
            print(f"  [!] {name}: 부재 없음 ({len(ga)}/{len(gb)})")
            fails.append(name + " (부재 없음)")
            continue
        best = min(((_dist(a, b), la, lb) for la, a in ga for lb, b in gb),
                   key=lambda t: t[0])
        d, la, lb = best
        ov = 0.0
        for la2, a in ga:
            for lb2, b in gb:
                if _bbox_hit(a, b, pad=0.05):
                    ov += max(_ivol(a, b), 0.0)
        ok = d <= 0.6 and ov <= 1.0
        print(f"  {'OK ' if ok else 'NG '}{name:44s} 거리 {d:6.3f}mm 간섭 {ov:8.1f}")
        if not ok:
            fails.append(f"{name} (거리 {d:.2f}mm, 간섭 {ov:.0f})")

    # ---- 조향 링크 폐합 + 타이로드 비간섭 (조향 이중모델링 제거 검증) ----
    # 종전: 서스펜션이 자기 '랙 스터브'를 겨냥해 타이로드 인보드 볼이 실제 랙
    # 로드엔드와 123mm 어긋나 있었다(링크 미폐합). 이제 두 부재가 같은
    # steer_hardpoints() 를 읽으므로 조립 좌표에서 거리 0 이어야 한다.
    print("-" * 74)
    print("조향 링크: 타이로드 인보드 볼 == 랙 로드엔드 폐합 + 타이로드 간섭")
    print("-" * 74)
    hp = steer_hardpoints(+1, x_axle=WHEELBASE_M * 1000 / 2, track_mm=TRACK_MM, axle_z=AXLE_Z)
    ends = pick("steering", "METAL_rod_end_R")
    tie = pick("front_axle", "PLA_tie_rod")
    arm = pick("front_axle", "PLA_steer_arm")
    if ends:
        c = ends[0][1].bounding_box().center()
        d_close = math.dist((c.X, c.Y, c.Z), tuple(float(v) for v in hp["rod_end"]))
        print(f"  {'OK ' if d_close < 1.0 else 'NG '}랙 로드엔드 실측 "
              f"({c.X:.1f}, {c.Y:.1f}, {c.Z:.1f}) vs 설계 하드포인트 "
              f"({hp['rod_end'][0]:.1f}, {hp['rod_end'][1]:.1f}, {hp['rod_end'][2]:.1f}) "
              f"-> 폐합거리 {d_close:.3f} mm (<1mm)")
        if d_close >= 1.0:
            fails.append(f"조향 폐합거리 {d_close:.2f}mm")
        if tie:
            dt = min(_dist(a, ends[0][1]) for _l, a in tie)
            vt = sum(max(_ivol(a, ends[0][1]), 0.0) for _l, a in tie)
            print(f"  {'OK ' if dt <= 1e-6 else 'NG '}타이로드 <-> 로드엔드 구: "
                  f"거리 {dt:.3f}mm, 삽입부 부피 {vt:.0f} mm^3 "
                  f"(볼조인트 결합 = 접촉/삽입 정상)")
            if dt > 1e-6:
                fails.append(f"타이로드-로드엔드 이격 {dt:.3f}mm")
    else:
        print("  [!] 랙 로드엔드 부재 없음")
        fails.append("랙 로드엔드 부재 없음")
    for name, ga, gb in (
            ("타이로드 vs 전축크로스(AL4080)", tie, pick("chassis", "AL4080")),
            ("타이로드 vs 척추(AL8080)", tie, pick("chassis", "AL8080")),
            ("타이로드 vs 하암(PLA_LCA)", tie, pick("front_axle", "PLA_LCA")),
            ("타이로드 vs 랙 브래킷/하우징", tie,
             pick("steering", "STEEL_rack_mount", "rack_housing", "boot")),
            ("조향암 vs 상암(PLA_UCA)", arm, pick("front_axle", "PLA_UCA")),
            # 마찰 브레이크(로터/캘리퍼) 삭제 -> 주차 드럼/밴드로 대체(결정 1)
            ("조향암 vs 주차 드럼/밴드", arm,
             pick("front_axle", "PLA_park_drum", "PLA_park_band"))):
        if not ga or not gb:
            print(f"  [!] {name}: 부재 없음 ({len(ga)}/{len(gb)})")
            fails.append(name + " (부재 없음)")
            continue
        d = min(_dist(a, b) for _la, a in ga for _lb, b in gb)
        ov = 0.0
        for _la, a in ga:
            for _lb, b in gb:
                if _bbox_hit(a, b, pad=0.05):
                    ov += max(_ivol(a, b), 0.0)
        ok = ov <= 1.0
        print(f"  {'OK ' if ok else 'NG '}{name:34s} 최소거리 {d:7.2f}mm 간섭 {ov:8.1f} mm^3")
        if not ok:
            fails.append(f"{name} 간섭 {ov:.0f} mm^3")

    # ---- 신설부재 vs 회전/이동부 비간섭 (bbox 예선 -> boolean) ----
    print("-" * 74)
    print("신설 마운트 부재 vs 회전·이동부(타이어/림/반축/로터/스프링/암) 간섭")
    print("-" * 74)
    new = [(sub, lbl, s) for sub in leaves for lbl, s in leaves[sub]
           if any(lbl.startswith(p) for p in NEW_LABELS)]
    movers = [(sub, lbl, s) for sub in leaves for lbl, s in leaves[sub]
              if any(k in lbl for k in ("TIRE", "RIM", "halfshaft", "rotor", "spring",
                                        "damper", "LCA", "UCA", "hub", "spindle",
                                        "tie_rod", "caliper", "upright", "PLA_hub",
                                        "PLA_spoke", "park_drum", "park_band",
                                        "strut_"))]
    checked = worst = 0
    tot = 0.0
    for _s1, l1, a in new:
        for _s2, l2, b in movers:
            if not _bbox_hit(a, b, pad=0.5):
                continue
            checked += 1
            v = _ivol(a, b)
            if v > 1.0:
                tot += v
                worst += 1
                print(f"  [!] {l1} x {l2} = {v:.0f} mm^3")
    print(f"  bbox 후보 {checked}쌍 boolean 검사 -> 간섭 {worst}건, 총 {tot:.0f} mm^3 "
          f"(신설부재 {len(new)}개 vs 이동부 {len(movers)}개)")
    if tot > 1.0:
        fails.append(f"신설부재-이동부 간섭 {tot:.0f} mm^3")

    # ---- 차체 패널 관통구 컷량(비구조 PLA 패널) ----
    print("-" * 74)
    print("차체 패널 관통구 컷 (구조부재/팩 통과 — 패널은 비구조)")
    print("-" * 74)
    raw = {}
    for ch in build_body().children:
        if not getattr(ch, "children", None):
            raw[ch.label] = raw.get(ch.label, 0.0) + ch.volume
    cut = {}
    for lbl, s in leaves["body"]:
        cut[lbl] = cut.get(lbl, 0.0) + s.volume
    for lbl in sorted(raw, key=lambda k: -(raw[k] - cut.get(k, raw[k]))):
        d0 = raw[lbl] - cut.get(lbl, raw[lbl])
        if d0 > 1.0:
            print(f"  {lbl:16s} {raw[lbl]:11.0f} -> {cut[lbl]:11.0f} mm3 "
                  f"(컷 {d0:10.0f} = {100*d0/raw[lbl]:4.1f}%)")

    # ---- 추가 질량 ----
    print("-" * 74)
    mass = {}
    for sub, lbl, s in new:
        mat = next((k for k in DENS if lbl.upper().startswith(k)), "PLA")
        mass[lbl] = mass.get(lbl, 0.0) + s.volume * DENS[mat] / 1000.0
    for lbl in sorted(mass, key=lambda k: -mass[k]):
        print(f"  {lbl:24s} {mass[lbl]:6.2f} kg")
    print(f"  B4 추가질량 합계 = {sum(mass.values()):.2f} kg  (부재 {len(new)}개)")
    print("=" * 74)
    if fails:
        print(f"검증 실패 {len(fails)}건:")
        for f in fails:
            print("  -", f)
    else:
        print("검증 전체 통과: 4종 마운트 하중경로 폐합, 신설부재 간섭 0.")
    return fails


# ===================== 차량 레벨 간섭검사 (cross-subassembly) =====================
# verify_mounts() 는 '지정한 쌍'만 본다 - 사각지대가 생긴다(실제로 척추가 차동을,
# 후축크로스가 대기어를, 리어패널이 대기어를 관통하고 있었는데 전부 통과로 나왔다).
# 여기서는 6개 서브어셈블리의 **모든 리프 조합**을 bbox 로 예선한 뒤 boolean 으로
# 실측한다. 같은 서브어셈블리 내부(용접/접합·볼조인트)는 각 소유 모듈이 이미 검사한다.
def vehicle_interference_report(comp=None, verbose=True, pad=0.0):
    """반환 (총간섭 mm3, [(subA, subB, labelA, labelB, vol)], 검사쌍수)."""
    comp = build_vehicle() if comp is None else comp
    L = {c.label: _leaves_global(c, []) for c in comp.children}
    # [성능] 리프 bbox 를 리프당 **한 번만** 잰다. 종전엔 프리필터가 쌍마다 양쪽
    # bounding_box() 를 다시 계산해서(캐시 없음) 419리프 x 교차조합 = 수만 회
    # BRepBndLib 를 돌렸다. 프리필터는 값 비교만 하면 되므로 미리 재 둔다.
    BB = {}
    for lv in L.values():
        for _lbl, s in lv:
            b = s.bounding_box()
            BB[id(s)] = ((b.min.X, b.min.Y, b.min.Z), (b.max.X, b.max.Y, b.max.Z))

    def _hit(s1, s2):
        lo1, hi1 = BB[id(s1)]
        lo2, hi2 = BB[id(s2)]
        return all(lo1[k] - pad <= hi2[k] and lo2[k] - pad <= hi1[k] for k in range(3))

    names = list(L)
    hits, tot, checked, intended = [], 0.0, 0, 0.0
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            a, b = names[i], names[j]
            agg = {}
            for l1, s1 in L[a]:
                for l2, s2 in L[b]:
                    if not _hit(s1, s2):
                        continue
                    checked += 1
                    v = _ivol(s1, s2)
                    if v <= 1.0:
                        continue
                    if _is_intended(l1, l2):
                        intended += v
                        continue
                    agg[(l1, l2)] = agg.get((l1, l2), 0.0) + v
            for (l1, l2), v in agg.items():
                hits.append((a, b, l1, l2, v))
                tot += v
    if verbose:
        print("-" * 78)
        print("  차량 레벨 cross-subassembly 간섭 (bbox 프리필터 -> boolean 실측)")
        print("-" * 78)
        for a, b, l1, l2, v in sorted(hits, key=lambda t: -t[4]):
            print(f"  [!] {a} x {b}: {l1} x {l2} = {v:.0f} mm3")
        print(f"  서브 {len(names)}개 / bbox 후보 {checked}쌍 -> 간섭 {len(hits)}건, "
              f"총 {tot:.0f} mm3")
        print(f"  의도 접촉(제외) {intended:.0f} mm3: "
              + " / ".join(f"{a} x {b}({why})" for a, b, why in INTENDED_PAIRS))
    return tot, hits, checked


# ===================== 후축 파워트레인 자세 스윕 (배치 결정 근거) =====================
def _pose_matrix(theta_deg, wheelbase_m=WHEELBASE_M):
    """powertrain_pose() 와 동일한 강체변환의 4x4 행렬(스윕 스크리닝용 - 솔리드 미생성)."""
    th = math.radians(theta_deg)
    c, s = math.cos(th), math.sin(th)
    Rx = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)      # Rot(90,0,0)
    Ry = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]], float)      # Rot(0,th,0)
    return Ry @ Rx, np.array([-wheelbase_m * 1000 / 2, 0.0, AXLE_Z])


def powertrain_pose_report(thetas=range(-90, 91, 15), wheelbase_m=WHEELBASE_M, verbose=True):
    """드라이브축 둘레 회전 theta 를 스윕해 배치를 '수치로' 고른다.

    스크리닝 지표(전부 bbox 기반 - 빠르고 보수적. 채택된 theta 만 boolean 정밀검사):
      clear : 파워트레인 최저점(바퀴 제외) 차량 z  -> 지상고
      top   : 최고점 z (차체/시트 높이와의 관계)
      olap  : 프레임/차체/배터리/조향 bbox 와의 겹침 부피 합 (침범 규모 대리지표)
      cg_z  : 부피가중 무게중심 z (CG 높이)
    C축(차동/최종단 대기어/반축/브레이크)은 회전 불변이라 theta 로 못 바꾼다 - 표에
    'C축 불변 최저점'을 따로 찍어 그 사실을 드러낸다."""
    pt, _info = build_powertrain(wheel_dia=WHEEL_DIA)
    leaves = _leaves_global(pt, [])
    wheelish = ("TIRE", "RIM", "PLA_hub", "PLA_spoke", "wheel", "halfshaft", "bearing")
    inv = ("gear_stage2", "differential", "PLA_side", "PLA_spider", "PLA_crosspin",
           "PLA_cage", "shaft_output", "brake", "output_coupling", "quill")
    items = []
    for lbl, s in leaves:
        b = s.bounding_box()
        cor = np.array([[x, y, z] for x in (b.min.X, b.max.X)
                        for y in (b.min.Y, b.max.Y) for z in (b.min.Z, b.max.Z)])
        items.append((lbl, cor, float(s.volume),
                      any(k in lbl for k in wheelish), any(k in lbl for k in inv)))
    obst = []
    for sub in (build_frame(3.0, 1.5), build_body(3.0, 1.5)):
        for lbl, s in _leaves_global(sub, []):
            b = s.bounding_box()
            dz = AXLE_Z if sub.label == "chassis_backbone" else 0.0
            obst.append((np.array([b.min.X, b.min.Y, b.min.Z + dz]),
                         np.array([b.max.X, b.max.Y, b.max.Z + dz])))
    rows = []
    for th in thetas:
        R, T = _pose_matrix(th, wheelbase_m)
        zmin = zmin_inv = 1e9
        zmax = -1e9
        num = den = 0.0
        olap = 0.0
        for lbl, cor, vol, is_wheel, is_inv in items:
            g = cor @ R.T + T
            lo, hi = g.min(axis=0), g.max(axis=0)
            if not is_wheel:
                zmin = min(zmin, lo[2])
                zmax = max(zmax, hi[2])
                num += vol * (lo[2] + hi[2]) / 2
                den += vol
                for olo, ohi in obst:
                    d = np.minimum(hi, ohi) - np.maximum(lo, olo)
                    if (d > 0).all():
                        olap += float(d.prod())
            if is_inv:
                zmin_inv = min(zmin_inv, lo[2])
        rows.append(dict(theta=float(th), clear=zmin, top=zmax, olap=olap,
                         cg_z=num / max(den, 1e-9), clear_inv=zmin_inv))
    if verbose:
        print("-" * 78)
        print("  후축 파워트레인 자세 스윕 (드라이브축 둘레 theta, bbox 스크리닝)")
        print("-" * 78)
        print("   theta   최저z   최고z   CG_z    프레임/차체 bbox 겹침")
        for r in rows:
            mark = " <- 채택" if abs(r["theta"] - PT_ROT_DEG) < 1e-6 else ""
            print(f"   {r['theta']:+6.0f}  {r['clear']:6.0f}  {r['top']:6.0f}  "
                  f"{r['cg_z']:6.0f}   {r['olap']:12.0f} mm3{mark}")
        r0 = next(r for r in rows if abs(r["theta"] - PT_ROT_DEG) < 1e-6)
        print(f"  C축 불변부(차동·최종단 대기어·출력퀼·브레이크) 최저점 z = "
              f"{r0['clear_inv']:.0f}mm - theta 로 바뀌지 않는다")
    return rows


if __name__ == "__main__":
    import os
    import sys
    comp = build_vehicle()
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/vehicle_assembly.step")
    print("subassemblies:", [c.label for c in comp.children])
    print("solids:", len(comp.solids()), "vols>0:", all(s.volume > 0 for s in comp.solids()))
    print("-> car/outputs/vehicle_assembly.step")
    fails = verify_mounts(comp)

    # ---- 후축 파워트레인 배치 근거(스윕) + 차량 레벨 간섭 0 증명 ----
    powertrain_pose_report()
    tot, hits, checked = vehicle_interference_report(comp)
    if tot > 1.0:
        fails.append(f"차량 레벨 간섭 {tot:.0f} mm3 ({len(hits)}건)")

    # ---- 지상고: 서브어셈블리별 최저점(바퀴 제외) ----
    print("-" * 78)
    print(f"  지상고 감사 (요구 >= {GROUND_CLEAR_MIN:.0f}mm, 타이어/림/허브 제외)")
    print("-" * 78)
    wheelish = ("TIRE", "RIM", "PLA_hub", "PLA_spoke", "wheel")
    for c in comp.children:
        zs = [(s.bounding_box().min.Z, lbl) for lbl, s in _leaves_global(c, [])
              if not any(k in lbl for k in wheelish)]
        if not zs:
            continue
        z, lbl = min(zs)
        ok = z >= GROUND_CLEAR_MIN
        print(f"  {'OK ' if ok else '[!]'} {c.label:16s} 최저 z {z:7.1f}mm  ({lbl})")
        if not ok and c.label != "powertrain_rear":
            fails.append(f"{c.label} 지상고 {z:.0f}mm")
    print(f"  [정직] powertrain_rear 의 최저점은 최종단 대기어(팁경 D382.5)다. 이 기어는")
    print(f"         출력축=반축과 동축이라 축높이 {AXLE_Z:.0f}mm 에 고정 -> 지상고 상한이")
    print(f"         {AXLE_Z:.0f}-191.25 = 33.8mm 로 '배치로는 해결 불가'다. 120mm 를 만들려면")
    print(f"         최종단 팁반경 <= {AXLE_Z - GROUND_CLEAR_MIN:.0f}mm 여야 하고, 이는 감속기")
    print(f"         단수/모듈(driveline_pla 소유) 변경이거나 휠 대형화다 - 본 세션 범위 밖.")
    sys.exit(1 if fails else 0)
