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
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import build123d as bd
from ev.frame3d import build_frame, SADDLE, Z_TOP, SEAT_MOUNT, SEAT_Z_TOP, SPINE_HALF_W
from ev.powertrain3d import build_powertrain, wheel
from ev.subsystems3d import steering_rack, battery_pack, pack_cradle
from ev.suspension3d import front_corner, STEER_GEOM, steer_hardpoints
from ev.bodyshell3d import build_body

WHEEL_DIA = 450.0
AXLE_Z = WHEEL_DIA / 2                    # 축 높이 = 바퀴 반경
AXLE_CLEAR = 150.0                        # frame3d._segments 와 동일(축 크로스 오프셋)
BAT_DZ = 110.0                            # 팩 중심 높이 = AXLE_Z + 110 -> 하면 z275
# 랙 배치(전축 기준): x 855, z 287. 상수 재선언 금지 — 조향 하드포인트 진실원천에서
# 받는다(서스펜션의 타이로드 인보드 볼도 같은 값으로 찍힌다 -> 링크 폐합).
STEER_DX, STEER_DZ = STEER_GEOM["rack_dx"], STEER_GEOM["rack_dz"]


def _frame_refs(wheelbase_m=2.1):
    """마운트가 물리는 프레임 기준면(차량 좌표) — frame3d 상수에서 유도(단일 진실원천)."""
    return dict(x_cross=wheelbase_m * 1000 / 2 - AXLE_CLEAR,   # 전축 크로스 X = 900
                cross_top_z=AXLE_Z + Z_TOP,                    # 크로스/척추 상면 = 265
                x_saddle=SADDLE["x"],                          # 척추 새들 X = 790
                saddle_top_z=AXLE_Z + Z_TOP + SADDLE["t"])     # 새들 상면 = 273


def _front_axle(x, track_mm=1250.0, wheelbase_m=2.1):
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


def _penetrations(wheelbase_m=2.1):
    m, boxes = SEAT_MOUNT, []
    z_spine_bot, z_spine_top = AXLE_Z - Z_TOP, AXLE_Z + Z_TOP          # 185 / 265
    boxes.append(("척추 채널", _span_box(-1600, 1600, -SPINE_HALF_W - 6, SPINE_HALF_W + 6,
                                       z_spine_bot - 4, z_spine_top + 4)))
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
    z_pack_bot = AXLE_Z + BAT_DZ - 60
    boxes.append(("배터리/크래들 창", _span_box(-238, 238, -75, 75,
                                            z_spine_top - 17, z_pack_bot + 28)))
    for sd in (+1, -1):                            # 상암(UCA)이 지나는 노즈 휠하우스
        boxes.append(("노즈 상암 휠하우스",
                      _span_box(1130, 1250, sd * 35, sd * 535,
                                AXLE_Z + 60, AXLE_Z + 120)))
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


def carve_body(body, wheelbase_m=2.1, report=False):
    """차체 패널(단일 솔리드 자식)에 관통구를 낸다. 시트 등 Compound 자식은 건드리지 않음."""
    tools = _penetrations(wheelbase_m)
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


def build_vehicle(length_m=3.0, width_m=1.5, wheelbase_m=2.1, carve=True):
    ax_f, ax_r = wheelbase_m * 1000 / 2, -wheelbase_m * 1000 / 2
    subs = []

    frame = build_frame(length_m, width_m)        # 척추/축크로스 + B4 새들·시트마운트
    frame = bd.Pos(0, 0, AXLE_Z) * frame          # 백본을 축높이로
    frame.label = "chassis"
    subs.append(frame)

    pt, _info = build_powertrain(wheel_dia=WHEEL_DIA)
    pt = bd.Pos(ax_r, 0, AXLE_Z) * (bd.Rot(90, 0, 0) * pt)   # 드라이브축 Z->Y, 후축
    pt.label = "powertrain_rear"
    subs.append(pt)

    subs.append(_front_axle(ax_f, wheelbase_m=wheelbase_m))

    # 배터리: 척추 '상면'에 안착(z275). 종전 z195~315는 척추(185~265) 내부에 박혀
    # 있어(간섭 1.84e6 mm^3) 하중경로·냉각·정비가 모두 불가능했다. +80mm 상승 대가는
    # 팩 30kg CG 상승 80mm(전체 CG +7mm 수준) — 관통 해소가 우선.
    bat_parts = list(battery_pack().children) + pack_cradle(
        spine_top_dz=(AXLE_Z + Z_TOP) - (AXLE_Z + BAT_DZ), spine_half_w=SPINE_HALF_W)
    bat = bd.Pos(0, 0, AXLE_Z + BAT_DZ) * bd.Compound(children=bat_parts)
    bat.label = "battery"
    subs.append(bat)

    body = build_body(length_m, width_m)          # 플로어팬+시트+실+노즈/리어
    if carve:
        body = carve_body(body, wheelbase_m)      # 구조부재 관통구
    body.label = "body"
    subs.append(body)

    # 조향랙: 전축 크로스 '뒤·위'(x855 z287). 종전 (930,185)는 크로스멤버(23649)·
    # 척추(11814)·하암(21305+3609)·피니언-하암(36287)을 관통했다.
    st = bd.Pos(ax_f + STEER_DX, 0, AXLE_Z + STEER_DZ) * steering_rack()
    st.label = "steering"
    subs.append(st)

    comp = bd.Compound(children=subs); comp.label = "vehicle"
    return comp


# ===================== B4 하중경로 폐합 검증 (수치, 사진 금지) =====================
try:
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    _HAVE_DIST = True
except Exception:                                  # pragma: no cover
    _HAVE_DIST = False

DENS = {"STEEL": 7.85e-3, "METAL": 7.85e-3, "AL": 2.70e-3, "PLA": 1.24e-3}
# 2026-07-31 결정 1(전 PLA/TPU): 서스펜션 코너의 타워/발판/브레이스 라벨이
# STEEL_ -> PLA_ 로 바뀌었다(suspension3d 소유). 프레임측(새들/시트/랙/팩)은
# 그 파일들 소유라 강재 라벨 그대로다.
NEW_LABELS = ("PLA_tower_", "PLA_brace_foot", "STEEL_saddle", "STEEL_seat_",
              "STEEL_rack_mount", "STEEL_pack_strap", "PLA_pack_cradle")


def _leaves_global(node, acc, loc=None):
    """(label, 전역좌표 솔리드) 리스트."""
    L = bd.Location() if loc is None else loc
    if getattr(node, "children", None):
        L2 = L * node.location
        for ch in node.children:
            _leaves_global(ch, acc, L2)
    else:
        acc.append((getattr(node, "label", "?"), L * node))
    return acc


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
         pick("front_axle", "PLA_brace_foot", ymin=0), pick("chassis", "STEEL_saddle")),
        ("1 쇼크타워: 새들 -> 척추(AL8080)",
         pick("chassis", "STEEL_saddle"), pick("chassis", "AL8080")),
        ("2 랙마운트: 랙 이어 -> 브래킷",
         pick("steering", "mount_ear_R"), pick("steering", "STEEL_rack_mount_R")),
        ("2 랙마운트: 브래킷 -> 전축 크로스(AL4080)",
         pick("steering", "STEEL_rack_mount"), pick("chassis", "AL4080")),
        ("3 배터리: 스트랩 -> 팩 리드 림",
         pick("battery", "STEEL_pack_strap"), pick("battery", "PLA_lid_rim")),
        ("3 배터리: 스트랩 -> 척추(AL8080)",
         pick("battery", "STEEL_pack_strap"), pick("chassis", "AL8080")),
        ("3 배터리: 크래들 트레이 -> 척추 상면",
         pick("battery", "PLA_pack_cradle"), pick("chassis", "AL8080")),
        ("3 배터리: 크래들 트레이 -> 팩 트레이",
         pick("battery", "PLA_pack_cradle"), pick("battery", "PLA_pack_tray")),
        ("4 시트: 시트 베이스 -> 종레일",
         pick("body", "SEAT_base"), pick("chassis", "STEEL_seat_rail")),
        ("4 시트: 종레일 -> 횡빔",
         pick("chassis", "STEEL_seat_rail"), pick("chassis", "STEEL_seat_beam")),
        ("4 시트: 횡빔 -> 척추 하면",
         pick("chassis", "STEEL_seat_beam"), pick("chassis", "AL8080")),
        ("4 시트: 척추 클램프 -> 척추 측면",
         pick("chassis", "STEEL_seat_clamp"), pick("chassis", "AL8080")),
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
    hp = steer_hardpoints(+1, x_axle=1050.0, track_mm=1250.0, axle_z=AXLE_Z)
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
    sys.exit(1 if fails else 0)
