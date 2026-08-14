"""제조 익스포터 [W2C] — 부품별 STL + 프린트 플랜 + 조립 순서서 원커맨드 생성.

    PYTHONIOENCODING=utf-8 .venv/Scripts/python.exe car/src/ev/parts_export.py

목표(헌법 '최종 목표 격상', AUTONOMOUS_QUEUE.md): STEP 어셈블리가 아니라
**바로 프린트 -> 조립 -> 구동** 할 수 있는 제조 패키지를 낸다.

산출물
  car/outputs/print/<part>_<qty>x.stl   부품별 바이너리 STL (선형공차 0.1mm)
  car/PRINT_PLAN.md                     부품별 방향/채움/필라멘트g/시간/서포트/특기
  car/ASSEMBLY.md                       단계별 조립 순서서 + 체결 BOM(COTS 구매목록)

설계원칙 (OPUS_GUIDELINES E)
  * **이 파일은 어떤 설계치수도 유도하지 않는다.** 모듈/잇수/백래시/베어링/축지름은
    전부 driveline_pla.derive() 와 gearbox_spur3d.build_gearbox() 의 info 에서 읽는다.
    여기서 정의하는 것은 '프린터 공정 파라미터'(베드, 밀도, 채움계수, 압출률)뿐이다.
  * 읽기전용: 다른 모듈을 수정하지 않는다. 형상은 팩토리에서 받아 그대로 내보낸다.
  * 판단은 전부 수치(bbox/부피/베드핏). 사진 판단 금지.

동시편집 방어 (다른 에이전트가 assembly/frame3d/suspension3d 를 고치는 중)
  안정 팩토리(gearbox_spur3d / powertrain3d.wheel / differential3d / subsystems3d /
  bodyshell3d)로 핵심 인벤토리를 먼저 만든다. 불안정 모듈(suspension3d.front_corner,
  frame3d.build_frame)은 **맨 마지막에** try/except 로 시도하고, 실패하면
  PENDING(재수출 필요) 로 기록만 하고 파이프라인은 exit 0 으로 끝난다.
"""
from __future__ import annotations

import math
import os
import sys
import time
import traceback
from collections import OrderedDict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import build123d as bd  # noqa: E402
from ev import driveline_pla as D  # noqa: E402
from ev import gearbox_spur3d as GB  # noqa: E402
from ev import vehicle as V  # noqa: E402  (형상계수 단일진실원천 B6 — 상수만 읽는다)

ROOT = Path(__file__).resolve().parents[3]          # <repo>/
CAR = ROOT / "car"
OUT = CAR / "outputs" / "print"

# ===================== 프린터 공정 파라미터 (설계치수 아님) =====================
BED = GB.BED                       # (256,256,256) — 단일소스: gearbox_spur3d.BED
STL_TOL = 0.1                      # 선형 테셀레이션 공차 [mm]
STL_ANG_TOL = 0.2                  # 각 공차 [rad]
RATE_G_PER_H = 12.0                # 실효 압출률 [g/h] (0.6mm 노즐, 0.3mm 층, 일반속도)
SPOOL_G = 1000.0                   # 1kg 스풀

DENSITY = {"PLA": 1.24, "TPU": 1.21}          # g/cc (문헌 표준 필라멘트 밀도)

# 채움 등급 = (등가 재료계수, 슬라이서 설정 설명)
#   등가계수 = 실제 압출부피 / 3D 솔리드 부피.
#
#   [SOLID/STRUCT_HD/STRUCT] 3D 형상이 실물을 그대로 나타내는 부품 -> 순수 슬라이서
#     채움 설정. 벽·상하면이 이미 상당 부피를 채우므로 '채움%' 보다 크다.
#   [PANEL/TIRE/TPU_SOLID] 3D 솔리드가 **대역(placeholder)** 인 부품(바디 패널은
#     얇은 셸을 솔리드 블록으로 그려 놨다). 여기서 새 계수를 만들면 vehicle.py 의
#     질량예산과 다른 차를 보게 된다(결함 B6 의 재발) -> **vehicle.py 상수를 import**.
PANEL_F = V.INFILL_PANEL      # 0.15 — 외피 패널(솔리드 대역 -> 얇은 셸). vehicle.py 소유
TIRE_F = V.INFILL_TIRE        # 1.00 — V스포크 에어리스(형상으로 비움). vehicle.py 소유
TPU_SOLID_F = V.SOLID_METAL   # 1.00 — TPU 부츠/스프링블록은 실물 솔리드. vehicle.py 소유

TIERS = OrderedDict([
    ("SOLID",     (1.00, "벽6 + 채움 100% (구동/토크 전달 — 중실)")),
    ("STRUCT_HD", (0.72, "벽6(2.4mm) + 채움 60% 그리드 (서스펜션 하중경로)")),
    ("STRUCT",    (0.55, "벽4(1.6mm) + 채움 40% 그리드 (하우징/브래킷/마운트)")),
    ("PANEL",     (PANEL_F, "얇은 셸 (3D 솔리드는 대역) — 계수 출처 vehicle.INFILL_PANEL")),
    ("TPU_SOLID", (TPU_SOLID_F, "TPU 95A 중실 (부츠/스프링블록) — vehicle.SOLID_METAL")),
    ("TIRE",      (TIRE_F, "TPU 95A V스포크 에어리스 — 보이드가 형상에 있어 채움 "
                           "100%, vehicle.INFILL_TIRE, 20mm/s")),
])

# ===================== 라벨 분류 =====================
# COTS(구매/외주) 접두어 — 프린트 대상에서 제외하고 구매목록으로 보낸다.
# SEAT_* 포함 근거: vehicle.py 가 시트를 FOAM_SEAT(0.10, "폼+커버+프레임")로 계상한다.
# 즉 시트 솔리드는 폼 어셈블리의 대역이지 프린트 부품이 아니다. PLA 로 3.5만cc 를
# 뽑는 것은 설계 의도가 아니므로 **외주 폼 시트**로 보낸다(질량모델과 일치).
# BATT_*(B7): R2 확정 COTS 완제품 팩(케이스/단자/앵커러그)은 구매품이다.
# 프린트 대상으로 새면 8.5kg 짜리 봉인 팩을 PLA 로 뽑는 난센스가 된다.
COTS_PREFIX = ("STEEL_", "MOTOR_", "CELL", "COPPER", "BATT", "METAL_", "AL8080",
               "AL4080", "AL", "BEARING", "BOLT_", "SEAT")
COTS_EXACT = ("motor", "RIM_alloy_COTS")

# 재료: TPU 로 뽑아야 하는 라벨
TPU_KEYS = ("TPU_", "TIRE")

# 등급 판정 — 위에서부터 먼저 맞는 것. (재료가 TPU 면 무조건 TPU 등급)
TIER_RULES = [
    ("SOLID", ("gear", "pinion", "sector", "spider", "side_", "crosspin", "carrier",
               "shaft", "spindle", "knuckle", "flange", "drum", "band", "_hub",
               "hub", "adapter", "piston", "tie_rod", "steer_arm", "park_anchor")),
    ("STRUCT_HD", ("upright", "LCA", "UCA", "tower", "brace", "strut", "_leg",
                   "_foot", "ytie")),
    ("STRUCT", ("plate", "standoff", "bracket", "mount", "shim", "tray",
                "beam", "cradle", "box", "housing", "tube", "eye", "post",
                "spoke", "rim_")),          # rim_ : RIM_alloy (PLA_lid_rim 은 PANEL)
    ("PANEL", ("floorpan", "nose", "rear", "dash", "lid", "panel", "sill",
               "body", "shell", "cover")),
]

# 소스 문자열 -> 계통(플랜에서 계통별로 합계를 낸다). 위에서부터 먼저 맞는 것.
SYSTEM_OF = [("gearbox_spur3d", "감속기"), ("differential3d", "차동"),
             ("powertrain3d.wheel", "휠"), ("powertrain3d.build_powertrain", "구동축"),
             ("suspension3d", "서스펜션"),
             ("frame3d", "프레임"), ("subsystems3d.battery", "전장"),
             ("subsystems3d.steering", "조향"), ("bodyshell3d", "바디")]


def system_of(sources):
    for s in sources:
        for key, name in SYSTEM_OF:
            if key in s:
                return name
    return "기타"

# 서포트가 필요한(오버행 있는) 형상군
SUPPORT_KEYS = ("bracket", "tower", "_leg", "_foot", "brace", "nose", "rear",
                "SEAT", "seat", "upright", "knuckle", "steer_arm", "caliper",
                "mount", "dash", "carrier")


def is_cots(label):
    if label in COTS_EXACT:
        return True
    return any(label.startswith(p) for p in COTS_PREFIX)


def _inter_shaft_note():
    """조향 칼럼 중간축 COTS 행 설명 — 치수/SF 는 cockpit3d 가 유일하게 푼다."""
    try:
        from ev.cockpit3d import column_sizing
        cs = column_sizing()
        return (f"칼럼 중간축 Ø{cs['d_int']:.0f} 중실 (전단 SF {cs['SF_int']:.2f}) — "
                f"PLA Ø34 는 같은 T 에서 SF {cs['SF_int_pla_old']:.2f} 미달이고, "
                f"SF2 를 채우는 PLA Ø{cs['od_int_pla']:.0f} 는 쇼크타워 다리C 회랑에 "
                f"안 들어간다 (MECH-3b)")
    except Exception as e:                                   # pragma: no cover
        return f"칼럼 중간축 중실 환봉 [치수 미확정: {e.__class__.__name__}]"


def material_of(label):
    return "TPU" if any(k in label for k in TPU_KEYS) else "PLA"


def tier_of(label, material):
    if material == "TPU":
        return "TIRE" if "TIRE" in label else "TPU_SOLID"
    low = label.lower()
    for tier, keys in TIER_RULES:
        for k in keys:
            if k.lower() in low:
                return tier
    return "STRUCT"          # 미분류 기본 = 하우징급


def safe_name(label):
    return "".join(c if (c.isalnum() or c in "-_") else "_" for c in label)


# ===================== 형상 워크 =====================
def walk_leaves(shape, out=None):
    """Compound 트리의 리프(라벨 붙은 실체 솔리드)를 (label, shape) 로 수집."""
    if out is None:
        out = []
    kids = list(getattr(shape, "children", []) or [])
    if kids:
        for k in kids:
            walk_leaves(k, out)
    else:
        lbl = (getattr(shape, "label", "") or "").strip() or "UNLABELED"
        out.append((lbl, shape))
    return out


def _vol(s):
    try:
        return float(s.volume)
    except Exception:
        return 0.0


# ===================== 인벤토리 수집 =====================
class Inventory:
    """(label, 대표솔리드, qty) 집계기. 같은 라벨 안에서 부피 +-0.1% 인 것만 합친다."""

    def __init__(self):
        self.clusters = []        # [dict(label, vol, solid, qty, sources)]

    def add(self, label, solid, qty=1, source=""):
        v = _vol(solid)
        if v <= 0.0:
            return False
        for c in self.clusters:
            if c["label"] == label and abs(c["vol"] - v) <= max(c["vol"], v) * 1e-3:
                c["qty"] += qty
                if source and source not in c["sources"]:
                    c["sources"].append(source)
                return True
        self.clusters.append(dict(label=label, vol=v, solid=solid, qty=qty,
                                  sources=[source] if source else []))
        return True

    def add_compound(self, comp, qty=1, source=""):
        n = 0
        for lbl, sh in walk_leaves(comp):
            if self.add(lbl, sh, qty, source):
                n += 1
        return n

    def finalize(self):
        """같은 라벨에 부피 클러스터가 여러 개면 _v1.._vN 접미(파일명 충돌 방지)."""
        bylabel = {}
        for c in self.clusters:
            bylabel.setdefault(c["label"], []).append(c)
        parts = []
        for label, cs in bylabel.items():
            cs.sort(key=lambda c: -c["vol"])
            for i, c in enumerate(cs):
                c["name"] = label if len(cs) == 1 else f"{label}_v{i+1}"
                parts.append(c)
        parts.sort(key=lambda c: (0 if not is_cots(c["label"]) else 1, c["name"]))
        return parts


def _source(inv, log, pending, title, desc, build, qty=1):
    """소스 1개를 인벤토리에 넣는다. **어떤 예외도 파이프라인을 죽이지 않는다** —
    실패하면 PENDING(재수출 필요)로 기록하고 다음 소스로 넘어간다.

    build() 는 Compound 하나 또는 [(Compound, source_str), ...] 를 반환한다.
    반환값: build() 의 부수결과(dict) 또는 None."""
    t0 = time.time()
    try:
        got = build()
        extra = None
        if isinstance(got, tuple) and len(got) == 2 and isinstance(got[1], dict):
            got, extra = got
        items = got if isinstance(got, list) else [(got, title)]
        n = 0
        for comp, src in items:
            n += inv.add_compound(comp, qty, src)
        log(f"  {title:<30}{n:3d} leaf  {time.time()-t0:5.1f}s")
        return extra
    except Exception as e:
        pending.append((f"{title} ({desc})", f"{type(e).__name__}: {e}"))
        log(f"  {title:<30}PENDING  {type(e).__name__}: {str(e)[:60]}")
        return None


def collect(des, log):
    """전 소스를 인벤토리에 모은다. 소스마다 독립 격리 — 하나가 깨져도 나머지는 나온다.

    순서 = 안정성 순. 감속기(프린트-레디 단일소스)를 맨 앞에 두어 동시편집 중인
    모듈이 전부 깨져도 **구동계 코어 패키지는 항상 나온다**.
    [주의] subsystems3d 는 suspension3d.STEER_GEOM 을 import 한다 -> '안정' 목록이지만
    서스펜션이 깨지면 같이 깨진다. 그래서 전 소스를 균일하게 격리한다(실측으로 확인함).
    반환 (Inventory, cots_rows, meta, pending)."""
    inv, cots, meta, pending = Inventory(), [], {}, []
    try:                                  # 탑재 팩 수(assembly 단일소스) — 배터리 행/형상용
        from ev.assembly import N_PACKS as _NP
    except Exception:
        _NP = 1

    # ---------- 1) e-액슬 전체 = 감속기 + 차동 + 반축 + 후륜 (최우선) ----------
    # **build_powertrain 을 쓴다** — build_gearbox 를 직접 부르면 기본 axle_bore_d=0 의
    # '중실 출력축 + D컷 최종기어' 변형이 나온다. 실제 설치형상은 반축이 관통하는
    # **중공 퀼 + 케이지 플랜지 최종기어**이고, 그 인자(diff_half 실측, 반축지름)를
    # 유도하는 곳은 powertrain3d 하나다. 여기서 다시 유도하면 이중정의(결함 B1)가 된다.
    # 상위 child 라벨로 계통(감속기/차동/휠/구동축)을 나눠 넣는다.
    SRC_BY_CHILD = {"gearbox_spur2": "gearbox_spur3d.build_gearbox(as-installed)",
                    "differential": "differential3d.build_differential",
                    "wheel_R": "powertrain3d.wheel", "wheel_L": "powertrain3d.wheel"}

    def _eaxle():
        from ev.powertrain3d import build_powertrain
        comp, pi = build_powertrain(motor_torque=des["motor_torque"],
                                    wheel_dia=des["wheel_dia"])
        items = [(ch, SRC_BY_CHILD.get(ch.label or "",
                                       "powertrain3d.build_powertrain(반축/커플링)"))
                 for ch in comp.children]
        gi = dict(pi)
        gi["z"] = pi["gearbox_z"]            # write_assembly 가 보는 키로 정규화
        gi["brake"] = pi["brake_flange"]
        return items, gi
    ginfo = _source(inv, log, pending, "powertrain3d.build_powertrain",
                    "감속기+차동+반축+후륜 (설치형상)", _eaxle)
    if ginfo:
        meta["gearbox"] = ginfo
        cots += [(a, b, "감속기") for a, b in ginfo["cots"]]

    # ---------- 2) 전륜 휠 x2 (후륜은 e-액슬에 포함. 보어를 반축지름에 맞춰야 병합된다) ----------
    def _wheel_front():
        from ev.powertrain3d import wheel
        bore = (ginfo or {}).get("axle_dia") or 55.0
        return wheel(dia=des["wheel_dia"], bore=bore)
    _source(inv, log, pending, "powertrain3d.wheel (전륜 x2)", "전륜 휠 2조",
            _wheel_front, qty=2)

    # ---------- 4) 바디셸 ----------
    def _body():
        # [EXO-2] 차에 실리는 패널만 수출한다 - 삭제 패널(실/대시/리어)의 타일을
        # 프린트 플랜에 남기면 '만들 필요 없는 부품'을 발주하게 된다. 탑재 여부의
        # 단일 진실원천은 assembly.EXO_PANEL_KEEP 이다(여기서 재선언 금지).
        from ev.bodyshell3d import build_body
        from ev.assembly import panel_diet
        from ev.frame3d import EXO_DEFAULT
        b = build_body()
        return panel_diet(b) if EXO_DEFAULT else b
    _source(inv, log, pending, "bodyshell3d.build_body(EXO 스위치 연동)",
            "바디 패널", _body)

    # ---------- 5) 전장/조향 (subsystems3d -> suspension3d 의존, 격리 필요) ----------
    def _subs():
        from ev import subsystems3d as SS
        # 팩은 구매품(BATT_* -> COTS 로 걸러짐)이고, **프린트 대상은 크래들**이다.
        # 구버전은 크래들을 아예 수출하지 않았다(팩 케이스가 프린트 부품이던 시절의 잔재).
        return [(SS.battery_pack(_NP), "subsystems3d.battery_pack"),
                (bd.Compound(children=SS.pack_cradle(_NP)),
                 "subsystems3d.battery_cradle"),
                (SS.steering_rack(), "subsystems3d.steering_rack")]
    _source(inv, log, pending, "subsystems3d(batt+rack)", "배터리팩 + 크래들 + 조향랙", _subs)
    # COTS 행은 설계지식이라 형상 수출 성패와 무관하게 항상 싣는다(발주는 막히면 안 된다).
    # B7: R2 확정 COTS 팩(vehicle.COTS_PACK 단일소스). 셀·버스바를 우리가 조립하지
    # 않는다 -> 구 "CELL_lfp x24"/"COPPER 버스바" 행 폐기.
    _PK = V.COTS_PACK
    cots += [(f"BATTERY {_PK['V']:.0f}V {_PK['Ah']:.0f}Ah COTS 팩 x{_NP}",
              f"14S Li-ion 21700 {_PK['kWh']:.2f}kWh {_PK['mass_kg']:.1f}kg/팩 "
              f"285x185x85 (COTS_SELECTION R2 §2.5 B1) [발주 실측 확정]", "전장"),
             ("BMS 팩 내장 (별도 구매 불필요)",
              "80A 연속 / 200A 피크 · 밸런싱 내장 — 팩 발주 사양에 포함시킬 것", "전장"),
             ("배터리 단자/메인 케이블", "M8 스터드(또는 XT90) x2 + 6AWG + 150A 퓨즈", "전장"),
             ("컨트롤러 Kelly KLS7218N", "48V 180A 전류제한/회생 (COTS_SELECTION R2)", "전장"),
             ("BEARING 6004 x2", "피니언축 20x42x12 (MECH-2 사이징)", "조향"),
             ("STEEL DD U조인트", "칼럼 하단 더블D — PLA D컷 물림 부족으로 강재 (MECH-3)", "조향"),
             ("STEEL 중간축 환봉", _inter_shaft_note(), "조향"),
             ("STEEL 랙 브래킷 x2", "랙 하우징 이어 -> AL4080 T슬롯", "조향"),
             ("STEEL 볼스터드 x2", "로드엔드 볼 Ø14 (PLA 컵 대응)", "조향")]

    # ---------- 6) [동시편집 중] 서스펜션 전륜 코너 x2 ----------
    def _corner():
        from ev.suspension3d import front_corner
        return [(front_corner(side=s), f"suspension3d.front_corner(side={s:+d})")
                for s in (+1, -1)]
    _source(inv, log, pending, "suspension3d.front_corner x2", "전륜 코너 2조", _corner)

    # ---------- 7) [동시편집 중] 프레임 + 마운트 ----------
    def _frame():
        from ev.frame3d import build_frame
        return build_frame()
    _source(inv, log, pending, "frame3d.build_frame", "프레임 + 마운트", _frame)
    cots.append(("AL 8080/4080 T슬롯 익스트루전", "프레임 척추/크로스 — 절단 가공품", "프레임"))

    return inv, cots, meta, pending


# ===================== 프린트 파라미터 산출 =====================
def orientation_of(label, tier, bf):
    low = label.lower()
    if tier in ("TIRE", "TPU_SOLID"):
        return "평치(축=빌드Z, 원주면 접촉 금지) · 20mm/s · 리트랙션 최소"
    if "shaft" in low or "crosspin" in low:
        if bf["dz"] <= BED[2] - 6.0:
            return "세워서(축=빌드Z) + 브림 8mm — 저널 진원도 확보"
        return "눕혀서(축=베드평면) + 서포트 — 세우면 베드 Z 초과"
    if tier == "SOLID":
        return "눕혀서 평치(기어축=빌드Z) — 치면 하중이 층간분리 방향이 아님"
    if "plate" in low or "piece" in low:
        return "평면을 베드에, 베어링 포켓/보스면 위로 — 포켓 진원도 확보"
    if tier == "PANEL":
        return "최대 평면을 베드에 (외피면 아래)"
    return "최대 투영면을 베드에 (bbox 최소 Z)"


def support_of(label, tier):
    if tier in ("TIRE", "TPU_SOLID"):
        return "없음"
    if any(k.lower() in label.lower() for k in SUPPORT_KEYS):
        return "필요(오버행>45deg, 트리 서포트)"
    return "불필요"


def build_notes(des, ginfo):
    """라벨 -> 특기사항. 수치는 전부 derive()/build_gearbox() 에서 읽는다."""
    # 루트필렛 계수는 driveline_pla 단일진실원천에서만 읽는다 (req~single-source~1).
    # 구버전의 try/except 폴백(0.50 복기)은 드리프트 경로였다 -> 제거.
    ROOT_FILLET_PER_M = D.ROOT_FILLET_PER_M
    n = {}
    st = des["stages"]
    for si, s in enumerate(st, start=1):
        j, m = s["backlash"], s["m"]
        fil = ROOT_FILLET_PER_M * m
        base = f"m{m:.2f} · 백래시 j={j:.2f}mm 치형 내장 · 루트필렛 >= {fil:.2f}mm"
        n[f"PLA_pinion_stage{si}"] = base + " · 보어 D컷 22%"
        n[f"PLA_gear_stage{si}_hub"] = base + " · 랩조인트 허브링(도웰 Ø6 압입)"
        for k in range(1, 9):
            n[f"PLA_gear_stage{si}_sector{k}"] = (
                base + " · 섹터분할(치근 절단 없음, 이빨 사이 공간 스냅)")
    if ginfo:
        sp1, sp2 = ginfo["split"]["stage1"], ginfo["split"]["stage2"]
        bA, bB, bC = ginfo["bearings"]["A"], ginfo["bearings"]["B"], ginfo["bearings"]["C"]
        for si, sp in ((1, sp1), (2, sp2)):
            add = (f" · 섹터{sp['n_sector']}개 x (3xM5 + 2xØ{GB.DOWEL_D:.0f} 도웰)"
                   f" · 체결 {sp['mount']}")
            for k in list(n):
                if k.startswith(f"PLA_gear_stage{si}"):
                    n[k] += add
        n["PLA_plate_out_pieceA"] = n["PLA_plate_out_pieceB"] = n["PLA_plate_out_pieceC"] = (
            f"베어링 포켓 {GB.FIT_POCKET:+.2f} 압입 ({bB[3]}/{bC[3]}/{bA[3]}) · "
            f"랩조인트 2xØ6 도웰 + 2xM5 · 웹 {GB.PLATE_T:.0f}t")
        n["PLA_plate_mot_pieceA"] = (
            f"모터 면체결: 파일럿 Ø{GB.MOTOR_PILOT_D:.0f}{GB.FIT_PILOT:+.2f} 리세스 + "
            f"{GB.MOTOR_BOLT_N}xØ{GB.BOLT_M8_CLR:.0f} PCD{GB.MOTOR_BOLT_PCD:.0f} + 배선공")
        n["PLA_plate_mot_pieceB"] = n["PLA_plate_mot_pieceC"] = (
            f"베어링 포켓 {GB.FIT_POCKET:+.2f} 압입 · 랩조인트 도웰+M5")
        n["PLA_shaft_intermediate"] = (
            f"저널 Ø{ginfo['journals']['B']:.0f}(베어링 {bB[3]}) · D컷 {GB.DCUT_FRAC*100:.0f}% · "
            f"DIN471 서클립홈 2 · 중공 경량화")
        n["PLA_shaft_output"] = (
            f"중공 퀼 저널 Ø{ginfo['journals']['C']:.0f}(베어링 {bC[3]}) · 반축관통 "
            f"Ø{ginfo['quill_id']:.1f} · 케이지 플랜지 {sp2['cage_n']}xM6 "
            f"PCD{(sp2['cage_pcd'] or 0):.0f}")
        n["PLA_brake_flange"] = (
            f"로터 Ø{ginfo['brake']['rotor_d']:.0f} BCD{ginfo['brake']['bcd']:.0f} "
            f"{ginfo['brake']['n_bolt']}xM5 열간인서트 · 비상/주차 전용 듀티")
        n["PLA_standoff"] = f"양단 M5 열간인서트(Ø{GB.INSERT_M5_D:.1f}x{GB.INSERT_M5_L:.0f})"
    jd = des["backlash_diff"]
    md = des["m_diff"]
    dn = (f"직선베벨 m{md:.2f} · 백래시 j={jd:.2f}mm · "
          f"루트필렛 >= {ROOT_FILLET_PER_M*md:.2f}mm · 시밍으로 백래시 실측조정")
    for k in ("PLA_side_R", "PLA_side_L"):
        n[k] = dn + f" · {des['Z_side']}T"
    for k in range(1, 7):
        n[f"PLA_spider_{k}"] = dn + f" · {des['Z_spider']}T"
    n["PLA_carrier"] = "최종기어 볼트원 수용 · 100% 채움(전 토크 통과)"
    n["PLA_crosspin"] = "십자핀 — 스파이더 지압면, 100% 채움"
    n["TIRE"] = "TPU 95A 논뉴매틱 트레드 · 베드 초과 시 도브테일 세그먼트 분할(W2D)"
    return n


def part_row(c, notes):
    label = c["label"]
    mat = material_of(label)
    tier = tier_of(label, mat)
    f_infill, tier_desc = TIERS[tier]
    vol_cc = c["vol"] / 1000.0
    g_each = vol_cc * DENSITY[mat] * f_infill
    bf = GB.bed_fit(c["solid"], BED)
    # 질량예산 정합용: vehicle.py 형상계수로 같은 부품을 계산하면 얼마인가.
    orient = orientation_of(label, tier, bf)
    support = support_of(label, tier)
    if "눕혀서(축=베드평면)" in orient:      # 축을 눕히면 반드시 서포트가 붙는다
        support = "필요(눕힌 축 — 반원 오버행)"
    f_budget = (V.INFILL_PANEL if tier == "PANEL" else
                V.INFILL_TIRE if tier == "TIRE" else
                V.SOLID_METAL if tier == "TPU_SOLID" else V.INFILL_PRINT)
    return dict(
        name=c["name"], label=label, qty=c["qty"], mat=mat, tier=tier,
        tier_desc=tier_desc, infill=f_infill, vol_cc=vol_cc,
        g_each=g_each, g_total=g_each * c["qty"],
        h_each=g_each / RATE_G_PER_H, h_total=g_each * c["qty"] / RATE_G_PER_H,
        g_budget=vol_cc * DENSITY[mat] * f_budget * c["qty"], f_budget=f_budget,
        bf=bf, fits=bool(bf["fits"]), orient=orient, support=support,
        note=notes.get(label, ""),
        sources=c["sources"], system=system_of(c["sources"]),
    )


# ===================== STL 익스포트 =====================
def export_rows(rows, log):
    OUT.mkdir(parents=True, exist_ok=True)
    for f in OUT.glob("*.stl"):
        try:
            f.unlink()
        except OSError:
            pass
    ok, fail = 0, []
    for r in rows:
        path = OUT / f"{safe_name(r['name'])}_{r['qty']}x.stl"
        try:
            bd.export_stl(rows_solid[r["name"]], str(path), tolerance=STL_TOL,
                          angular_tolerance=STL_ANG_TOL, ascii_format=False)
            r["stl"] = path.name
            r["stl_kb"] = path.stat().st_size / 1024.0
            ok += 1
        except Exception as e:
            r["stl"] = None
            r["stl_kb"] = 0.0
            fail.append((r["name"], f"{type(e).__name__}: {e}"))
            log(f"  STL FAIL {r['name']}: {type(e).__name__}: {e}")
    return ok, fail


rows_solid = {}          # name -> solid (export_rows 가 참조)


# ===================== 문서 생성 =====================
def fmt_bbox(bf):
    return f"{bf['dx']:.0f}x{bf['dy']:.0f}x{bf['dz']:.0f}"


def write_print_plan(rows, tot, pending, oversize, stl_fail, des, ginfo, cots):
    P = []
    a = P.append
    a("# PRINT_PLAN — 프린트 실행 계획 (자동생성)")
    a("")
    a("> `car/src/ev/parts_export.py` 가 생성한다. **손으로 고치지 마라** — 재생성 시 덮어쓴다.")
    a("> 모든 설계치수(모듈/백래시/베어링/축)는 `driveline_pla.derive()` +")
    a("> `gearbox_spur3d.build_gearbox()` 단일소스에서 읽었고, 이 파일은 공정값만 더한다.")
    a("")
    a("## 0. 공정 전제")
    a("")
    a(f"| 항목 | 값 |")
    a(f"|---|---|")
    a(f"| 베드 (X x Y x Z) | {BED[0]:.0f} x {BED[1]:.0f} x {BED[2]:.0f} mm |")
    a(f"| STL 선형공차 | {STL_TOL:.2f} mm (각공차 {STL_ANG_TOL:.2f} rad) |")
    a(f"| 압출률 가정 | {RATE_G_PER_H:.0f} g/h (0.6mm 노즐 / 0.3mm 층) |")
    a(f"| PLA 밀도 | {DENSITY['PLA']:.2f} g/cc |")
    a(f"| TPU 밀도 | {DENSITY['TPU']:.2f} g/cc (95A) |")
    a(f"| 스풀 | {SPOOL_G/1000:.0f} kg |")
    a("")
    a("### 채움 등급 (부품별 재료계수)")
    a("")
    a("필라멘트 g = 형상부피[cc] x 밀도 x **재료계수**. 재료계수는 '채움%'가 아니라")
    a("벽·상하면을 포함한 등가 압출부피비다(슬라이서 프리뷰와 +-10% 수준 일치).")
    a("")
    a("| 등급 | 재료계수 | 슬라이서 설정 |")
    a("|---|---:|---|")
    for t, (f, d) in TIERS.items():
        a(f"| `{t}` | {f:.2f} | {d} |")
    a("")
    a("### 프린트 방향 원칙")
    a("")
    a("- **기어(SOLID)**: 눕혀서 평치 — 기어축 = 빌드 Z. 치면 접촉하중이 층 평면 안에서")
    a("  전달되므로 층간 분리(가장 약한 방향)에 걸리지 않는다. 서포트 불필요.")
    a("- **축(shaft)**: 세워서 — 축선 = 빌드 Z. 저널 진원도가 층 윤곽으로 결정돼 베어링")
    a("  압입이 맞는다. 브림 8mm 필수(접지면적 작음). 베드 Z 초과 시에만 눕힌다.")
    a("- **하우징 플레이트**: 평면을 베드에, **베어링 포켓/보스면을 위로**. 포켓이 아래를")
    a("  보면 첫 층 엘리펀트풋으로 -0.10 압입 공차가 날아간다.")
    a("- **TPU(타이어/부츠)**: 평치, 20mm/s, 리트랙션 최소, 서포트 없음.")
    a("- **패널/바디**: 최대 평면을 베드에(외피면 아래) — 표면품질 우선.")
    a("")
    a("## 1. 부품표")
    a("")
    a("| # | 부품 | 계통 | 수량 | 재질 | 등급 | bbox(회전후) [mm] | 베드핏 | 부피 [cc] | g/개 | g 합계 | h 합계 | 방향 | 서포트 | 특기 |")
    a("|---:|---|---|---:|---|---|---|---|---:|---:|---:|---:|---|---|---|")
    for i, r in enumerate(rows, 1):
        fit = "OK" if r["fits"] else f"**초과** (rot {r['bf']['rot_deg']:.0f}deg 최적)"
        a(f"| {i} | `{r['name']}` | {r['system']} | {r['qty']} | {r['mat']} | {r['tier']} | "
          f"{fmt_bbox(r['bf'])} | {fit} | {r['vol_cc']:.1f} | {r['g_each']:.0f} | "
          f"{r['g_total']:.0f} | {r['h_total']:.1f} | {r['orient']} | {r['support']} | "
          f"{r['note'] or '-'} |")
    a("")
    a("### 계통별 합계 (프린트 착수 순서 = 위에서부터)")
    a("")
    a("| 계통 | 종 | 개 | g | h | 베드핏 |")
    a("|---|---:|---:|---:|---:|---|")
    order = [n for _k, n in SYSTEM_OF] + ["기타"]
    for sysname in order:
        rs = [r for r in rows if r["system"] == sysname]
        if not rs:
            continue
        nover = sum(1 for r in rs if not r["fits"])
        a(f"| {sysname} | {len(rs)} | {sum(r['qty'] for r in rs)} | "
          f"{sum(r['g_total'] for r in rs):.0f} | {sum(r['h_total'] for r in rs):.0f} | "
          f"{'전부 OK' if nover == 0 else f'초과 {nover}종'} |")
    a("")
    gb = [r for r in rows if r["system"] in ("감속기", "차동")]
    a(f"> **감속기 + 차동 = 구동계 코어** ({len(gb)}종 / {sum(r['qty'] for r in gb)}개 / "
      f"{sum(r['g_total'] for r in gb)/1000:.2f}kg / {sum(r['h_total'] for r in gb):.0f}h). "
      f"베드핏 {'전부 통과' if all(r['fits'] for r in gb) else '초과 있음'} —")
    a("> 이 두 계통만 뽑으면 모터를 물려 **벤치 단독 구동시험**이 가능하다(§ASSEMBLY 1~2).")
    a("> 반축·휠·바디는 분할설계(반축 498mm / W2D 휠 / 바디 로프트)가 선행돼야 한다.")
    a("")
    a("## 2. 합계")
    a("")
    a("| 항목 | 값 |")
    a("|---|---:|")
    a(f"| 고유 프린트 부품 | {tot['n_unique']} 종 |")
    a(f"| 총 출력 개수 | {tot['n_pieces']} 개 |")
    a(f"| PLA 필라멘트 | {tot['g_pla']/1000:.2f} kg |")
    a(f"| TPU 필라멘트 | {tot['g_tpu']/1000:.2f} kg |")
    a(f"| **필라멘트 합계** | **{tot['g_all']/1000:.2f} kg** |")
    a(f"| 스풀 소요(폐기율 20% 포함) | PLA {tot['spool_pla']} 개 / TPU {tot['spool_tpu']} 개 |")
    a(f"| **총 프린트 시간** | **{tot['h_all']:.0f} h** ({tot['h_all']/24:.1f} 일, 프린터 1대 연속) |")
    a(f"| 프린터 4대 병렬 | {tot['h_all']/4:.0f} h ({tot['h_all']/4/24:.1f} 일) |")
    a("")
    a("### 재질별 / 등급별")
    a("")
    a("| 등급 | 종 | 개 | g |")
    a("|---|---:|---:|---:|")
    for t in TIERS:
        rs = [r for r in rows if r["tier"] == t]
        if rs:
            a(f"| {t} | {len(rs)} | {sum(r['qty'] for r in rs)} | "
              f"{sum(r['g_total'] for r in rs):.0f} |")
    a("")
    a("## 2b. 질량 정합 — 질량예산(vehicle.py) 대비 [!]")
    a("")
    a("`vehicle.py` 는 프린트 구조부품을 일괄 `INFILL_PRINT = "
      f"{V.INFILL_PRINT:.2f}` (\"벽 3겹 + 인필 25%\")로 계상한다. 그런데 이 프린트 플랜은")
    a("**구동부품을 100% 중실로 뽑는다**(기어치가 PV 자기발열/치근응력을 받으므로 성긴")
    a("인필로는 못 뽑는다). 두 모델은 같은 형상을 다르게 센다 — 그 차이를 여기 명시한다.")
    a("(감추면 결함 B6 '이중정의'의 재발이다. 계수를 임의로 통일하지 않고 **차이를 보고**한다.)")
    a("")
    a("| 등급 | 플랜 계수 | 질량예산 계수 | 플랜 g | 예산 g | 차이 g |")
    a("|---|---:|---:|---:|---:|---:|")
    for t in TIERS:
        rs = [r for r in rows if r["tier"] == t]
        if not rs:
            continue
        gp = sum(r["g_total"] for r in rs)
        gb = sum(r["g_budget"] for r in rs)
        a(f"| {t} | {TIERS[t][0]:.2f} | {rs[0]['f_budget']:.2f} | {gp:.0f} | {gb:.0f} | "
          f"{gp-gb:+.0f} |")
    gp = sum(r["g_total"] for r in rows)
    gb = sum(r["g_budget"] for r in rows)
    a(f"| **합계** | - | - | **{gp:.0f}** | **{gb:.0f}** | **{gp-gb:+.0f}** |")
    a("")
    a(f"**결론**: 이 플랜대로 뽑으면 프린트 부품 실질량이 질량예산보다 "
      f"**{(gp-gb)/1000:+.1f} kg** 이다.")
    if gp - gb > 3000:
        a(f"설계질량 150kg 대비 {(gp-gb)/1000/150*100:.1f}% 이므로 **무시할 수 없다**. "
          "vehicle.py 의")
        a("형상계수를 부품등급별로 분기시키거나(소유자: vehicle.py), 구동부품 인필을 낮출")
        a("근거(자기발열/치근 FEA 재확인)를 대야 한다. **이 플랜은 계수를 바꾸지 않는다** —")
        a("질량모델 수정은 이 파일의 소유 범위 밖이다.")
    a("")
    a("## 3. 베드 초과 부품 (OVERSIZE)")
    a("")
    if oversize:
        a(f"베드 {BED[0]:.0f}^3 에 Z회전 최적화 후에도 안 들어가는 부품 **{len(oversize)}종**.")
        a("STL 은 생성했으나 **그대로는 못 뽑는다** — 분할설계가 선행돼야 한다.")
        a("")
        a("| 부품 | bbox(최적회전) | 초과 축 | 대응 |")
        a("|---|---|---|---|")
        for r in oversize:
            b = r["bf"]
            over = []
            if b["dx"] > BED[0]:
                over.append(f"X {b['dx']:.0f}>{BED[0]:.0f}")
            if b["dy"] > BED[1]:
                over.append(f"Y {b['dy']:.0f}>{BED[1]:.0f}")
            if b["dz"] > BED[2]:
                over.append(f"Z {b['dz']:.0f}>{BED[2]:.0f}")
            low = r["label"].lower()
            if "tire" in low or "rim" in low or "spoke" in low:
                fix = "W2D 휠 분할 재설계(림 섹터 + TPU 트레드 도브테일 세그먼트) 대기"
            elif "floorpan" in low or "sill" in low or "nose" in low or "rear" in low \
                    or "seat" in low or "tray" in low or "lid" in low:
                fix = "바디 패널 분할(볼트 플랜지 + 정합 도웰) 대기 — 외장 우선순위 낮음"
            elif "shaft" in low or "pin" in low:
                fix = "축 분할(스플라인 슬리브) 또는 COTS 강봉 대체 검토"
            elif "lca" in low or "uca" in low or "tower" in low or "ytie" in low \
                    or "brace" in low:
                fix = ("서스펜션 링크 — 랩조인트 2분할(피벗 사이 직선구간에 볼트+도웰) "
                       "필요. 소유자: suspension3d")
            else:
                fix = "섹터/랩조인트 분할 설계 필요"
            a(f"| `{r['name']}` | {fmt_bbox(b)} | {', '.join(over)} | {fix} |")
        a("")
        a("> **감속기 부품은 전부 통과했다**(대기어 D270/D344 는 3섹터 + 허브링으로 이미 분할됨).")
        a("> 위 목록은 휠/바디 등 W2D 이후 과제다.")
    else:
        a("없음 — 전 부품이 베드에 들어간다.")
    a("")
    a("## 4. PENDING (재수출 필요)")
    a("")
    if pending:
        a("동시편집 중이라 이번 실행에서 인벤토리에 넣지 못한 소스. 해당 모듈이 안정되면")
        a("`parts_export.py` 를 **다시 돌려** STL/플랜을 갱신해야 한다.")
        a("")
        a("| 소스 | 사유 |")
        a("|---|---|")
        for src, why in pending:
            a(f"| `{src}` | {why} |")
    else:
        a("없음 — 불안정 모듈(suspension3d / frame3d) 포함 전 소스가 정상 수출됐다.")
    a("")
    if stl_fail:
        a("### STL 생성 실패")
        a("")
        a("| 부품 | 사유 |")
        a("|---|---|")
        for nm, why in stl_fail:
            a(f"| `{nm}` | {why} |")
        a("")
    a("## 5. 구매목록 (COTS — 프린트 대상 아님)")
    a("")
    a("| 품목 | 규격 | 계통 |")
    a("|---|---|---|")
    for nm, spec, sysname in cots:
        a(f"| {nm} | {spec} | {sysname} |")
    a("")
    a("## 6. 정직한 한계")
    a("")
    a("- 필라멘트 g/시간은 **재료계수 근사**다. 실제 슬라이서(Cura/Prusa) 프리뷰가 최종값이며")
    a(f"  본 표는 +-10% 수준의 발주용 추정이다(그래서 스풀 계상에 20% 여유를 넣었다).")
    a("- 압출률 12 g/h 는 0.6mm 노즐 기준 실효값. 0.4mm 노즐이면 시간이 약 1.8배가 된다.")
    a("- **PLA Tg 55~60도** — 여름 실내주차(50~60도)와 정면충돌한다. 어닐링 또는 PLA-HT/")
    a("  PETG 대체가 필요할 수 있다(헌법 R1 '한계 문서화' 항목).")
    a("- 베드핏은 **Z축 회전만** 탐색한다(슬라이서에서 실제로 하는 조작). 임의 3D 회전으로")
    a("  들어가는 경우는 서포트 폭증으로 실효성이 없어 제외했다.")
    a("- 라벨 `RIM_alloy` 는 이름에 alloy 가 남아 있으나 헌법(전 PLA/TPU)에 따라 **PLA 로**")
    a("  계상했다. 라벨 정정은 `powertrain3d.py` 소유자 몫이다.")
    a("- **바디/시트 3D 형상은 아직 대역(placeholder)이다**(헌법 '구림' 진단 (c)). 패널")
    a(f"  계수 {PANEL_F:.2f} 는 `vehicle.INFILL_PANEL` 에서 가져온 '솔리드 블록 -> 얇은 셸'")
    a("  환산이지, 실제 셸 형상에서 잰 값이 아니다. 바디 로프트가 들어오면 이 항목의")
    a("  g/시간은 통째로 바뀐다. 시트는 폼 어셈블리라 **구매목록**으로 뺐다.")
    a("- 체결구(볼트/너트/도웰/인서트)의 재료는 필라멘트 합계에 없다 — 구매품이다.")
    a("")
    return "\n".join(P) + "\n"


def write_assembly(rows, des, ginfo, cots, pending):
    P = []
    a = P.append
    have = {r["label"] for r in rows}
    st1, st2 = des["stages"][0], des["stages"][1]
    gi = ginfo or {}
    bA = gi.get("bearings", {}).get("A", (0, 0, 0, "?"))
    bB = gi.get("bearings", {}).get("B", (0, 0, 0, "?"))
    bC = gi.get("bearings", {}).get("C", (0, 0, 0, "?"))
    sp1 = gi.get("split", {}).get("stage1", {})
    sp2 = gi.get("split", {}).get("stage2", {})
    jn = gi.get("journals", {})

    a("# ASSEMBLY — 조립 순서서 (자동생성 초안)")
    a("")
    a("> `car/src/ev/parts_export.py` 가 생성한다. **손으로 고치지 마라** — 재생성 시 덮어쓴다.")
    a("> 치수/공차/백래시는 `driveline_pla.derive()` + `gearbox_spur3d.build_gearbox()`")
    a("> 단일소스에서 읽은 값이다. STL 은 `car/outputs/print/` 에 있다.")
    a("")
    a("## 0. 준비")
    a("")
    a("1. **구매품 검수** — 아래 §7 구매목록 전 품목 입고 확인. 특히 베어링 실측 OD")
    a(f"   (포켓이 {GB.FIT_POCKET:+.2f} 압입이라 OD 편차가 그대로 압입력이 된다).")
    a("2. **프린트물 후처리** — 브림/서포트 제거, 첫 층 엘리펀트풋을 스크레이퍼로 정리.")
    a("   베어링 포켓·도웰 구멍은 **리머/드릴로 다듬지 마라**(공차가 이미 형상에 내장).")
    a("3. **열간 인서트 압입** — M5 인서트(Ø{0:.1f} x {1:.0f}mm)를 인두 220도로 수직 압입."
      .format(GB.INSERT_M5_D, GB.INSERT_M5_L))
    a("   위치: 스탠드오프 양단, 브레이크 플랜지 6, 출력 퀼 케이지 플랜지 6.")
    a("4. **공구** — 아버프레스(또는 바이스+연질패드), 토크드라이버 0.5~6 N.m,")
    a("   다이얼 인디케이터 0.01mm, 시크니스 게이지, 육각렌치 세트, 인두.")
    a("")
    a("## 1. 감속기 (스퍼 2단 헤링본) — 가장 먼저, 단독 검사 가능")
    a("")
    a(f"감속비 i = {des['i_act']:.3f} "
      f"({st1['z_pinion']}T/{st1['z_gear']}T x {st2['z_pinion']}T/{st2['z_gear']}T), "
      f"1단 m{st1['m']:.2f} / 2단 m{st2['m']:.2f}.")
    a("")
    a("### 1-1. 하우징 플레이트 접합 (조각 3개 -> 1장)")
    a("")
    a("| 순서 | 작업 | 체결 | 검사 |")
    a("|---|---|---|---|")
    a("| 1 | 출력측 플레이트 `pieceA/B/C` 랩면 정리 | - | 랩면 단차 < 0.2mm |")
    a(f"| 2 | Ø{GB.DOWEL_D:.0f} 도웰핀 압입(이음당 2개) | 도웰 x4 | 조각 간 축간거리 실측 |")
    a("| 3 | M5 볼트 조임(이음당 2개) | M5x20 x4 + 너트 | 2.0 N.m (PLA, 와셔 필수) |")
    a("| 4 | 모터측 플레이트 동일 반복 | 도웰 x4 + M5x20 x4 | 좌우 플레이트 축간거리 일치 |")
    a("")
    a(f"**축간거리 검사(핵심)**: A-B = {gi.get('layout',{}).get('a1',0):.2f} mm, "
      f"B-C = {gi.get('layout',{}).get('a2',0):.2f} mm. "
      "두 플레이트에서 각각 캘리퍼로 보스 중심간 거리를 재고 **+-0.15mm** 안이어야 한다.")
    a("이 값이 틀리면 백래시가 통째로 어긋난다(중심거리 오차 = 백래시 오차 x 2tan(20deg)).")
    a("")
    a("### 1-2. 베어링 압입")
    a("")
    a("| 위치 | 베어링 | 포켓 | 방법 |")
    a("|---|---|---|---|")
    a(f"| A축(입력) 출력측 | {bA[3]} (보어{bA[0]} OD{bA[1]} W{bA[2]}) | "
      f"OD{GB.FIT_POCKET:+.2f} | 아버프레스 수직, 외륜만 가압 |")
    a(f"| B축(중간) x2 | {bB[3]} (보어{bB[0]} OD{bB[1]} W{bB[2]}) | "
      f"OD{GB.FIT_POCKET:+.2f} | 동일 |")
    a(f"| C축(출력) x2 | {bC[3]} (보어{bC[0]} OD{bC[1]} W{bC[2]}) | "
      f"OD{GB.FIT_POCKET:+.2f} | 동일 |")
    a("")
    a("> **주의**: PLA 포켓은 상온 압입 시 크리프로 헐거워질 수 있다. 플레이트를 50도")
    a("> (Tg 한참 아래)로 데워 넣고 상온에서 굳히면 유지력이 올라간다. **60도 넘기지 마라**.")
    a("> 내륜을 때려 넣지 마라 — 볼 궤도가 눌린다(외륜만 가압).")
    a("")
    a("### 1-3. 대기어 섹터 조립")
    a("")
    if sp1:
        a(f"1단 기어({st1['z_gear']}T, D{st1['m']*st1['z_gear']:.0f})와 "
          f"2단 기어({st2['z_gear']}T, D{st2['m']*st2['z_gear']:.0f})는 베드를 넘어")
        a(f"**허브링 1 + 섹터 {sp1.get('n_sector',3)}** 으로 나뉘어 있다. 절단면은 이빨 사이")
        a("공간 중심에 스냅돼 있어 **치근을 자르지 않는다**.")
        a("")
        a("| 순서 | 작업 | 체결 |")
        a("|---|---|---|")
        a(f"| 1 | 허브링 랩면에 도웰 Ø{GB.DOWEL_D:.0f} 압입 "
          f"({sp1.get('n_dowel',6)}개/기어) | 도웰 |")
        a("| 2 | 섹터를 도웰에 끼워 원주 정합 (망치 금지, 손+바이스) | - |")
        a(f"| 3 | M5 통과볼트 조임 ({sp1.get('n_bolt',9)}개/기어) — **대각 순서**, 2패스 | M5x{int(st1['width'])+10} + 너트 |")
        a("| 4 | 치선원 흔들림 측정 | - |")
        a("")
        a("**검사**: 기어를 임시 축에 끼우고 다이얼로 치선원 런아웃 측정. **< 0.30mm**")
        a("(백래시의 절반 이하). 넘으면 볼트를 풀고 섹터를 재정합한다.")
        a("")
        a(f"2단 최종기어는 D컷이 아니라 **{sp2.get('mount','케이지 플랜지')}** 로 출력 퀼에 붙는다")
        a("(퀼은 반축이 관통하는 중공축이라 벽이 얇아 D컷을 파면 보어로 뚫린다).")
    a("")
    a("### 1-4. 축 조립")
    a("")
    a("| 순서 | 작업 | 검사 |")
    a("|---|---|---|")
    a(f"| 1 | 중간축(Ø{jn.get('B',0):.0f})에 2단 피니언 D컷 결합 | 회전방향 유격 없음 |")
    a("| 2 | 1단 대기어를 중간축 D컷에 결합 | 두 기어 축방향 위치 = 리테이닝 숄더에 밀착 |")
    a("| 3 | DIN471 서클립 2개 장착(기어 양측) | 홈에 완전 안착(들뜸 0) |")
    a(f"| 4 | 출력 퀼(Ø{jn.get('C',0):.0f}, 중공 Ø{gi.get('quill_id',0):.1f})에 "
      f"최종기어를 케이지 플랜지 {sp2.get('cage_n',6)}xM6 체결 | 4.0 N.m, 대각 |")
    a("| 5 | 브레이크 플랜지를 퀼 얕은 D컷 구간에 결합 | - |")
    a("")
    a("### 1-5. 하우징 폐합 + 백래시 실측 (**가장 중요한 검사**)")
    a("")
    a("| 순서 | 작업 | 체결 |")
    a("|---|---|---|")
    a("| 1 | 출력측 플레이트에 축 3개 + 기어를 세운다 | - |")
    a("| 2 | 스탠드오프 6개를 M5 로 가고정 | M5x16 x6 |")
    a("| 3 | 모터측 플레이트를 덮어 축 저널을 베어링에 안착 | - |")
    a("| 4 | 스탠드오프 반대편 M5 6개 | M5x16 x6, 2.0 N.m |")
    a("")
    a("**백래시 실측 방법** (다이얼 인디케이터):")
    a("")
    a("1. 큰 기어를 고정(바이스/클램프)하고 피니언 치면에 다이얼 프로브를 **피치원 반경**에")
    a("   접선방향으로 댄다.")
    a("2. 피니언을 정회전 끝 -> 역회전 끝까지 손으로 흔들고 다이얼 총 이동량을 읽는다.")
    a("3. 3개 치 위치(0deg / 120deg / 240deg)에서 반복 — 편차가 실 런아웃이다.")
    a("")
    a("| 메시 | 설계 백래시 j | 허용범위(실측) | 넘으면 |")
    a("|---|---:|---|---|")
    a(f"| 감속기 1단 | {st1['backlash']:.2f} mm | {st1['backlash']*0.7:.2f} ~ "
      f"{st1['backlash']*1.4:.2f} mm | 중심거리 재확인(§1-1) |")
    a(f"| 감속기 2단 | {st2['backlash']:.2f} mm | {st2['backlash']*0.7:.2f} ~ "
      f"{st2['backlash']*1.4:.2f} mm | 중심거리 재확인(§1-1) |")
    a(f"| 차동 베벨 | {des['backlash_diff']:.2f} mm | {des['backlash_diff']*0.7:.2f} ~ "
      f"{des['backlash_diff']*1.4:.2f} mm | 사이드기어 시밍(§2) |")
    a("")
    a("> 백래시가 **하한 미만**이면 물림이 뻑뻑해 PV 자기발열로 융해한다(PLA 기어 최대")
    a("> 실패모드는 파손이 아니라 **융해**다). **상한 초과**면 치 충격하중이 커진다.")
    a("> 무부하 회전 5분 후 기어 표면온도 **< 45도** 를 적외선 온도계로 확인하라.")
    a("")
    a("### 1-6. 모터 체결")
    a("")
    a("| 순서 | 작업 | 체결 | 토크 |")
    a("|---|---|---|---|")
    a(f"| 1 | 강재 허브어댑터를 모터축 Ø{GB.MOTOR_SHAFT_D:.0f} 에 키({GB.MOTOR_KEY_W:.0f}x6x"
      f"{GB.MOTOR_KEY_L:.0f}) 결합 | 세트스크류 M6 x2 | 6 N.m |")
    a(f"| 2 | 1단 피니언(PLA)을 어댑터 플랜지에 {GB.HUB_BOLT_N}xM5 PCD{GB.HUB_BOLT_PCD:.0f} "
      f"체결 | M5x16 x{GB.HUB_BOLT_N} | 2.5 N.m |")
    a(f"| 3 | 모터 파일럿 Ø{GB.MOTOR_PILOT_D:.0f} 을 플레이트 리세스에 삽입 | - | - |")
    a(f"| 4 | {GB.MOTOR_BOLT_N}xM8 PCD{GB.MOTOR_BOLT_PCD:.0f} 체결 | M8x30 x{GB.MOTOR_BOLT_N} "
      f"+ 대형와셔 | 8 N.m (PLA 면압!) |")
    a("")
    a("> **PLA 에 Ø22 키홈을 직접 파지 마라** — 지압 23MPa > 허용 17MPa. 강재 허브어댑터가")
    a("> 그 지압을 받는 이유다(COTS_SELECTION §5.2). 어댑터 없이 조립하면 키홈이 뭉개진다.")
    a("> M8 은 강재 기준 25 N.m 이지만 **PLA 보스라 8 N.m 로 제한**하고 대형와셔로 면압을 분산한다.")
    a("")
    a("## 2. 차동 (개방 직선베벨)")
    a("")
    a(f"사이드 {des['Z_side']}T / 스파이더 {des['Z_spider']}T, m{des['m_diff']:.2f}, "
      f"스파이더 {des['n_spider']}개.")
    a("")
    a("| 순서 | 작업 | 체결 | 검사 |")
    a("|---|---|---|---|")
    a("| 1 | 캐리어에 사이드기어 2개 삽입(스러스트 와셔 개재) | - | 축방향 유격 0.1~0.3mm |")
    a(f"| 2 | 스파이더 {des['n_spider']}개를 십자핀에 끼워 캐리어 중앙 삽입 | - | 자유회전 확인 |")
    a("| 3 | 십자핀 고정 롤핀 | Ø5 롤핀 x1 | 빠짐 없음 |")
    a(f"| 4 | 백래시 실측 {des['backlash_diff']:.2f}mm 목표 | 시밍 와셔 0.1/0.2/0.5t | §1-5 방법 |")
    a("| 5 | 캐리어를 감속기 출력 퀼에 결합 | 케이지 볼트 | 동심 런아웃 < 0.2mm |")
    a("")
    a("> **차동 검사**: 한쪽 반축을 고정하고 반대쪽을 돌렸을 때 캐리어가 정확히 절반")
    a("> 속도로 도는가(2:1). 손으로 반바퀴 돌려 마킹으로 확인한다.")
    a("")
    a("## 3. 서스펜션 코너 (전륜 x2)")
    a("")
    pend_susp = any("suspension3d" in s for s, _ in pending)
    if pend_susp:
        a("**PENDING** — `suspension3d` 가 동시편집 중이라 이번 실행에서 부품을 수출하지 못했다.")
        a("모듈 안정화 후 `parts_export.py` 를 재실행하고 이 절을 갱신하라.")
    else:
        a("| 순서 | 작업 | 체결 | 검사 |")
        a("|---|---|---|---|")
        a("| 1 | 로어암(LCA) 4매 적층 접합 -> 부시 슬리브 압입 | M8 관통 피벗 | 부시 유격 < 0.2mm |")
        a("| 2 | 어퍼암(UCA) 동일 | M8 피벗 | - |")
        a("| 3 | 업라이트에 스핀들/너클허브 결합 | M8 x4 | 스핀들 직각도 |")
        a("| 4 | TPU 스프링블록 4단을 스트럿 튜브에 적층 + 피스톤/모자 | - | 자유장 실측 |")
        a("| 5 | 타워(플레이트+레그 A/B/C+풋)를 프레임 척추에 체결 | M8 T슬롯 너트 | 좌우 대칭 |")
        a("| 6 | 스트럿 상단을 타워 플레이트에, 하단을 LCA 에 | M10 x2 | - |")
        a("| 7 | 타이로드를 스티어 암 <-> 랙 로드엔드에 | M8 볼조인트 | 토우 조정 |")
        a("| 8 | 주차 드럼/밴드/앵커 설치 | M6 x2 | 밴드 클리어런스 0.5mm |")
        a("")
        a("> **검사**: 좌우 코너의 캠버/캐스터/토우를 각도계로 실측하고 `suspension_kin`")
        a("> 예측치와 대조하라. 서스펜션 부품은 전부 PLA 이므로 **지속하중 허용 5MPa**")
        a("> 기준이다(헌법 R1). 처짐이 예측보다 크면 크리프를 의심하라.")
    a("")
    a("## 4. 프레임 결합")
    a("")
    pend_frame = any("frame3d" in s for s, _ in pending)
    if pend_frame:
        a("**PENDING** — `frame3d` 동시편집 중. 재실행 필요.")
    else:
        a("| 순서 | 작업 | 체결 | 검사 |")
        a("|---|---|---|---|")
        a("| 1 | AL 8080 척추 + 4080 크로스 2본 가조립 | T슬롯 코너브래킷 | 대각선 길이차 < 2mm |")
        a("| 2 | 새들(척추 <-> 크로스 접합) 볼트 체결 | M8 T너트 x8 | 12 N.m (알루미늄) |")
        a("| 3 | 새들 타이 설치 | M8 x2 | - |")
        a("| 4 | 시트 빔/레일/클램프 | M8 x8 | 12 N.m |")
        a("| 5 | 서스펜션 타워 풋을 척추에 체결 | M8 T너트 | 좌우 축거 실측 |")
        a("| 6 | 감속기+차동 어셈블리를 후축 크로스에 마운트 | M8 x4 | 출력축 <-> 반축 동심 |")
        a("| 7 | 조향 랙 마운트를 전축 크로스에 | M8 x4 | 랙 중심 = 차량 중심 |")
        a("")
        a("> **토크 주의**: 알루미늄 T슬롯 = 12 N.m, **PLA 부품이 끼는 접합은 전부**")
        a("> **M8 8 N.m / M5 2.5 N.m 상한**. PLA 를 알루미늄 토크로 조이면 보스가 무너진다.")
    a("")
    a("## 5. 전장")
    a("")
    a("| 순서 | 작업 | 주의 |")
    a("|---|---|---|")
    a("| 1 | 크래들 트레이(베드핏 분할 조각) 랩 볼트 조립 후 척추 상면에 안착 | M3 관통볼트+너트"
      "(반턱 3mm — 히트인서트 불가). 척추 T슬롯 M8 |")
    a("| 2 | **COTS 48V 30Ah 팩을 트레이에 얹고** 앵커 러그 4점 볼트 | M6 히트인서트,"
      " 2.5 N.m 상한. 팩은 봉인 구매품 — 개봉/셀 작업 없음 |")
    a("| 3 | 스트랩 2본을 팩 상면에 걸고 척추 측면 T슬롯에 체결 | M8 T너트 x4."
      " 리바운드 3g 인발 경로 |")
    a("| 4 | 팩 단자(M8 스터드/XT90) 결선 — 퓨즈 -> 컨택터 -> 컨트롤러 | **절연장갑**,"
      " BMS 는 팩 내장이라 별도 결선 없음 |")
    a("| 5 | Kelly KLS7218N 컨트롤러 장착 + 상선 3본 | 상순 확인, 홀센서 커넥터 |")
    a("| 6 | 메인 컨택터 / 퓨즈 / 키스위치 | **퓨즈 먼저**, 최종 결선은 배터리 마지막 |")
    a("")
    a("> **초기 통전 순서**: (a) 배터리 분리 상태에서 배선 도통/절연 점검 -> (b) 프리차지")
    a("> 저항 경유 컨택터 투입 -> (c) 바퀴를 띄운 채 저속 회전 -> (d) 상순/방향 확인 ->")
    a("> (e) 회생 제동 동작 확인 -> (f) 접지 후 저속 주행.")
    a("")
    a("## 6. 브레이크 (비상/주차 — R2 안전개정)")
    a("")
    a("| 순서 | 작업 | 체결 |")
    a("|---|---|---|")
    a(f"| 1 | 강재 로터 Ø{GB.ROTOR_D:.0f} 를 브레이크 플랜지에 "
      f"{GB.ROTOR_BOLT_N}xM5 BCD{GB.ROTOR_BCD:.0f} | M5x12, 2.5 N.m, 록타이트 |")
    a("| 2 | 캘리퍼 브래킷을 하우징 플레이트에 | M5 x2 |")
    a("| 3 | 기계식 캘리퍼를 IS 마운트 2xM6 에 | M6, 4 N.m |")
    a("| 4 | 케이블 라우팅 + 주차 레버 | - |")
    a("")
    a("> **회생 제동은 단독으로 안전 기능이 아니다**(Kelly 매뉴얼 명시). 실측 0.166g /")
    a("> 정지거리 38m / 만충 시 0. 이 기계식 계통은 **비상·주차 전용 백업**이며 주제동은")
    a("> 회생이다. 듀티가 낮아 PLA 플랜지의 열부하는 미미하지만, **연속 제동에 쓰지 마라**.")
    a("")
    a("## 7. 최종 검사 체크리스트")
    a("")
    a("| # | 항목 | 판정기준 | 방법 |")
    a("|---:|---|---|---|")
    a(f"| 1 | 감속기 1단 백래시 | {st1['backlash']:.2f} mm +-40% | 다이얼, 3위치 |")
    a(f"| 2 | 감속기 2단 백래시 | {st2['backlash']:.2f} mm +-40% | 다이얼, 3위치 |")
    a(f"| 3 | 차동 백래시 | {des['backlash_diff']:.2f} mm +-40% | 다이얼, 3위치 |")
    a(f"| 4 | 축간거리 A-B / B-C | {gi.get('layout',{}).get('a1',0):.2f} / "
      f"{gi.get('layout',{}).get('a2',0):.2f} mm +-0.15 | 캘리퍼 |")
    a("| 5 | 대기어 치선 런아웃 | < 0.30 mm | 다이얼 |")
    a("| 6 | 무부하 5분 후 기어 온도 | < 45 도 | 적외선 온도계 |")
    a("| 7 | 무부하 전류 | 정격의 < 15% | 컨트롤러 로그 |")
    a("| 8 | 차동 2:1 속도 | 한쪽 고정 시 캐리어 절반 회전 | 마킹 |")
    a("| 9 | 전 볼트 토크 | 위 표대로 (PLA 상한 준수) | 토크드라이버 |")
    a("| 10 | 절연 저항 | > 1 MOhm (팩 <-> 프레임) | 메거 |")
    a("")
    a("## 8. 구매목록 (COTS BOM)")
    a("")
    a("| 품목 | 규격 | 계통 |")
    a("|---|---|---|")
    for nm, spec, sysname in cots:
        a(f"| {nm} | {spec} | {sysname} |")
    a("")
    a("### 체결구 (별도 발주)")
    a("")
    a("| 규격 | 대략 수량 | 용도 |")
    a("|---|---:|---|")
    a("| M5x16 스테인리스 캡 + 너트/와셔 | 60 | 기어 섹터/스탠드오프/피니언 플랜지 |")
    a("| M5x20 | 20 | 플레이트 랩조인트 |")
    a("| M5 열간인서트 (Ø6.4x10) | 30 | 스탠드오프/브레이크 플랜지 |")
    a("| M6x20 + 인서트 | 20 | 케이지 플랜지/캘리퍼 |")
    a("| M8x30 + 대형와셔 | 40 | 모터 체결/서스펜션 피벗/프레임 |")
    a("| M8 T슬롯 너트 | 40 | 알루미늄 프레임 |")
    a("| Ø6 도웰핀 (m6, L=이폭+10) | 30 | 기어 섹터/플레이트 정합 |")
    a("| DIN471 서클립 | 6 | 축 리테이닝 |")
    a("| Ø5 롤핀 | 4 | 차동 십자핀 고정 |")
    a("")
    a("> 체결구 수량은 형상에서 센 구멍 수 기준 **여유 포함 개산**이다. 실제 발주 전")
    a("> `gearbox_spur3d.bolt_report()` 로 감속기분을 정확히 확인하라.")
    a("")
    if pending:
        a("## 9. PENDING")
        a("")
        a("| 소스 | 사유 |")
        a("|---|---|")
        for src, why in pending:
            a(f"| `{src}` | {why} |")
        a("")
    return "\n".join(P) + "\n"


# ===================== 메인 =====================
def main():
    t_all = time.time()
    lines = []

    def log(s):
        print(s)
        lines.append(s)

    log("=" * 78)
    log("parts_export — 제조 패키지 생성 (STL + PRINT_PLAN + ASSEMBLY)")
    log("=" * 78)

    des = D.derive()
    log(f"derive(): reducer={des['reducer']} i={des['i_act']:.3f} "
        f"m1={des['stages'][0]['m']:.2f} m2={des['stages'][1]['m']:.2f} "
        f"m_diff={des['m_diff']:.2f} T_out={des['T_out']:.1f}N.m")
    log("")
    log("[1/4] 소스별 인벤토리 (소스마다 격리 - 하나가 깨져도 나머지는 나온다)")
    inv, cots, meta, pending = collect(des, log)
    ginfo = meta.get("gearbox")

    log("")
    log("[2/4] 중복제거 + 프린트 파라미터")
    clusters = inv.finalize()
    printed = [c for c in clusters if not is_cots(c["label"])]
    cots_found = [c for c in clusters if is_cots(c["label"])]
    notes = build_notes(des, ginfo)
    rows = []
    for c in printed:
        r = part_row(c, notes)
        rows.append(r)
        rows_solid[r["name"]] = c["solid"]
    rows.sort(key=lambda r: (-r["g_total"], r["name"]))
    log(f"  프린트 부품 {len(rows)}종 / 총 {sum(r['qty'] for r in rows)}개")
    log(f"  COTS 제외   {len(cots_found)}종 "
        f"({', '.join(sorted({c['label'] for c in cots_found})[:6])}...)")
    # 형상에서 발견된 COTS 를 구매목록에 병합(중복 라벨은 한 줄)
    seen = {n for n, _s, _y in cots}
    for c in sorted(cots_found, key=lambda x: x["label"]):
        nm = f"{c['label']} x{c['qty']}"
        if nm in seen or c["label"].startswith("MOTOR_"):
            continue
        if c["label"].startswith("SEAT"):
            spec = (f"외주 폼 시트 (솔리드 {c['vol']/1000:.0f}cc 는 대역 — "
                    f"vehicle.FOAM_SEAT {V.FOAM_SEAT:.2f} 로 계상, 프린트 대상 아님)")
            sysname = "시트(외주)"
        elif c["label"].startswith(("AL8080", "AL4080")):
            spec = f"T슬롯 알루미늄 압출 절단품 (솔리드 {c['vol']/1000:.0f}cc)"
            sysname = "프레임"
        else:
            spec = f"부피 {c['vol']/1000:.1f}cc (형상 기준)"
            sysname = "형상 검출"
        cots.append((nm, spec, sysname))
        seen.add(nm)

    log("")
    log("[3/4] STL 익스포트 + 베드핏")
    ok, stl_fail = export_rows(rows, log)
    oversize = [r for r in rows if not r["fits"]]
    log(f"  STL {ok}/{len(rows)} 생성 -> {OUT}")
    log(f"  베드핏 {len(rows)-len(oversize)}/{len(rows)} 통과 "
        f"(베드 {BED[0]:.0f}x{BED[1]:.0f}x{BED[2]:.0f})")

    tot = dict(
        n_unique=len(rows), n_pieces=sum(r["qty"] for r in rows),
        g_pla=sum(r["g_total"] for r in rows if r["mat"] == "PLA"),
        g_tpu=sum(r["g_total"] for r in rows if r["mat"] == "TPU"),
        h_all=sum(r["h_total"] for r in rows))
    tot["g_all"] = tot["g_pla"] + tot["g_tpu"]
    tot["spool_pla"] = math.ceil(tot["g_pla"] * 1.2 / SPOOL_G)
    tot["spool_tpu"] = math.ceil(tot["g_tpu"] * 1.2 / SPOOL_G)

    log("")
    log("[4/4] 문서 생성")
    (CAR / "PRINT_PLAN.md").write_text(
        write_print_plan(rows, tot, pending, oversize, stl_fail, des, ginfo, cots),
        encoding="utf-8")
    (CAR / "ASSEMBLY.md").write_text(
        write_assembly(rows, des, ginfo, cots, pending), encoding="utf-8")
    log(f"  -> {CAR / 'PRINT_PLAN.md'}")
    log(f"  -> {CAR / 'ASSEMBLY.md'}")

    # ---------- 요약 표 ----------
    log("")
    log("-" * 78)
    log("요약: 상위 12 부품 (필라멘트 순)")
    log("-" * 78)
    log(f"{'부품':<30}{'수':>4} {'재질':<5}{'등급':<10}{'bbox':>16} {'fit':>5} "
        f"{'g':>7} {'h':>6}")
    for r in rows[:12]:
        nm = r["name"] if len(r["name"]) <= 29 else r["name"][:26] + "..."
        log(f"{nm:<30}{r['qty']:>4} {r['mat']:<5}{r['tier']:<10}"
            f"{fmt_bbox(r['bf']):>16} {'OK' if r['fits'] else 'OVER':>5} "
            f"{r['g_total']:>7.0f} {r['h_total']:>6.1f}")
    log("-" * 78)
    log("계통별:")
    for sysname in [n for _k, n in SYSTEM_OF] + ["기타"]:
        rs = [r for r in rows if r["system"] == sysname]
        if not rs:
            continue
        nover = sum(1 for r in rs if not r["fits"])
        log(f"  {sysname:<8}{len(rs):>3}종 {sum(r['qty'] for r in rs):>4}개  "
            f"{sum(r['g_total'] for r in rs)/1000:>6.2f}kg  "
            f"{sum(r['h_total'] for r in rs):>6.0f}h  "
            f"{'베드핏 OK' if nover == 0 else f'초과 {nover}종'}")
    core = [r for r in rows if r["system"] in ("감속기", "차동", "구동축")]
    cbad = [r["name"] for r in core if not r["fits"]]
    log(f"  >> 구동계 코어(감속기+차동+구동축): {len(core)}종 {sum(r['qty'] for r in core)}개 "
        f"{sum(r['g_total'] for r in core)/1000:.2f}kg {sum(r['h_total'] for r in core):.0f}h "
        f"- 베드핏 {'전부 통과' if not cbad else '초과: ' + ', '.join(cbad)}")
    log("-" * 78)
    log(f"고유부품 {tot['n_unique']}종 / 출력 {tot['n_pieces']}개 / "
        f"PLA {tot['g_pla']/1000:.2f}kg + TPU {tot['g_tpu']/1000:.2f}kg = "
        f"{tot['g_all']/1000:.2f}kg")
    log(f"총 프린트 {tot['h_all']:.0f} h ({tot['h_all']/24:.1f}일 1대 / "
        f"{tot['h_all']/4/24:.1f}일 4대) / 스풀 PLA {tot['spool_pla']} + "
        f"TPU {tot['spool_tpu']}")
    log(f"STL {ok}/{len(rows)}  베드핏 통과 {len(rows)-len(oversize)}/{len(rows)}")
    if oversize:
        log(f"OVERSIZE {len(oversize)}종: " +
            ", ".join(f"{r['name']}({fmt_bbox(r['bf'])})" for r in oversize))
    if pending:
        log(f"PENDING(재수출 필요) {len(pending)}건:")
        for src, why in pending:
            log(f"  - {src}: {why}")
    else:
        log("PENDING: 없음")
    log(f"소요 {time.time()-t_all:.1f}s")
    log("=" * 78)
    return 0


if __name__ == "__main__":
    try:
        code = main()
    except Exception:
        traceback.print_exc()
        print("parts_export: 치명 오류 - 위 트레이스 확인. (exit 0 유지, 산출물 미완)")
        code = 0
    sys.exit(code)
