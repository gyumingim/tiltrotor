"""DIY 전기 마이크로카 통합 설계도구 — 입력 -> 전 서브시스템 공식 산출.

북극성: 입력(모터·목표) 넣으면 도로부하->파워트레인->구동계->브레이크->조향->배터리
->중량까지 공식으로 한 번에. 납품 수준. 재료: Al8080 프레임 제외 전부 PLA/TPU.

모든 계수 라벨(EV_SUBSYSTEMS.md 근거). 실측 나오면 교체. cp949 안전(특수문자 없음).
"""
from __future__ import annotations
import math
import sys
from pathlib import Path
from dataclasses import dataclass, field
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

G = 9.81
RHO = 1.225


@dataclass
class Vehicle:
    # ---- 사용자 입력 ----
    length_m: float = 3.0
    width_m: float = 1.5
    wheel_dia_mm: float = 450.0
    top_kmh: float = 40.0
    motor_torque_Nm: float = 20.0     # 모터 피크토크 (R2 실물 BLDC-D130 3kW)
    motor_rpm: float = 3000.0
    n_seat: int = 2
    range_km: float = 40.0
    grade_pct: float = 15.0           # 등판 목표
    accel_0_to_top_s: float = 10.0
    # ---- 계수 (라벨) ----
    Crr: float = 0.012                # 구름저항(경질타이어 아스팔트)
    CdA: float = 0.70                 # 항력면적(박스형 DIY)
    eta_drive: float = 0.88
    mu_road: float = 0.75
    rear_frac: float = 0.55           # 후륜 하중분율(RWD)
    driver_kg: float = 70.0
    consumption_Wh_km: float = 70.0   # 트위지 63 실측+마진
    dod: float = 0.80

    def wheel_r(self):
        return self.wheel_dia_mm / 2000.0


# ---------------- 중량: 재료·형상 계수 (라벨 근거) ----------------
# 재료 밀도 [g/mm^3]. PLA/TPU/알루미늄/강. 라벨 접두사로 매핑.
DENSITY = {"aluminum": 2.70e-3, "steel": 7.85e-3, "pla": 1.24e-3, "tpu": 1.21e-3}

# FDM/폼 형상계수: 3D 솔리드 부피 -> 실제 부품 질량. **단일 진실원천(B6)**
# 3D 모델의 솔리드는 시각/구조 대역이다. 실제 프린트 부품은 '벽 셸 + 성긴 인필'
# 이라 솔리드가 아니고, 시트는 폼, T-슬롯 프레임은 속 빈 압출이다. 따라서 솔리드
# 부피에 형상계수를 곱해 실물 질량으로 환산(안 하면 마이크로카가 ~580kg 비현실).
# 이 상수와 form_factor()/leaf_mass_kg()가 유일한 정의다. cg_weights는 import만 한다
# (예전엔 cg_weights가 자체 FORM={AL 0.48, PLA 0.28, TPU 0.30}을 두어 질량예산과
#  다른 차를 봤다 -> CG 총질량 290kg vs 예산 235kg. 그 이중정의를 제거했다).
INFILL_PRINT = 0.35   # FDM 구조부품(기어·업라이트·휠 림/허브/스포크): 벽 3겹+인필 ~25%
INFILL_PANEL = 0.15   # 외피 패널(플로어팬/실/노즈/리어/대시): 얇은 셸(속 비움)
INFILL_TIRE = 1.00    # TPU 에어리스 타이어 = **100% 채움**.
# [스테일 청산 2026-08-07] 0.35 는 '허니컴 트레드' 시절 값이었다. 그때 타이어는 3D 상
# **속이 꽉 찬 원환 대역**(Ø450<->Ø366 x 폭150)이었고 0.35 가 그 대역과 실물 벌집구조의
# 차이를 메우는 계수였다. 지금 타이어는 V스포크 36스트럿 에어리스로 **형상 자체가 비어
# 있고**(스포크·그루브·보이드가 전부 솔리드에 반영돼 있다) 프린트는 100% 채움이 전제다
# (powertrain3d.tire_report 7절이 같은 말을 한다). 0.35 를 그대로 두면 CAD 실측 2.78kg/개
# 짜리 타이어를 0.97kg 으로 세게 되고, 질량표가 tire_report 와 다른 차를 본다(결함 B6 형).
# 주의: 이름은 '인필'이 맞다 - 값이 1.00 인 인필률이지, 형상계수 우회가 아니다.
TPU_THINWALL = 0.35   # 얇은 벽 TPU 인쇄(부츠/그로밋: 3D 솔리드가 대역) — BOM 필라멘트 관점
#   질량회계(form_factor)는 부츠를 실물 솔리드로 보고, BOM 은 프린트 물량으로 본다.
#   두 관점 차이는 의도된 것이고(bom._infill 주석), 이 상수가 그 BOM 쪽 값이다.
FOAM_SEAT = 0.10      # 시트 = 폼+커버+프레임(솔리드 블록은 대역)
SOLID_METAL = 1.00    # 절삭/판재/봉재 금속(강 암·로터·반축, AL 하우징) = 솔리드 그대로
AL_EXTRUSION = 0.48   # T-슬롯 AL 압출(AL8080/AL4080): 중공. 공표 선밀도(kg/m) 정합값.
#                       검증: AL_EXTRUSION x 척추/크로스 솔리드합 == frame_length_mass
#                       (오차 <2%, __main__ 자기검사에서 수치 출력)
WIRING_KG = 12.0      # 배선/하네스/커넥터(3D 미모델 -> 추정 유지)
FASTENER_FRAC = 0.03  # 볼트/브래킷/체결(3D 미모델 -> 추정 유지)
MOTOR_KG = 15.0       # 모터: 3D는 중공 셸 근사라 부피x밀도 대신 추정(전기모터 ~15kg)
# [EXO-2 2026-08-03] 익소카 노출 트러스(PLA_exo_*)는 **이미 실제 벽두께로 모델링**돼
# 있다: 튜브 = perimeter x 압출폭으로 유도한 중공 단면, 러그 = 구각+환형 슬리브 셸,
# 발 = 솔리드 브래킷. 따라서 부피가 곧 재료량이다 -> 형상계수 1.0.
# INFILL_PRINT(0.35)를 그대로 먹이면 42.2kg 짜리 트러스를 14.8kg 으로 세게 되고,
# trellis3d.measured_mass 와 차량 질량표가 서로 다른 차를 보게 된다(결함 B6 재발).
EXO_SHELL = 1.00

_GEOM_CACHE = {}


def _classify_material(label: str) -> str:
    """라벨 접두사 -> 재료 카테고리(밀도 매핑). motor/battery는 별도 고정처리."""
    L = (label or "").upper()
    if L.startswith("MOTOR_") or L.startswith("STEEL_ENDBELL") or L.startswith("STEEL_TERMINAL"):
        return "motor"            # 모터 하우징: 고정 추정으로 흡수(부피x밀도 안 함)
    if L.startswith("CELL_") or L.startswith("COPPER_") or L.startswith("BATT_"):
        # BATT_*(B7): COTS 완제품 팩 목업(케이스/단자/앵커러그) = 구매품.
        # CELL_/COPPER_ 는 구형상(24S 셀그리드) 호환용으로 남긴다.
        return "battery"          # 팩 고정질량(COTS_PACK.mass_kg)으로 흡수(이중계산 방지)
    if L.startswith("AL"):
        return "aluminum"         # AL8080/AL4080/AL_gearbox/AL_motor_mount
    if L.startswith("STEEL_") or L.startswith("METAL_"):
        return "steel"
    if L.startswith("TIRE") or L.startswith("TPU_") or L.startswith("SEAT"):
        return "tpu"              # 타이어/부츠/시트(고무·폼 대역)
    return "pla"                  # PLA_*/RIM/hub 및 기본(프린트 부품)


def _classify_component(sub_label: str, leaf_label: str) -> str:
    """서브어셈블리 + 리프 라벨 -> mass_budget 컴포넌트 버킷."""
    L = (leaf_label or "").upper()
    if L.startswith("TIRE") or L.startswith("RIM") or L.startswith("PLA_HUB") \
            or L.startswith("PLA_SPOKE"):
        return "wheels"           # 휠 부품은 어느 축이든 wheels로
    if sub_label == "chassis":
        return "frame"
    if sub_label == "powertrain_rear":
        if L.startswith("MOTOR_") or L.startswith("STEEL_ENDBELL") \
                or L.startswith("STEEL_TERMINAL"):
            return "motor"
        return "driveline"        # 유성·차동·하우징·반축·베어링·커플링
    if sub_label in ("front_axle", "steering"):
        return "susp_steer_brake"
    if sub_label == "battery":
        return "battery"
    if sub_label == "body":
        return "seats_body_wiring"
    return "other"


def _is_al_extrusion(label: str) -> bool:
    """AL + 숫자 라벨(AL8080/AL4080) = T-슬롯 압출. AL_gearbox_housing 등은 솔리드."""
    L = (label or "").upper()
    return L.startswith("AL") and len(L) > 2 and L[2].isdigit()


# 배터리 서브어셈블리 중 '차체측 마운트'(= 우리가 만드는 부품 -> 별도 계상).
# [B7 2026-08-02] 나머지(BATT_pack_case/BATT_terminal/BATT_anchor_lug)는 **COTS 완제품
# 팩** 이라 질량이 COTS_PACK.mass_kg(8.5kg/팩)에 이미 들어 있다 -> 형상계수 0
# (이중계산 금지). 구버전의 PLA_pack_tray/PLA_lid_rim/PLA_bms_box(자작 케이스)는
# 형상 자체가 삭제됐다 - 우리가 만드는 것은 크래들뿐이다.
PACK_MOUNT_LABELS = ("PLA_PACK_CRADLE", "STEEL_PACK_STRAP")


def form_factor(sub_label: str, leaf_label: str) -> float:
    """리프 1개의 형상계수(솔리드 부피 -> 실물 질량). 형상계수 정의의 유일한 분기.
    0.0 = 부피x밀도로 세지 않는 리프(모터 셸/셀·버스바/팩 케이스 = 고정질량으로 흡수).
    mass_budget(질량예산)과 cg_weights(무게중심)가 **같은 함수**를 쓰므로 두 산출이
    정확히 같은 차를 본다."""
    mat = _classify_material(leaf_label)
    if mat in ("motor", "battery"):
        return 0.0                                  # 고정 추정질량으로 별도 배치
    bucket = _classify_component(sub_label, leaf_label)
    L = (leaf_label or "").upper()
    if bucket == "battery" and not L.startswith(PACK_MOUNT_LABELS):
        return 0.0                                  # 팩 케이스 = 팩 선질량에 이미 포함
    if L.startswith("PLA_EXO_"):
        return EXO_SHELL                            # 트러스는 실벽두께 모델(상단 주석)
    if mat == "aluminum":
        return AL_EXTRUSION if _is_al_extrusion(L) else SOLID_METAL
    if mat == "steel":
        return SOLID_METAL
    if mat == "tpu":
        if L.startswith("SEAT"):
            return FOAM_SEAT                        # 폼+커버(솔리드 블록은 대역)
        if L.startswith("TIRE"):
            return INFILL_TIRE                      # V스포크 에어리스 = 100% 채움
        return SOLID_METAL                          # TPU 부츠/그로밋 = 실물 솔리드
    # pla
    return INFILL_PANEL if bucket == "seats_body_wiring" else INFILL_PRINT


def leaf_mass_kg(sub_label: str, leaf_label: str, volume_mm3: float) -> float:
    """리프 실물질량[kg] = 부피 x 밀도 x 형상계수. 질량 관련 모든 산출의 최소단위."""
    mat = _classify_material(leaf_label)
    f = form_factor(sub_label, leaf_label)
    if f <= 0.0:
        return 0.0
    return volume_mm3 * DENSITY[mat] * f / 1000.0   # g -> kg


# ---------------- 중량: 실측 3D 솔리드 부피 적분 ----------------
def mass_from_geometry(v: Vehicle, battery_kg: float, motor_kg: float = MOTOR_KG) -> dict:
    """실제 3D 어셈블리를 만들어 리프 솔리드의 부피x밀도를 적분.
    반환: 컴포넌트x재료, 서브어셈블리, 재료별 '순수 솔리드' 질량(형상계수 미적용).
    부피는 강체변환 불변이라 로컬 리프에서 계산(전역변환 안 함 -> 260솔리드 ~0.1s).
    caveat: 배터리=팩 고정질량(셀 솔리드 합 안 씀), 모터=고정 추정(중공 셸)."""
    from ev.assembly import build_vehicle
    from ev.inspect3d import _leaves
    key = (round(v.length_m, 4), round(v.width_m, 4))
    comp = _GEOM_CACHE.get(key)
    if comp is None:
        comp = build_vehicle(v.length_m, v.width_m)
        _GEOM_CACHE[key] = comp

    comp_mat = {}      # {component: {material: kg_solid}}       형상계수 前(원시)
    comp_eff = {}      # {component: {material: kg_effective}}   형상계수 後(실물)
    sub_raw = {}       # {sub_label: kg_solid}
    sub_eff = {}       # {sub_label: kg_effective}
    mat_total = {}     # {material: kg_solid}
    mat_eff = {}       # {material: kg_effective}
    n_solids = 0
    for sub in comp.children:
        acc = []
        _leaves(sub, acc)
        for leaf in acc:
            n_solids += 1
            mat = _classify_material(leaf.label)
            if mat in ("motor", "battery"):
                continue          # 고정처리(부피x밀도 하지 않음)
            try:
                vol = leaf.volume
            except Exception:
                vol = 0.0
            m = vol * DENSITY[mat] / 1000.0        # g -> kg (원시 솔리드)
            me = leaf_mass_kg(sub.label, leaf.label, vol)   # 실물(형상계수 적용)
            bucket = _classify_component(sub.label, leaf.label)
            comp_mat.setdefault(bucket, {})
            comp_mat[bucket][mat] = comp_mat[bucket].get(mat, 0.0) + m
            comp_eff.setdefault(bucket, {})
            comp_eff[bucket][mat] = comp_eff[bucket].get(mat, 0.0) + me
            sub_raw[sub.label] = sub_raw.get(sub.label, 0.0) + m
            sub_eff[sub.label] = sub_eff.get(sub.label, 0.0) + me
            mat_total[mat] = mat_total.get(mat, 0.0) + m
            mat_eff[mat] = mat_eff.get(mat, 0.0) + me

    comp_raw = {c: sum(d.values()) for c, d in comp_mat.items()}
    comp_effs = {c: sum(d.values()) for c, d in comp_eff.items()}
    return {"component_material": comp_mat, "component_raw": comp_raw,
            "component_material_eff": comp_eff, "component_eff": comp_effs,
            "subassembly_raw": sub_raw, "subassembly_eff": sub_eff,
            "material_total": mat_total, "material_eff": mat_eff,
            "n_solids": n_solids, "motor_fixed": motor_kg, "battery_fixed": battery_kg}


# ---------------- 중량 (바텀업): 추정 기반(원본 보존) ----------------
def _mass_budget_estimate(v: Vehicle, battery_kg: float) -> dict:
    # 프레임: 실제 생성 프레임(frame3d)에서 길이x(kg/m) 산출 -> 3D와 단일 진실원천
    from ev.frame3d import frame_length_mass
    _, frame = frame_length_mass(v.length_m, v.width_m)
    wheels = 4 * 3.0                               # 프린트 벌집휠 ~3kg
    motor = 15.0
    driveline = 8.0                                # PLA 유성+차동(가벼움)
    susp_steer_brake = 40.0
    seats_body_wiring = 20.0 + 12.0 * v.n_seat + 15.0
    curb = frame + wheels + motor + driveline + battery_kg + susp_steer_brake + seats_body_wiring
    return {"frame": frame, "wheels": wheels, "motor": motor, "driveline": driveline,
            "battery": battery_kg, "susp_steer_brake": susp_steer_brake,
            "seats_body_wiring": seats_body_wiring, "curb": curb,
            "total_with_driver": curb + v.driver_kg}


# ---------------- 중량 (바텀업): 기하 기반(형상계수 보정) ----------------
def mass_budget(v: Vehicle, battery_kg: float, use_geometry: bool = True) -> dict:
    """컴포넌트 질량 산출. 기본은 실측 3D 솔리드 부피 기반(형상계수 보정).
    신뢰 가능한 곳은 기하로: 서스펜션 금속·구동계 금속(솔리드 실물), 휠·바디(프린트).
    대역인 곳은 추정 유지: 모터(중공 셸), 배선/체결(3D 미모델).
    프레임은 T-슬롯 압출이 속 비어서 솔리드 부피가 3배 과대 -> 공표 선밀도(kg/m) 유지.
    기존 키(frame/wheels/motor/driveline/battery/susp_steer_brake/seats_body_wiring/
    curb/total_with_driver) 전부 보존. use_geometry=False면 원본 추정치.
    형상계수는 leaf_mass_kg()가 리프별로 이미 적용 -> 여기서 다시 곱하지 않는다."""
    from ev.frame3d import frame_length_mass
    if not use_geometry:
        return _mass_budget_estimate(v, battery_kg)
    try:
        gm = mass_from_geometry(v, battery_kg)
        ce = gm["component_material_eff"]          # 형상계수 적용된 실물질량

        def g(comp, mat):
            return ce.get(comp, {}).get(mat, 0.0)

        # 프레임: AL 압출은 공표 선밀도(솔리드 부피는 T-슬롯 중공 무시로 과대) + 섀시에
        # 붙은 구조 마운트(강: 시트빔/레일/클램프/새들 ~9kg)를 기하에서 가산.
        # 예전엔 frame = frame_length_mass 뿐이라 이 강재가 통째로 누락됐다(B4 지적).
        _, frame_al = frame_length_mass(v.length_m, v.width_m)
        frame_mounts = g("frame", "steel") + g("frame", "pla") + g("frame", "tpu")
        frame = frame_al + frame_mounts
        # 휠: 허니컴 타이어(TPU) + 프린트 림/허브/스포크(PLA), 둘 다 인필 보정
        wheels = g("wheels", "tpu") + g("wheels", "pla")
        # 구동계: 프린트 기어(PLA) 인필 + 솔리드 금속(강 반축·베어링·커플링, 알루미늄 하우징)
        driveline = g("driveline", "pla") + g("driveline", "steel") + g("driveline", "aluminum")
        # 서스/조향/제동: 솔리드 강(암·코일오버·스핀들·로터·랙, 쇼크타워·랙마운트 포함)
        #                 + 프린트 업라이트 + TPU 부츠
        susp_steer_brake = (g("susp_steer_brake", "steel") + g("susp_steer_brake", "pla")
                            + g("susp_steer_brake", "tpu"))
        # 시트/바디/배선: 외피 패널(얇은 셸) + 시트(폼) + 배선 추정
        seats_body_wiring = (g("seats_body_wiring", "pla")
                             + g("seats_body_wiring", "tpu") + WIRING_KG)
        motor = MOTOR_KG
        # 배터리: 팩 고정질량 + 차체측 마운트(크래들·스트랩) 기하.
        # 예전엔 팩 고정질량뿐이라 마운트가 누락됐다(B4 지적). 팩 케이스는 battery_case
        # 버킷으로 분리돼 형상계수 0 -> 팩 선질량과 이중계산되지 않는다.
        battery_mount = g("battery", "steel") + g("battery", "pla") + g("battery", "aluminum")
        battery = battery_kg + battery_mount
        subtotal = (frame + wheels + motor + driveline + battery
                    + susp_steer_brake + seats_body_wiring)
        fasteners = subtotal * FASTENER_FRAC          # 볼트/브래킷(3D 미모델)
        curb = subtotal + fasteners
        return {"frame": frame, "wheels": wheels, "motor": motor, "driveline": driveline,
                "battery": battery, "susp_steer_brake": susp_steer_brake,
                "seats_body_wiring": seats_body_wiring, "fasteners": fasteners,
                "curb": curb, "total_with_driver": curb + v.driver_kg,
                "frame_al": frame_al, "frame_mounts": frame_mounts,
                "battery_pack": battery_kg, "battery_mount": battery_mount,
                "source": "geometry", "geometry": gm}
    except Exception as e:                            # 3D 실패 시 추정치로 폴백(견고성)
        mb = _mass_budget_estimate(v, battery_kg)
        mb["source"] = "estimate(fallback: %s)" % type(e).__name__
        return mb


# ---------------- 중량: 추정 vs 기하 비교표 ----------------
def mass_compare(v: Vehicle, battery_kg: float):
    """컴포넌트별 추정치 vs 기하유도(보정) + 원시 솔리드 부피 질량을 표로 출력."""
    est = _mass_budget_estimate(v, battery_kg)
    geo = mass_budget(v, battery_kg, use_geometry=True)
    gm = geo.get("geometry", {})
    raw = gm.get("component_raw", {})
    keys = ["frame", "wheels", "motor", "driveline", "battery",
            "susp_steer_brake", "seats_body_wiring"]
    print("[중량 비교]  추정 vs 실측3D솔리드(보정)  단위 kg")
    print("  %-20s %8s %10s %8s   %s" % ("component", "estimate", "geom(보정)",
                                          "delta", "원시솔리드"))
    for k in keys:
        e = est.get(k, 0.0)
        gv = geo.get(k, 0.0)
        rv = raw.get(k, None)
        # 모터=중공 셸(부피x밀도 미적용), 배터리=팩 고정질량 -> 원시 솔리드 무의미
        rs = "   (고정)" if k in ("motor", "battery") or rv is None else "%8.1f" % rv
        print("  %-20s %8.1f %10.1f %+8.1f   %s" % (k, e, gv, gv - e, rs))
    print("  %-20s %8.1f %10.1f %+8.1f" % ("curb", est["curb"], geo["curb"],
                                           geo["curb"] - est["curb"]))
    print("  %-20s %8.1f %10.1f %+8.1f" % ("total_with_driver",
          est["total_with_driver"], geo["total_with_driver"],
          geo["total_with_driver"] - est["total_with_driver"]))
    mt = gm.get("material_total", {})
    me = gm.get("material_eff", {})
    print("  원시 솔리드 재료합:  " + " ".join("%s %.0f" % (m, mt[m])
          for m in sorted(mt)) + "  (형상계수 前, %d솔리드)" % gm.get("n_solids", 0))
    print("  형상계수 後 실물합:  " + " ".join("%s %.1f" % (m, me[m])
          for m in sorted(me)) + "  (leaf_mass_kg 단일정의)")
    # 구조 마운트 계상 확인(예전엔 두 항목이 통째로 누락)
    print("  frame = AL압출 선밀도 %.1f + 섀시 구조마운트(기하) %.1f  |  "
          "battery = 팩 %.1f + 마운트(크래들·스트랩) %.2f"
          % (geo.get("frame_al", 0.0), geo.get("frame_mounts", 0.0),
             geo.get("battery_pack", 0.0), geo.get("battery_mount", 0.0)))
    # AL 압출 형상계수 자기검사: 0.48 x 섀시 AL 솔리드 == 공표 선밀도 질량?
    al_solid = gm.get("component_material", {}).get("frame", {}).get("aluminum", 0.0)
    fa = geo.get("frame_al", 0.0)
    if al_solid > 0 and fa > 0:
        chk = AL_EXTRUSION * al_solid
        print("  [자기검사] AL_EXTRUSION %.2f x 솔리드 %.1f = %.1f vs 공표선밀도 %.1f "
              "-> 오차 %+.1f%% (<2%% 목표)" % (AL_EXTRUSION, al_solid, chk, fa,
                                              (chk / fa - 1) * 100))


# ---------------- 도로부하 / 파워트레인 ----------------
def roadload(v: Vehicle, m_total: float) -> dict:
    r = v.wheel_r()
    vmax = v.top_kmh / 3.6
    theta = math.atan(v.grade_pct / 100.0)
    a = vmax / v.accel_0_to_top_s
    F_rr = v.Crr * m_total * G
    F_aero = 0.5 * RHO * v.CdA * vmax ** 2
    F_grade = m_total * G * math.sin(theta)
    F_accel = m_total * a * 1.05
    F_cruise = F_rr + F_aero
    F_grade_tot = F_rr * math.cos(theta) + F_aero + F_grade
    F_launch = F_rr + F_accel
    P_cruise = F_cruise * vmax / v.eta_drive
    P_grade = F_grade_tot * vmax / v.eta_drive
    T_wheel_cruise = F_cruise * r
    T_wheel_grade = F_grade_tot * r          # 바퀴 총토크(수요)
    T_wheel_launch = F_launch * r
    T_demand = max(T_wheel_grade, T_wheel_launch)
    wheel_rpm = vmax / (2 * math.pi * r) * 60
    i_total = v.motor_rpm / wheel_rpm
    # 트랙션 한계
    T_traction = v.mu_road * (m_total * G * v.rear_frac) * r
    return {"F_cruise": F_cruise, "F_grade": F_grade_tot, "P_cruise_kW": P_cruise / 1000,
            "P_grade_kW": P_grade / 1000, "T_demand_axle": T_demand,
            "T_traction_axle": T_traction, "wheel_rpm": wheel_rpm, "i_total": i_total,
            "vmax_ms": vmax}


# ---------------- 브레이크 ----------------
def brakes(v: Vehicle, m_total: float, decel_g: float = 0.7) -> dict:
    r = v.wheel_r()
    L_wb = v.length_m - 0.9                       # 휠베이스 추정
    h_cg = 0.50
    a = decel_g * G
    F_brake = m_total * a
    dW = (h_cg / L_wb) * F_brake
    W = m_total * G
    Wf = W * 0.5 + dW
    Wr = W * 0.5 - dW
    Tf = (F_brake * Wf / W) / 2 * r               # 앞바퀴 1개 토크
    Tr = (F_brake * Wr / W) / 2 * r
    sf = 1.25
    return {"decel_g": decel_g, "stop_dist_m": (v.top_kmh / 3.6) ** 2 / (2 * a),
            "T_front_wheel": Tf * sf, "T_rear_wheel": Tr * sf, "L_wb": L_wb}


# ---------------- 조향 (애커먼) ----------------
def steering(v: Vehicle) -> dict:
    L = v.length_m - 0.9
    w = v.width_m - 0.25
    d_avg = math.radians(35.0)
    R_bicycle = L / math.tan(d_avg)
    di = math.atan(L / (R_bicycle - w / 2))
    do = math.atan(L / (R_bicycle + w / 2))
    return {"wheelbase_m": L, "track_m": w, "inner_deg": math.degrees(di),
            "outer_deg": math.degrees(do), "turn_radius_m": L / math.sin(do)}


# ---------------- 배터리 ----------------
# R2 COTS 확정 팩(헌법 개정): 48V 14S Li-ion 30Ah 1.55kWh, 8.5kg, BMS 80A.
# 구버전은 목표항속(40km)에서 72V/3.5kWh 를 역산했는데 R2 실물과 어긋났다(정직성 격차).
# 이제 '실물 팩'이 1차이고, 항속은 결과로 보고한다. n_packs 병렬로 확장 가능.
COTS_PACK = dict(V=48.0, Ah=30.0, kWh=1.55, mass_kg=8.5)   # research/COTS_SELECTION.md


def battery(v: Vehicle, n_packs: int = 1) -> dict:
    """COTS 48V 팩 기준(단일진실원천 = R2). 반환 키는 구버전 호환 유지.
    range_km_actual: 실물 팩으로 나오는 항속(설계 소비율) - 목표와 다르면 그게 진실이다."""
    pk = COTS_PACK
    pack_kWh = pk["kWh"] * n_packs
    usable = pack_kWh * v.dod * 1000.0
    rng = usable / v.consumption_Wh_km
    target_kWh = v.range_km * v.consumption_Wh_km / 1000.0 / v.dod
    return {"pack_kWh": pack_kWh, "V_sys": pk["V"], "Ah": pk["Ah"] * n_packs,
            "mass_NMC_kg": pk["mass_kg"] * n_packs,       # 호환키: 실팩 질량으로 통일
            "mass_LFP_kg": pk["mass_kg"] * n_packs,
            "n_packs": n_packs, "range_km_actual": rng,
            "range_km_target": v.range_km, "target_kWh_for_range": target_kWh,
            "range_gap": rng < v.range_km}


# ---------------- 성능 시뮬 (점질량 종방향) ----------------
def performance(v: Vehicle, m_total: float, i_ratio: float, pack_kWh: float) -> dict:
    r = v.wheel_r()
    peak_factor = 2.5                              # 모터 피크=연속의 2.5배(짧은시간)
    F_res = lambda spd: v.Crr * m_total * G + 0.5 * RHO * v.CdA * spd ** 2
    F_trac = v.mu_road * m_total * G * v.rear_frac
    # 바퀴 구동력(모터 피크토크*비/r, 트랙션·모터 한계)
    F_wheel = min(v.motor_torque_Nm * peak_factor * i_ratio * v.eta_drive / r, F_trac)
    # 최고속: 모터 rpm 한계 + 저항 균형 중 작은 값
    v_motor = (v.motor_rpm / i_ratio) * (2 * math.pi * r) / 60
    v_res = math.sqrt(max((F_wheel - v.Crr * m_total * G) / (0.5 * RHO * v.CdA), 0))
    v_top = min(v_motor, v_res)
    # 0->목표속 시간 (오일러 적분)
    dt, spd, t = 0.05, 0.0, 0.0
    vt = v.top_kmh / 3.6
    while spd < vt and t < 60:
        a = (F_wheel - F_res(spd)) / m_total / 1.05
        if a <= 0:
            t = float("inf"); break
        spd += a * dt; t += dt
    # 등판능력: 저속서 F_wheel = Crr*mg*cos + mg*sin
    grade_max = 0.0
    for g_pct in range(0, 60):
        th = math.atan(g_pct / 100)
        if F_wheel >= v.Crr * m_total * G * math.cos(th) + m_total * G * math.sin(th):
            grade_max = g_pct
    # 항속: 순항파워 기반
    P_cruise = (v.Crr * m_total * G + 0.5 * RHO * v.CdA * vt ** 2) * vt / v.eta_drive
    wh_ideal = P_cruise / v.top_kmh * 1000 / 1000        # 이론 평지순항 소비(하한, 질량결합)
    usable = pack_kWh * v.dod * 1000
    rng = usable / v.consumption_Wh_km                    # 설계 소비율로 통일(배터리와 정합)
    # X7: 질량결합 현실 소비율 진단(과도·보조부하 마진 1.35) -> 실질 항속. 설계정합은 유지.
    wh_real = wh_ideal * 1.35
    rng_mass = usable / wh_real
    # 구름저항 비중(질량 민감도): 순항력 중 구름항 분율
    f_roll = v.Crr * m_total * G
    f_aero = 0.5 * RHO * v.CdA * vt ** 2
    roll_frac = f_roll / (f_roll + f_aero)
    return {"v_top_kmh": v_top * 3.6, "accel_0_top_s": t, "grade_max_pct": grade_max,
            "cruise_ideal_Wh_km": wh_ideal, "range_km": rng, "F_wheel_N": F_wheel,
            "consumption_mass_Wh_km": wh_real, "range_mass_km": rng_mass,
            "roll_frac_at_top": roll_frac}


def exo_mass_card(m_total, P=print):
    """[EXO-2 결정카드] 익소카 트러스 탑재 시 질량 델타 + 150kg 목표 갭.

    트러스는 **아직 탑재돼 있지 않다**(frame3d.EXO_DEFAULT=False, 패키징 충돌 3.2M mm3).
    그래도 질량 결정은 사용자 몫이라 등급별 표를 여기서 계속 낸다 — 등급을 낮추면
    트러스가 싸지고, 그 선택이 곧 EXO-2b 재설계의 입력이다."""
    try:
        from ev.frame3d import EXO_DEFAULT
        from ev import trellis3d as T
        cad = T.measured_mass()["total"]
        pdel, det = T._panel_mass_deletable()
    except Exception as e:                                # pragma: no cover
        P(f"   [EXO 질량카드] 산출 불가: {type(e).__name__}: {e}")
        return None
    net = cad - pdel
    tgt = 150.0
    P(f"   [EXO 결정카드] 트러스 CAD 실측 {cad:.2f}kg - 삭제패널 {pdel:.2f}kg "
      f"(실{det.get('sill',0):.2f}/대시{det.get('dash',0):.2f}/리어{det.get('rear',0):.2f})"
      f" = 순증 **{net:+.2f}kg**")
    P(f"       탑재상태 {'ON' if EXO_DEFAULT else 'OFF(패키징 충돌 - EXO-2b 대기)'} · "
      f"현재 총질량 {m_total:.1f}kg (목표 {tgt:.0f} 대비 {m_total-tgt:+.1f}) · "
      f"트러스 탑재 시 {m_total+net:.1f}kg (갭 {m_total+net-tgt:+.1f})")
    P(f"       등급 민감도(승하차 연직하중 -> 트러스 해석질량): "
      f"1500N=55.3 / 1200N=46.7 / 1000N=40.6 / 700N=32.1 kg "
      f"-> 등급 완화가 유일한 감량 레버(증거 trellis3d::load_sensitivity)")
    return net


# ---------------- 통합 리포트 ----------------
def design_report(v: Vehicle):
    bat = battery(v)
    mb = mass_budget(v, bat["mass_LFP_kg"])       # LFP(안전) 기준
    m = mb["total_with_driver"]
    rl = roadload(v, m)
    br = brakes(v, m)
    st = steering(v)

    P = print
    P("=" * 66)
    P("DIY 전기 마이크로카 통합 설계 (공식 산출)")
    P("=" * 66)
    P(f"제원 L{v.length_m}xW{v.width_m}m . 휠 D{v.wheel_dia_mm:.0f} . {v.n_seat}인 . 목표 {v.top_kmh:.0f}km/h")
    P(f"입력 모터 {v.motor_torque_Nm:.0f}Nm@{v.motor_rpm:.0f}rpm . 항속 {v.range_km:.0f}km . 등판 {v.grade_pct:.0f}%\n")

    src = mb.get("source", "geometry")
    P(f"[중량 바텀업]  공차 {mb['curb']:.0f}kg + 운전자 {v.driver_kg:.0f} = 총 {m:.0f}kg  (출처: {src})")
    # 헌법 결정2(설계질량 150kg)와 기하실측의 격차를 조용히 넘기지 않는다(정직 게이트).
    from ev.driveline_pla import M_TOTAL_KG as _M_CONST
    if m > _M_CONST * 1.10:
        _cap_meas = 0.75 * m * 9.81 * 0.55 * v.wheel_r()
        _cap_const = 0.75 * _M_CONST * 9.81 * 0.55 * v.wheel_r()
        P(f"   [!] 설계질량 {_M_CONST:.0f}kg(헌법·사이징 입력) < 기하실측 {m:.0f}kg (+{(m/_M_CONST-1)*100:.0f}%)")
        P(f"       실측 트랙션캡 {_cap_meas:.0f} vs 사이징캡 {_cap_const:.0f} N·m -> 기어가 실차에서 과소사이징 위험.")
        P(f"       경로: (a) 감량으로 150 달성(주 타깃: 시트/바디 {mb.get('seats_body_wiring',0):.0f}kg·프레임강재마운트) (b) 사이징질량 상향 재산출")
    P(f"   프레임{mb['frame']:.0f} 배터리{mb['battery']:.0f} 휠{mb['wheels']:.0f} "
      f"모터{mb['motor']:.0f} 구동{mb['driveline']:.0f} 서스/조향/제동{mb['susp_steer_brake']:.0f} "
      f"시트/바디/배선{mb['seats_body_wiring']:.0f} 체결{mb.get('fasteners', 0.0):.0f}")
    mass_compare(v, bat["mass_LFP_kg"])
    exo_mass_card(m, P)
    P("")

    P(f"[파워트레인]  순항 {rl['P_cruise_kW']:.2f}kW . {v.grade_pct:.0f}%등판 {rl['P_grade_kW']:.2f}kW")
    P(f"   바퀴수요토크 {rl['T_demand_axle']:.0f}Nm . 트랙션한계 {rl['T_traction_axle']:.0f}Nm "
      f". 총감속 {rl['i_total']:.2f}:1 (바퀴 {rl['wheel_rpm']:.0f}rpm)\n")

    P(f"[브레이크]  {br['decel_g']:.1f}g . 정지 {br['stop_dist_m']:.1f}m . "
      f"앞바퀴 {br['T_front_wheel']:.0f}Nm 뒤 {br['T_rear_wheel']:.0f}Nm . 4륜디스크")
    pf = performance(v, m, rl["i_total"], bat["pack_kWh"])
    P(f"[성능]  최고속 {pf['v_top_kmh']:.0f}km/h . 0-{v.top_kmh:.0f} {pf['accel_0_top_s']:.1f}s . "
      f"등판 {pf['grade_max_pct']:.0f}% . 항속 {pf['range_km']:.0f}km "
      f"(설계 {v.consumption_Wh_km:.0f}Wh/km, 이론순항 {pf['cruise_ideal_Wh_km']:.0f})")
    P(f"   [X7 질량결합진단] 현실소비 {pf['consumption_mass_Wh_km']:.0f}Wh/km -> 실질항속 {pf['range_mass_km']:.0f}km "
      f". 순항력 구름분율 {pf['roll_frac_at_top']*100:.0f}%(질량민감도). 설계70은 보수마진 포함")
    P(f"[조향]  휠베이스 {st['wheelbase_m']:.2f}m 트랙 {st['track_m']:.2f}m . "
      f"애커먼 안{st['inner_deg']:.0f}/밖{st['outer_deg']:.0f}deg . 회전반경 {st['turn_radius_m']:.1f}m")
    P(f"[배터리]  {bat['pack_kWh']:.2f}kWh {bat['V_sys']:.0f}V {bat['Ah']:.0f}Ah x{bat['n_packs']}팩 . "
      f"LFP {bat['mass_LFP_kg']:.0f}kg / NMC {bat['mass_NMC_kg']:.0f}kg\n")

    P("[재료]  Al8080 프레임 제외 전부 PLA/TPU. 구동계=유성(부하분담)+헤링본.")
    P("[정직]  프린트 벌집휠은 저속 검증용. 구동토크는 전류제한으로 수요근처 제한 권장.")
    return {"vehicle": v, "mass": mb, "roadload": rl, "brakes": br,
            "steering": st, "battery": bat, "performance": pf}


if __name__ == "__main__":
    design_report(Vehicle())
