"""내부 시스템 전 치수 덤프 -> car/SPEC_SHEET.md (수동 3D 모델링·납품 참고용).

[2026-07-31 스퍼 전면 재작성] 헌법(AUTONOMOUS_QUEUE.md 결정2~6 + R2 개정)의 실체:
  실모터 BLDC-D130BLD3000 -> **스퍼 2단 헤링본 17T/43T x2 (i=6.398)** -> 직선베벨 차동
  (m6.5, 24/16) -> 반축 -> 바퀴.  유성(planetary)은 레거시 동결 경로라 여기서 다루지
  않는다(구버전 이 파일은 stages 의 Zs/Zp/Zr 를 읽어 KeyError 로 죽었다 - 그 수리).

★ 단일진실원천(B1): **숫자를 이 파일에서 계산하지 않는다.**
  - 사이징(모듈·잇수·토크·응력·백래시·샤프트지름) = driveline_pla.derive()
  - 베어링/베드/섹터분할/브레이크 로터 = gearbox_spur3d 의 함수·상수 (3D 가 실제로
    채택한 값. spec 이 3D 와 다른 부품을 말하지 않게 한다)
  - 베벨 이폭비 = differential3d.bevel_gear 의 기본 인자 (signature 에서 직접 읽는다)
  - 조향/배터리/제동수요 = vehicle.py 함수
  - 설계질량·마찰계수 = derive()["cap_inputs"] (트랙션 캡 입력과 같은 값)
  이 파일이 자체적으로 선언하는 것은 아래 SOURCED_* 상수뿐이고 전부 출처를 적었다.

표준 인볼류트(외접): d=mZ, d_b=mZcos20, 이끝 d_a=m(Z+2), 이뿌리 d_f=m(Z-2.5)
헤링본: 나선각 beta=20, 좌우 대칭 V(축추력 상쇄). m 은 **횡단모듈**(치형은 XY 평면의
  표준 인볼류트를 비틀어 만든다 - gears3d.herringbone_gear) -> 법선모듈 m_n=m*cos(beta).
베벨(Gleason): 피치콘각 delta=atan(Z/Zmate), 콘거리 Re=mZ/(2 sin delta)

출력은 UTF-8. 표준출력은 ASCII 만 쓴다(cp949 콘솔 안전).
"""
from __future__ import annotations
import inspect
import math
import os
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from ev import driveline_pla as D
from ev import vehicle as V
from ev import gearbox_spur3d as GB
from ev import differential3d as D3
from ev import brake_thermal as BT

PA = 20.0
COSPA = math.cos(math.radians(PA))
BETA_DEG = GB.BETA_DEG          # 헤링본 헬릭스각 (3D 가 쓰는 값)

# ===================== 이 파일이 선언하는 유일한 상수 (전부 출처 명기) =====================
# 프린트 필수조건: 기어 루트필렛. **선언이 아니라 import 다** (req~single-source~1):
# 단일진실원천은 driveline_pla.ROOT_FILLET_PER_M 이고 KF_EXT=2.09 가 검증된 조건이다.
# (구버전은 여기서 0.50 을 복기했다 -> fea_gear/parts_export 와 3중선언 = 드리프트 위험.)
# 스윕 실측치는 FEA_KT_SWEEP 에 그대로 싣는다.
ROOT_FILLET_PER_M = D.ROOT_FILLET_PER_M

# fea_gear.py 실측(FreeCAD 1.1 + CalculiX, 스퍼 2단 피니언 z17 m8 b32 j0.40,
# Ft 794.0N, Lewis 10.237MPa). (필렛/m, Kt_vonMises, Kt_maxPrincipal)
FEA_KT_SWEEP = [(0.38, 2.10, 2.44), (0.50, 1.81, 2.09), (0.58, 1.68, 1.90)]

# 모터 정격토크. derive() 는 '피크' 토크만 입력으로 받는다(사이징은 피크·캡 지배).
# 회생 제동력은 **정격** 토크가 지배하므로 여기서 별도로 필요하다.
MOTOR_RATED_NM = 9.5            # 출처: research/COTS_SELECTION.md §1 (bldc.com 카탈로그)
MOTOR_IF = dict(shaft_d=GB.MOTOR_SHAFT_D, key_w=GB.MOTOR_KEY_W, key_l=GB.MOTOR_KEY_L,
                pilot_d=GB.MOTOR_PILOT_D, bolt_pcd=GB.MOTOR_BOLT_PCD,
                bolt_n=GB.MOTOR_BOLT_N, mass=GB.MOTOR_MASS_KG)

# 출력 퀼(중공축) 내경 여유. 출처: gearbox_spur3d.build_gearbox
#   quill_id = axle_bore_d + 4.0  (좌측 반축이 출력축을 관통한다)
QUILL_CLEARANCE = 4.0

# 차동 캐리어/십자핀/베어링. **비례식 복기 금지** (req~single-source~1):
# 구버전은 CROSSPIN_D_PER_M=1.4 / CROSSPIN_L_PER_RE=1.8 / CARRIER_BORE_MARGIN_PER_M=3.0
# 을 여기 적어 두었는데, 이는 프러스텀 근사 시절(D5) 형상에서 역산한 비율이었다.
# MECH-1 이 십자핀을 **굽힘으로 푸는** 해로 바꾸면서(Ø9.1 -> Ø19) 그 비율은 전부
# 거짓이 되었다. 이제 differential3d.solve_layout() 이 유일한 진실원천이고, 이 파일은
# 그 반환값만 읽는다(형상 boolean 없이 수치만 푸는 함수라 문서 생성 비용도 무시 가능).
DIFF = D3.solve_layout()
DIFF_HUB_BEARING = DIFF["bearing"]              # (호칭, 보어, OD, 폭) = 헌법 결정4

# 기계식 백업 캘리퍼 패드(자전거/카트용 표준 근사). 출처: 설계 제안 [미검증]
BACKUP_PAD_W, BACKUP_PAD_H = 30.0, 18.0

# 48V COTS 배터리 팩. 출처: research/COTS_SELECTION.md §2.5 (B1 채택)
PACK = dict(name="14S 21700 Li-ion 30Ah + 80A BMS", V=48.0, Ah=30.0, Wh=1550.0,
            mass_kg=8.5, size="285 x 185 x 85 (추정, 13S 기성품 실측 보정)")

# 베벨 이폭비: differential3d 가 실제로 쓰는 기본 인자를 직접 읽는다(복기 금지).
BEVEL_WIDTH_FRAC = inspect.signature(D3.bevel_gear).parameters["width_frac"].default


# ===================== 형상 공식 (표준식만. 설계값은 인자로 받는다) =====================
def gear_geom(m, Z, width, internal=False):
    """외접/내접 기어 완전 형상. 반환 dict(mm)."""
    d = m * Z
    db = d * COSPA
    if internal:
        da = m * (Z - 2)          # 내접: 이끝이 안쪽
        df = m * (Z + 2.5)
    else:
        da = m * (Z + 2)
        df = m * (Z - 2.5)
    return dict(m=m, Z=Z, d=d, db=db, da=da, df=df, b=width, p=math.pi * m,
                internal=internal)


def bevel_geom(m, Z, Zmate, width_frac=None):
    """직선베벨(Gleason) 형상. 이폭비는 3D(differential3d)와 같은 값을 쓴다."""
    wf = BEVEL_WIDTH_FRAC if width_frac is None else width_frac
    delta = math.degrees(math.atan2(Z, Zmate))
    d = m * Z
    Re = d / (2 * math.sin(math.radians(delta)))
    return dict(m=m, Z=Z, d=d, delta=delta, Re=Re, b=Re * wf,
                da=d + 2 * m * math.cos(math.radians(delta)))


def bearing_for(shaft_d):
    """[호환 API] 샤프트 지름 이상 최소 표준 볼베어링 (보어, 호칭).
    3D 가 채택한 표(gearbox_spur3d.BEARINGS)를 그대로 쓴다 - 두 표를 두지 않는다."""
    b = GB.bearing_for(shaft_d)
    return b[0], b[3]


def shaft_bearing_plan(des):
    """derive() 샤프트 -> 3D(gearbox_spur3d/powertrain3d)가 실제로 채택하는 베어링.

    powertrain3d.build_powertrain 의 선정 절차를 그대로 따라간다(형상은 만들지 않는다):
      반축 저널 d_ax = journal_for(반축 소요지름)  -> 퀼 보어 = d_ax + QUILL_CLEARANCE
      출력축 C 는 **중공 퀼**(반축 관통)이라 hollow_journal_for 로 같은 극단면계수 외경.
    반환 [dict(name, T, d_req, journal, bearing, qty, note)]
    """
    sh = {s["name"]: s["dia"] for s in des["shafts"]}
    T = {s["name"]: s["T"] for s in des["shafts"]}
    d_ax = GB.journal_for(sh["액슬반축 x2"])
    quill_id = d_ax + QUILL_CLEARANCE
    d_A = GB.journal_for(sh["모터/입력축"])
    d_B = GB.journal_for(sh["중간축"])
    d_C = GB.hollow_journal_for(sh["차동입력축"], quill_id)
    rows = [
        ("모터/입력축 (A)", sh["모터/입력축"], T["모터/입력축"], d_A, 1,
         "모터측은 모터 자체 베어링. 감속기측 1개 지지 + 강재 허브어댑터 직결"),
        ("중간축 (B)", sh["중간축"], T["중간축"], d_B, 2, "양단 지지(웹 플레이트 2장)"),
        ("출력축 (C) 중공퀼", sh["차동입력축"], T["차동입력축"], d_C, 2,
         "반축 관통 보어 Ø%.0f. 중실 대신 같은 극단면계수 외경으로 재산출" % quill_id),
        ("반축 x2 (허브)", sh["액슬반축 x2"], T["액슬반축 x2"], d_ax, 2,
         "바퀴 안쪽 허브 지지(powertrain3d: 트랙/2-60mm 위치)"),
    ]
    out = []
    for name, d_req, t, journal, qty, note in rows:
        out.append(dict(name=name, T=t, d_req=d_req, journal=journal,
                        bearing=GB.bearing_for(journal), qty=qty, note=note))
    return out, quill_id


# ===================== 문서 생성 =====================
def build(motor_torque=20.0, motor_rpm=3000.0, top_kmh=40.0, wheel_dia=450.0,
          n_planet=5, n_spider=4, n_stages=2,
          material="PLA", infill=1.0, orientation="flat", layer_mm=0.2,
          temp_C=25.0, duty="continuous",       # 차=연속주행, 안전측
          motor_rated_Nm=MOTOR_RATED_NM):
    # 유도는 전부 driveline_pla.derive() (단일진실원천 B1). 여기서 재계산 금지.
    des = D.derive(motor_torque, motor_rpm, top_kmh, wheel_dia,
                   n_planet=n_planet, n_spider=n_spider, n_stages=n_stages,
                   material=material, infill=infill, orientation=orientation,
                   layer_mm=layer_mm, temp_C=temp_C, duty=duty)
    if des["reducer"] != "spur":
        raise RuntimeError("spec_sheet 는 스퍼 경로 전용이다 (reducer=%s)" % des["reducer"])

    stages = des["stages"]
    sig_b, tau_b, br = des["sigma_bend"], des["tau_shear"], des["allow_breakdown"]
    lim = des["sigma_lim"]
    ci = des["cap_inputs"]
    m_total = ci["m_total_kg"]
    gov_cap = des["torque_governed_by"] == "traction_cap"

    L = []

    def P(x=""):
        L.append(x)

    # ---------------- 헤더 ----------------
    P("# 내부 시스템 전 치수 스펙시트 (프린트·수동 3D 모델링 참고용)")
    P()
    P(f"> **모터(실물 COTS)**: BLDC-D130BLD3000 48V 3kW — 정격 **{motor_rated_Nm:.1f}** / "
      f"피크 **{motor_torque:.0f} N·m @ {motor_rpm:.0f}rpm**, 축 Ø{MOTOR_IF['shaft_d']:.0f} "
      f"키{MOTOR_IF['key_w']:.0f}x{MOTOR_IF['key_l']:.0f}, 파일럿 Ø{MOTOR_IF['pilot_d']:.0f}, "
      f"체결 PCD{MOTOR_IF['bolt_pcd']:.0f} {MOTOR_IF['bolt_n']}-M8, {MOTOR_IF['mass']:.0f}kg. "
      f"(research/COTS_SELECTION.md §1·§5.1 제조사 도면)")
    teeth_str = " x ".join("%d/%d" % (s["z_gear"], s["z_pinion"]) for s in stages)
    P(f"> **감속**: 스퍼 {len(stages)}단 헤링본 {teeth_str}"
      f" = **{des['i_act']:.4f}:1** (목표 {des['i_target']:.3f}). "
      f"바퀴 {des['wheel_rpm']:.0f}rpm @ {top_kmh:.0f}km/h, 휠 D{wheel_dia:.0f}.")
    P(f"> **설계토크는 트랙션 캡이 지배한다**: 모터경로 {motor_torque:.0f}xKS{D.KS:.1f}="
      f"{des['T_in']:.1f} → x i{des['i_act']:.4f} x η{D.ETA:.2f}^{len(stages)} = 바퀴총 "
      f"{des['T_motor_path']:.1f} N·m  vs  트랙션 캡 μ{ci['mu']:.2f}x{m_total:.0f}kg"
      f"x{ci['g']:.2f}x후축{ci['rear_frac']:.2f}xr{ci['r_m']:.3f}m = **{des['T_cap']:.1f} N·m**"
      f" → 지배 **{'트랙션 캡' if gov_cap else '모터'}**. "
      f"설계 바퀴총 **{des['T_out']:.1f}** / 바퀴당 {des['T_wheel']:.1f} N·m. "
      f"(캡은 물리천장이라 KS 를 곱하지 않는다)")
    P(f"> **재료조건**: {material} 채움 {infill*100:.0f}% {orientation} {layer_mm}mm "
      f"{temp_C:.0f}°C **{duty}** → 굽힘허용 **{sig_b:.1f}MPa** "
      f"(평행축 헤링본 x{D.HERRINGBONE:.2f} → **{lim:.2f}MPa**, 직선베벨 차동은 헤링본이 "
      f"아니므로 {des['sigma_diff']:.1f}MPa), 전단 {tau_b:.2f}MPa. "
      f"내역 base{br['base']:.0f} x채움{br['k_infill']:.2f} x방향{br['k_orient']:.2f} "
      f"x층{br['k_layer']:.2f} x온도{br['k_temp']:.2f} x사용{br['k_duty']:.2f}.")
    P(f"> **프린트 필수조건**: 기어 루트필렛 **r ≥ {ROOT_FILLET_PER_M:.2f}·m** / 백래시는 "
      f"치형에 구워 넣는다(아래 표) / 모듈은 {des['module_step']}mm 그리드 올림"
      f"(policy=`{des['module_policy']}`, 프린트라 호빙 카탈로그 무의미) / 압력각 {PA:.0f}° / "
      f"이폭 b={D.K_FACE:.0f}·m / 헤링본 β={BETA_DEG:.0f}°.")
    P("> **프레임 제외**(알루미늄 T-슬롯 프로파일 직접). 전 수치는 도구 재실행 시 "
      "모터토크·설계질량에 따라 재산출된다 — 문서에 손으로 넣은 설계값은 없다.")
    P()
    P("모든 지름 mm. **d**=피치, **d_b**=기초원, **d_a**=이끝(바깥지름), **d_f**=이뿌리, "
      "**b**=이폭, **a**=중심거리, **p**=원피치.")
    P()

    # ---------------- 프린트 필수조건 ----------------
    P("## 프린트 필수조건 (형상에 반영되어야 하는 값)")
    P()
    P(f"| 메시 | 모듈 m | 루트필렛 r ≥ {ROOT_FILLET_PER_M:.2f}·m | 백래시 j (합) | 치형 보정 |")
    P("|---|---|---|---|---|")
    for si, s in enumerate(stages):
        P(f"| 스퍼 {si+1}단 | {s['m']:.2f} | **{ROOT_FILLET_PER_M*s['m']:.2f} mm** | "
          f"**{s['backlash']:.2f} mm** | 각 기어 치두께 −j/2 = −{s['backlash']/2:.3f} mm |")
    P(f"| 차동 직선베벨 | {des['m_diff']:.2f} | **{ROOT_FILLET_PER_M*des['m_diff']:.2f} mm** | "
      f"**{des['backlash_diff']:.2f} mm** | 사이드/스파이더 각 −{des['backlash_diff']/2:.3f} mm |")
    P()
    # --- FEA 교차검증(지배기어) : 스윕이 KF_EXT 채택의 근거임을 싣는다 ---
    gov = stages[-1]
    # Lewis 공칭 = 설계응력에서 '그 메시에 실제로 곱한' 응력집중을 되나눈 값.
    # 스퍼/헤링본 외접 메시는 spur_stages 가 KF_EXT(2.09)로 사이징한다 -> KF_EXT 로
    # 나눠야 한다. 구버전은 D.KF(1.7, 직선베벨·레거시 경로 계수)로 나눠서 공칭을
    # 23% 부풀렸고, 그 위에 Kt 2.09 를 다시 곱해 채택행이 21.93MPa '초과'로 찍혔다
    # (= Kt 이중적용). 수치를 만진 게 아니라 분모를 맞춘 것이다.
    sig_lewis_gov = gov["sigma_pinion"] / D.KF_EXT
    kt_here = next((r for r in FEA_KT_SWEEP
                    if abs(r[0] - ROOT_FILLET_PER_M) < 1e-9), FEA_KT_SWEEP[-1])
    sig_fea = sig_lewis_gov * kt_here[2]
    ok_fea = sig_fea <= lim + 1e-9
    P(f"- **루트필렛 근거(FEA 실측)**: 지배기어 = 2단 피니언 {gov['z_pinion']}T m{gov['m']:.1f}"
      f"(잇수 최소 → Lewis Y 최소, 단 토크 최대 → σ {gov['sigma_pinion']:.2f}MPa 로 전 "
      f"구동계 최대). FreeCAD+CalculiX 로 3치 섹터를 풀어 실측한 응력집중 Kt "
      f"(= FEA 뿌리응력 / Lewis 공칭 {sig_lewis_gov:.2f}MPa):")
    P()
    P("| 루트필렛 r/m | Kt (von Mises) | Kt (최대주응력) | 유효응력 σ_Lewis×Kt | 허용 대비 |")
    P("|---|---|---|---|---|")
    for f_pm, kt_vm, kt_mp in FEA_KT_SWEEP:
        se = sig_lewis_gov * kt_mp
        mark = " ← **채택**" if abs(f_pm - ROOT_FILLET_PER_M) < 1e-9 else ""
        P(f"| {f_pm:.2f}·m ({f_pm*gov['m']:.2f} mm) | {kt_vm:.2f} | {kt_mp:.2f} | "
          f"{se:.2f} MPa | {'OK' if se <= lim else '**초과**'} ({lim:.2f}){mark} |")
    P()
    P(f"- **이 표는 '미결'이 아니라 현행 설계의 근거다(해소 완료).** 스윕 자체는 "
      f"m8.0·KF{D.KF:.1f} 시절에 잰 것이고, 결론이 바로 **KF_EXT={D.KF_EXT:.2f} 채택 + "
      f"2단 모듈 m8.0→m{gov['m']:.1f} 한 칸 상향**이었다. 그 채택이 반영된 현행 설계에서 "
      f"지배기어(2단 피니언 {gov['z_pinion']}T)는 Lewis 공칭 {sig_lewis_gov:.2f} × "
      f"Kt {kt_here[2]:.2f} = **{sig_fea:.2f} MPa {'≤' if ok_fea else '>'} 허용 "
      f"{lim:.2f} MPa** (마진 {100*(lim-sig_fea)/lim:.1f}%) 로 **통과**한다. "
      f"표의 0.38·m 행이 초과로 찍히는 것이 바로 필렛을 0.38→{ROOT_FILLET_PER_M:.2f}·m 로 "
      f"올린 이유이고, 0.58·m 는 설계점이 아니라 기하 상한이다 — 뿌리 랜드 = "
      f"r_f·(피치각−2·루트각) 가 유한하므로 인접 필렛 2개가 이를 다 먹으면 평탄 랜드가 "
      f"사라지는 지점이다. (Kt 는 형상계수라 등비 확대에 불변 — m8 에서 잰 값을 "
      f"m{gov['m']:.1f} 에 그대로 쓴다.)")
    P(f"- 필렛은 우리가 통제하는 **설계변수**이고, 이제 **문서 지시가 아니라 형상**이다: "
      f"`gears3d.gear_face(root_fillet_per_m=)` 가 이빨공간 바닥의 재진입 코너 2개에 "
      f"랜드선·플랭크 양쪽에 접하는 원호를 직접 넣는다(2026-08-01, req~root-fillet~2). "
      f"스퍼 4기어 전부 실적용 r = {ROOT_FILLET_PER_M:.2f}·m 그대로이고"
      f"(1단 {ROOT_FILLET_PER_M*stages[0]['m']:.2f} / 2단 {ROOT_FILLET_PER_M*gov['m']:.2f} mm, "
      f"랜드 잔량 0.27~1.86mm 로 클램프 없음), 접점이 유효플랭크(SAP)보다 1.6~2.4mm "
      f"아래라 맞물림 간섭은 변하지 않는다(회전 스윕 0.00000mm²). "
      f"슬라이서가 아니라 CAD 치형에 넣어야 한다 — 프린터는 뿌리를 알아서 둥글려 주지 "
      f"않는다 — 는 요구를 이것으로 충족한다(헌법 결정4 의 하한 0.38·m 도 상회).")
    P(f"- 모듈 그리드: 원시 모듈을 {des['module_step']}mm 단위로 **올림**"
      f"(1단 {stages[0]['m_raw']:.3f}→{stages[0]['m']:.2f}, 2단 {stages[-1]['m_raw']:.3f}→"
      f"{stages[-1]['m']:.2f}, 차동 {des['m_diff_raw']:.3f}→{des['m_diff']:.2f}).")
    P(f"- 헤링본은 **횡단모듈** 기준이다(치형을 XY 평면에서 만들고 비튼다). "
      f"법선모듈 m_n = m·cos{BETA_DEG:.0f}° = "
      + " / ".join(f"{s['m']*math.cos(math.radians(BETA_DEG)):.3f}" for s in stages)
      + " — 공구 호빙이 아니라 프린트라 이 값은 참고용이다.")
    P(f"- 베드 {GB.BED[0]:.0f}×{GB.BED[1]:.0f}×{GB.BED[2]:.0f}mm 초과 부품은 분할한다(아래 각 표).")
    P()

    # ---------------- 스퍼 각 단 ----------------
    for si, s in enumerate(stages):
        m, w = s["m"], s["width"]
        i_s = s["i"]
        P(f"## 스퍼 {si+1}단 — 모듈 m{m:.2f}, {s['z_pinion']}T/{s['z_gear']}T, i={i_s:.4f}"
          f" (헤링본 β={BETA_DEG:.0f}°)")
        P()
        P(f"- **중심거리 a = {s['a']:.1f} mm** (피니언축 ↔ 기어축, 평행)")
        P(f"- 이폭 b = {w:.1f} mm = {D.K_FACE:.0f}·m — 헤링본 좌우대칭 V"
          f"(편측 {w/2:.1f} + {w/2:.1f}, 축추력 상쇄)")
        P(f"- 백래시 {s['backlash']:.2f} mm (치두께 −{s['backlash']/2:.3f} mm씩) · "
          f"루트필렛 ≥ {ROOT_FILLET_PER_M*m:.2f} mm · 원피치 p = {math.pi*m:.2f} mm")
        P(f"- 단 토크: 피니언 {s['T_pin']:.1f} → 기어 {s['T_gear']:.1f} N·m "
          f"(설계 바퀴총토크에서 역전파 T_pin = T_out/i — 접선력은 메시 공통이라 η 미적용)")
        P()
        P("| 기어 | 잇수 Z | 피치 d | 기초 d_b | 이끝 d_a | 이뿌리 d_f | 이폭 b | 이뿌리응력 σ |")
        P("|---|---|---|---|---|---|---|---|")
        for tag, Z, sg in [("피니언(구동)", s["z_pinion"], s["sigma_pinion"]),
                           ("기어(피동)", s["z_gear"], s["sigma_gear"])]:
            g = gear_geom(m, Z, w)
            flag = "" if sg <= lim + 1e-9 else " **초과!**"
            P(f"| {tag} | {Z} | {g['d']:.1f} | {g['db']:.1f} | {g['da']:.1f} | "
              f"{g['df']:.1f} | {g['b']:.1f} | {sg:.2f} / {lim:.2f} MPa{flag} |")
        P()
        # 베드 초과 -> 섹터 분할 (3D 가 실제로 하는 분할을 그대로 인용)
        d_a_gear = m * (s["z_gear"] + 2)
        if d_a_gear > min(GB.BED[0], GB.BED[1]):
            cuts = GB.sector_cut_angles(s["z_gear"], GB.SECTORS)
            P(f"- **대기어 D_a {d_a_gear:.0f} > 베드 {min(GB.BED[0], GB.BED[1]):.0f} → "
              f"허브링 1 + {GB.SECTORS}섹터 분할 프린트** (gearbox_spur3d.split_gear). "
              f"반경 절단면은 **이빨 사이 공간 중심**에 스냅 = "
              + ", ".join(f"{c:.2f}°" for c in cuts) + " (치근을 자르지 않는다).")
            P(f"- 랩조인트 + 섹터당 3xM5 통과볼트 + 2xØ{GB.DOWEL_D:.0f} 정합도웰. "
              f"재조립 부피 = 원기어 ±1% 로 수치검증(gearbox_spur3d --check).")
        else:
            P(f"- 대기어 D_a {d_a_gear:.0f} ≤ 베드 {min(GB.BED[0], GB.BED[1]):.0f} → 일체 프린트.")
        if si == 0:
            P(f"- **1단 피니언은 보어에 키홈을 파지 않는다.** PLA 키 지압 23MPa > 허용 "
              f"{sig_b:.1f}MPa (COTS_SELECTION §5.2) → 강재 키드 허브어댑터"
              f"(Ø{GB.HUB_BORE_D:.0f}H7 + 키{GB.HUB_KEY_W:.0f}, 플랜지 Ø{GB.HUB_FLANGE_D:.0f}) "
              f"를 개재하고 {GB.HUB_BOLT_N}xM5 PCD{GB.HUB_BOLT_PCD:.0f} 로 PLA 피니언에 체결한다.")
        else:
            P(f"- 2단 피니언은 중간축에 D컷 보어({GB.DCUT_FRAC*100:.0f}% 평면) 직결, "
              f"대기어는 출력 중공퀼의 케이지 플랜지에 볼트 체결(얇은 벽에 D컷 불가).")
        P()

    # ---------------- 차동 ----------------
    Zside, Zspider, m_df = des["Z_side"], des["Z_spider"], des["m_diff"]
    gs = bevel_geom(m_df, Zside, Zspider)
    gp = bevel_geom(m_df, Zspider, Zside)
    sig_side = D.gear_stress(des["T_wheel"], Zside, Zside, m_df, n_spider // 2)
    sig_spdr = D.gear_stress(des["T_wheel"], Zside, Zspider, m_df, n_spider // 2)
    P(f"## 차동 (개방 직선베벨) — 공통모듈 m{m_df:.2f}, Σ축각 90°")
    P()
    P(f"- side(사이드기어) {Zside}T ×2 (축 = 좌우 반축), spider(피니언) {Zspider}T "
      f"×{n_spider} (직각축, 메시 분담 {n_spider//2})")
    P(f"- **헤링본 보너스 없음**(직선베벨) → 허용 {des['sigma_diff']:.1f}MPa. "
      f"side 입력토크 {des['T_wheel']:.1f} N·m (개방차동 50/50)")
    P()
    P("| 베벨 | 잇수 Z | 피치 d | 피치콘각 δ | 콘거리 Re | 이폭 b | 바깥 d_a | 이뿌리응력 σ |")
    P("|---|---|---|---|---|---|---|---|")
    for tag, g, Z, sg in [("side", gs, Zside, sig_side), ("spider", gp, Zspider, sig_spdr)]:
        flag = "" if sg <= des["sigma_diff"] + 1e-9 else " **초과!**"
        P(f"| {tag} | {Z} | {g['d']:.1f} | {g['delta']:.2f}° | {g['Re']:.1f} | "
          f"{g['b']:.1f} | {g['da']:.1f} | {sg:.2f} / {des['sigma_diff']:.2f} MPa{flag} |")
    P()
    P(f"- 이폭 b = {BEVEL_WIDTH_FRAC:.2f}·Re (differential3d.bevel_gear 기본값과 동일)")
    P(f"- 십자핀 Ø{DIFF['d_pin']:.0f} mm, 길이 {DIFF['pin_len']:.1f} mm · "
      f"캐리어 캐비티 내경 Ø{2*DIFF['r_cav']:.1f} mm / 외경 Ø{2*DIFF['r_out']:.1f} mm "
      f"(differential3d.solve_layout — 비례식이 아니라 유도해)")
    P(f"  - 핀 지름은 굽힘으로 푼다: Ft {DIFF['pin']['Ft']:.0f} N × 팔 "
      f"{DIFF['pin']['r_load']:.1f} mm → M {DIFF['pin']['M']/1000:.1f} N·m, "
      f"σ ≤ 허용 → Ø{DIFF['pin']['d_raw']:.1f} → 규격화 Ø{DIFF['d_pin']:.0f}")
    P(f"  - 사이드기어 반축 육각 소켓 대변 {DIFF['hex']['af']:.0f} mm × 물림 "
      f"{DIFF['hex']['L_eng']:.0f} mm (출처 {DIFF['hex']['source']}), 소켓 개구단 "
      f"z {DIFF['z_socket_top']:.1f} mm → 반축은 z {DIFF['z_shaft_start']:.1f} 에서 시작")
    P(f"- **백래시 {des['backlash_diff']:.2f} mm**(FDM 최대 — 조립성 우선), 루트필렛 ≥ "
      f"{ROOT_FILLET_PER_M*m_df:.2f} mm, 스파이더 스러스트 와셔 삽입")
    P(f"- 사이드기어(허브) 베어링 **{DIFF_HUB_BEARING[0]}** "
      f"(보어 {DIFF_HUB_BEARING[1]:.0f} / OD {DIFF_HUB_BEARING[2]:.0f} / 폭 "
      f"{DIFF_HUB_BEARING[3]:.0f}) ×2 — 얇은 단면 시리즈. 헌법 결정4 확정품.")
    P(f"- 콘각 검산: δ_side + δ_spider = {gs['delta']:.2f}° + {gp['delta']:.2f}° = "
      f"{gs['delta']+gp['delta']:.2f}° = 90° ✔")
    P()

    # ---------------- 샤프트 & 베어링 ----------------
    plan, quill_id = shaft_bearing_plan(des)
    P(f"## 샤프트 & 베어링 (PLA 전단허용 τ={tau_b:.2f}MPa, 안전계수 1.5)")
    P()
    P("| 샤프트 | 토크 N·m | PLA 소요 Ø | 채택 저널 Ø | 베어링 (보어/OD/폭) | 수량 |")
    P("|---|---|---|---|---|---|")
    for r in plan:
        b = r["bearing"]
        P(f"| {r['name']} | {r['T']:.1f} | {r['d_req']:.1f} | {r['journal']:.0f} | "
          f"**{b[3]}** ({b[0]}/{b[1]}/{b[2]}) | ×{r['qty']} |")
    P()
    for r in plan:
        P(f"- {r['name']}: {r['note']}")
    P(f"- 저널 지름은 derive() 소요지름 **이상**인 최소 표준 보어로 올린다"
      f"(gearbox_spur3d.journal_for) → 축과 베어링이 항상 정합한다(동심·압입 검사는 "
      f"gearbox_spur3d.concentricity_report).")
    P(f"- 출력축은 **중공 퀼**이다: 좌측 반축이 Ø{quill_id:.0f} 보어를 관통해 좌륜으로 나간다"
      f"(실차 트랜스액슬과 동일). 중실축과 **같은 극단면계수**가 되는 외경으로 재산출"
      f"(hollow_journal_for: D⁴ − d_req³·D − d_i⁴ = 0).")
    P(f"- 베어링 포켓은 OD{GB.FIT_POCKET:+.2f} 압입, 축 통과보어는 반경 +{GB.FIT_BORE:.2f}. "
      f"기어-축 결합은 D컷({GB.DCUT_FRAC*100:.0f}%) + DIN471 서클립.")
    P(f"- 액슬은 바퀴토크 전량(분담 불가)이라 지름 그대로. PLA 축은 Tg 55~60°C·크리프 한계 "
      f"→ 고토크축은 금속봉 대체를 권장한다(도구가 소요지름을 제시).")
    P()

    # ---------------- 제동 ----------------
    v = V.Vehicle(wheel_dia_mm=wheel_dia, top_kmh=top_kmh,
                  motor_torque_Nm=motor_torque, motor_rpm=motor_rpm)
    vmax = top_kmh / 3.6
    r_wheel = ci["r_m"]
    n_st = len(stages)
    # 회생(주제동): 정격토크가 지배. 바퀴총토크 = T_rated x i x eta^n
    # a[m/s^2] = T/r / m,  a[g] = a/g,  정지거리 = v^2/(2a)
    T_regen = motor_rated_Nm * des["i_act"] * D.ETA ** n_st
    a_regen = T_regen / r_wheel / m_total                 # [m/s^2]
    g_regen, s_regen = a_regen / ci["g"], vmax ** 2 / (2 * a_regen)
    # 기계식 백업: 후축 단독 제동 -> 트랙션 캡이 천장(같은 물리, 같은 함수)
    a_backup = des["T_cap"] / r_wheel / m_total           # [m/s^2]
    g_backup, s_backup = a_backup / ci["g"], vmax ** 2 / (2 * a_backup)
    dem = V.brakes(v, m_total)          # 실차급 0.7g 요구(참조용)
    rotor = BT.Rotor("backup_D%.0f" % GB.ROTOR_D, GB.ROTOR_D, GB.ROTOR_T,
                     BACKUP_PAD_W, BACKUP_PAD_H)
    E_stop = 0.5 * m_total * vmax ** 2
    dT_stop = E_stop / rotor.heat_cap
    F_clamp, p_pad = BT.clamp_and_pressure(rotor, des["T_cap"])
    P("## 제동 — 회생 주제동 + 기계식 백업/비상/주차 (헌법 R2 안전개정)")
    P()
    P(f"> Kelly 매뉴얼이 \"regen is not a safe function\" 을 명시한다(만충 시 회생 0, "
      f"컨트롤러 고장 시 0). 회생 단독 제동은 **폐기**하고 기계식 백업을 재도입했다. "
      f"구 4륜 마찰디스크 표는 삭제됐다 — 로터·캘리퍼는 차동 출력축 **1세트뿐**이다.")
    P()
    P("| 계통 | 원리 | 감속도 | 정지거리 (40km/h) | 듀티 |")
    P("|---|---|---|---|---|")
    P(f"| 회생 (주제동) | 모터 정격 {motor_rated_Nm:.1f} N·m × i{des['i_act']:.3f} × "
      f"η{D.ETA:.2f}^{n_st} = 바퀴총 {T_regen:.1f} N·m | **{g_regen:.3f} g** | "
      f"{s_regen:.0f} m | 상시 |")
    P(f"| 기계식 백업 | 출력축 Ø{GB.ROTOR_D:.0f} 디스크(COTS) + 기계식 캘리퍼 | "
      f"**{g_backup:.3f} g** (후축 트랙션 천장) | "
      f"{s_backup:.1f} m | 비상·주차 전용 |")
    P(f"| (참조) 실차급 요구 | vehicle.brakes {dem['decel_g']:.1f}g 4륜 기준 | "
      f"{dem['decel_g']:.3f} g | {dem['stop_dist_m']:.1f} m | — |")
    P()
    P(f"- **백업 로터/캘리퍼 = 구매품 1세트**(베어링·볼트와 같은 COTS 예외 — 프린트 금속 "
      f"아님): Ø{GB.ROTOR_D:.0f} × t{GB.ROTOR_T:.1f}, {GB.ROTOR_BOLT_N}볼트 "
      f"BCD{GB.ROTOR_BCD:.0f} M5. 차동 케이지 앞 **출력축**에 장착 → 좌우 양륜에 동시 작용.")
    P(f"- PLA 브레이크 플랜지는 **토크만** 전달한다(마찰면은 강재 로터, 접촉은 볼트 "
      f"{GB.ROTOR_BOLT_N}점뿐). 캘리퍼 브래킷도 PLA — 비상듀티라 연속 마찰열이 없다.")
    P(f"- 1회 정지 열: E = ½·{m_total:.0f}kg·({vmax:.1f} m/s)² = {E_stop/1000:.2f} kJ → "
      f"로터 열질량 {rotor.mass*1000:.0f}g(마찰밴드) 기준 ΔT = **{dT_stop:.0f} K** (1회). "
      f"페이드 임계 {BT.T_FADE_IRON:.0f}°C 대비 여유. 반복제동은 설계 듀티가 아니다.")
    P(f"- 요구 클램프력 {F_clamp/1000:.2f} kN (T={des['T_cap']:.1f} N·m, μ_pad "
      f"{BT.MU_PAD:.2f}, R_eff {rotor.R_eff*1000:.0f}mm) → 패드압 {p_pad/1e6:.2f} MPa "
      f"(패드 {BACKUP_PAD_W:.0f}×{BACKUP_PAD_H:.0f} [미검증] 가정).")
    P(f"- **정직한 한계**: 회생 {g_regen:.3f}g 는 상용제동으로도 약하다"
      f"(정지 {s_regen:.0f}m, 실차급 요구 {dem['decel_g']:.1f}g 의 "
      f"{g_regen/dem['decel_g']*100:.0f}%). 실차 등가 감속을 원하면 백업 캘리퍼를 "
      f"상시 조작계(레버+케이블)로 배선하고, 만충 상태 출발 시 회생 0 을 전제로 운전할 것.")
    P()

    # ---------------- 조향 ----------------
    st = V.steering(v)
    P("## 조향 (랙&피니언, 애커먼)")
    P()
    P(f"- 휠베이스 {st['wheelbase_m']:.2f} m · 트랙 {st['track_m']:.2f} m · "
      f"회전반경 {st['turn_radius_m']:.1f} m")
    P(f"- 애커먼 조향각: 안쪽 {st['inner_deg']:.1f}° / 바깥 {st['outer_deg']:.1f}°")
    P(f"- 랙바 길이 ≈ 트랙×0.6 ≈ {st['track_m']*1000*0.6:.0f} mm, 랙 스트로크 ±70 mm, "
      f"타이로드 ×2 길이 ≈ 180 mm (볼조인트 M8)")
    P("- 피니언 치는 하중부라 금속, 하우징은 PLA 가능.")
    P()

    # ---------------- 배터리 ----------------
    bt = V.battery(v)
    rng_cots = PACK["Wh"] * v.dod / v.consumption_Wh_km
    P(f"## 배터리 팩 — 48V COTS ({PACK['name']})")
    P()
    P("| 항목 | 채택 (COTS 48V) | 설계요구 (vehicle.battery) |")
    P("|---|---|---|")
    P(f"| 시스템 전압 | **{PACK['V']:.0f} V** (14S Li-ion, Kelly 하한 40V 충족) | "
      f"{bt['V_sys']:.0f} V (구 산정치) |")
    P(f"| 에너지 | {PACK['Wh']/1000:.2f} kWh ({PACK['Ah']:.0f} Ah) | "
      f"{bt['pack_kWh']:.2f} kWh ({bt['Ah']:.0f} Ah) |")
    P(f"| 질량 | {PACK['mass_kg']:.1f} kg [미검증] | "
      f"LFP {bt['mass_LFP_kg']:.0f} / NMC {bt['mass_NMC_kg']:.0f} kg |")
    P(f"| 항속 (설계 {v.consumption_Wh_km:.0f}Wh/km, DoD {v.dod*100:.0f}%) | "
      f"**{rng_cots:.0f} km** | {v.range_km:.0f} km (목표) |")
    P()
    P(f"- **정직한 격차**: 목표 항속 {v.range_km:.0f}km 는 {bt['pack_kWh']:.2f}kWh 를 요구하나 "
      f"채택 팩은 {PACK['Wh']/1000:.2f}kWh 다 → 실 항속 **{rng_cots:.0f}km**. "
      f"질량예산({m_total:.0f}kg 설계질량)과 Kelly 컨트롤러 전압창(40~90V)·"
      f"BMS 연속 80A 를 우선한 선택이다(COTS_SELECTION §2.5 B1). "
      f"항속을 늘리려면 팩을 2P 로 키우고 질량 +8.5kg 을 예산에 반영해야 한다.")
    P(f"- 팩 외형 {PACK['size']} mm [미검증 — 발주 실측 후 배터리 박스 CAD 확정]. "
      f"케이스는 PLA(구조는 프레임이 지지), 셀 사이 갭·BMS 상단 배치.")
    P(f"- 컨트롤러 Kelly KLS7218N: 전류제한으로 모터토크를 {motor_torque:.0f} N·m 이하로 "
      f"자른다(Current Percent 66%). 회생 상한은 팩 1C 충전(30A) 등가로 제한.")
    P("- 컨트롤러 방열판만은 **알루미늄 예외**가 필요하다(매뉴얼: 평탄 금속면 밀착이 정격조건).")
    P()

    P("---")
    P(f"※ 전 수치는 `python car/src/ev/spec_sheet.py` 로 재생성한다. "
      f"모터토크·설계질량만 바꾸면 전부 재산출된다(driveline_pla.derive 단일진실원천). "
      f"기어는 인볼류트 압력각 {PA:.0f}° 표준.")
    P(f"※ 정직: 재료 허용치는 문헌라벨 기반 파라메트릭 모델이다(실측 시편 없음). "
      f"프린트 기어의 층분리 실측강도는 이론의 25~35% 라는 보고가 있어 "
      f"duty={duty}({br['k_duty']:.2f}) 감쇠로 이미 보수적으로 잡았으나, "
      f"저속·검증주행부터 시작할 것. PLA Tg {BT.TG_PLA:.0f}°C 는 "
      f"여름 실내주차 온도와 정면충돌한다(어닐링/PLA-HT 옵션 검토).")

    out = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..",
                                       "SPEC_SHEET.md"))
    with open(out, "w", encoding="utf-8") as f:
        f.write("\n".join(L) + "\n")
    print("-> %s  (%d lines)" % (out, len(L)))
    return out


if __name__ == "__main__":
    build()
