# -*- coding: utf-8 -*-
"""볼트 조인트 정밀검증 (VDI2230-lite 손계산) - B4 마운트가 만든 모든 체결부.

목적(OPUS_GUIDELINES D-6, 사용자 승인): 하중경로 마운트 4종이 생긴 뒤 '실제로
해석할 조인트'가 존재하게 되었다. 각 조인트의 수요하중을 부재 리포트에서 그대로
받아, 용량경로(볼트 전단 / 판 베어링 / T슬롯 벽 베어링 / T너트 인발 / 프리로드
마찰)를 각각 손계산하고 지배모드와 SF를 낸다. FEA 없이 닫히는 부분을 먼저 닫고,
닫히지 않는 것만 [!] 로 남긴다.

수요하중 출처(재계산 금지 - 부재 리포트가 단일 진실원천):
  suspension3d.tower_report   : 쇼크타워 3다리 축력 -> 발 A/B 반력
  suspension3d.strap_geom     : U스트랩/Y타이 유효 베어링 치수(형상과 같은 선언)
  frame3d.saddle_stop_report  : 새들 X 수요 + 타이 플레이트 용량
  frame3d.seat_mount_report   : 시트 마운트 척추 조인트 전단
  subsystems3d.rack_mount_report : 랙 브래킷 볼트 반력
  배터리 팩 30kg (vehicle.py 질량표) x 2g 수직 / 1g 횡

핵심 사실 하나: 이 프레임의 T슬롯은 '부재 축방향'으로 달린다. 따라서
  * 슬롯 축과 직교하는 하중  -> 볼트가 슬롯 벽에 물린다(베어링 = 구조적 정지).
  * 슬롯 축과 평행한 하중    -> 걸릴 벽이 없다(마찰만 = 미끄럼 지배).
조인트 하나하나에 이 구분을 표시한다. '마찰 지배'는 SF가 커 보여도 설계결함이다.

Run: PYTHONIOENCODING=utf-8 .venv/Scripts/python.exe car/src/ev/joints.py
cp949 안전(ASCII 화살표).
"""
from __future__ import annotations
import math
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from ev.frame3d import (AL_YIELD, AL_E, STEEL_YIELD, SLOT_LIP_T, SADDLE_TIE,
                        SPINE_HALF_W, saddle_stop_report, seat_mount_report)
# J1/J2 신설 U스트랩/Y타이의 '치수'와 '재료 허용치'는 형상을 만드는 쪽이 유일 선언이다.
# (2026-07-31 결정 1: 타워 발판/Y타이/키가 전부 강재 -> PLA 로 바뀌었다. 볼트/T너트만
#  COTS 강재로 남고, 프레임은 여전히 AL 이므로 립/벽 용량식은 그대로다.)
from ev.suspension3d import (strap_geom, FOOT_STRAP, YTIE, CROSS_SEC, SLOT_W,
                             FILLET_R, SPINE_SLOT_CY,
                             PLA_BEND, PLA_SHEAR, PLA_COMP, PLA_E,
                             PLA_SUS_BEND, SUS_RATIO, SUS_LOAD,
                             DESIGN_MASS_KG, DYN, DYN_SUS)

# ============================ LITERATURE 상수 ================================
# 전부 문헌/벤더 라벨값. 실측·시험 데이터가 나오면 여기만 교체한다.
BOLT_D = 8.0            # M8 공칭경 [mm]
BOLT_AS = 36.6          # M8 응력단면적 [mm^2] (ISO 898-1 표값)
F_YB = 640.0            # 8.8급 항복(f_yb) [MPa]
F_UB = 800.0            # 8.8급 인장강도(f_ub) [MPa]
TAU_ALLOW = 240.0       # 볼트 전단허용 [MPa] - 간이 손계산 관용값(= 0.6*f_yb/1.6).
                        #   참고: EN1993-1-8 은 0.6*f_ub/1.25 = 384MPa -> 본 값은 보수측.
SIG_BOLT_ALLOW = 400.0  # 볼트 인장허용 [MPa] (= f_yb/1.6)
PRELOAD_STEEL = 0.60 * F_YB * BOLT_AS      # 강-강 체결 프리로드 [N] (0.6 x proof)
MU = 0.20               # 건조 알루미늄-강 마찰계수 (문헌 0.15~0.30 중앙값)
TNUT_PRELOAD = 3000.0   # M8 T너트 실용 프리로드 상한 [N] - 슬롯 립이 항복하기 전.
                        #   (강-강 14kN 를 T슬롯에 그대로 걸 수 없다. 이게 마찰 용량의 천장.)
TNUT_PULLOUT = 3000.0   # M8 T너트 슬롯 인발 허용 [N] (40계열, 벤더 2.5~5kN 중 하한측)
WALL_T = 2.0            # 압출재 외벽 두께 [mm] (벽 국부압축/관통볼트 베어링용, 벤더 전형값)
# SLOT_LIP_T (=2.0, frame3d) : T슬롯 립 두께. 3D 단면은 솔리드 근사라 모델 실측 불가.

SF_MIN = 2.0            # 이 미만은 [!] (조인트는 단일 고장점 -> 부재보다 높게 요구)

# ===================== [2026-07-31] 지속하중 이원 판정 =========================
# 종전 이 파일은 '과도 2g x PLA 17MPa' 한 케이스만 봤다. 그런데 J1/J2 가 받는 것은
# **스프링 정적 프리로드**다 - 차가 서 있는 동안 계속 걸린다. FDM PLA 는 상온에서도
# 크리프하므로 이 경로에는 suspension3d 와 같은 규약(지속 = 1g x PLA_SUS 5.0MPa)을
# 걸어야 한다(R1 채택 사항). 규약은 suspension3d 가 단일 선언하고 여기서는 읽기만 한다.
#
# 무엇이 '지속'인가 (suspension3d.load_set 과 같은 판단):
#   J1/J2 쇼크타워 발  : 스프링 정적 프리로드 -> 지속. 하중비 SUS_LOAD(=1g/2g).
#   J3 새들 X 정지구조 : 같은 스트럿 경로(다리C 축력)에서 나온다 -> 지속.
#   J4 시트 클램프     : 탑승자 착석 -> 지속(1g).
#   J5 조향랙          : 조향 반력. 정차 중 0 -> **지속 케이스 없음**.
#   J6 배터리          : 수직은 팩 자중이라 지속(1g). 횡 1g / 리바운드 3g 는 과도.
# 재료별 지속허용: **PLA 만 감쇠**한다(x SUS_RATIO). AL 압출/강 볼트/T너트는 상온
# 지속하중에서 크리프하지 않으므로 허용치가 두 케이스에서 같다.
SUS_OF = {"J1": SUS_LOAD, "J2": SUS_LOAD, "J3": SUS_LOAD, "J4": SUS_LOAD,
          "J5": 0.0, "J6": SUS_LOAD}


def _mat_of(name):
    """모드 이름 -> 지속허용 감쇠 대상인가. 프린트 PLA 부재만 크리프한다.
    (모드 이름에 'PLA' 를 반드시 적어두는 것이 이 분류의 규약이고, report() 가
     분류 결과를 매 실행 목록으로 출력해 감사 가능하게 한다.)"""
    return "PLA" if "PLA" in name else "METAL"


# ============================ 용량경로 함수 ==================================
def cap_bolt_shear(n):
    """볼트 전단 용량 [N] (단전단, n개)."""
    return n * TAU_ALLOW * BOLT_AS


def cap_bolt_tension(n):
    return n * SIG_BOLT_ALLOW * BOLT_AS


def cap_slot_bearing(n, lip=SLOT_LIP_T):
    """T슬롯 립 베어링 [N]. 하중이 슬롯 축과 '직교'할 때만 유효(구조적 정지)."""
    return n * AL_YIELD * BOLT_D * lip


def cap_plate_bearing(n, t, yld=STEEL_YIELD):
    """판 볼트공 베어링 [N]. yld 로 재료를 지정한다(PLA 판이면 PLA_COMP)."""
    return n * yld * BOLT_D * t


def cap_pla_bearing(area):
    """PLA 부재의 정적 면압(베어링) 용량 [N]."""
    return area * PLA_COMP


def cap_pla_shear(area):
    """PLA 부재의 전단 용량 [N] (키 뿌리 등)."""
    return area * PLA_SHEAR


def cap_friction(n, preload=TNUT_PRELOAD, mu=MU):
    """프리로드 마찰 [N]. 슬롯 축방향 하중은 이것밖에 없다(= 미끄럼 지배)."""
    return n * preload * mu


def cap_tnut_pullout(n):
    return n * TNUT_PULLOUT


def cap_face_bearing(area, yld=AL_YIELD):
    """면 직접 베어링(압축) [N]."""
    return area * yld


def cap_wall_comp(n_wall, length, t=WALL_T, yld=AL_YIELD):
    """압출재 벽 국부압축(웹 크리플링) [N]. 강성 스트랩이 면압을 벽선으로 재분배할 때
    실제로 하중을 위/아래로 나르는 단면 = 벽 두께 x 접촉길이 x 벽 장수."""
    return n_wall * t * length * yld


def cap_wall_buckle(n_wall, length, b, t=WALL_T, k=4.0, nu=0.33):
    """벽 국부좌굴(사방단순지지 판, 폭 b = 벽 높이) [N]. sig_cr 이 항복보다 크면
    항복이 선행한다(그 경우 이 행은 참고값)."""
    sig_cr = k * math.pi ** 2 * AL_E / (12.0 * (1 - nu ** 2)) * (t / b) ** 2
    return n_wall * t * length * sig_cr


def cap_key_bearing(L_key, lip=SLOT_LIP_T, yld=AL_YIELD):
    """전단 키 -> T슬롯 립 베어링 [N] (새들 타이 J3 와 같은 모델: L x 립두께 x 항복).
    하중이 슬롯 축과 '직교'할 때만 유효(구조적 정지)."""
    return L_key * lip * yld


def cap_plate_bend_udl(width, t, span, yld=PLA_BEND):
    """등분포 단순지지 판(폭 width, 두께 t, 스팬 span) 굽힘 한계 총하중 [N].
    M=wL^2/8, Z=width t^2/6 -> F = 8 Z yld / span."""
    return 8.0 * (width * t ** 2 / 6.0) * yld / span


def cap_tab_bend(L_key, t_key, arm, yld=PLA_BEND):
    """세운 키(탭)의 뿌리 굽힘 한계 하중 [N]. Z = L t^2/6, M = F x arm."""
    return (L_key * t_key ** 2 / 6.0) * yld / arm


def cap_wall_udl_bend(area, land_span, t=WALL_T, yld=AL_YIELD):
    """(참고) 얇은 외벽을 '균일압력'으로 볼 때의 판굽힘 한계 총하중 [N].
    벽 스트립(슬롯 립 ~ 코너 사이 land_span)이 단순지지 판이라는 이상화.
    강성 스트랩이 압력을 지지선으로 재분배하면 이 모드는 지배하지 않는다."""
    p_allow = 8.0 * t ** 2 * yld / (6.0 * land_span ** 2)
    return area * p_allow


# ============================ 조인트 정의 ====================================
def _tower_feet():
    """쇼크타워 발 A/B 반력벡터 [N] (suspension3d 실측 - 재계산 금지)."""
    import numpy as np
    from ev.suspension3d import tower_report
    tr = tower_report(side=+1)
    n = tr["nodes"]
    out, unit = [], []
    for i in (0, 1, 2):
        e = (n["feet"][i] - n["p0"])
        e = e / np.linalg.norm(e)
        F = -tr["legs"][i]["N"] * e          # 부재가 '발'에 가하는 힘
        out.append((float(F[0]), float(F[1]), float(F[2]), tr["legs"][i]["N"]))
        unit.append(tuple(float(v) for v in e))
    tr = dict(tr, unit=unit)
    return out, tr


def build_joints():
    """조인트 목록. 각 항목: dict(id, name, note, demand_txt, modes[])
    modes: (모드명, 수요[N], 용량[N], 축방향구분, 비고)"""
    feet, tr = _tower_feet()
    (fxA, fyA, fzA, NA), (fxB, fyB, fzB, NB), (fxC, fyC, fzC, NC) = feet
    J = []

    # ===== J1/J2 공통: 신설 U스트랩/Y타이 유효 치수 (suspension3d 가 유일 선언) =====
    sg = strap_geom()
    sw, yt = FOOT_STRAP, YTIE
    cw, ch = CROSS_SEC                        # 크로스 4080 (X폭 40, Z높이 80)
    A_brg = sg["brg_w"] * sg["strap_w"]       # 상/하면 순접촉 (라운드+홈 제외)
    A_face = sg["face_h"] * sg["strap_w"]     # 전/후면 순접촉
    n_wall = 2                                # 하중을 나르는 압출 외벽 장수
    land = sg["brg_w"] / 2.0                  # 하면 벽 스트립(코너~슬롯립) 스팬
    # 좌우 타워의 Y분력은 미러 대칭이라 합이 0 -> Y타이가 발A/발B 를 묶으면
    # 척추로 넘기는 '순 Y분력'은 두 발의 대수합만 남는다(측당).
    Fy_net = abs(fyA + fyB)
    # 키 탭 굽힘 팔: 종전엔 Y타이 상면(z_bot)에서 척추 하면까지 가느다란 탭 하나로
    # 세워 팔이 (z_key_top - z_bot) - key_d/2 = 22.5mm 였다. PLA 로는 이 모드가
    # SF 0.33 로 파탄난다 -> suspension3d 가 척추 하면까지 PLA 페데스탈로 받치고
    # 물림깊이만큼의 '짧은 키'만 남겼다. 따라서 팔 = key_d/2.
    tab_arm = yt["key_d"] / 2.0
    A_ped = yt["w"] * sg["ped_y"] - SLOT_W * yt["w"]     # 페데스탈 순접촉(슬롯홈 제외)
    Z_ped = yt["w"] * sg["ped_y"] ** 2 / 6.0            # 페데스탈 뿌리 굽힘 단면계수
    y_feet = [float(f[1]) for f in tr["nodes"]["feet"]]             # 발 Y (실측 절점)
    span_ab = abs(y_feet[0] - y_feet[1])                            # 발A~발B Y타이 스팬
    I_tie = yt["w"] * yt["t"] ** 3 / 12.0                           # 타이 약축 관성

    # ---- J1: 쇼크타워 발B -> 전축크로스 U스트랩 (다리B 인장 = 최대 수요) ------
    FB = math.sqrt(fxB ** 2 + fyB ** 2 + fzB ** 2)
    FB_perp = math.hypot(fxB, fzB)            # 슬롯축(Y)에 직교하는 성분
    nb = 4                                    # 전/후면 웹의 T슬롯 볼트 4xM8(클램프)
    J.append(dict(
        id="J1", name="쇼크타워 발B -> 전축크로스 U스트랩",
        note=("다리B 축력 %+.0fN(인장) -> 발 반력 (%.0f, %.0f, %.0f)N. U스트랩이 상면 "
              "발판 -> 전/후면 웹 -> 크로스 '하면' 스트랩판(PLA %.0ft)으로 감싸 인상 "
              "%.0fN 을 하면 면베어링으로 받고, 하판 상면의 전단 키가 하면 슬롯(축 Y)에 "
              "물려 X분력 %.0fN 을 형상으로 정지시킨다. 볼트(COTS M8)는 클램프로 격하. "
              "재료가 강재 -> PLA 로 바뀌면서 하판 두께 8 -> %.0f, 발판 Y폭 70 -> %.0f 로 "
              "재유도했다(PLA 굽힘 %.1fMPa / 전단 %.1fMPa). 프레임측(AL 립·벽) 용량은 "
              "불변이고, 150kg 재산정으로 수요만 2.2배 내려갔다."
              % (NB, fxB, fyB, fzB, sw["bot_t"], abs(fzB), abs(fxB),
                 sw["bot_t"], sw["pad_w"], PLA_BEND, PLA_SHEAR)),
        demand_txt="Z 인상 %.0f / X %.0f / Y %.0f N (합력 %.0f) - 하면접촉 %.0fx%.0f=%.0fmm2"
                   % (abs(fzB), abs(fxB), abs(fyB), FB, sg["brg_w"], sg["strap_w"], A_brg),
        modes=[
            ("Z 인상 -> 하면 순접촉 면베어링", abs(fzB), cap_face_bearing(A_brg),
             "직교", "%.0fx%.0f (R%.0fx2+홈%.0f 제외)"
             % (sg["brg_w"], sg["strap_w"], FILLET_R, SLOT_W)),
            ("Z 인상 -> AL 측벽 %d장 국부압축" % n_wall, abs(fzB),
             cap_wall_comp(n_wall, sg["strap_w"]), "직교",
             "%dx%.1fx%.0fmm 웹 크리플링" % (n_wall, WALL_T, sg["strap_w"])),
            ("Z 인상 -> 측벽 국부좌굴(판)", abs(fzB),
             cap_wall_buckle(n_wall, sg["strap_w"], ch), "직교", "항복이 선행"),
            ("Z 인상 -> PLA 하판 굽힘(%.0ft)" % sw["bot_t"], abs(fzB),
             cap_plate_bend_udl(sg["strap_w"], sw["bot_t"], cw), "-",
             "스팬 %.0f 등분포, PLA %.1fMPa" % (cw, PLA_BEND)),
            ("Z 인상 -> PLA 웹 2장 인장(%.0ft)" % sw["fl_t"], abs(fzB),
             2 * sw["fl_t"] * sg["strap_w"] * PLA_BEND, "-", ""),
            ("X -> 하면 슬롯 전단 키 립베어링", abs(fxB),
             cap_key_bearing(sg["strap_w"]), "직교",
             "AL 립: L%.0f x %.1f" % (sg["strap_w"], SLOT_LIP_T)),
            ("X -> PLA 키 면압(물림 %.0fmm)" % sw["key_d"], abs(fxB),
             cap_pla_bearing(sg["strap_w"] * sw["key_d"]), "직교",
             "PLA 측: L%.0f x %.0f" % (sg["strap_w"], sw["key_d"])),
            ("X -> PLA 키 뿌리 전단(%.0f폭)" % sw["key_w"], abs(fxB),
             cap_pla_shear(sg["strap_w"] * sw["key_w"]), "직교",
             "PLA 전단 %.1fMPa" % PLA_SHEAR),
            ("X -> 웹 면베어링 -> 상하벽 압축", abs(fxB),
             cap_wall_comp(n_wall, sg["strap_w"]), "직교",
             "면압 %.2fMPa (%.0fx%.0f)" % (abs(fxB) / A_face, sg["face_h"],
                                          sg["strap_w"])),
            ("X -> PLA 웹 면베어링", abs(fxB), cap_pla_bearing(A_face), "직교",
             "병렬 - 키와 함께 X를 받는다"),
            ("Y -> Y타이 랩 볼트 %dxM8 전단" % yt["n_bolt_foot"], abs(fyB),
             cap_bolt_shear(yt["n_bolt_foot"]), "-", "강-강, 경로는 J2"),
            ("볼트 전단 %dxM8(합력)" % nb, FB, cap_bolt_shear(nb), "-", "클램프 여유"),
            ("[종전] AL T슬롯 립 베어링(직교분력)", FB_perp, cap_slot_bearing(nb),
             "직교", "설계결함 확인 -> U스트랩으로 대체"),
            ("(참고) 하면 벽 균일압력 판굽힘", abs(fzB),
             cap_wall_udl_bend(A_brg, land), "직교",
             "land %.0fmm 이상화 / 아래 소견" % land),
        ]))

    # ---- J2: 쇼크타워 발A -> 전축크로스 U스트랩 + Y타이 (압축 + 횡) -----------
    na = 4
    J.append(dict(
        id="J2", name="쇼크타워 발A -> 전축크로스 U스트랩 + Y타이",
        note=("다리A %+.0fN(압축). 수직분력은 발판이 크로스 상면을 직접 누른다(무해). "
              "문제였던 Y분력 %+.0fN 은 크로스 T슬롯(축 Y)과 평행이라 마찰뿐이었다. "
              "Y타이가 같은 측 발A(%+.0fN)/발B(%+.0fN)를 묶어 순분력 %.0fN 만 남기고, "
              "그것을 '척추 하면 T슬롯(축 X = Y하중과 직교)'의 전단 키로 넘긴다. "
              "좌우 타워의 Y는 미러 대칭이므로 척추 안에서 자기평형(좌우 키가 y=+-%.0f "
              "홈의 반대쪽 벽을 민다). PLA 전환의 핵심 변경 2건: (a) 바 두께 8 -> %.0f "
              "(PLA E=%.0fMPa 라 압축 좌굴이 지배 - 강재 E의 1/64), (b) 키를 척추 "
              "하면까지 세우던 얇은 탭(팔 22.5mm, PLA SF 0.33) 폐기 -> %.0fx%.0f "
              "PLA 페데스탈이 척추 하면을 직접 받치고 키는 물림깊이만 남긴다(팔 %.1fmm)."
              % (NA, fyA, fyA, fyB, Fy_net, SPINE_SLOT_CY, yt["t"], PLA_E,
                 yt["w"], sg["ped_y"], tab_arm)),
        demand_txt="Fz %+.0f / Fy %+.0f / Fx %+.0f N -> Y타이 순분력 %.0f N" % (
            fzA, fyA, fxA, Fy_net),
        fyA=fyA, fyB=fyB, Fy_net=Fy_net,
        modes=[
            ("수직압축 -> 상면 순접촉 면베어링", abs(fzA), cap_face_bearing(A_brg),
             "직교", "%.0fx%.0f AL 상면" % (sg["brg_w"], sg["strap_w"])),
            ("수직압축 -> AL 측벽 %d장 국부압축" % n_wall, abs(fzA),
             cap_wall_comp(n_wall, sg["strap_w"]), "직교", ""),
            ("Y -> PLA Y타이 바 인장(%.0fx%.0f)" % (yt["w"], yt["t"]), abs(fyA),
             yt["w"] * yt["t"] * PLA_BEND, "-", "PLA %.1fMPa" % PLA_BEND),
            ("Y -> 타이-발판 랩 볼트 %dxM8 전단" % yt["n_bolt_foot"], abs(fyA),
             cap_bolt_shear(yt["n_bolt_foot"]), "-", "COTS 강 볼트"),
            ("Y -> PLA 발판 볼트공 베어링(%.0ft)" % sw["bot_t"], abs(fyA),
             cap_plate_bearing(yt["n_bolt_foot"], sw["bot_t"], PLA_COMP), "-",
             "PLA 측이 지배"),
            ("Y 역방향 압축시 타이 좌굴(PLA)", abs(fyA),
             math.pi ** 2 * PLA_E * I_tie / span_ab ** 2, "-",
             "오일러 양단핀, E %.0f, 스팬 %.0f(발A~발B)" % (PLA_E, span_ab)),
            ("Y순 -> 척추 하면 슬롯 전단 키 립베어링", Fy_net,
             cap_key_bearing(sg["key_len"]), "직교",
             "AL 립: L%.0f x %.1f (홈 축 X)" % (sg["key_len"], SLOT_LIP_T)),
            ("Y순 -> PLA 키 면압(물림 %.0f)" % yt["key_d"], Fy_net,
             cap_pla_bearing(sg["key_len"] * yt["key_d"]), "직교", "PLA 측"),
            ("Y순 -> 키 탭 뿌리 굽힘(PLA)", Fy_net,
             cap_tab_bend(sg["key_len"], yt["key_w"], tab_arm), "-",
             "탭 팔 %.1fmm (페데스탈이 받쳐 팔이 짧다)" % tab_arm),
            ("Y순 -> PLA 페데스탈 뿌리 굽힘", Fy_net,
             PLA_BEND * Z_ped / sg["ped_h"], "-",
             "%.0fx%.0f, 높이 %.0f" % (yt["w"], sg["ped_y"], sg["ped_h"])),
            ("수직압축 -> PLA 페데스탈 순접촉 면압", abs(fzA), cap_pla_bearing(A_ped),
             "직교", "%.0f mm2 (척추 하면)" % A_ped),
            ("Y순 -> 척추 하면 벽 슬롯벽~코너 압축", Fy_net,
             cap_wall_comp(1, sg["key_len"]), "직교",
             "%.1fmm 벽, 스팬 %.0f" % (WALL_T, SPINE_HALF_W - SPINE_SLOT_CY
                                    - SLOT_W / 2)),
            ("X -> 하면 슬롯 전단 키 립베어링", abs(fxA),
             cap_key_bearing(sg["strap_w"]), "직교", ""),
            ("X(슬롯 직교) 볼트 립 베어링", abs(fxA), cap_slot_bearing(na), "직교",
             "병렬 여유"),
            ("[종전] Y(슬롯 평행) 프리로드 마찰", abs(fyA), cap_friction(na), "평행",
             "설계결함 확인 -> Y타이로 대체"),
        ]))

    # ---- J3: 새들 X 정지구조 (frame3d.saddle_tie) ----------------------------
    # frame3d.saddle_stop_report 의 기본 인자(F_brace=5838, e_brace=...)는 337kg
    # 시절 하드코딩값이다. 수요는 부재 리포트가 단일 진실원천이어야 하므로 여기서
    # tower_report 실측(다리C 축력 + 방향 단위벡터)을 그대로 넘긴다.
    st = saddle_stop_report(F_brace=abs(NC), e_brace=tr["unit"][2])
    t = SADDLE_TIE
    Fx = st["Fx"]
    J.append(dict(
        id="J3", name="새들 X 정지구조(타이 플레이트) [신설]",
        note=("브레이스 X분력 %.0fN x 좌우2 = %.0fN. 새들은 좌우 공용 1개라 합산된다. "
              "종전엔 척추 측면 슬롯(축 X = 하중과 '평행') 볼트 마찰뿐 -> 미끄럼 지배. "
              "신설 타이는 하중을 전축크로스 상면 슬롯(축 Y = 하중과 '직교')의 전단 키로 "
              "넘긴다 -> 구조적 정지." % (st["Fx1"], Fx)),
        demand_txt="X %.0f N (측당 %.0f x 2)" % (Fx, st["Fx1"]),
        modes=[
            ("[종전] 플랜지 볼트 마찰만", Fx, st["F_fric"], "평행", "설계결함 확인"),
            ("종주판 %.0fx%.0f 인장" % (t["run_w"], t["run_t"]), Fx,
             st["A_run"] * STEEL_YIELD, "-", ""),
            ("랩 볼트 %dxM8 전단(강-강)" % t["n_bolt"], Fx,
             cap_bolt_shear(t["n_bolt"]), "-", "%.0fN/볼트" % st["V_bolt"]),
            ("랩/새들상판 베어링(6t·8t)", Fx, cap_plate_bearing(t["n_bolt"], 6.0),
             "-", "얇은 쪽 6t 지배"),
            ("전단 키 -> 크로스 슬롯 립 베어링", Fx, st["A_brg"] * AL_YIELD, "직교",
             "L %.0fmm x %.1fmm" % (st["L_key"], SLOT_LIP_T)),
            ("키 베어링 + 잔존 마찰 병렬", Fx, st["A_brg"] * AL_YIELD + st["F_fric"],
             "직교", "실제 합성 경로"),
        ]))

    # ---- J4: 시트 횡빔 척추 클램프 -------------------------------------------
    sm = seat_mount_report()
    n_clamp_per_beam = 2
    F_clamp = sm["shear_joint"] / n_clamp_per_beam        # 클램프 1개 수직 전단
    nsc = 4                                              # 클램프당 볼트(측면 슬롯 z=+-20 x2열)
    J.append(dict(
        id="J4", name="시트 횡빔 -> 척추 측면 클램프 x4",
        note=("탑승자 2인 x 100kg x 2g = %.0fN. 횡빔이 척추 '하면'을 지나므로 하중은 "
              "빔을 아래로 떼어낸다 -> 클램프가 전단으로 받는다. 척추 측면 슬롯축은 X, "
              "하중은 Z -> 슬롯 직교(베어링 가능). 클램프판 60x65 는 z=+-20 두 슬롯에 "
              "각 2개씩 %dxM8 이 들어간다." % (sm["shear_joint"] * 2, nsc)),
        demand_txt="클램프 1개당 수직 전단 %.0f N / %dxM8" % (F_clamp, nsc),
        modes=[
            ("볼트 전단 %dxM8" % nsc, F_clamp, cap_bolt_shear(nsc), "-", ""),
            ("클램프판 베어링(8t)", F_clamp, cap_plate_bearing(nsc, 8.0), "-", ""),
            ("AL T슬롯 립 베어링", F_clamp, cap_slot_bearing(nsc), "직교", ""),
            ("(참고) 프리로드 마찰 여유", F_clamp, cap_friction(nsc), "보조", ""),
            ("(참고) 볼트 2개만일 때 립 베어링", F_clamp, cap_slot_bearing(2),
             "직교", "-> 4개 필요 근거"),
        ]))

    # ---- J5: 조향랙 브래킷 -> 전축크로스 후면 --------------------------------
    from ev.subsystems3d import rack_mount_report
    rm = rack_mount_report()
    F_couple = rm["bolt"]                    # 커플 반력 = 볼트 축력(면 법선 X)
    F_dir = rm["F_tie"] / 2.0                # 직접 전단(Y = 슬롯 평행)
    nr = 2
    J.append(dict(
        id="J5", name="조향랙 브래킷 -> 전축크로스 후면 T슬롯",
        note=("타이로드 %.0fN(Y) x 팔 %.0fmm = %.0fNm 커플. 볼트는 후면(법선 X)에 "
              "박히고 %.0fmm 이격이라 커플 반력이 '볼트 축방향' = T너트 인발이다. "
              "직접 전단 %.0fN 은 슬롯축(Y)과 평행 -> 마찰뿐."
              % (rm["F_tie"], rm["arm"], rm["M_Nm"], 50.0, F_dir)),
        demand_txt="볼트 축력 %.0f N + 슬롯평행 전단 %.0f N (%dxM8)" % (
            F_couple, F_dir, nr),
        modes=[
            ("T너트 인발(커플 반력)", F_couple, cap_tnut_pullout(1), "축", "볼트 1개 지배"),
            ("볼트 인장", F_couple, cap_bolt_tension(1), "축", ""),
            ("Y(슬롯 평행) 마찰", F_dir, cap_friction(nr), "평행", "구조적 정지 없음"),
            ("(개선안) 볼트 4개시 마찰", F_dir, cap_friction(4), "평행", ""),
        ]))

    # ---- J6: 배터리 스트랩 -> 척추 측면 --------------------------------------
    # [B7 2026-08-02] PACK_KG 은 72V/3.5kWh 자작팩 시절의 하드코딩 30.0 이었다.
    # R2 확정 COTS 팩(48V 30Ah 8.5kg)으로 바뀌었으므로 단일소스에서 받는다.
    # 발 수도 크래들 설계(팩당 스트랩 2 x 좌우발 2)에서 유도한다.
    from ev.vehicle import COTS_PACK
    from ev.assembly import N_PACKS
    PACK_KG = COTS_PACK["mass_kg"] * N_PACKS
    n_foot = 4 * N_PACKS                     # 팩당 (스트랩 2 x 좌우발 2)
    Fv = PACK_KG * 9.81 * 2.0                # 2g 수직
    Fl = PACK_KG * 9.81 * 1.0                # 1g 횡
    Fr = PACK_KG * 9.81 * 3.0                # 3g 리바운드(인발, pack_cradle 문서 하중)
    J.append(dict(
        id="J6", name="배터리 스트랩 -> 척추 측면 T슬롯 x%d" % n_foot,
        note=("팩 %.0fkg. 수직 2g %.0fN 은 슬롯축(X)과 직교 -> 립 베어링. "
              "횡 1g %.0fN 과 리바운드 3g %.0fN 은 발을 측면에서 떼어낸다 -> T너트 인발."
              % (PACK_KG, Fv, Fl, Fr)),
        demand_txt="수직 %.0f N / 횡 %.0f N / 리바운드 %.0f N (발 %d, 발당 1xM8)" % (
            Fv, Fl, Fr, n_foot),
        modes=[
            ("수직 AL 슬롯 립 베어링", Fv, cap_slot_bearing(n_foot), "직교", ""),
            ("횡 1g T너트 인발", Fl, cap_tnut_pullout(n_foot // 2), "축",
             "편측 2발이 받음", 0.0),
            ("리바운드 3g T너트 인발", Fr, cap_tnut_pullout(n_foot), "축", "", 0.0),
            ("볼트 전단(수직)", Fv, cap_bolt_shear(n_foot), "-", ""),
        ]))
    return J, tr


# ============================ 리포트 =========================================
HANDOFF = {
    # J1/J2 는 본 세션에서 닫았다(suspension3d: U스트랩 + 하면 전단 키 + Y타이 +
    # 척추 하면 슬롯 전단 키). 남은 handoff 는 J5 뿐.
    "J5": ("subsystems3d(rack_mounts): SF 자체는 충분하나 Y(슬롯 평행) 경로가 마찰뿐이다. "
           "조향은 단일 고장점이므로 볼트 2 -> 4개(마찰 2배)로 올리고, 브래킷 웹 하단에 "
           "크로스 하면을 감싸는 짧은 립(면베어링)을 추가해 미끄럼 경로를 없애라. "
           "웹은 이미 56mm 폭이라 상/하 슬롯(z=+-20) 2열 배치가 가능하다."),
}

# 지배모드가 SF>=2 라도 반드시 남겨야 하는 가정/한계(정직한 천장). 통과해도 출력한다.
# 전 PLA 전환으로 숫자가 전부 바뀌었으므로 상수 텍스트가 아니라 '그때그때 계산'한다
# (선언-구현 간극 금지: 캐비어트에 낡은 숫자를 남기지 않는다).
def _modes(j):
    """모드 튜플 -> **이원(과도/지속) 판정** dict.
    튜플 6번째 원소가 있으면 그 모드만의 지속하중비(없으면 조인트 기본 SUS_OF).
    지속 허용은 PLA 부재만 x SUS_RATIO 로 감쇠한다(금속은 상온 크리프 없음)."""
    s_j = SUS_OF.get(j["id"], 0.0)
    for m in j["modes"]:
        name, dem, cap, axis, note = m[:5]
        s = m[5] if len(m) > 5 else s_j
        mat = _mat_of(name)
        cap_s = cap * SUS_RATIO if mat == "PLA" else cap
        dem_s = dem * s
        sf_t = cap / dem if dem > 1e-9 else float("inf")
        sf_s = cap_s / dem_s if dem_s > 1e-9 else float("inf")
        yield dict(name=name, dem=dem, cap=cap, axis=axis, note=note, mat=mat,
                   sus=s, dem_sus=dem_s, cap_sus=cap_s, sf_tr=sf_t, sf_sus=sf_s,
                   sf=min(sf_t, sf_s), gov=("과도" if sf_t <= sf_s else "지속"),
                   ref=(name.startswith("(") or name.startswith("[종전]")
                        or axis == "보조"))


def _sf_of(j, key):
    """모드 이름에 key 가 든 모드의 **지배 케이스 SF**."""
    for m in _modes(j):
        if key in m["name"]:
            return m["sf"]
    return float("nan")


def build_caveats(J):
    sw, yt = FOOT_STRAP, YTIE
    sg = strap_geom()
    j1, j2 = J[0], J[1]
    # 하판(PLA bot_t)의 굽힘강성 / AL 외벽(2mm)의 굽힘강성 비 = (E비)x(두께비^3)
    stiff = (PLA_E / AL_E) * (sw["bot_t"] / WALL_T) ** 3
    sf_udl = _sf_of(j1, "균일압력")
    sf_wall = _sf_of(j1, "AL 측벽")
    sf_key = _sf_of(j1, "PLA 키 뿌리")
    sf_lip = _sf_of(j1, "하면 슬롯 전단 키 립")
    fyA, fyB, fy_net = j2["fyA"], j2["fyB"], j2["Fy_net"]
    # 조립공차로 한쪽 발만 먼저 물면 상쇄가 없다 -> 최악 수요 = |fyA|
    sf_key_worst = cap_pla_bearing(sg["key_len"] * yt["key_d"]) / max(abs(fyA), 1.0)
    sf_ped_worst = (PLA_BEND * (yt["w"] * sg["ped_y"] ** 2 / 6.0) / sg["ped_h"]) \
        / max(abs(fyA), 1.0)
    return (
        ("J1", "수직 인상의 '실제' 지배는 AL 측벽 국부압축(웹 크리플링, SF %.2f)이다. "
               "같은 하중을 '하면 2mm 벽에 균일압력'으로 이상화하면 SF %.2f 로 떨어진다"
               "(위 참고행). 차이는 접촉압 재분배 여부인데, 하판을 강재 8t -> PLA %.0ft "
               "로 바꾼 지금 하판/AL외벽 굽힘강성비는 %.0f배다(강재 8t 때는 195배). "
               "즉 재분배 가정은 여전히 성립하지만 여유는 4배 줄었다 - 하판 두께를 "
               "낮추면 이 가정부터 재검토할 것. 다만 150kg 재산정으로 수요가 2.2배 "
               "내려가 균일압력 이상화로도 SF %.2f 가 나온다(종전엔 0.72 였다). "
               "즉 이 항목은 '가정에 기대지 않고도' 닫혔다."
               % (sf_wall, sf_udl, sw["bot_t"], stiff, sf_udl)),
        ("J1", "X 경로는 이제 PLA 측이 지배한다(키 뿌리 전단 SF %.2f < AL 립 베어링 "
               "SF %.2f) - 그리고 그 지배는 **지속 케이스**다(스프링 정적 프리로드가 "
               "계속 걸린다 -> 허용 전단 %.1f -> %.2f MPa). 즉 이 조인트의 크기를 정한 "
               "것은 범프 충격이 아니라 크리프다. 층간 접착이 약한 방향으로 프린트되면 "
               "실측이 이보다 더 낮으므로, 키는 반드시 전단면이 적층면과 직교하도록 "
               "(즉 발판을 눕혀서) 프린트할 것 - 도면 주기사항이지 해석값이 아니다."
               % (sf_key, sf_lip, PLA_SHEAR, PLA_SHEAR * SUS_RATIO)),
        ("J2", "Y 경로의 최종 반력점은 척추다. 발A/발B 의 Y분력이 %+.0fN / %+.0fN 로 "
               "거의 상쇄돼 측당 순분력은 %.0fN 뿐이다(Y타이가 의도한 결과이고, 좌우 "
               "타워끼리도 미러 대칭이라 척추 안에서 다시 자기평형이다). 다만 이 상쇄는 "
               "'두 발이 같은 강성으로 동시에 물려 있을 때'의 값이다. 조립 공차로 한쪽만 "
               "먼저 물면 척추 키가 최대 %.0fN 을 받는다 - 그 최악에서도 PLA 키 면압 "
               "SF %.1f / 페데스탈 뿌리굽힘 SF %.1f 이므로 안전측이다. 이 '최악 가정'을 "
               "표의 지배모드로 올리지 않은 이유는 수요 출처(tower_report)가 양발 동시 "
               "물림을 전제하기 때문이며, 그 전제를 여기 명시해 둔다."
               % (fyA, fyB, fy_net, abs(fyA), sf_key_worst, sf_ped_worst)),
    )


def report():
    J, tr = build_joints()
    line = "=" * 78
    print(line)
    print("  볼트 조인트 정밀검증 (VDI2230-lite 손계산) - B4 마운트 전 체결부")
    print(line)
    print("  볼트    : M8 8.8  As %.1fmm2  tau_allow %.0fMPa  sig_allow %.0fMPa"
          % (BOLT_AS, TAU_ALLOW, SIG_BOLT_ALLOW))
    print("  프리로드: 강-강 %.0fN(0.6xproof) / T너트 실용상한 %.0fN"
          % (PRELOAD_STEEL, TNUT_PRELOAD))
    print("  마찰    : mu %.2f (AL-강 건조)   T너트 인발허용 %.0fN"
          % (MU, TNUT_PULLOUT))
    print("  AL      : 6063-T5 항복 %.0fMPa  T슬롯 립 %.1fmm  외벽 %.1fmm"
          % (AL_YIELD, SLOT_LIP_T, WALL_T))
    print("  강재    : S275/SS400 항복 %.0fMPa (COTS 볼트/T너트/새들·시트 프레임 부재)"
          % STEEL_YIELD)
    print("  PLA     : 굽힘/인장 %.1f  전단 %.1f  면압 %.1f MPa  E %.0fMPa "
          "(타워 발판·Y타이·키 - 결정 1)" % (PLA_BEND, PLA_SHEAR, PLA_COMP, PLA_E))
    print("  하중기준: 설계질량 %.0fkg. **이원 판정** 과도 %.1fg x PLA %.1fMPa / "
          "지속 %.1fg x PLA %.1fMPa" % (DESIGN_MASS_KG, DYN, PLA_BEND, DYN_SUS,
                                       PLA_SUS_BEND))
    print("            (지속 = 스프링 정적 프리로드/착석/팩 자중처럼 '수 시간 걸리는' "
          "하중. PLA 만 감쇠) 요구 SF >= %.1f" % SF_MIN)
    print("  전부 문헌/벤더 라벨값. 실측 시험치가 나오면 상수만 교체한다.")

    findings, summary = [], []
    for j in J:
        print("")
        print("-" * 78)
        print("  %s  %s" % (j["id"], j["name"]))
        print("      %s" % j["note"])
        print("      수요: %s" % j["demand_txt"])
        s_j = SUS_OF.get(j["id"], 0.0)
        print("      지속 케이스: %s" % (
            "하중비 %.2f (= %.0fg/%.0fg)  PLA 허용 x%.3f -> %.2f MPa"
            % (s_j, DYN_SUS, DYN, SUS_RATIO, PLA_SUS_BEND) if s_j > 0 else
            "없음 (정차 중 이 하중은 0) -> 과도가 항상 지배"))
        print("      %-36s%8s%8s%7s%8s%7s %-5s %s"
              % ("용량경로(모드)", "과도수요", "용량", "과도SF", "지속수요", "지속SF",
                 "슬롯축", "지배"))
        gov, par = None, []
        for m in _modes(j):
            flag = "" if (m["sf"] >= SF_MIN or m["ref"]) else "  [!]"
            print("      %-36s%8.0f%8.0f%7.2f%8.0f%7s %-5s %-4s%s%s"
                  % (m["name"], m["dem"], m["cap"], m["sf_tr"], m["dem_sus"],
                     ("  -  " if m["sf_sus"] == float("inf") else
                      "%5.2f" % m["sf_sus"]),
                     m["axis"], m["gov"], flag,
                     ("  " + m["note"]) if m["note"] else ""))
            if "병렬" in m["name"]:
                par.append(m["sf"])
            elif not m["ref"] and (gov is None or m["sf"] < gov[1]):
                gov = (m["name"], m["sf"], m["axis"], m["gov"])
        # 지배모드 SF. 같은 하중에 병렬 합성 경로가 있으면 그 값을 함께 본다.
        sf_par = max(par) if par else gov[1]
        gov_txt = "%s SF %.2f (%s 케이스)" % (gov[0], gov[1], gov[3])
        if par:
            gov_txt += "  (병렬 합성 경로 SF %.2f)" % sf_par
        ok = max(gov[1], sf_par) >= SF_MIN
        slip = gov[2] == "평행"                  # 마찰 지배 = SF 무관하게 설계품질 결함
        print("      => 지배모드: %s   %s%s"
              % (gov_txt, "OK" if ok else "[!] SF<2",
                 "  [~] 마찰(미끄럼) 지배 - 구조적 정지구조 없음" if slip else ""))
        summary.append((j["id"], j["name"], gov[0], gov[1], sf_par, ok, slip,
                        gov[3], s_j))
        if not ok:
            findings.append((j["id"], gov[0], gov[1], "SF<%.1f" % SF_MIN))
        elif slip:
            findings.append((j["id"], gov[0], gov[1], "마찰 지배"))

    print("")
    print(line)
    print("  요약 - 조인트별 지배모드 / 지배 케이스 / 최소 SF (요구 >= %.1f)" % SF_MIN)
    print(line)
    print("  %-4s%-28s%-24s%6s%7s%7s%7s"
          % ("ID", "조인트", "지배모드", "지배", "SF", "합성", "지속비"))
    for jid, name, gname, sf, sfp, ok, slip, case, s_j in summary:
        print("  %-4s%-28s%-24s%6s%7.2f%7.2f%7.2f%s"
              % (jid, name[:27], gname[:23], case, sf, sfp, s_j,
                 ("  [!]" if not ok else "") + ("  [~]마찰지배" if slip else "")))
    n_sus = sum(1 for r in summary if r[7] == "지속")
    print("  지배 케이스: 지속 %d / 과도 %d 조인트. 지속 판정은 '스프링 정적 프리로드가"
          % (n_sus, len(summary) - n_sus))
    print("  계속 걸린다'는 사실에서 나오고, PLA 허용만 x%.3f 로 감쇠한다(금속 불변)."
          % SUS_RATIO)
    pla_modes = sorted({m["name"] for j in J for m in _modes(j)
                        if m["mat"] == "PLA"})
    print("  PLA(크리프 감쇠 대상)로 분류된 모드 %d개 - 분류 감사용 전량 출력:"
          % len(pla_modes))
    for nm in pla_modes:
        print("    - %s" % nm)
    print(line)
    if findings:
        print("설계 소견(정직):")
        for jid, gname, sf, kind in findings:
            print("  [%s] %s 지배모드 '%s' SF %.2f (%s)"
                  % ("!" if kind.startswith("SF") else "~", jid, gname, sf, kind))
            if jid in HANDOFF:
                print("      handoff: %s" % HANDOFF[jid])
    else:
        print("전 조인트 SF >= %.1f, 마찰 지배 없음" % SF_MIN)
    cav = build_caveats(J)
    if cav:
        print("가정·한계(통과했어도 남긴다 - 정직한 천장):")
        for jid, txt in cav:
            print("  [~] %s %s" % (jid, txt))
    print(line)
    j1, j2, j3 = summary[0][3], summary[1][3], summary[2][3]
    print("  구조적 결론: T슬롯 프레임에서 '슬롯 평행' 하중은 마찰뿐이므로 1차 하중경로로")
    print("  쓸 수 없다(SF 숫자가 커도 미끄럼 = 위치 상실). 처방은 하나로 통일됐다 -")
    print("  '하중과 직교하는 슬롯의 전단 키 + 면베어링'. 새들 J3 %.2f, 타워 발 J1 %.2f"
          % (j3, j1))
    print("  (U스트랩 하면 면베어링 + 하면슬롯 키), 발A/Y J2 %.2f (Y타이 + 척추 하면슬롯"
          % j2)
    print("  키, 좌우 자기평형). 남은 handoff 는 J5(조향랙) 하나 - 마찰 지배는 SF 가")
    print("  커도 위치 상실이므로 볼트 증설 + 하면 립을 권고한다.")
    print(line)
    return findings


if __name__ == "__main__":
    f = report()
    sys.exit(0)
