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
# J1/J2 신설 U스트랩/Y타이의 '치수'는 형상을 만드는 쪽이 유일 선언이다(E 지침).
from ev.suspension3d import (strap_geom, FOOT_STRAP, YTIE, CROSS_SEC, SLOT_W,
                             FILLET_R, SPINE_SLOT_CY, STEEL_E)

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
    """강판 볼트공 베어링 [N]."""
    return n * yld * BOLT_D * t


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


def cap_plate_bend_udl(width, t, span, yld=STEEL_YIELD):
    """등분포 단순지지 판(폭 width, 두께 t, 스팬 span) 굽힘 한계 총하중 [N].
    M=wL^2/8, Z=width t^2/6 -> F = 8 Z yld / span."""
    return 8.0 * (width * t ** 2 / 6.0) * yld / span


def cap_tab_bend(L_key, t_key, arm, yld=STEEL_YIELD):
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
    out = []
    for i in (0, 1, 2):
        e = (n["feet"][i] - n["p0"])
        e = e / np.linalg.norm(e)
        F = -tr["legs"][i]["N"] * e          # 부재가 '발'에 가하는 힘
        out.append((float(F[0]), float(F[1]), float(F[2]), tr["legs"][i]["N"]))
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
    tab_arm = (sg["z_key_top"] - sg["z_bot"]) - yt["key_d"] / 2.0   # 키 탭 굽힘 팔
    y_feet = [float(f[1]) for f in tr["nodes"]["feet"]]             # 발 Y (실측 절점)
    span_ab = abs(y_feet[0] - y_feet[1])                            # 발A~발B Y타이 스팬
    I_tie = yt["w"] * yt["t"] ** 3 / 12.0                           # 타이 약축 관성

    # ---- J1: 쇼크타워 발B -> 전축크로스 U스트랩 (다리B 인장 = 최대 수요) ------
    FB = math.sqrt(fxB ** 2 + fyB ** 2 + fzB ** 2)
    FB_perp = math.hypot(fxB, fzB)            # 슬롯축(Y)에 직교하는 성분
    nb = 4                                    # 전/후면 웹의 T슬롯 볼트 4xM8(클램프)
    J.append(dict(
        id="J1", name="쇼크타워 발B -> 전축크로스 U스트랩",
        note=("다리B 축력 %+.0fN(인장) -> 발 반력 (%.0f, %.0f, %.0f)N. 종전 C클램프는 "
              "수직 인상 %.0fN 을 '전/후면 T슬롯 볼트 전단 = 립 베어링'으로 받아 SF 0.69 "
              "였다. 신설 U스트랩은 상면 발판 -> 전/후면 웹 -> 크로스 '하면' 스트랩판"
              "(%.0ft)으로 감싸 인상을 하면 면베어링으로 받고, 하판 상면의 전단 키가 "
              "하면 슬롯(축 Y)에 물려 X분력 %.0fN 을 형상으로 정지시킨다. 볼트는 "
              "클램프(위치유지)로 격하 -> 1차 하중경로에서 마찰/립 전단이 사라졌다."
              % (NB, fxB, fyB, fzB, abs(fzB), sw["bot_t"], abs(fxB))),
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
            ("Z 인상 -> 스트랩 하판 굽힘(%.0ft)" % sw["bot_t"], abs(fzB),
             cap_plate_bend_udl(sg["strap_w"], sw["bot_t"], cw), "-",
             "스팬 %.0f 등분포" % cw),
            ("Z 인상 -> 스트랩 웹 2장 인장(%.0ft)" % sw["fl_t"], abs(fzB),
             2 * sw["fl_t"] * sg["strap_w"] * STEEL_YIELD, "-", ""),
            ("X -> 하면 슬롯 전단 키 립베어링", abs(fxB),
             cap_key_bearing(sg["strap_w"]), "직교",
             "L%.0f x 립%.1f" % (sg["strap_w"], SLOT_LIP_T)),
            ("X -> 웹 면베어링 -> 상하벽 압축", abs(fxB),
             cap_wall_comp(n_wall, sg["strap_w"]), "직교",
             "면압 %.1fMPa (%.0fx%.0f)" % (abs(fxB) / A_face, sg["face_h"],
                                          sg["strap_w"])),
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
              "문제였던 Y분력 %+.0fN 은 크로스 T슬롯(축 Y)과 평행이라 마찰뿐이었다"
              "(SF 0.78). 신설 Y타이가 같은 측 발A(%+.0fN)/발B(%+.0fN)를 묶어 순분력 "
              "%.0fN 만 남기고, 그것을 '척추 하면 T슬롯(축 X = Y하중과 직교)'의 전단 "
              "키로 넘긴다. 좌우 타워의 Y는 미러 대칭이므로 척추 안에서 자기평형"
              "(좌우 키가 y=+-%.0f 홈의 반대쪽 벽을 민다). 새들 타이(J3)와 동일 처방."
              % (NA, fyA, fyA, fyB, Fy_net, SPINE_SLOT_CY)),
        demand_txt="Fz %+.0f / Fy %+.0f / Fx %+.0f N -> Y타이 순분력 %.0f N" % (
            fzA, fyA, fxA, Fy_net),
        modes=[
            ("수직압축 -> 상면 순접촉 면베어링", abs(fzA), cap_face_bearing(A_brg),
             "직교", "%.0fx%.0f AL 상면" % (sg["brg_w"], sg["strap_w"])),
            ("수직압축 -> AL 측벽 %d장 국부압축" % n_wall, abs(fzA),
             cap_wall_comp(n_wall, sg["strap_w"]), "직교", ""),
            ("Y -> Y타이 바 인장(%.0fx%.0f)" % (yt["w"], yt["t"]), abs(fyA),
             yt["w"] * yt["t"] * STEEL_YIELD, "-", "강재"),
            ("Y -> 타이-발판 랩 볼트 %dxM8 전단" % yt["n_bolt_foot"], abs(fyA),
             cap_bolt_shear(yt["n_bolt_foot"]), "-", "강-강"),
            ("Y 역방향 압축시 타이 좌굴", abs(fyA),
             math.pi ** 2 * STEEL_E * I_tie / span_ab ** 2, "-",
             "오일러 양단핀, 스팬 %.0f(발A~발B)" % span_ab),
            ("Y순 -> 척추 하면 슬롯 전단 키 립베어링", Fy_net,
             cap_key_bearing(sg["key_len"]), "직교",
             "L%.0f x 립%.1f (홈 축 X)" % (sg["key_len"], SLOT_LIP_T)),
            ("Y순 -> 키 탭 뿌리 굽힘(강재)", Fy_net,
             cap_tab_bend(sg["key_len"], yt["key_w"], tab_arm), "-",
             "탭 팔 %.1fmm" % tab_arm),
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

    # ---- J3: 새들 X 정지구조 (frame3d.saddle_tie - 본 세션 신설) -------------
    st = saddle_stop_report()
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
    PACK_KG = 30.0
    n_foot = 4                               # 스트랩 2 x 좌우발 2
    Fv = PACK_KG * 9.81 * 2.0                # 2g 수직
    Fl = PACK_KG * 9.81 * 1.0                # 1g 횡
    Fr = PACK_KG * 9.81 * 3.0                # 3g 리바운드(인발, pack_cradle 문서 하중)
    J.append(dict(
        id="J6", name="배터리 스트랩 -> 척추 측면 T슬롯 x4",
        note=("팩 %.0fkg. 수직 2g %.0fN 은 슬롯축(X)과 직교 -> 립 베어링. "
              "횡 1g %.0fN 과 리바운드 3g %.0fN 은 발을 측면에서 떼어낸다 -> T너트 인발."
              % (PACK_KG, Fv, Fl, Fr)),
        demand_txt="수직 %.0f N / 횡 %.0f N / 리바운드 %.0f N (발 %d, 발당 1xM8)" % (
            Fv, Fl, Fr, n_foot),
        modes=[
            ("수직 AL 슬롯 립 베어링", Fv, cap_slot_bearing(n_foot), "직교", ""),
            ("횡 1g T너트 인발", Fl, cap_tnut_pullout(n_foot // 2), "축",
             "편측 2발이 받음"),
            ("리바운드 3g T너트 인발", Fr, cap_tnut_pullout(n_foot), "축", ""),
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
CAVEATS = (
    ("J1", "수직 인상의 '실제' 지배는 AL 측벽 국부압축(웹 크리플링)이다. 같은 하중을 "
           "'하면 2mm 벽에 균일압력'으로 이상화하면 SF 0.72 로 떨어진다(위 참고행). "
           "차이는 접촉압 재분배 여부다: 하판 8t 강판의 굽힘강성은 AL 2mm 벽의 "
           "~195배(E비 3.0 x 두께비^3 64)라 압력이 코너/슬롯벽 지지선으로 몰린다 "
           "-> 벽 압축이 1차 경로. 따라서 (a) 하판 8t 는 이 가정의 전제조건이다"
           "(6t 로 낮추면 재검토), (b) 이 한 항목만은 FEA 또는 벤더 립/면압 시험치로 "
           "확정할 것을 권고한다. 균일압력 이상화로도 SF2 를 만들려면 스트랩 폭이 "
           "292mm 필요한데 하암 부싱(y 105~135)이 막는다 = 기하가 닫아준 문제 아님."),
    ("J1", "X 지배모드(하면 슬롯 전단 키 립베어링 SF 2.86)는 립 두께 2.0mm 보수값에 "
           "정비례한다. 벤더 단면도 실측 립이 2.5mm 면 SF 3.6 -> 상수만 교체하면 된다."),
    ("J2", "Y 경로의 최종 반력점은 척추다. 좌우 동상 하중이면 좌우 키가 서로 상쇄해 "
           "척추 순하중 0 이지만, 편측 범프(한쪽 타워만 가력)에서는 척추가 1088N 을 "
           "횡으로 받는다. 가력점이 전축 크로스 접합부에서 40mm 뒤라 팔이 짧아 "
           "국부적으로 무해(M~0.05kNm)하나, frame3d.strength_report 에 이 횡하중 "
           "항목은 아직 없다(추가 권고)."),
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
    print("  강재    : S275/SS400 항복 %.0fMPa      요구 SF >= %.1f"
          % (STEEL_YIELD, SF_MIN))
    print("  전부 문헌/벤더 라벨값. 실측 시험치가 나오면 상수만 교체한다.")

    findings, summary = [], []
    for j in J:
        print("")
        print("-" * 78)
        print("  %s  %s" % (j["id"], j["name"]))
        print("      %s" % j["note"])
        print("      수요: %s" % j["demand_txt"])
        print("      %-38s%9s%9s%7s %s"
              % ("용량경로(모드)", "수요[N]", "용량[N]", "SF", "슬롯축"))
        gov, par = None, []
        for name, dem, cap, axis, note in j["modes"]:
            sf = cap / dem if dem > 0 else float("inf")
            # ref = 참고행(대안/종전 상정). 보조 = 병렬 여유분이라 지배모드에서 제외.
            ref = name.startswith("(") or name.startswith("[종전]") or axis == "보조"
            flag = "" if (sf >= SF_MIN or ref) else "  [!]"
            print("      %-38s%9.0f%9.0f%7.2f %-5s%s%s"
                  % (name, dem, cap, sf, axis, flag,
                     ("  " + note) if note else ""))
            if "병렬" in name:
                par.append(sf)
            elif not ref and (gov is None or sf < gov[1]):
                gov = (name, sf, axis)
        # 지배모드 SF. 같은 하중에 병렬 합성 경로가 있으면 그 값을 함께 본다.
        sf_par = max(par) if par else gov[1]
        gov_txt = "%s SF %.2f" % (gov[0], gov[1])
        if par:
            gov_txt += "  (병렬 합성 경로 SF %.2f)" % sf_par
        ok = max(gov[1], sf_par) >= SF_MIN
        slip = gov[2] == "평행"                  # 마찰 지배 = SF 무관하게 설계품질 결함
        print("      => 지배모드: %s   %s%s"
              % (gov_txt, "OK" if ok else "[!] SF<2",
                 "  [~] 마찰(미끄럼) 지배 - 구조적 정지구조 없음" if slip else ""))
        summary.append((j["id"], j["name"], gov[0], gov[1], sf_par, ok, slip))
        if not ok:
            findings.append((j["id"], gov[0], gov[1], "SF<%.1f" % SF_MIN))
        elif slip:
            findings.append((j["id"], gov[0], gov[1], "마찰 지배"))

    print("")
    print(line)
    print("  요약 - 조인트별 지배모드 / 최소 SF")
    print(line)
    print("  %-4s%-32s%-26s%7s%7s" % ("ID", "조인트", "지배모드", "SF", "합성"))
    for jid, name, gname, sf, sfp, ok, slip in summary:
        print("  %-4s%-32s%-26s%7.2f%7.2f%s"
              % (jid, name[:31], gname[:25], sf, sfp,
                 ("  [!]" if not ok else "") + ("  [~]마찰지배" if slip else "")))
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
    if CAVEATS:
        print("가정·한계(통과했어도 남긴다 - 정직한 천장):")
        for jid, txt in CAVEATS:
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
