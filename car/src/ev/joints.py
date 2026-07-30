# -*- coding: utf-8 -*-
"""볼트 조인트 정밀검증 (VDI2230-lite 손계산) — B4 마운트가 만든 모든 체결부.

목적(OPUS_GUIDELINES D-6, 사용자 승인): 하중경로 마운트 4종이 생긴 뒤 '실제로
해석할 조인트'가 존재하게 되었다. 각 조인트의 수요하중을 부재 리포트에서 그대로
받아, 용량경로(볼트 전단 / 판 베어링 / T슬롯 벽 베어링 / T너트 인발 / 프리로드
마찰)를 각각 손계산하고 지배모드와 SF를 낸다. FEA 없이 닫히는 부분을 먼저 닫고,
닫히지 않는 것만 [!] 로 남긴다.

수요하중 출처(재계산 금지 — 부재 리포트가 단일 진실원천):
  suspension3d.tower_report   : 쇼크타워 3다리 축력 -> 발 A/B 반력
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
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from ev.frame3d import (AL_YIELD, STEEL_YIELD, SLOT_LIP_T, SADDLE_TIE,
                        saddle_stop_report, seat_mount_report)

# ============================ LITERATURE 상수 ================================
# 전부 문헌/벤더 라벨값. 실측·시험 데이터가 나오면 여기만 교체한다.
BOLT_D = 8.0            # M8 공칭경 [mm]
BOLT_AS = 36.6          # M8 응력단면적 [mm^2] (ISO 898-1 표값)
F_YB = 640.0            # 8.8급 항복(f_yb) [MPa]
F_UB = 800.0            # 8.8급 인장강도(f_ub) [MPa]
TAU_ALLOW = 240.0       # 볼트 전단허용 [MPa] — 간이 손계산 관용값(= 0.6*f_yb/1.6).
                        #   참고: EN1993-1-8 은 0.6*f_ub/1.25 = 384MPa -> 본 값은 보수측.
SIG_BOLT_ALLOW = 400.0  # 볼트 인장허용 [MPa] (= f_yb/1.6)
PRELOAD_STEEL = 0.60 * F_YB * BOLT_AS      # 강-강 체결 프리로드 [N] (0.6 x proof)
MU = 0.20               # 건조 알루미늄-강 마찰계수 (문헌 0.15~0.30 중앙값)
TNUT_PRELOAD = 3000.0   # M8 T너트 실용 프리로드 상한 [N] — 슬롯 립이 항복하기 전.
                        #   (강-강 14kN 를 T슬롯에 그대로 걸 수 없다. 이게 마찰 용량의 천장.)
TNUT_PULLOUT = 3000.0   # M8 T너트 슬롯 인발 허용 [N] (40계열, 벤더 2.5~5kN 중 하한측)
WALL_T = 2.0            # 압출재 외벽 두께 [mm] (관통 드릴 볼트 베어링용, 벤더 전형값)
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


def cap_through_bearing(n, walls=2):
    """관통 드릴 볼트가 압출 외벽 walls장에 베어링 [N] (T슬롯 대안)."""
    return n * AL_YIELD * BOLT_D * WALL_T * walls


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


# ============================ 조인트 정의 ====================================
def _tower_feet():
    """쇼크타워 발 A/B 반력벡터 [N] (suspension3d 실측 — 재계산 금지)."""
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
    import math
    feet, tr = _tower_feet()
    (fxA, fyA, fzA, NA), (fxB, fyB, fzB, NB), (fxC, fyC, fzC, NC) = feet
    J = []

    # ---- J1: 쇼크타워 발B -> 전축크로스 C클램프 (다리B 인장 = 최대 수요) ------
    FB = math.sqrt(fxB ** 2 + fyB ** 2 + fzB ** 2)
    FB_perp = math.hypot(fxB, fzB)            # 슬롯축(Y)에 직교하는 성분 -> 베어링
    FB_par = abs(fyB)                         # 슬롯축 평행 성분 -> 마찰뿐
    nb = 4                                    # C클램프 전단볼트 4xM8 (기설계)
    J.append(dict(
        id="J1", name="쇼크타워 발B -> 전축크로스 C클램프",
        note=("다리B 축력 %+.0fN(인장) -> 발 반력 (%.0f, %.0f, %.0f)N. C클램프는 "
              "프로파일 전/후면(법선 X)을 감싸고 볼트는 그 면의 T슬롯(축 Y)에 들어간다. "
              "-> X,Z 성분 %.0fN 은 슬롯 직교(베어링 가능), Y 성분 %.0fN 은 평행(마찰뿐)."
              % (NB, fxB, fyB, fzB, FB_perp, FB_par)),
        demand_txt="합력 %.0f N (직교 %.0f / 평행 %.0f) / %dxM8 = %.0f N/볼트" % (
            FB, FB_perp, FB_par, nb, FB / nb),
        modes=[
            ("볼트 전단 %dxM8" % nb, FB, cap_bolt_shear(nb), "-", "8.8 tau 240MPa"),
            ("C클램프 강판 베어링(6t)", FB, cap_plate_bearing(nb, 6.0), "-", ""),
            ("AL T슬롯 립 베어링(직교분력)", FB_perp, cap_slot_bearing(nb), "직교",
             "립 %.1fmm 보수" % SLOT_LIP_T),
            ("Y(슬롯 평행) 마찰", FB_par, cap_friction(nb), "평행", "mu %.2f" % MU),
            ("(참고) 프리로드 마찰만", FB, cap_friction(nb), "보조", "종전 상정"),
            ("직교 베어링 + 마찰 병렬", FB_perp,
             cap_friction(nb) + cap_slot_bearing(nb), "직교", "실제 합성 경로"),
            ("(대안) 관통드릴 볼트 2벽 베어링", FB_perp, cap_through_bearing(nb),
             "직교", "T슬롯 대신 드릴"),
        ]))

    # ---- J2: 쇼크타워 발A -> 전축크로스 C클램프 (압축 + 횡) -------------------
    na = 4
    A_pad = 40.0 * 70.0                       # 발판 Box(cross_w=40, 70, pad_t)
    J.append(dict(
        id="J2", name="쇼크타워 발A -> 전축크로스 C클램프",
        note=("다리A %+.0fN(압축). 수직분력은 발판이 크로스 상면을 직접 누른다(무해). "
              "문제는 Y분력 %+.0fN: C클램프가 물린 면의 슬롯축이 Y라서 '슬롯 평행' "
              "= 걸릴 벽이 없다 -> 마찰 지배." % (NA, fyA)),
        demand_txt="Fz %+.0f / Fy %+.0f / Fx %+.0f N" % (fzA, fyA, fxA),
        modes=[
            ("수직압축 발판 면베어링", abs(fzA), cap_face_bearing(A_pad), "-",
             "40x70 AL 상면"),
            ("Y(슬롯 평행) 프리로드 마찰", abs(fyA), cap_friction(na), "평행",
             "구조적 정지 없음"),
            ("X(슬롯 직교) 립 베어링", abs(fxA), cap_slot_bearing(na), "직교", ""),
            ("볼트 전단(Y,X 합력)", math.hypot(fyA, fxA), cap_bolt_shear(na), "-", ""),
        ]))

    # ---- J3: 새들 X 정지구조 (frame3d.saddle_tie — 본 세션 신설) -------------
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
    "J1": ("suspension3d(shock_tower): C클램프를 크로스 '하면'까지 감싸는 U스트랩으로 "
           "바꿔 수직 인장을 하면 면베어링(40x70=2800mm2 -> 3.7MPa, SF 30)으로 받게 하라. "
           "T슬롯 볼트 4개로 10kN 수직은 어떤 조합으로도 SF2 를 못 넘는다."),
    "J2": ("suspension3d(shock_tower): 발A 의 Y분력 3.1kN 은 슬롯 평행이라 마찰뿐이다. "
           "발판 사이에 크로스 상면 슬롯(축 Y)이 아니라 '상면 위 도웰/키' 또는 좌우 발을 "
           "잇는 스트럿(Y 자기평형)을 넣어라 — 새들 타이(J3)와 같은 처방."),
    "J5": ("subsystems3d(rack_mounts): SF 자체는 충분하나 Y(슬롯 평행) 경로가 마찰뿐이다. "
           "조향은 단일 고장점이므로 볼트 2 -> 4개(마찰 2배)로 올리고, 브래킷 웹 하단에 "
           "크로스 하면을 감싸는 짧은 립(면베어링)을 추가해 미끄럼 경로를 없애라. "
           "웹은 이미 56mm 폭이라 상/하 슬롯(z=+-20) 2열 배치가 가능하다."),
}


def report():
    J, tr = build_joints()
    line = "=" * 78
    print(line)
    print("  볼트 조인트 정밀검증 (VDI2230-lite 손계산) — B4 마운트 전 체결부")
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
    print("  요약 — 조인트별 지배모드 / 최소 SF")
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
    print(line)
    print("  구조적 결론: T슬롯 프레임에서 '슬롯 평행' 하중은 마찰뿐이므로 1차 하중경로로")
    print("  쓸 수 없다(SF 숫자가 커도 미끄럼 = 위치 상실). 새들(J3)은 전단 키로 슬롯")
    print("  직교 경로를 만들어 닫혔다(SF %.2f). 남은 J1/J2/J5 는 같은 처방(면베어링/"
          % summary[2][3])
    print("  도웰·키/볼트 증설)이 필요한 handoff 다.")
    print(line)
    return findings


if __name__ == "__main__":
    f = report()
    sys.exit(0)
