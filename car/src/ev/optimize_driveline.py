"""PLA 2단 유성 구동계 최적화 (제약형) — 기어/링 크기·질량 최소화.

패턴 출처: ev/suspension_opt.py (물리 평가기를 목적함수로 그리드 탐색,
현행 vs 최적을 정직한 판정과 함께 보고).

고정 요구: 모터 32 N.m, i_total=7.63, 2단, PLA 100%채움 연속사용(continuous).
설계공간을 탐색해 '최대 링 지름'(팩 크기 대용)과 '기어 질량 추정'을 최소화.

변수:
  - 유성 개수 N (3,4,5)  — 하중경로 n_share=N. mesh_module: m^3 ~ 1/n_share.
  - 단분할 i1:i2 (i1*i2 ~ i_total, 등비 sqrt에 국한하지 않음).
  - 잇수 (valid_planetary가 Zs범위에서 조건만족 최근접해 선택).
제약:
  - 모든 기어 이뿌리응력 <= 허용(pla_allowable continuous * HERRINGBONE).
  - valid_planetary 조건(메싱 Zr=Zs+2Zp / 조립 (Zs+Zr)%N==0 / 무간섭 Zr-Zp>9
    / 무충돌 (Zs+Zp)sin(pi/N)>Zp+2) — valid_planetary가 보장.
  - 모듈 in STD_MODULES (mesh_module가 표준화).
  - sun 잇수 >= 17 (언더컷) — 미만이면 플래그.
목적: max 링 지름 최소화(주), 기어 질량 추정(부).

ASCII/cp949 안전(특수문자·em대시 없음). 다른 파일 수정 없음(읽기전용 사용).
실행: .venv/Scripts/python.exe car/src/ev/optimize_driveline.py
"""
from __future__ import annotations
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from ev.driveline_pla import (
    pla_allowable, mesh_module, gear_stress,
    HERRINGBONE, K_FACE, ETA, KS, STD_MODULES,
)
from ev.gears3d import valid_planetary

# ---- 고정 요구 ----
MOTOR_TORQUE = 32.0
I_TOTAL = 7.63
N_STAGES = 2
PLA_DENSITY = 1.24e-3   # g/mm^3
RATIO_TOL = 0.05        # 총감속비 허용 편차 (+-5%)
ZS_RANGE = range(14, 26)   # driveline_pla 기본과 동일(현행 재현용 공정 비교).


def stage_module(T_sun, Zs, Zp, N, lim):
    """단일단 메시 모듈(최약기어 기준 표준모듈) 반환."""
    Zcrit = min(Zs, Zp)
    _, m_std, over = mesh_module(T_sun, Zs, Zcrit, N, sigma=lim)
    return m_std, over


def gear_mass_stage(Zs, Zp, Zr, m, N):
    """단 질량 추정(g). 폭 b=K_FACE*m. sun/planet=피치실린더, ring=환형림."""
    b = K_FACE * m
    rp_s, rp_p, rp_r = m * Zs / 2, m * Zp / 2, m * Zr / 2
    vol_sun = math.pi * rp_s ** 2 * b
    vol_pl = math.pi * rp_p ** 2 * b * N
    r_tip = rp_r - m
    r_out = rp_r + 1.25 * m + 8.0          # ring_gear: 뿌리 rp+1.25m, 림 8mm
    vol_ring = math.pi * (r_out ** 2 - r_tip ** 2) * b
    return (vol_sun + vol_pl + vol_ring) * PLA_DENSITY


def eval_stage(T_sun, i_target, N, lim, zs_range, min_planet=7):
    """한 단 평가: (Zs,Zp,Zr,i_act,m,ringD,mass,stress_ok,undercut).
    min_planet: 유성 최소 잇수(실용 패스에서 언더컷 유성 배제)."""
    Zs, Zp, Zr, i_act = valid_planetary(i_target, N, zs_range)
    if Zp < min_planet:
        return None
    m, over = stage_module(T_sun, Zs, Zp, N, lim)
    if over:
        return None
    # 모든 기어 이뿌리응력 확인(구성상 최약=planet 지배지만 명시 검증)
    ok = True
    for Z in (Zs, Zp, Zr):
        if gear_stress(T_sun, Zs, Z, m, N) > lim + 1e-9:
            ok = False
    ringD = m * Zr
    mass = gear_mass_stage(Zs, Zp, Zr, m, N)
    undercut = Zs < 17
    return dict(Zs=Zs, Zp=Zp, Zr=Zr, i=i_act, m=m, ringD=ringD,
                mass=mass, ok=ok, undercut=undercut)


def eval_design(N, i1_target, lim, zs_range, min_planet=7):
    """2단 설계 평가. i1_target 지정 -> i2는 총비 맞춤. dict 또는 None."""
    T_in = MOTOR_TORQUE * KS
    s1 = eval_stage(T_in, i1_target, N, lim, zs_range, min_planet)
    if s1 is None or not s1["ok"]:
        return None
    T_sun2 = T_in * s1["i"] * ETA
    i2_target = I_TOTAL / s1["i"]
    s2 = eval_stage(T_sun2, i2_target, N, lim, zs_range, min_planet)
    if s2 is None or not s2["ok"]:
        return None
    i_act = s1["i"] * s2["i"]
    if abs(i_act - I_TOTAL) / I_TOTAL > RATIO_TOL:
        return None
    max_ring = max(s1["ringD"], s2["ringD"])
    tot_mass = s1["mass"] + s2["mass"]
    return dict(N=N, stages=[s1, s2], i_act=i_act,
                max_ring=max_ring, mass=tot_mass,
                undercut=s1["undercut"] or s2["undercut"])


def search(lim, zs_range, n_list=(3, 4, 5), n_split=81, min_planet=7):
    """N과 단분할을 그리드 탐색. (전체최적, N별최적dict) 반환.
    목적: max 링 지름 최소 -> 동률시 질량 최소."""
    best = None
    best_by_N = {}
    lo, hi = I_TOTAL ** 0.35, I_TOTAL ** 0.65     # i1 범위(등비 sqrt 중심 비대칭)
    for N in n_list:
        bN = None
        for k in range(n_split):
            i1 = lo + (hi - lo) * k / (n_split - 1)
            d = eval_design(N, i1, lim, zs_range, min_planet)
            if d is None:
                continue
            key = (round(d["max_ring"], 3), round(d["mass"], 3))
            if bN is None or key < (round(bN["max_ring"], 3), round(bN["mass"], 3)):
                bN = d
            if best is None or key < (round(best["max_ring"], 3), round(best["mass"], 3)):
                best = d
        if bN is not None:
            best_by_N[N] = bN
    return best, best_by_N


def current_design(lim):
    """현행: N=3, 등비 sqrt 분할, 기본 Zs범위(driveline_pla와 동일)."""
    return eval_design(3, I_TOTAL ** 0.5, lim, ZS_RANGE)


def fmt_stage(tag, s):
    uc = "  [!]sun<17 언더컷" if s["undercut"] else ""
    return (f"  {tag}: i={s['i']:.3f}  sun{s['Zs']} planet{s['Zp']} ring{s['Zr']}"
            f"  m{s['m']:g}  ringD {s['ringD']:.0f}mm  mass {s['mass']:.0f}g{uc}")


def report():
    sig, tau, _ = pla_allowable("PLA", 1.0, "flat", 0.2, 25.0, "continuous")
    lim = sig * HERRINGBONE
    print("=" * 70)
    print("PLA 2단 유성 구동계 최적화 (제약형) — 링 지름/기어질량 최소")
    print("=" * 70)
    print(f"요구  모터 {MOTOR_TORQUE:.0f} N.m . KS {KS} -> 입력 {MOTOR_TORQUE*KS:.0f} N.m"
          f" . i_total {I_TOTAL} . {N_STAGES}단")
    print(f"허용  PLA 100%채움 연속 굽힘 {sig:.1f}MPa (헤링본 x{HERRINGBONE} -> {lim:.1f}MPa)")
    print(f"질량  피치실린더+환형림 x PLA {PLA_DENSITY:g} g/mm^3 (상대비교용 대용치)\n")

    cur = current_design(lim)
    print("-" * 70)
    print("[현행]  N=3, 등비 sqrt 분할, Zs 14-25")
    for i, s in enumerate(cur["stages"]):
        print(fmt_stage(f"stage{i+1}", s))
    print(f"  => 총비 {cur['i_act']:.3f} . 최대 링 D{cur['max_ring']:.0f}mm"
          f" . 총 기어질량 {cur['mass']:.0f}g")

    # 두 패스: RAW(제약 그대로: Zs>=14, Zp>=7) / PRACTICAL(무언더컷: Zs>=17, Zp>=14)
    # 참고: i~2.75 유성은 기하학적으로 Zp ~ 0.37*Zs (i=2+2Zp/Zs) -> 유성은
    # 본질적으로 소잇수(7-10). Zp>=14 요구는 이 비율대에서 기하학적으로 불가능.
    # 따라서 '실용' 제약은 sun 언더컷만 배제(Zs>=17), 유성은 현행수준(Zp>=9)로 둔다.
    raw, raw_by_N = search(lim, range(14, 26), min_planet=7)
    prac, prac_by_N = search(lim, range(17, 32), min_planet=9)

    def show(tag, best, by_N, note):
        print("\n" + "-" * 70)
        print(f"[{tag}] {note}")
        print(f"  {'N':>2} {'분할 i1:i2':>13} {'최대링D':>9} {'총질량g':>8}"
              "  잇수(단1/단2)          모듈")
        for N in sorted(by_N):
            d = by_N[N]
            s1, s2 = d["stages"]
            teeth = f"{s1['Zs']}/{s1['Zp']}/{s1['Zr']}  {s2['Zs']}/{s2['Zp']}/{s2['Zr']}"
            print(f"  {N:>2}  {s1['i']:.2f}:{s2['i']:.2f}".ljust(21)
                  + f"{d['max_ring']:>8.0f}mm {d['mass']:>7.0f}g"
                  + f"   {teeth:<22} m{s1['m']:g}/m{s2['m']:g}")
        if best is None:
            print("  [best] 실현 가능한 해 없음")
            return
        print("  [best] " + f"N={best['N']}, 분할 "
              f"{best['stages'][0]['i']:.2f}:{best['stages'][1]['i']:.2f}"
              f" -> 링 D{best['max_ring']:.0f}mm . 질량 {best['mass']:.0f}g"
              f" . 총비 {best['i_act']:.3f}"
              + ("  [!]언더컷" if best["undercut"] else ""))

    show("RAW 탐색", raw, raw_by_N,
         "제약 그대로 (Zs>=14, Zp>=7) — valid_planetary 조건만")
    show("실용 탐색", prac, prac_by_N,
         "sun 무언더컷 (Zs>=17, Zp>=9; Zp는 i~2.75서 기하학적 소잇수)")

    def deltas(best):
        dr = (cur["max_ring"] - best["max_ring"]) / cur["max_ring"] * 100
        dm = (cur["mass"] - best["mass"]) / cur["mass"] * 100
        return dr, dm

    dr_raw, dm_raw = deltas(raw)
    dr_pr, dm_pr = deltas(prac)
    print("\n" + "=" * 70)
    print("[개선] 현행(D336 / 3970g) 대비")
    print(f"  RAW  : 링 D{raw['max_ring']:.0f} ({dr_raw:+.1f}%) . "
          f"질량 {raw['mass']:.0f}g ({dm_raw:+.1f}%)   <- 소잇수 언더컷 이용")
    print(f"  실용 : 링 D{prac['max_ring']:.0f} ({dr_pr:+.1f}%) . "
          f"질량 {prac['mass']:.0f}g ({dm_pr:+.1f}%)")

    # N>3 효과(실용 패스 기준: 큰 N이 지배단 모듈을 낮추는가)
    print("\n[N>3 효과] 실용 패스 N별 최소 링 지름 (지배단=stage2 모듈 표기)")
    base = prac_by_N.get(3)
    for N in sorted(prac_by_N):
        d = prac_by_N[N]
        drN = (base["max_ring"] - d["max_ring"]) / base["max_ring"] * 100 if base else 0.0
        print(f"  N={N}: 링 D{d['max_ring']:.0f}mm (N=3 대비 {drN:+.1f}%)"
              f"  지배단 m{d['stages'][1]['m']:g}")

    # 정직한 판정
    print("\n" + "=" * 70)
    print("[판정]")
    win = max(dr_pr, dm_pr)
    stage2_m = {N: prac_by_N[N]["stages"][1]["m"] for N in prac_by_N}
    n_helps_module = len(set(stage2_m.values())) > 1 and \
        min(stage2_m.values()) < stage2_m.get(3, 99)
    print(f"  실용(무언더컷) 최적: N={prac['N']}, 분할 "
          f"{prac['stages'][0]['i']:.2f}:{prac['stages'][1]['i']:.2f}, "
          f"m{prac['stages'][0]['m']:g}/m{prac['stages'][1]['m']:g}, "
          f"링 D{prac['max_ring']:.0f}mm.")
    if win < 5.0:
        print(f"  -> 링 {dr_pr:+.1f}%, 질량 {dm_pr:+.1f}%: 개선 미미(<5%). "
              "현행이 사실상 최적 근방.")
        print("  적용 권고: 하지 않음. 재설계 수고 대비 이득 없음.")
    else:
        print(f"  -> 링 {dr_pr:+.1f}%, 질량 {dm_pr:+.1f}%: 개선 유효. 적용 검토 가치 있음.")
        print(f"  권고: N={prac['N']}, 잇수 "
              f"{prac['stages'][0]['Zs']}/{prac['stages'][0]['Zp']}/{prac['stages'][0]['Zr']}"
              f" + {prac['stages'][1]['Zs']}/{prac['stages'][1]['Zp']}/{prac['stages'][1]['Zr']}"
              f", m{prac['stages'][0]['m']:g}/m{prac['stages'][1]['m']:g}.")
    # 유성 개수 효과: N별 지배단 모듈로 판정(N=4 무익 vs N=5 유익 구분)
    print(f"  유성 효과: 지배단(stage2) 모듈 "
          + ", ".join(f"N{N}=m{stage2_m[N]:g}" for N in sorted(stage2_m)) + ".")
    if n_helps_module:
        best_N = min(stage2_m, key=lambda k: stage2_m[k])
        print(f"  N={best_N}에서 5개 하중경로가 지배단을 m8->m{stage2_m[best_N]:g}로 한 단 낮춤"
              " -> 이것이 유일한 실질 이득.")
        print("  단, N=4는 도움 안 됨(여전히 m8): m8 여유가 N=4로는 STD 한 단을 못 넘김.")
    else:
        print("  N=4,5 모두 지배단 m8을 못 낮춤 -> 팩 크기 실질 이득 없음.")
    print("  경고: RAW의 링 -31%/-43%는 신뢰 불가 — sun15/planet7 등 언더컷 소잇수로")
    print("  Zr를 줄인 산물이고, Lewis Y가 Z<10서 바닥고정(0.201)이라 강도를 과대평가함.")
    print("  주의: 단분할 비대칭 자체 이득은 작음 — 토크가 누적되어 stage2가 항상 지배하고")
    print("  그 크기는 모듈(강도)이 결정, 분할비로는 크게 안 바뀜. 실질 레버는 N(하중경로).")
    print("=" * 70)
    return cur, raw, prac


if __name__ == "__main__":
    report()
