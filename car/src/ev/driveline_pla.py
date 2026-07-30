"""DIY 전기차 구동계 - PLA 유성 치수 산출 (파라미터). [비판검토 반영 재작성]

북극성: 모터 토크 입력 -> PLA 각 기어·샤프트 치수.
    python car/src/ev/driveline_pla.py --motor-torque 32 --motor-rpm 3600 --top-kmh 40

아키텍처: 모터 -> [유성 감속(N유성, 헤링본, PLA)] -> [차동(베벨 4스파이더, PLA)] -> 액슬 -> 바퀴.
전제: Al8080 프레임이 차 무게 지탱. 기어·샤프트는 구동토크만. 전부 PLA.

★ 핵심 원리 (비판검토 S1~S3 반영): 맞물리는 한 메시는 '단일 공통 모듈'.
  모듈은 그 메시의 접선력 Ft로 '최약(잇수 최소) 기어'가 버티게 사이징.
  sigma = Ft/(b m Y),  b=k m,  Ft=2 T_ref/(m Z_ref)/n_share
  -> m^3 = 2 T_ref Kf /(Z_ref n_share k Y_crit sigma)
  힘은 메시 전체에 보존되므로 sun 기준 사이징이 planet·ring에 자동 정합(내접 ring은 더 강함).

★ N=5 유성 기본 (2026-07-30 사용자 승인, OPUS_GUIDELINES C-1/D-3):
  유성 5개 = 하중경로 5분담 -> 지배단 모듈 m8 -> m6, 최대 링 D336 -> D294.
  단분할은 등비(sqrt)가 아닌 비대칭 탐색해(practical=True): stage1 i2.96 / stage2 i2.58.
  선정 제약: Zs>=17(무언더컷) . Zp>=9 . 전 기어응력<=허용 . m in STD_MODULES .
             valid_planetary 4조건(메싱/조립/무간섭/무충돌).
  목적함수: 최대 링지름 최소 -> 동률시 기어질량 최소 (탐색 출처 optimize_driveline.py
  '실용 패스'. 결정론적: 같은 입력이면 항상 같은 해).
  유성 잇수<=13(9T/13T)은 언더컷 -> 양의 전위 x=+0.3 (stages[i]['shift_p']).
  3D는 이 전위를 그대로 적용(planet +x / sun -x / ring +x = 중심거리 불변).

★ 헤링본 정합 (B2 해소, 2026-07-30): 사이징의 HERRINGBONE=1.15 강도보너스와
  차량 3D 기하가 이제 일치한다 - powertrain3d 가 herringbone=True 로 조립한다.
  (구버전은 사이징만 헤링본, 3D는 스퍼였다. gears3d 에 내접 헬리컬 링을 구현하고
  헬릭스 hand 를 sun=-beta / planet,ring=+beta 로 바로잡아 해소. 수치는 gears3d 참조.)

계수 라벨. 실측 나오면 교체. cp949 안전(특수문자 없음).
"""
from __future__ import annotations
import argparse
import math
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from ev.gears3d import valid_planetary

# ---- 재료: PLA (레거시 기본 = 보수적 장기허용, 테스트 호환) ----
PLA_SIGMA_BEND = 10.0
PLA_TAU_SHEAR = 6.0
KF = 1.7    # 응력집중·적용계수. X1 기어치 FEA로 검증: FEA/Lewis=1.71(vM)~2.06(주응력), 잘필렛뿌리 ~1.7 -> 1.5(낙관)→1.7(보수) 격상
KS = 1.5
HERRINGBONE = 1.15
ETA = 0.95
K_FACE = 4.0
STD_MODULES = [1, 1.25, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 10, 12, 16, 20]

# ---- 유성 잇수 선정 (N=5 실용 탐색) ----
ZS_RANGE_LEGACY = range(14, 26)      # 구버전 등비분할용 (N=3 회귀 재현)
ZS_RANGE_PRACTICAL = range(17, 32)   # 무언더컷 sun (Zs>=17). 27/31 도달에 충분
MIN_PLANET_TEETH = 9                 # i~2.7 유성은 기하학적으로 소잇수 -> 9 하한
SPLIT_TOL = 0.05                     # 총감속비 허용편차 +-5%
SPLIT_GRID = 81                      # 단분할 그리드 점수(결정론적)
SHIFT_PLANET = 0.3                   # 언더컷 보정 양의 전위계수 x
SHIFT_Z_MAX = 13                     # Zp<=13 이면 전위 적용(17 미만이지만 실효 하한)
PLA_DENSITY = 1.24e-3                # g/mm^3 (질량 대용치: 동률 타이브레이크용)

# ---- 파라메트릭 강도 모델 (채움·소재·방향·층높이·온도·사용유형) ----
# base = 100% 채움·잘뽑은 FDM 단기 굽힘강도(MPa), shear = 전단/굽힘 비, Tg(°C).
# 문헌 범위 라벨(PLA 굽힘 70~110). 네 프린터 시편(ASTM D790) 실측 시 교체.
MATERIALS = {
    "PLA":    dict(flex=85.0, shear_ratio=0.55, Tg=57),
    "PETG":   dict(flex=70.0, shear_ratio=0.55, Tg=80),
    "PLA-CF": dict(flex=95.0, shear_ratio=0.50, Tg=60),
    "ABS":    dict(flex=60.0, shear_ratio=0.55, Tg=100),
}
# 단기강도 -> 설계허용 감쇠(크리프·피로 반영). ultimate=재료천장(설계margin 0).
DUTY = {"ultimate": 1.00, "single": 0.60, "intermittent": 0.35, "continuous": 0.20}


def pla_allowable(material="PLA", infill=1.0, orientation="flat",
                  layer_mm=0.2, temp_C=25.0, duty="single"):
    """채움/소재/방향/층높이/온도/사용유형 -> (굽힘허용 σ, 전단허용 τ, 내역).
    σ = base × k_infill × k_orient × k_layer × k_temp × k_duty.
      k_infill = 0.30 + 0.70·infill  (100%→1.0, 선형+오프셋)
      k_orient = flat(축수직·이빨 층내, 강) 1.0 / upright(축수평, 층분리 취약) 0.60
      k_layer  = 0.2mm 기준 1.0 (얇을수록 접착↑, 완만)
      k_temp   = 25°C 1.0 → Tg서 0.30 선형(연화)
      k_duty   = 단기→허용 감쇠(크리프·피로)
    """
    mat = MATERIALS[material]
    infill = max(0.2, min(1.0, infill))
    k_infill = 0.30 + 0.70 * infill
    k_orient = 1.0 if orientation == "flat" else 0.60
    k_layer = max(0.85, min(1.05, 1.0 - (layer_mm - 0.2) * 0.4))
    k_temp = max(0.30, min(1.0, 1.0 - (temp_C - 25.0) / (mat["Tg"] - 25.0) * 0.7))
    k_duty = DUTY[duty]
    sigma = mat["flex"] * k_infill * k_orient * k_layer * k_temp * k_duty
    tau = sigma * mat["shear_ratio"]
    return sigma, tau, dict(base=mat["flex"], k_infill=k_infill, k_orient=k_orient,
                            k_layer=k_layer, k_temp=k_temp, k_duty=k_duty,
                            material=material, infill=infill, duty=duty,
                            orientation=orientation, temp_C=temp_C, layer_mm=layer_mm)


def lewis_Y(n):
    t = {10: .201, 12: .245, 14: .277, 16: .295, 17: .303, 18: .309, 20: .322,
         24: .337, 30: .358, 40: .389, 50: .408, 60: .421, 80: .43, 100: .44}
    ks = sorted(t)
    n = max(ks[0], min(ks[-1], n))
    for a, b in zip(ks, ks[1:]):
        if a <= n <= b:
            return t[a] + (t[b] - t[a]) * (n - a) / (b - a)
    return .32


def mesh_module(T_ref_Nm, Z_ref, Z_crit, n_share, sigma=None):
    """한 메시의 단일 공통 모듈. T_ref=구동기어 토크, Z_ref=그 잇수,
    Z_crit=최약(잇수최소) 기어, n_share=분담 접점 수. 헤링본 강도 반영."""
    sig = sigma or (PLA_SIGMA_BEND * HERRINGBONE)
    T = T_ref_Nm * 1000.0
    Yc = lewis_Y(Z_crit)
    m = (2 * T * KF / (Z_ref * n_share * K_FACE * Yc * sig)) ** (1 / 3)
    over = m > STD_MODULES[-1]
    ms = next((s for s in STD_MODULES if s >= m), STD_MODULES[-1])
    return m, ms, over


def gear_stress(T_ref_Nm, Z_ref, Z_gear, m, n_share):
    """주어진 모듈에서 특정 기어(Z_gear)의 실 이뿌리 응력 (Y 포함, S4 수정)."""
    T = T_ref_Nm * 1000.0
    Ft = 2 * T / (m * Z_ref) / n_share
    b = K_FACE * m
    return Ft * KF / (b * m * lewis_Y(Z_gear))


def shaft_dia(T_Nm, sf=1.5, tau=None):
    return (16 * T_Nm * 1000 * sf / (math.pi * (tau or PLA_TAU_SHEAR))) ** (1 / 3)


def planet_shift(Zp):
    """유성 전위계수 x: 잇수<=SHIFT_Z_MAX(13) 이면 +SHIFT_PLANET(언더컷 보정), 아니면 0.
    3D 적용 규칙(gears3d.build_planetary): planet +x / sun -x / ring +x
    -> 외접쌍 합=0, 내접쌍 차=0 이므로 중심거리 a=m(Zs+Zp)/2 불변."""
    return SHIFT_PLANET if Zp <= SHIFT_Z_MAX else 0.0


def gear_mass_stage(Zs, Zp, Zr, m, N):
    """단 기어질량 추정(g). 폭 b=K_FACE*m. sun/planet=피치실린더, ring=환형림.
    절대값이 아닌 '동률 타이브레이크용 대용치'."""
    b = K_FACE * m
    rp_s, rp_p, rp_r = m * Zs / 2, m * Zp / 2, m * Zr / 2
    vol = math.pi * rp_s ** 2 * b + math.pi * rp_p ** 2 * b * N
    r_tip, r_out = rp_r - m, rp_r + 1.25 * m + 8.0        # ring_gear: 뿌리 rp+1.25m, 림 8
    vol += math.pi * (r_out ** 2 - r_tip ** 2) * b
    return vol * PLA_DENSITY


def _stage_dict(T_sun, Zs, Zp, Zr, i, m, over, N):
    return dict(Zs=Zs, Zp=Zp, Zr=Zr, i=i, m=m, T_sun=T_sun, over=over,
                shift_p=planet_shift(Zp), ring_dia=m * Zr,
                mass_g=gear_mass_stage(Zs, Zp, Zr, m, N))


def planetary_stages(T_in, i_total, n_planet, n_stages, sigma=None,
                     zs_range=None, stage_split=None):
    """다단 유성(관용 모드): 총비를 분할해 각 단 사이징. 제약 위반은 플래그만(거부 안 함).
    stage_split=[i1,i2,..] 로 단별 목표비 직접 지정 가능(없으면 등비 sqrt 분할).
    sigma=메시 허용응력(헤링본 포함). None이면 레거시 기본."""
    zs = zs_range if zs_range is not None else ZS_RANGE_LEGACY
    splits = list(stage_split) if stage_split else [i_total ** (1.0 / n_stages)] * n_stages
    stages = []
    T = T_in
    for i_stage in splits:
        Zs, Zp, Zr, i = valid_planetary(i_stage, n_planet, zs)
        Zcrit = min(Zs, Zp)                               # 최약(잇수최소)=planet이 지배
        _, m, over = mesh_module(T, Zs, Zcrit, n_planet, sigma=sigma)  # 최약기어 기준 단일모듈
        stages.append(_stage_dict(T, Zs, Zp, Zr, i, m, over, n_planet))
        T = T * i * ETA                                   # 다음 단 입력토크
    return stages


def _stage_pick(T_sun, i_target, N, sigma, zs_range, min_planet):
    """실용 제약을 만족하는 한 단. 하나라도 위반하면 None(호출자가 다른 분할을 시도)."""
    Zs, Zp, Zr, i = valid_planetary(i_target, N, zs_range)
    if Zp < min_planet:                                   # 언더컷 극소잇수 유성 배제
        return None
    _, m, over = mesh_module(T_sun, Zs, min(Zs, Zp), N, sigma=sigma)
    if over:                                              # 표준모듈 상한 초과
        return None
    for Z in (Zs, Zp, Zr):                                # 전 기어 이뿌리응력 확인
        if gear_stress(T_sun, Zs, Z, m, N) > sigma + 1e-9:
            return None
    return _stage_dict(T_sun, Zs, Zp, Zr, i, m, over, N)


def practical_stages(T_in, i_total, n_planet, n_stages, sigma,
                     zs_range=None, min_planet=MIN_PLANET_TEETH,
                     tol=SPLIT_TOL, n_grid=SPLIT_GRID):
    """실용 사이징 탐색(N=5 기본 경로). 단분할을 그리드 탐색해 최적 잇수·모듈 선정.

    제약: Zs in zs_range(기본 17-31, 무언더컷) . Zp>=min_planet(9) .
          전 기어응력<=sigma . m in STD_MODULES . |i_act-i_total|<=tol(다단만).
    목적: 최대 링지름 최소 -> 동률이면 총 기어질량 최소.
    결정론적(고정 그리드, 사전식 비교). 해가 없으면 None -> 호출자가 등비분할로 폴백.
    출처: optimize_driveline.py '실용 패스'(읽기전용 탐색도구)의 결과를 여기 내재화.
    """
    zs = zs_range if zs_range is not None else ZS_RANGE_PRACTICAL
    if n_stages <= 1:
        first = [i_total]
    else:                                  # i1 범위: 등비 sqrt 중심 비대칭 (i^0.35~i^0.65)
        lo, hi = i_total ** 0.35, i_total ** 0.65
        first = [lo + (hi - lo) * k / (n_grid - 1) for k in range(n_grid)]
    best, best_key = None, None
    for i1 in first:
        st, T, rem, ok = [], T_in, i_total, True
        for k in range(n_stages):
            tgt = i1 if k == 0 else rem ** (1.0 / (n_stages - k))
            s = _stage_pick(T, tgt, n_planet, sigma, zs, min_planet)
            if s is None:
                ok = False
                break
            st.append(s)
            T = T * s["i"] * ETA
            rem = rem / s["i"]
        if not ok:
            continue
        i_act = 1.0
        for s in st:
            i_act *= s["i"]
        if n_stages > 1 and abs(i_act - i_total) / i_total > tol:
            continue                       # 총비 이탈(단일단은 기하한계라 면제)
        key = (round(max(s["ring_dia"] for s in st), 3),
               round(sum(s["mass_g"] for s in st), 3))
        if best_key is None or key < best_key:
            best, best_key = st, key
    return best


Z_SIDE = 24          # 차동 사이드기어 잇수
Z_SPIDER = 16        # 차동 스파이더(피니언) 잇수


def derive(motor_torque=32.0, motor_rpm=3600.0, top_kmh=40.0, wheel_dia=450.0,
           n_planet=5, n_spider=4, n_stages=2,
           material="PLA", infill=1.0, orientation="flat", layer_mm=0.2,
           temp_C=25.0, duty="continuous",
           sigma_bend=None, tau_shear=None,
           practical=True, zs_range=None, stage_split=None,
           min_planet=MIN_PLANET_TEETH):
    """★ 단일진실원천(B1): 구동계 사이징 유도는 여기 한 곳에서만 한다.

    design()/powertrain3d/spec_sheet/bom/onepager 는 전부 이 함수 결과만 쓴다.
    (같은 유도를 두 파일에서 계산하지 마라 - D8/B1 결함의 원인.)

    잇수 선정 모드:
      practical=True (기본, N=5 승인설계) : practical_stages() 로 단분할 그리드 탐색.
          Zs>=17(무언더컷) . Zp>=min_planet(9) . 최대링지름 최소 -> 질량 최소.
          해가 없으면 등비분할로 폴백(select_mode='equal_fallback').
      stage_split=[i1,i2,..] : 단별 목표비 직접 지정(탐색 생략, select_mode='split').
      practical=False        : 구버전 등비 sqrt 분할(select_mode='equal').
      zs_range               : sun 잇수 탐색범위 직접 지정(기본 실용 17-31 / 레거시 14-25).

    허용응력: sigma_bend/tau_shear 를 주면 그 값을 쓴다(레거시 호출 호환).
    안 주면 pla_allowable(material, infill, ...) 로 산출.
    반환 dict:
      stages : [dict(Zs,Zp,Zr,i,m,T_sun,over,width,shift_p,ring_dia,mass_g)] 단별 사이징
               shift_p = 유성 전위계수(Zp<=13 이면 +0.3; 3D는 planet +x/sun -x/ring +x)
      m_diff, over_diff, Z_side, Z_spider : 차동 베벨
      i_target, i_act, wheel_rpm          : 감속
      T_in, T_out, T_wheel                : 설계토크(N.m)
      sigma_bend, tau_shear, sigma_lim    : 허용(sigma_lim=굽힘x헤링본, 메시 사이징 기준)
      allow_breakdown                     : pla_allowable 내역
          (sigma_bend/tau_shear 를 직접 넘긴 경우 이 내역은 그 값과 무관 - 참고용)
      select_mode, max_ring_dia, gear_mass_g
      n_planet, n_spider, n_stages, motor_torque, motor_rpm, top_kmh, wheel_dia
    """
    sig_a, tau_a, br = pla_allowable(material, infill, orientation, layer_mm, temp_C, duty)
    sb = sigma_bend if sigma_bend is not None else sig_a
    ts = tau_shear if tau_shear is not None else tau_a
    lim = sb * HERRINGBONE                                    # 메시 허용(헤링본 보너스)

    r = wheel_dia / 2000.0
    wheel_rpm = (top_kmh / 3.6) / (2 * math.pi * r) * 60
    i_target = motor_rpm / wheel_rpm
    T_in = motor_torque * KS

    stages, mode = None, "equal"
    if stage_split:
        mode = "split"
    elif practical:
        stages = practical_stages(T_in, i_target, n_planet, n_stages, lim,
                                  zs_range=zs_range, min_planet=min_planet)
        mode = "practical" if stages else "equal_fallback"
    if stages is None:                                        # 등비분할(폴백/레거시)
        zr = zs_range if zs_range is not None else (
            ZS_RANGE_PRACTICAL if practical else ZS_RANGE_LEGACY)
        stages = planetary_stages(T_in, i_target, n_planet, n_stages, sigma=lim,
                                  zs_range=zr, stage_split=stage_split)
    i_act = 1.0
    T_out = T_in
    for s in stages:
        s["width"] = K_FACE * s["m"]                          # 이폭 b=4m
        i_act *= s["i"]
        T_out = T_out * s["i"] * ETA                          # 최종 출력(바퀴 총)
    T_wheel = T_out / 2.0

    # 차동 베벨: 스파이더 n개 -> n/2 메시가 분담
    _, m_df, over_df = mesh_module(T_out / 2, Z_SIDE, Z_SPIDER, n_spider // 2, sigma=lim)

    return dict(stages=stages, m_diff=m_df, over_diff=over_df,
                Z_side=Z_SIDE, Z_spider=Z_SPIDER,
                i_target=i_target, i_act=i_act, wheel_rpm=wheel_rpm,
                T_in=T_in, T_out=T_out, T_wheel=T_wheel,
                sigma_bend=sb, tau_shear=ts, sigma_lim=lim,
                allow_breakdown=br, select_mode=mode,
                max_ring_dia=max(s["ring_dia"] for s in stages),
                gear_mass_g=sum(s["mass_g"] for s in stages),
                n_planet=n_planet, n_spider=n_spider, n_stages=n_stages,
                motor_torque=motor_torque, motor_rpm=motor_rpm,
                top_kmh=top_kmh, wheel_dia=wheel_dia)


def design(motor_torque, motor_rpm=3600.0, top_kmh=40.0, wheel_dia=450.0,
           n_planet=5, n_spider=4, n_stages=1, sigma_bend=None, tau_shear=None,
           practical=True, zs_range=None, stage_split=None):
    """CLI 리포트. 유도는 전부 derive()가 한다(여기서 재계산 금지)."""
    # 레거시 기본 허용(테스트 호환): 인자 없으면 보수적 장기허용 상수.
    d = derive(motor_torque, motor_rpm, top_kmh, wheel_dia,
               n_planet=n_planet, n_spider=n_spider, n_stages=n_stages,
               sigma_bend=sigma_bend if sigma_bend is not None else PLA_SIGMA_BEND,
               tau_shear=tau_shear if tau_shear is not None else PLA_TAU_SHEAR,
               practical=practical, zs_range=zs_range, stage_split=stage_split)
    stages = d["stages"]
    wheel_rpm, i_target, i_act = d["wheel_rpm"], d["i_target"], d["i_act"]
    T_in, T_out, T_wheel = d["T_in"], d["T_out"], d["T_wheel"]
    sb, ts, lim = d["sigma_bend"], d["tau_shear"], d["sigma_lim"]
    Zside, Zspider, m_df = d["Z_side"], d["Z_spider"], d["m_diff"]

    print("=" * 70)
    print(f"DIY 전기차 - PLA 유성({n_stages}단) 구동계 치수 [검증판]")
    print("=" * 70)
    print(f"재료허용  굽힘 {sb:.1f}MPa(헤링본→{lim:.1f}) . 전단 {ts:.1f}MPa")
    print(f"입력  모터 {motor_torque:.1f} N.m @ {motor_rpm:.0f}rpm . 목표 {top_kmh:.0f}km/h . 휠 D{wheel_dia:.0f}")
    print(f"감속  바퀴 {wheel_rpm:.0f}rpm -> 목표 {i_target:.2f} / 실비 {i_act:.2f}:1")
    if abs(i_act - i_target) / i_target > SPLIT_TOL:
        print(f"    [!] 실비가 목표에서 {(i_act-i_target)/i_target*100:+.0f}% 벗어남"
              f" (유성 {n_planet}개 무충돌 조건의 기하한계. 단수를 늘려라)")
    print(f"설계토크  입력 {T_in:.1f} -> 출력(바퀴총) {T_out:.1f} -> 바퀴당 {T_wheel:.1f} N.m")
    print(f"잇수선정  {d['select_mode']}  (유성 {n_planet}개 . 최대 링 D{d['max_ring_dia']:.0f}"
          f" . 기어질량추정 {d['gear_mass_g']:.0f}g)\n")

    max_ring = 0
    for si, s in enumerate(stages):
        print(f"[유성 {si+1}단] i={s['i']:.2f} sun{s['Zs']} planet{s['Zp']}x{n_planet} ring{s['Zr']} "
              f"| 모듈 m{s['m']:.0f} | 링 D{s['m']*s['Zr']:.0f}mm | 조립 (Zs+Zr)%N={(s['Zs']+s['Zr'])%n_planet}")
        for tag, Z in [("sun", s['Zs']), ("planet", s['Zp']), ("ring", s['Zr'])]:
            sig = gear_stress(s['T_sun'], s['Zs'], Z, s['m'], n_planet)
            fl = "" if sig <= lim else " [!]초과"
            print(f"    {tag:<8}{Z:>4}T  D{s['m']*Z:>4.0f}mm  {sig:>5.1f}MPa{fl}")
        max_ring = max(max_ring, s['m'] * s['Zr'])
        if s['Zs'] < 17:
            print(f"    [!] sun {s['Zs']}<17 언더컷 위험")
        if s["shift_p"] > 0:
            print(f"    전위 planet {s['Zp']}T x=+{s['shift_p']:.1f} (언더컷 보정, sun -x / ring +x"
                  f" -> 중심거리 a={s['m']*(s['Zs']+s['Zp'])/2:.1f}mm 불변)")
        elif s['Zp'] < 17:
            print(f"    [i] planet {s['Zp']}T<17 경미 언더컷 - 전위 미적용"
                  f" (적용기준 Zp<={SHIFT_Z_MAX})")
    print(f"\n[차동 베벨] side{Zside} spider{Zspider}x{n_spider} | 공통모듈 m{m_df:.0f}")
    for tag, Z, Zc in [("side", Zside, Zside), ("spider", Zspider, Zspider)]:
        sig = gear_stress(T_out / 2, Zside, Z, m_df, n_spider // 2)
        fl = "" if sig <= lim else " [!]초과"
        print(f"    {tag:<8}{Z:>4}T  D{m_df*Z:>4.0f}mm  {sig:>5.1f}MPa{fl}")
    print(f"\n최대 링 지름 D{max_ring:.0f}mm  (256베드 초과분 분할프린트)")
    Zs, Zp, Zr = stages[0]['Zs'], stages[0]['Zp'], stages[0]['Zr']
    m_pl = stages[0]['m']

    print(f"\n{'샤프트':<18}{'토크':>7}{'PLA D':>9}")
    for name, T in [("모터/입력축", T_in), ("차동입력축(캐리어)", T_out), ("액슬반축 x2", T_wheel)]:
        print(f"{name:<18}{T:>6.1f}{shaft_dia(T, tau=ts):>7.1f}mm")

    print("\n" + "-" * 70)
    print("맞물림 메시는 단일모듈(조립가능). 링은 내접이라 같은모듈서 더 강함.")
    print("액슬은 바퀴토크(분담불가)라 지름 그대로. 마모·피로·PLA온도(Tg 55-60) 별도한계.")
    return dict(Zs=Zs, Zp=Zp, Zr=Zr, m_planet=m_pl, m_diff=m_df, i_act=i_act,
                T_out=T_out, T_wheel=T_wheel,
                # 아래는 derive() 결과 그대로 (테스트가 설계값을 재선언하지 않도록)
                n_planet=n_planet, n_spider=n_spider, n_stages=n_stages,
                i_target=i_target, T_in=T_in, stages=stages,
                sigma_bend=sb, tau_shear=ts, sigma_lim=lim,
                select_mode=d["select_mode"], max_ring_dia=d["max_ring_dia"],
                shift_p=stages[0]["shift_p"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--motor-torque", type=float, default=32.0)
    ap.add_argument("--motor-rpm", type=float, default=3600.0)
    ap.add_argument("--top-kmh", type=float, default=40.0)
    ap.add_argument("--wheel-dia", type=float, default=450.0)
    ap.add_argument("--stages", type=int, default=2)      # R1: 2단 기본(링 축소)
    ap.add_argument("--planets", type=int, default=5)     # C-1: N=5 기본(승인)
    ap.add_argument("--equal-split", action="store_true",  # 구버전 등비 sqrt 분할
                    help="실용탐색 대신 등비(sqrt) 단분할 사용")
    ap.add_argument("--material", default="PLA", choices=list(MATERIALS))
    ap.add_argument("--infill", type=float, default=1.0)  # 0.2~1.0 (기본 100%)
    ap.add_argument("--orientation", default="flat", choices=["flat", "upright"])
    ap.add_argument("--layer", type=float, default=0.2)
    ap.add_argument("--temp", type=float, default=25.0)
    ap.add_argument("--duty", default="single", choices=list(DUTY))
    a = ap.parse_args()
    sig, tau, br = pla_allowable(a.material, a.infill, a.orientation, a.layer, a.temp, a.duty)
    print(f"[강도] {a.material} 채움{a.infill*100:.0f}% {a.orientation} {a.layer}mm {a.temp:.0f}C {a.duty}"
          f" -> 굽힘 {sig:.1f}MPa (base{br['base']:.0f} ×채움{br['k_infill']:.2f}"
          f" ×방향{br['k_orient']:.2f} ×층{br['k_layer']:.2f} ×온도{br['k_temp']:.2f} ×사용{br['k_duty']:.2f})")
    design(a.motor_torque, a.motor_rpm, a.top_kmh, a.wheel_dia, n_stages=a.stages,
           n_planet=a.planets, sigma_bend=sig, tau_shear=tau,
           practical=not a.equal_split)


if __name__ == "__main__":
    main()
