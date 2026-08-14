"""DIY 전기차 구동계 - PLA 치수 산출 (파라미터). [v2: 스퍼 2단 + 트랙션 캡]

북극성: 모터 토크 + 차량질량 입력 -> PLA 각 기어·샤프트 치수.
    python car/src/ev/driveline_pla.py --motor-torque 32 --motor-rpm 3600 --top-kmh 40
    python car/src/ev/driveline_pla.py --reducer planetary      (레거시 유성 리포트)

아키텍처(기본): 모터 -> [스퍼 2단 평행축 헤링본 17/47 x2] -> [차동(직선베벨 24/16,
4스파이더)] -> 액슬 -> 바퀴.  전부 PLA/TPU(금속 프레임 제외).

★★ 헌법(AUTONOMOUS_QUEUE.md 사용자 확정결정 2~6)이 이 파일에 구현돼 있다:
  (결정2) 설계질량 150kg -> **트랙션 캡**이 사이징을 지배한다.
      T_cap = mu * m_total * g * rear_frac * r  (바퀴총, N.m)
      설계 바퀴총토크 = min(모터경로, 트랙션 캡).  모터경로에만 KS(1.5)를 곱한다 -
      캡은 '타이어가 더는 못 전달한다'는 물리 천장이라 안전율을 곱할 대상이 아니다
      (곱하면 존재하지 않는 하중을 설계하는 것). 캡 초과분은 슬립으로 빠져나간다.
  (결정3) 감속기 = 스퍼(평행축) 2단 헤링본 17T/47T x2 = i 7.6436. 유성은 옵션 보존.
  (결정4) 차동 = 직선베벨 24T/16T. **직선베벨에 헤링본 보너스 1.15 를 곱하던 버그 제거**
      (베벨은 헤링본이 아니다) -> 차동 허용응력 = sigma_bend 그대로.
  (결정5) 비표준 모듈 허용 (프린트라 호빙 카탈로그 무의미): module_policy="print".
  (결정6) 백래시 기본: 차동 0.45 / 감속기 2단 0.40 / 1단 0.30 (FDM).

전제: 프레임이 차 무게 지탱. 기어·샤프트는 구동토크만.

★ 핵심 원리 (비판검토 S1~S3 반영): 맞물리는 한 메시는 '단일 공통 모듈'.
  모듈은 그 메시의 접선력 Ft로 '최약(잇수 최소) 기어'가 버티게 사이징.
  sigma = Ft/(b m Y),  b=k m,  Ft=2 T_ref/(m Z_ref)/n_share
  -> m^3 = 2 T_ref Kf /(Z_ref n_share k Y_crit sigma)
  힘은 메시 전체에 보존되므로 sun 기준 사이징이 planet·ring에 자동 정합(내접 ring은 더 강함).

★ 스퍼 2단 사이징 절차 (reducer="spur", 기본):
  1) 트랙션 캡과 모터경로를 각각 계산 -> 작은 쪽이 설계 바퀴총토크 T_out(governed_by).
  2) T_out 에서 **역전파**로 각 단 피니언 토크를 구한다: T_pin = T_stage_out / i.
     (eta 를 나누지 않는 이유: 한 메시의 접선력 Ft 는 구동/피동 공통이다. eta 는 마찰로
      새는 '동력' 장부지 이빨 하중 증폭계수가 아니다. 시스템 동력수지에는 eta 를 쓴다.)
  3) 각 단 모듈은 최약기어 = 피니언(z=17, Lewis Y 최소)에서 n_share=1 로 사이징.
     평행축이라 헤링본 가능 -> sigma_lim = sigma_bend x HERRINGBONE(1.15).
  4) module_policy 로 반올림(print=MODULE_STEP 그리드 / std=STD_MODULES).
  이폭 b=K_FACE*m, 중심거리 a=m(zp+zg)/2, 백래시는 결정6.

★ 모듈 그리드(MODULE_STEP=0.5)에 대한 정직한 기록:
  헌법 결정5는 "0.25 스텝", 결정3/4는 "1단 m5.5 / 2단 m7.5 / 차동 m6.5(D156/104)"를
  동시에 못박는다. 이 두 개는 서로 충돌한다 - 원시값이 5.322 / 7.471 / 6.224 라서
  0.25 그리드는 5.5 / 7.5 / **6.25**(D150/100) 를 준다. 0.5 그리드라야 세 값이 전부
  사용자 확정치와 일치한다 -> 기본 그리드를 0.5 로 두고(확정 치수 보존 우선),
  `module_step=0.25` 로 언제든 전환 가능하게 파라미터화했다. 어느 쪽이든 응력은 통과.

★ N=5 유성 (레거시 옵션, reducer="planetary"). 2026-07-30 승인분 그대로 동결:
  유성 5개 = 하중경로 5분담 -> 지배단 모듈 m8 -> m6, 최대 링 D336 -> D294.
  단분할은 등비(sqrt)가 아닌 비대칭 탐색해(practical=True): stage1 i2.96 / stage2 i2.58.
  선정 제약: Zs>=17(무언더컷) . Zp>=9 . 전 기어응력<=허용 . m in STD_MODULES .
             valid_planetary 4조건(메싱/조립/무간섭/무충돌).
  목적함수: 최대 링지름 최소 -> 동률시 기어질량 최소 (탐색 출처 optimize_driveline.py
  '실용 패스'. 결정론적: 같은 입력이면 항상 같은 해).
  유성 잇수<=13(9T/13T)은 언더컷 -> 양의 전위 x=+0.3 (stages[i]['shift_p']).
  3D는 이 전위를 그대로 적용(planet +x / sun -x / ring +x = 중심거리 불변).

  [동결] reducer="planetary" 는 회귀보존 경로다: 트랙션 캡 미적용, STD_MODULES 반올림,
  차동 베벨의 헤링본 보너스도 구거동 유지(제거하면 m8->m10 으로 튀어 legacy 3D/
  test_geom3d 가 바뀐다). 결정4의 버그제거는 '살아있는 설계'=스퍼 경로에 적용된다.
  W2 에서 유성 3D 가 스퍼로 교체되면 이 경로는 폐기한다.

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
KF = 1.7    # 응력집중·적용계수(직선베벨·레거시 경로). 구 유성 sun z24 FEA: 풀필렛서 Kt 1.60~1.89.
KF_EXT = 2.09  # 외접 스퍼/헤링본 메시 전용 (2026-07-31 fea_gear 스윕 실측):
#   지배기어 z17 m8, 루트필렛 0.50m(채택·기하상한 0.58m)에서 Kt = 1.81(vM)~2.09(주응력).
#   gear_face 루트가 트로코이드 아닌 반경직선 근사라 치근이 얇음 -> 실측 상한 2.09 채택.
#   조건: 인쇄 루트필렛 >= 0.50*m (아래 ROOT_FILLET_PER_M). 결과: 2단 m8.0->8.5, 1단 m6.0->6.5.

# ---- 이뿌리 필렛 계수: **전 프로그램 단일진실원천** (req~single-source~1) ----
# KF_EXT=2.09 가 검증된 조건 그 자체다. 이 값을 바꾸면 KF_EXT 도 무효가 된다.
# 근거(fea_gear.py 헤더의 실측 스윕, 스퍼 2단 피니언 z17 m8 b32 j0.40, Ft 794.0N,
# Lewis 10.237MPa, PLA 허용 19.55MPa):
#     0.38*m (3.04mm) : Kt = 2.10(vM) ~ 2.44(주응력)   [헌법 결정4 의 하한]
#     0.50*m (4.00mm) : Kt = 1.81      ~ 2.09          [채택 = KF_EXT 의 출처]
#     0.58*m (4.64mm) : Kt = 1.68      ~ 1.90          [기하 상한: 뿌리 랜드 소멸]
# 0.58*m 은 설계점이 아니라 기하천장이다(랜드 9.33mm 를 필렛 2개가 9.28mm 먹는다).
# 0.50*m 은 1.3mm 랜드를 남기는 '인쇄할 가치가 있는 최대 필렛'.
# 소비처(전부 import, 복기 금지): gears3d.gear_face(치형에 실제 삽입) /
#   fea_gear.FILLET_PER_M / spec_sheet.ROOT_FILLET_PER_M / parts_export.build_notes /
#   아래 차동 리포트.
ROOT_FILLET_PER_M = 0.50
KS = 1.5
HERRINGBONE = 1.15
ETA = 0.95
K_FACE = 4.0
STD_MODULES = [1, 1.25, 1.5, 2, 2.5, 3, 4, 5, 6, 8, 10, 12, 16, 20]

# ---- 결정2: 트랙션 캡 (설계질량 150kg, 후륜구동) ----
M_TOTAL_KG = 150.0   # 사람 포함 설계질량
MU_TIRE = 0.75       # 건조 아스팔트 PLA/TPU 트레드 문헌라벨
REAR_FRAC = 0.55     # 후축 하중분담(구동축)
G_ACC = 9.81

# ---- 결정3: 스퍼 2단(평행축 헤링본). (피니언, 기어) 잇수 ----
SPUR_TEETH = ((17, 43), (17, 43))     # i = (43/17)^2 = 6.3979 (R2 실모터 3000rpm 정합)
# ---- 결정5: 비표준 모듈(프린트). print 정책의 반올림 그리드 ----
MODULE_STEP = 0.5    # 헌법 확정치 m5.5/m7.5/m6.5 를 그대로 재현하는 그리드(위 docstring)
MODULE_POLICY = "print"
# ---- 결정6: 백래시 [mm] ----
BACKLASH_SPUR = (0.30, 0.40)          # 1단 / 2단
BACKLASH_DIFF = 0.45
DEFAULT_REDUCER = "spur"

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


def round_module(m_raw, policy=MODULE_POLICY, step=MODULE_STEP):
    """원시 모듈 -> 채택 모듈. (결정5)
      policy="print" : step(기본 0.5mm) 그리드로 **올림**. 프린터엔 호빙 카탈로그가
                       없으므로 표준모듈로 올리는 낭비(예: 6.22 -> 8)를 하지 않는다.
      policy="std"   : STD_MODULES 중 이상인 최소값(레거시/유성 경로).
    반환 (m, over). over = 원시값이 STD 상한(20)을 넘음 = 설계 파탄 신호."""
    over = m_raw > STD_MODULES[-1]
    if policy == "std":
        return next((s for s in STD_MODULES if s >= m_raw), STD_MODULES[-1]), over
    return round(math.ceil(m_raw / step - 1e-9) * step, 6), over


def traction_cap(m_total_kg=M_TOTAL_KG, mu=MU_TIRE, rear_frac=REAR_FRAC, wheel_dia=450.0):
    """타이어가 지면에 전달 가능한 **바퀴총** 토크 천장 [N.m] (결정2).
    T = mu * m_total * g * rear_frac * r.  안전율을 곱하지 않는다(물리 천장)."""
    return mu * m_total_kg * G_ACC * rear_frac * (wheel_dia / 2000.0)


def mesh_module(T_ref_Nm, Z_ref, Z_crit, n_share, sigma=None,
                module_policy="std", module_step=MODULE_STEP, kf=None):
    """한 메시의 단일 공통 모듈. T_ref=구동기어 토크, Z_ref=그 잇수,
    Z_crit=최약(잇수최소) 기어, n_share=분담 접점 수.
    sigma=그 메시의 허용응력(헤링본이면 호출자가 x1.15 해서 넘긴다 - 여기서 곱하지 않는다).
    module_policy 기본은 "std"(레거시 호출 호환). 스퍼/차동은 "print" 로 부른다."""
    sig = sigma or (PLA_SIGMA_BEND * HERRINGBONE)
    T = T_ref_Nm * 1000.0
    Yc = lewis_Y(Z_crit)
    m = (2 * T * (kf or KF) / (Z_ref * n_share * K_FACE * Yc * sig)) ** (1 / 3)
    ms, over = round_module(m, module_policy, module_step)
    return m, ms, over


def gear_stress(T_ref_Nm, Z_ref, Z_gear, m, n_share, kf=None):
    """주어진 모듈에서 특정 기어(Z_gear)의 실 이뿌리 응력 (Y 포함, S4 수정).
    kf: 치형별 응력집중(외접 스퍼/헤링본=KF_EXT 실측 2.09, 직선베벨/레거시=KF 1.7)."""
    T = T_ref_Nm * 1000.0
    Ft = 2 * T / (m * Z_ref) / n_share
    b = K_FACE * m
    return Ft * (kf or KF) / (b * m * lewis_Y(Z_gear))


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


def spur_stages(T_wheel_total, teeth=SPUR_TEETH, sigma=None,
                module_policy=MODULE_POLICY, module_step=MODULE_STEP,
                backlash=BACKLASH_SPUR):
    """스퍼(평행축) 다단 사이징. (결정3)

    T_wheel_total = 설계 바퀴총토크(=감속기 출력, 트랙션 캡 반영 후).
    마지막 단부터 **역전파**: T_pin = T_stage_out / i,  다음(앞) 단의 출력 = 이 단의 T_pin.
    각 단 모듈은 피니언(최약, z=17)에서 n_share=1 로 사이징(같은 메시=단일 공통모듈).
    sigma = 메시 허용응력(헤링본 포함해서 넘길 것).
    반환: [dict(z_pinion,z_gear,i,m,m_raw,over,width,a,T_pin,T_gear,
                d_pinion,d_gear,sigma_pinion,sigma_gear,ok,backlash)] (1단->N단 순서)"""
    sig = sigma or (PLA_SIGMA_BEND * HERRINGBONE)
    out = []
    T_out_stage = T_wheel_total
    for k in range(len(teeth) - 1, -1, -1):                  # 뒷단부터 역전파
        zp, zg = teeth[k]
        i = zg / zp
        T_pin = T_out_stage / i                              # 접선력 공통 -> eta 미적용
        m_raw, m, over = mesh_module(T_pin, zp, min(zp, zg), 1, sigma=sig, kf=KF_EXT,
                                     module_policy=module_policy,
                                     module_step=module_step)
        s_p = gear_stress(T_pin, zp, zp, m, 1, kf=KF_EXT)
        s_g = gear_stress(T_pin, zp, zg, m, 1, kf=KF_EXT)
        out.append(dict(
            z_pinion=zp, z_gear=zg, i=i, m=m, m_raw=m_raw, over=over,
            width=K_FACE * m, a=m * (zp + zg) / 2.0,
            T_pin=T_pin, T_gear=T_out_stage,
            d_pinion=m * zp, d_gear=m * zg,
            sigma_pinion=s_p, sigma_gear=s_g,
            ok=(max(s_p, s_g) <= sig + 1e-9) and not over,
            backlash=backlash[k] if k < len(backlash) else backlash[-1],
            # 질량 대용치(피치실린더 x 이폭). 절대값 아님 - 비교/예산용.
            mass_g=math.pi * ((m * zp / 2) ** 2 + (m * zg / 2) ** 2) *
            (K_FACE * m) * PLA_DENSITY,
        ))
        T_out_stage = T_pin
    out.reverse()
    return out


Z_SIDE = 24          # 차동 사이드기어 잇수 (결정4)
Z_SPIDER = 16        # 차동 스파이더(피니언) 잇수 (결정4)


def derive(motor_torque=20.0, motor_rpm=3000.0, top_kmh=40.0, wheel_dia=450.0,
           n_planet=5, n_spider=4, n_stages=2,
           material="PLA", infill=1.0, orientation="flat", layer_mm=0.2,
           temp_C=25.0, duty="continuous",
           sigma_bend=None, tau_shear=None,
           practical=True, zs_range=None, stage_split=None,
           min_planet=MIN_PLANET_TEETH,
           reducer=DEFAULT_REDUCER, m_total_kg=M_TOTAL_KG, mu=MU_TIRE,
           rear_frac=REAR_FRAC, module_policy=MODULE_POLICY,
           module_step=MODULE_STEP, spur_teeth=SPUR_TEETH,
           backlash_spur=BACKLASH_SPUR, backlash_diff=BACKLASH_DIFF,
           z_side=Z_SIDE, z_spider=Z_SPIDER):
    """★ 단일진실원천(B1): 구동계 사이징 유도는 여기 한 곳에서만 한다.

    design()/powertrain3d/spec_sheet/bom/onepager 는 전부 이 함수 결과만 쓴다.
    (같은 유도를 두 파일에서 계산하지 마라 - D8/B1 결함의 원인.)

    reducer="spur" (기본, 결정3) : 평행축 2단. 트랙션 캡(결정2) 적용, module_policy
        (기본 print), 차동 베벨 헤링본버그 제거(결정4), 백래시(결정6) 포함.
        stages 원소 = spur_stages() 의 dict (z_pinion/z_gear/a/T_pin/...).
    reducer="planetary" (레거시 동결) : 아래 유성 경로. **트랙션 캡·print정책·베벨
        버그제거를 적용하지 않는다** - powertrain3d/test_geom3d 회귀보존 전용.

    잇수 선정 모드(planetary 전용):
      practical=True (기본, N=5 승인설계) : practical_stages() 로 단분할 그리드 탐색.
          Zs>=17(무언더컷) . Zp>=min_planet(9) . 최대링지름 최소 -> 질량 최소.
          해가 없으면 등비분할로 폴백(select_mode='equal_fallback').
      stage_split=[i1,i2,..] : 단별 목표비 직접 지정(탐색 생략, select_mode='split').
      practical=False        : 구버전 등비 sqrt 분할(select_mode='equal').
      zs_range               : sun 잇수 탐색범위 직접 지정(기본 실용 17-31 / 레거시 14-25).

    허용응력: sigma_bend/tau_shear 를 주면 그 값을 쓴다(레거시 호출 호환).
    안 주면 pla_allowable(material, infill, ...) 로 산출.
    반환 dict:
      stages : 단별 사이징. spur -> spur_stages() dict / planetary -> 유성 dict
               (Zs,Zp,Zr,i,m,T_sun,over,width,shift_p,ring_dia,mass_g)
      m_diff, over_diff, Z_side, Z_spider, backlash_diff, sigma_diff : 차동 베벨
      i_target, i_act, wheel_rpm          : 감속
      T_in                                : 모터경로 입력토크(=motor_torque x KS)
      T_motor_path                        : 모터경로 바퀴총토크(T_in x i_act x eta^n)
      T_cap                               : 트랙션 캡(바퀴총). cap_inputs 에 근거
      T_out, T_wheel                      : **설계** 바퀴총 / 바퀴당 토크
      torque_governed_by                  : "traction_cap" | "motor" |
                                            "motor(legacy_planetary,cap_off)"
      shafts : [dict(name,T,dia)] 설계토크 기준 PLA 샤프트 지름
      sigma_bend, tau_shear, sigma_lim    : 허용(sigma_lim=굽힘x헤링본=평행축 메시 기준)
      allow_breakdown                     : pla_allowable 내역
          (sigma_bend/tau_shear 를 직접 넘긴 경우 이 내역은 그 값과 무관 - 참고용)
      select_mode, max_gear_dia, max_ring_dia(=spur 에선 max_gear_dia 별칭), gear_mass_g
      reducer, module_policy, module_step, cap_inputs
      n_planet, n_spider, n_stages, motor_torque, motor_rpm, top_kmh, wheel_dia
    """
    sig_a, tau_a, br = pla_allowable(material, infill, orientation, layer_mm, temp_C, duty)
    sb = sigma_bend if sigma_bend is not None else sig_a
    ts = tau_shear if tau_shear is not None else tau_a
    lim = sb * HERRINGBONE                                    # 평행축 메시(헤링본 보너스)

    r = wheel_dia / 2000.0
    wheel_rpm = (top_kmh / 3.6) / (2 * math.pi * r) * 60
    i_target = motor_rpm / wheel_rpm
    T_in = motor_torque * KS                                  # KS 는 모터경로에만
    T_cap = traction_cap(m_total_kg, mu, rear_frac, wheel_dia)

    if reducer == "spur":
        n_st = len(spur_teeth)
        i_act = 1.0
        for zp, zg in spur_teeth:
            i_act *= zg / zp
        T_motor = T_in * i_act * ETA ** n_st                  # 동력수지엔 eta 적용
        T_out = min(T_motor, T_cap)
        gov = "traction_cap" if T_cap < T_motor else "motor"
        stages = spur_stages(T_out, spur_teeth, sigma=lim,
                             module_policy=module_policy, module_step=module_step,
                             backlash=backlash_spur)
        # 차동 베벨: 직선베벨이라 헤링본 보너스 없음(결정4 버그제거) -> sigma_bend 그대로
        m_raw_d, m_df, over_df = mesh_module(T_out / 2, z_side, z_spider, n_spider // 2,
                                             sigma=sb, module_policy=module_policy,
                                             module_step=module_step)
        sigma_diff = sb
        shafts = [dict(name="모터/입력축", T=stages[0]["T_pin"]),
                  dict(name="중간축", T=stages[0]["T_gear"]),
                  dict(name="차동입력축", T=T_out),
                  dict(name="액슬반축 x2", T=T_out / 2.0)]
        for sh in shafts:
            sh["dia"] = shaft_dia(sh["T"], tau=ts)            # 전단엔 헤링본 보너스 없음
        max_gear = max(max(s["d_pinion"], s["d_gear"]) for s in stages)
        return dict(stages=stages, m_diff=m_df, m_diff_raw=m_raw_d, over_diff=over_df,
                    Z_side=z_side, Z_spider=z_spider,
                    backlash_diff=backlash_diff, sigma_diff=sigma_diff,
                    i_target=i_target, i_act=i_act, wheel_rpm=wheel_rpm,
                    T_in=T_in, T_motor_path=T_motor, T_cap=T_cap,
                    T_out=T_out, T_wheel=T_out / 2.0,
                    torque_governed_by=gov, shafts=shafts,
                    sigma_bend=sb, tau_shear=ts, sigma_lim=lim,
                    allow_breakdown=br, select_mode="spur_fixed_teeth",
                    max_gear_dia=max_gear, max_ring_dia=max_gear,
                    gear_mass_g=sum(s["mass_g"] for s in stages), reducer="spur",
                    module_policy=module_policy, module_step=module_step,
                    cap_inputs=dict(m_total_kg=m_total_kg, mu=mu, rear_frac=rear_frac,
                                    g=G_ACC, r_m=r),
                    n_planet=n_planet, n_spider=n_spider, n_stages=n_st,
                    motor_torque=motor_torque, motor_rpm=motor_rpm,
                    top_kmh=top_kmh, wheel_dia=wheel_dia)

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

    # 차동 베벨: 스파이더 n개 -> n/2 메시가 분담.
    # [레거시 동결] 여기 sigma=lim(헤링본 보너스)은 직선베벨엔 틀린 값이다(결정4).
    # 스퍼 경로에선 제거했다. 이 경로만 구거동 유지 = powertrain3d/test_geom3d 회귀보존.
    _, m_df, over_df = mesh_module(T_out / 2, Z_SIDE, Z_SPIDER, n_spider // 2, sigma=lim)

    shafts = [dict(name="모터/입력축", T=T_in), dict(name="차동입력축(캐리어)", T=T_out),
              dict(name="액슬반축 x2", T=T_wheel)]
    for sh in shafts:
        sh["dia"] = shaft_dia(sh["T"], tau=ts)
    return dict(stages=stages, m_diff=m_df, over_diff=over_df,
                Z_side=Z_SIDE, Z_spider=Z_SPIDER,
                backlash_diff=backlash_diff, sigma_diff=lim,   # lim = 레거시(버그) 값
                i_target=i_target, i_act=i_act, wheel_rpm=wheel_rpm,
                T_in=T_in, T_out=T_out, T_wheel=T_wheel,
                T_motor_path=T_out, T_cap=T_cap, shafts=shafts,
                torque_governed_by="motor(legacy_planetary,cap_off)",
                sigma_bend=sb, tau_shear=ts, sigma_lim=lim,
                allow_breakdown=br, select_mode=mode, reducer="planetary",
                module_policy="std", module_step=None,
                cap_inputs=dict(m_total_kg=m_total_kg, mu=mu, rear_frac=rear_frac,
                                g=G_ACC, r_m=r),
                max_ring_dia=max(s["ring_dia"] for s in stages),
                max_gear_dia=max(s["ring_dia"] for s in stages),
                gear_mass_g=sum(s["mass_g"] for s in stages),
                n_planet=n_planet, n_spider=n_spider, n_stages=n_stages,
                motor_torque=motor_torque, motor_rpm=motor_rpm,
                top_kmh=top_kmh, wheel_dia=wheel_dia)


def design(motor_torque=20.0, motor_rpm=3000.0, top_kmh=40.0, wheel_dia=450.0,
           n_planet=5, n_spider=4, n_stages=1, sigma_bend=None, tau_shear=None,
           practical=True, zs_range=None, stage_split=None,
           reducer=DEFAULT_REDUCER, duty="continuous", m_total_kg=M_TOTAL_KG,
           mu=MU_TIRE, rear_frac=REAR_FRAC, module_policy=MODULE_POLICY,
           module_step=MODULE_STEP, spur_teeth=SPUR_TEETH):
    """CLI 리포트. 유도는 전부 derive()가 한다(여기서 재계산 금지).
    허용응력 기본 = pla_allowable(duty) . 차는 연속주행이므로 duty="continuous"(17.0MPa).
    (구버전은 PLA_SIGMA_BEND=10.0 상수였다. 상수는 호환용으로 남기되 기본에서 제외.)"""
    d = derive(motor_torque, motor_rpm, top_kmh, wheel_dia,
               n_planet=n_planet, n_spider=n_spider, n_stages=n_stages, duty=duty,
               sigma_bend=sigma_bend, tau_shear=tau_shear,
               practical=practical, zs_range=zs_range, stage_split=stage_split,
               reducer=reducer, m_total_kg=m_total_kg, mu=mu, rear_frac=rear_frac,
               module_policy=module_policy, module_step=module_step,
               spur_teeth=spur_teeth)
    if d["reducer"] == "spur":
        return _report_spur(d)
    return _report_planetary(d)


def _report_planetary(d):
    """[레거시] 유성 리포트 (--reducer planetary)."""
    motor_torque, motor_rpm = d["motor_torque"], d["motor_rpm"]
    top_kmh, wheel_dia = d["top_kmh"], d["wheel_dia"]
    n_planet, n_spider, n_stages = d["n_planet"], d["n_spider"], d["n_stages"]
    stages = d["stages"]
    wheel_rpm, i_target, i_act = d["wheel_rpm"], d["i_target"], d["i_act"]
    T_in, T_out, T_wheel = d["T_in"], d["T_out"], d["T_wheel"]
    sb, ts, lim = d["sigma_bend"], d["tau_shear"], d["sigma_lim"]
    Zside, Zspider, m_df = d["Z_side"], d["Z_spider"], d["m_diff"]

    print("=" * 70)
    print(f"DIY 전기차 - PLA 유성({n_stages}단) 구동계 치수 [레거시 동결 경로]")
    print("=" * 70)
    print("주의  이 경로는 회귀보존용이다: 트랙션 캡 미적용(모터경로 그대로),")
    print("      STD 모듈 반올림, 차동 베벨에 헤링본 보너스 잔존(결정4 버그). 신규설계는 스퍼.")
    print(f"재료허용  굽힘 {sb:.1f}MPa(헤링본->{lim:.1f}) . 전단 {ts:.1f}MPa")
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
    for sh in d["shafts"]:
        print(f"{sh['name']:<18}{sh['T']:>6.1f}{sh['dia']:>7.1f}mm")

    print("\n" + "-" * 70)
    print("맞물림 메시는 단일모듈(조립가능). 링은 내접이라 같은모듈서 더 강함.")
    print("액슬은 바퀴토크(분담불가)라 지름 그대로. 마모·피로·PLA온도(Tg 55-60) 별도한계.")
    out = dict(d)                                  # derive() 결과가 진실원천
    out.update(Zs=Zs, Zp=Zp, Zr=Zr, m_planet=m_pl, shift_p=stages[0]["shift_p"])
    return out


def _report_spur(d):
    """스퍼 2단 + 차동 리포트 (기본 경로, 헌법 결정2~6)."""
    stages, ci = d["stages"], d["cap_inputs"]
    T_out, T_wheel, lim = d["T_out"], d["T_wheel"], d["sigma_lim"]
    sb, ts = d["sigma_bend"], d["tau_shear"]
    Zside, Zspider, m_df, n_spider = d["Z_side"], d["Z_spider"], d["m_diff"], d["n_spider"]
    gov_cap = d["torque_governed_by"] == "traction_cap"

    print("=" * 70)
    print(f"DIY 전기차 - PLA 스퍼 {len(stages)}단 + 직선베벨 차동 [150kg 트랙션캡 사이징]")
    print("=" * 70)
    print(f"재료허용  굽힘 {sb:.1f}MPa . 평행축 메시(헤링본 x{HERRINGBONE:.2f}) -> {lim:.1f}MPa"
          f" . 직선베벨 차동 -> {d['sigma_diff']:.1f}MPa (헤링본 아님) . 전단 {ts:.1f}MPa")
    print(f"입력  모터 {d['motor_torque']:.1f} N.m @ {d['motor_rpm']:.0f}rpm"
          f" . 목표 {d['top_kmh']:.0f}km/h . 휠 D{d['wheel_dia']:.0f}")
    print(f"감속  바퀴 {d['wheel_rpm']:.0f}rpm -> 목표 {d['i_target']:.3f} / 실비 {d['i_act']:.4f}:1"
          f"  ({'x'.join(f'{zg}/{zp}' for zp, zg in [(s['z_pinion'], s['z_gear']) for s in stages])})")
    print()
    print("[설계토크: 두 경로 비교]")
    print(f"  모터경로   {d['motor_torque']:.1f} x KS{KS:.1f} = {d['T_in']:.1f} N.m"
          f" -> x i{d['i_act']:.4f} x eta{ETA:.2f}^{len(stages)} = 바퀴총 {d['T_motor_path']:.1f} N.m")
    print(f"  트랙션캡   mu{ci['mu']:.2f} x {ci['m_total_kg']:.0f}kg x {ci['g']:.2f}"
          f" x 후축{ci['rear_frac']:.2f} x r{ci['r_m']:.3f}m = 바퀴총 {d['T_cap']:.1f} N.m"
          f"  (물리천장 - KS 미적용)")
    print(f"  => 지배: {'트랙션 캡' if gov_cap else '모터'}"
          f" . 설계 바퀴총 {T_out:.1f} -> 바퀴당 {T_wheel:.1f} N.m")
    if gov_cap:
        print(f"     캡 지배 = 모터가 남는다. 슬립 없이 쓸 수 있는 모터토크 상한"
              f" {T_out/(d['i_act']*ETA**len(stages)):.1f} N.m (컨트롤러 전류제한 권장)")
    print(f"모듈정책  {d['module_policy']}"
          + (f" (올림 그리드 {d['module_step']}mm)" if d['module_policy'] == 'print'
             else " (STD_MODULES)") + "\n")

    for si, s in enumerate(stages):
        print(f"[스퍼 {si+1}단] 피니언{s['z_pinion']}T / 기어{s['z_gear']}T  i={s['i']:.4f}"
              f" | 모듈 m{s['m']:.2f}(원시 {s['m_raw']:.3f}) | 이폭 b={s['width']:.1f}mm"
              f" | 중심거리 a={s['a']:.1f}mm | 백래시 {s['backlash']:.2f}mm")
        for tag, Z, D_, sg in [("피니언", s['z_pinion'], s['d_pinion'], s['sigma_pinion']),
                               ("기어", s['z_gear'], s['d_gear'], s['sigma_gear'])]:
            fl = "" if sg <= lim + 1e-9 else " [!]초과"
            print(f"    {tag:<8}{Z:>4}T  D{D_:>6.1f}mm  T={s['T_pin'] if tag=='피니언' else s['T_gear']:>6.1f}N.m"
                  f"  {sg:>5.2f}/{lim:.2f}MPa{fl}")
        if not s["ok"]:
            print("    [!] 이 단은 응력/모듈 한계 위반")

    sig_side = gear_stress(T_wheel, Zside, Zside, m_df, n_spider // 2)
    sig_spdr = gear_stress(T_wheel, Zside, Zspider, m_df, n_spider // 2)
    print(f"\n[차동 직선베벨] side{Zside} spider{Zspider}x{n_spider} | 공통모듈 m{m_df:.2f}"
          f"(원시 {d['m_diff_raw']:.3f}) | 백래시 {d['backlash_diff']:.2f}mm"
          f" | 루트필렛 >= {ROOT_FILLET_PER_M*m_df:.2f}mm"
          f" ({ROOT_FILLET_PER_M:.2f}*m)")
    for tag, Z, sg in [("side", Zside, sig_side), ("spider", Zspider, sig_spdr)]:
        fl = "" if sg <= d["sigma_diff"] + 1e-9 else " [!]초과"
        print(f"    {tag:<8}{Z:>4}T  D{m_df*Z:>6.1f}mm  {sg:>5.2f}/{d['sigma_diff']:.2f}MPa{fl}")
    print(f"    side 토크 {T_wheel:.1f} N.m (개방차동 50/50), 분담메시 {n_spider//2}")

    print(f"\n최대 기어 지름 D{d['max_gear_dia']:.1f}mm  (256베드 초과분 분할프린트)"
          f" . 기어질량추정 {d['gear_mass_g']:.0f}g")
    print(f"\n{'샤프트':<16}{'토크':>7}{'PLA D':>9}")
    for sh in d["shafts"]:
        print(f"{sh['name']:<16}{sh['T']:>6.1f}{sh['dia']:>7.1f}mm")

    print("\n" + "-" * 70)
    print("한 메시는 단일 공통모듈(조립가능). 각 단은 최약기어=피니언(z17)로 사이징.")
    print("단 토크는 설계 바퀴총토크에서 역전파(T_pin=T_out/i) - 접선력은 메시 공통.")
    print("액슬은 바퀴토크(분담불가)라 지름 그대로. 마모·피로·PLA온도(Tg 55-60) 별도한계.")
    out = dict(d)                                  # derive() 결과가 진실원천
    out.update(m_stage1=stages[0]["m"], m_stage2=stages[-1]["m"])
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--motor-torque", type=float, default=20.0)
    ap.add_argument("--motor-rpm", type=float, default=3000.0)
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
    # 차는 연속주행 = 크리프/피로 감안. 기본을 continuous 로(구버전 single 은 단발 시험용).
    ap.add_argument("--duty", default="continuous", choices=list(DUTY))
    ap.add_argument("--reducer", default=DEFAULT_REDUCER, choices=["spur", "planetary"],
                    help="spur=평행축 2단(기본) / planetary=레거시 유성(동결)")
    ap.add_argument("--mass", type=float, default=M_TOTAL_KG, help="설계질량 kg(사람 포함)")
    ap.add_argument("--mu", type=float, default=MU_TIRE, help="타이어-노면 마찰계수")
    ap.add_argument("--rear-frac", type=float, default=REAR_FRAC, help="후축(구동축) 하중분담")
    ap.add_argument("--module-policy", default=MODULE_POLICY, choices=["print", "std"])
    ap.add_argument("--module-step", type=float, default=MODULE_STEP,
                    help="print 정책 올림 그리드 mm (0.5 기본 / 0.25 도 가능)")
    a = ap.parse_args()
    sig, tau, br = pla_allowable(a.material, a.infill, a.orientation, a.layer, a.temp, a.duty)
    print(f"[강도] {a.material} 채움{a.infill*100:.0f}% {a.orientation} {a.layer}mm {a.temp:.0f}C {a.duty}"
          f" -> 굽힘 {sig:.1f}MPa (base{br['base']:.0f} x채움{br['k_infill']:.2f}"
          f" x방향{br['k_orient']:.2f} x층{br['k_layer']:.2f} x온도{br['k_temp']:.2f} x사용{br['k_duty']:.2f})")
    design(a.motor_torque, a.motor_rpm, a.top_kmh, a.wheel_dia, n_stages=a.stages,
           n_planet=a.planets, sigma_bend=sig, tau_shear=tau,
           practical=not a.equal_split, reducer=a.reducer, duty=a.duty,
           m_total_kg=a.mass, mu=a.mu, rear_frac=a.rear_frac,
           module_policy=a.module_policy, module_step=a.module_step)


if __name__ == "__main__":
    main()
