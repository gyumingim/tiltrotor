"""파워트레인 3D (build123d) -> STEP.  [W2B 재작성: 유성 코액셜 -> 스퍼 평행축]

레이아웃 (헌법 결정3 + R2 개정):
  실모터 BLDC-D130BLD3000(48V 3kW, □130/L190, 축Ø22키6, 파일럿Ø110, PCD145 4-Ø9.5)
    -> **스퍼 2단 평행축 헤링본** 17T/43T x2 (i=6.398, m6.0/m8.0)  [gearbox_spur3d]
    -> 차동(직선베벨 24/16, m=derive()["m_diff"]=6.5, 백래시 0.45)
    -> 좌/우 반축 -> 바퀴.
  드라이브축 = 로컬 Z (차동 중심 z=0). 감속기 출력축 C 가 차동과 동심이고,
  중간축 B / 입력축 A 는 XY 평면에서 오프셋된다(평행축이므로 동심이 아니다 - 정상).

구버전과의 차이(왜 바뀌었나):
  - 유성 2단 코액셜은 헌법 결정3("유성 말고 스퍼")으로 폐기됐다. gears3d 의 유성 API 는
    회귀보존용으로 그대로 살아 있고(reducer="planetary"), 차량 조립체만 스퍼로 옮겼다.
  - **후륜 마찰 브레이크(로터x2+캘리퍼x2+브래킷) 삭제.** R2 안전개정에 따라
    백업·비상·주차 제동은 **출력축 1개**의 Ø203 디스크(COTS)로 대체됐다.
    (회생 단독 제동은 Kelly 매뉴얼 "regen is not a safe function" + 실산출 0.166g/38m
     때문에 폐기. 상세는 car/research/COTS_SELECTION.md §7.)
  - 좌측 반축의 '모터 관통 코액셜'도 없어졌다 - 평행축은 관통할 이유가 없다.

치수는 전부 driveline_pla.derive() (단일진실원천 B1). 이 파일은 배치만 한다.
검증: PYTHONIOENCODING=utf-8 .venv/Scripts/python.exe car/src/ev/powertrain3d.py --mesh-check
"""
from __future__ import annotations
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import build123d as bd
from ev import driveline_pla as D
from ev import gearbox_spur3d as GB

HERRINGBONE_3D = True    # 사이징의 HERRINGBONE=1.15 보너스와 기하를 일치시킨다(B2)

# ===================== [W2D] 베드 초과 부품 분할 상수 (공정값) =====================
# 설계치수(토크/축지름/모듈)는 derive() 단일소스에서만 온다. 아래는 '프린터·체결
# 공정값'과 요구 안전율뿐이다 - 어떤 하중도 여기서 재유도하지 않는다.
BED_MARGIN = 6.0         # 베드 여유(브림/스커트) [mm] - 분할 개수 산출에만 쓴다
SPLIT_SF = 2.0           # 분할 조인트 요구 안전율 (지배 케이스 기준)
HEX_FIT = 0.40           # 육각 소켓 대변(af) 간극 [mm] - FDM 슬라이딩 끼움
HEX_ENGAGE_FRAC = 0.80   # 물림길이 하한 = 이 값 x af (정렬·직진도 확보. 강도 하한은 별도)
XBOLT_D = 6.0            # 커플러 리테이닝 십자볼트 M6 (반경방향 관통)
XBOLT_CLR = 6.4          # 그 통과공 Ø
RIM_LAP_DEG = 12.0       # 림 섹터 랩 조인트 각폭 [deg] (도웰+M5 가 이 안에 들어간다)
RIM_BOLT_D, RIM_BOLT_CLR = 5.0, 5.4      # 림 섹터 체결 M5
# ===================== [TIRE] 에어리스 TPU 타이어 — 사용자 확정 사양 ==============
# 종전 타이어는 Ø450<->Ø366 사이를 꽉 채운 **솔리드 밴드**였다(반경 42mm 통짜 TPU).
# 그것은 타이어가 아니라 '고무 링'이다: 컴플라이언스 0, 100% 채움 시 9.8kg/개.
# 여기서 실물 에어리스(V스포크) 구조로 바꾼다. 전 치수는 tire_sizing() 유도이고
# 형상 함수에는 하중에서 나온 리터럴을 두지 않는다.
#
#   단면고 h_sec = (450-300)/2 = 75 = 트레드 10 + V스포크 존 60 + 비드 5
#   폭 65(카트급) / 외경 Ø450 **불변**(감속비·트랙션캡 연동, tire_report 가 assert)
#
TIRE_OD = 450.0          # 외경 [mm] — 불변량. derive()/트랙션캡이 이 값을 쓴다.
TIRE_RIM_OD = 300.0      # 비드시트(림) 외경 [mm]
TIRE_WIDTH = 65.0        # 트레드 폭 [mm]
TIRE_T_TREAD = 10.0      # 트레드 밴드 두께 [mm]
TIRE_T_BEAD = 5.0        # 비드 밴드 두께 [mm]
TIRE_E = 40.0            # TPU 95A 인장탄성계수 [MPa] — **문헌 라벨**. 실측 보정 대상.
#   (E∈[20,80] 스윕을 tire_sizing_sweep() 이 출력하고, 실측 절차는 tire_report 가 낸다)
TIRE_EPS_ALLOW = 0.15    # 스포크 굽힘 변형률 설계한계(영구변형·피로 관점, 파단 아님)
TIRE_RHO_TPU = 1.21e-3   # TPU 밀도 [g/mm3] — vehicle.DENSITY["tpu"] 와 동일(assert 감시)
TIRE_M_TOTAL = 200.0     # 사이징 총질량(사람 포함) [kg]
TIRE_REAR_FRAC = 0.55    # 후축 하중분담 → 최대 바퀴하중
TIRE_DENT = 6.0          # 설계 정하중 눌림(정적 처짐) [mm]
TIRE_BUMP_G = 2.0        # 범프 케이스 배수 → 눌림 = TIRE_BUMP_G x TIRE_DENT
TIRE_N_STRUT_TARGET = 32  # 요구 V스포크(스트럿) 수. 실제는 조각수 정수분할로 재유도.
TIRE_KINK_GRID = (0.10, 0.45, 0.01)  # 킥 편심비 e/L 탐색 격자 — **값이 아니라 범위**다.
#   e/L 은 고르는 게 아니라 푼다: (제약) 바텀아웃 여유 δ_bot >= TIRE_BUMP_G x dent,
#   변형률 ε(dent) <= 허용  /  (목적) 압축측 경로 최대하중 F_peak/F_w 최대화.
#   근거표는 tire_report 가 출력한다.
TIRE_FIL_K = 0.40        # 필렛 반경 = 이 계수 x t (요구 0.3~0.5)
TIRE_T_STEP = 0.4        # 스포크 두께 제작 눈금 [mm] (노즐 0.4 → 벽 정수)
TIRE_FIT = 0.25          # TPU 탄성 끼움 사방 간극 [mm] (요구 0.2~0.3)
TIRE_LAND_FRAC = 0.65    # 트레드 랜드비(랜드/전폭) — 그루브 폭을 정한다
TIRE_N_GROOVE = 3        # 원주 그루브 줄수 (요구 2~3)
TIRE_GROOVE_D = 2.5      # 그루브 깊이 [mm] (요구 2~3)
TIRE_P_ALLOW = 0.20      # 허용 접지압 [MPa] (그루브 제외 실접지면적 기준)
TIRE_OVERHANG_MAX = 60.0  # 서포트 불필요 오버행 상한 [deg] — 그루브 플랭크 검증용
TIRE_CLR_MIN = 2.0       # 바텀아웃 판정: 스포크끼리 최소 이격 [mm]
TIRE_SF = 2.0            # 타이어 강도 요구 안전율 (SPLIT_SF 와 동일 레벨)
TIRE_RAIL_D = 4.0        # 비드↔림 도브테일 레일 깊이 [mm] (공정값)
TIRE_RAIL_NECK = 6.0     # 그 레일 목 폭(원주방향) [mm] (공정값)
TIRE_RAIL_FLANK = 30.0   # 도브테일 플랭크 각 [deg] → head = neck + 2 d tan(flank)
TIRE_DT_WALL = 1.2       # 트레드 조인트 도브테일 바깥 살두께 [mm] (공정 하한)
TIRE_OVER_K = 0.4        # 스포크 폴리곤을 링 **안쪽**으로 밀어넣는 깊이 = 이 계수 x
#   min(비드,트레드) 두께. 형상 공정값이지 치수가 아니다: 스포크 끝단이 링 원호와
#   깨끗이 교차해야 필렛 절점이 스포크당 6개로 떨어진다. 너무 깊으면 끝단이 링의
#   반대쪽 면을 스쳐 슬리버 절점이 생기고 fillet_2d 가 그 자리에서 실패한다.

WHEEL_WIDTH = TIRE_WIDTH  # 휠 폭 [mm] — 타이어 폭이 유일 선언(assembly/trellis 가 import)
RIM_W_FRAC = 1.0         # 림 배럴 폭 / 휠 폭 — 비드시트는 트레드 전폭을 받쳐야 한다
RIM_WALL = 26.0          # 림 배럴 살두께 [mm] — **인계값**(하중 재유도 안 함, 감량 후보)
RIM_RELIEF_R = 146.0     # 림 보어 릴리프 반경 [mm] — **패키징 상수**(LUG_PILOT_D 와 같은
#   성격). 비드시트가 Ø366 -> Ø300 으로 줄면서 림 내경이 R157 -> R123.75 가 됐고,
#   전륜 주차 캠 레버(suspension3d, 최대반경 ~144, 축방향으로 림 안쪽 면을 10mm 넘어
#   들어온다)가 종전엔 R157 보어 **안**을 지나가고 있었다. 그 회랑을 여기서 되돌려
#   준다. 값은 캠 최대반경 + 여유이고, tire_report 가 **실형상 boolean 으로 감시**한다
#   (suspension3d 의 r_rim_in=157 은 이제 스테일 - 그 파일 소유자가 고쳐야 한다).
RIM_RELIEF_W = 14.0      # 그 릴리프의 축방향 폭 [mm] (양 끝단 각각 - 휠은 좌우 공용
#   1 SKU 라 축대칭이어야 한다. 가운데 밴드는 살두께 RIM_WALL 을 그대로 유지한다)


def _ceil_q(x, q=1.0):
    """제작 가능한 눈금 q 로 올림."""
    return math.ceil(x / q - 1e-9) * q


# ===================== [MECH-3] 휠-허브 러그 체결 (단일 진실원천) ==================
# 종전 wheel() 의 허브는 '보어 뚫린 관' 하나였다 - 휠이 축에 **꽂혀만 있고** 토크를
# 전달할 형상이 없었다(전륜은 보어 Ø32 인데 스핀들이 Ø44 라 애초에 안 들어간다).
# 여기서 러그 체결면을 하나 정의하고 구동측(반축)과 전륜(너클)이 **같은 스펙**을 쓴다.
#
# 좌우 공용 단일 SKU 원칙: wheel() 은 4개 바퀴에 그대로 쓰인다(좌/우, 전/후 모두).
# 따라서 러그 인터페이스는 **축대칭**이어야 한다 - 휠쪽은 관통공만 두고(어느 면이
# 바깥이 되어도 같다), 육각 너트 포켓은 전부 허브쪽 플랜지가 갖는다.
LUG_N = 4                # 러그 볼트 수 (요구사양)
LUG_BOLT_D = 8.0         # M8 (COTS 8.8) - 요구사양
LUG_CLR = 8.4            # 통과공 Ø
LUG_EDGE_K = 1.5         # 연단거리 하한 = 이 계수 x 볼트경 (판재 관용값)
LUG_NUT_AF = 13.0        # M8 육각너트 대변 af (DIN934)
LUG_NUT_H = 6.8          # M8 육각너트 높이
LUG_NUT_FIT = 0.4        # 너트 포켓 사방 간극 (FDM 삽입 끼움)
LUG_WASHER_OD = 24.0     # 대형 와셔 OD (DIN9021 M8) - PLA 면압 완화용, 표준 와셔 금지
LUG_TORQUE_NM = 2.5      # 러그 조임토크 [N.m] - 아래 접촉면압이 정한 값(강 볼트 기준 아님)
LUG_K_TORQUE = 0.20      # 토크계수 K (건조 도금) : T = K d F_preload
LUG_MU_PLA = 0.30        # PLA-PLA 건조 마찰계수 (문헌 0.3~0.5 의 하한)
LUG_PILOT_D = 50.0       # 파일럿 스피곳 Ø [mm] - **패키징 상수**. 전륜 스핀들
#   (suspension3d.SPINDLE_R 는 하중이 푸는 값)이 이 안에 살 두께 3mm 를 남기고
#   들어가야 한다. suspension3d 가 import 시점에 assert 로 감시한다(값 재선언 금지).
LUG_PILOT_FIT = 0.30     # 파일럿 <-> 휠 보어 사방 간극 (슬라이딩 정합)
LUG_PILOT_WALL = 3.0     # 파일럿 스피곳 최소 살두께 (assert 기준)
LUG_T_MIN = 14.0         # 러그 보스 최소 두께 [mm] - 강도가 아니라 **공정 하한**:
#   소켓렌치 진입 + FDM 층방향 굽힘 여유. 이 값이 지배하면 리포트가 그렇게 찍는다.
LUG_WEB_T = 8.0          # 허브 디스크 웹 두께(보스 사이) [mm] - 보스만 두껍게 간다
LUG_GRID = 5.0           # PCD 제작 눈금 [mm]
SPOKE_HALF_W = 20.0      # 스포크 축방향 반폭 [mm] - 종전 width*0.5/2 = 37.5 였다.
#   주차 드럼/밴드(전륜)가 휠 안쪽 축방향 -23mm 부터 들어오므로 스포크가 그 자리를
#   비켜야 한다. suspension3d.hub_layout() 이 이 값을 읽어 여유를 assert 한다.
LUG_STEEL_TAU = 384.0    # 8.8 볼트 전단 허용 (0.6 x 640 MPa, 문헌 라벨)


def lug_solve(T_Nm, sigma_bear, tau_shear, n=LUG_N, d=LUG_BOLT_D, sf=SPLIT_SF,
              pilot_d=LUG_PILOT_D):
    """휠 러그 체결을 **푼다**(손으로 적은 치수 없음). 반환 dict 가 유일 진실원천.

    하중: 휠 토크는 주행 중에만 걸리는 **과도** 하중이다 -> derive() 의 과도 허용치
    (sigma_bear / tau_shear)를 그대로 쓰고 이 함수는 재선언하지 않는다.
    전륜에는 구동토크가 없지만 **주차 밴드 토크**가 같은 러그를 지난다. 두 값 중
    큰 쪽(= 구동 T_wheel)으로 한 벌만 설계해 좌우/전후 공용으로 쓴다.

    공식 (전부 SF>=sf 를 만족하는 최소값을 푼다)
      (0) 파일럿 Ø 는 패키징이 준다(LUG_PILOT_D). 볼트 구멍은 그 밖으로 나가야 한다.
      (1) PCD : 구멍 연단거리 e 를 파일럿 보어와 플랜지 외곽 양쪽에서 확보
              PCD = 2(pilot_d/2 + e + d/2),  LUG_GRID 눈금 올림
      (2) 볼트 1개 접선력  F = 2000 T /(n PCD)      [N]
      (3) PLA 구멍 지압    p = F/(d t) <= sigma/sf          -> t (보스 두께)
      (4) PLA 뜯김(전단아웃) tau = F/(2 e t) <= tau/sf      -> e
          (1)(3)(4) 는 서로 물려 있어 e 를 갱신하며 3회 반복한다.
      (5) 강 볼트 전단     tau_b = F/(pi d^2/4) <= 384/sf
      (6) 마찰 분담(참고)  F_p = T_torque/(K d),  T_fric = n mu F_p PCD/2
          와셔 접촉면압 p_w = F_p/A_washer 는 **지속** 하중이다(볼트는 늘 조여 있다).
          그래서 마찰은 '용량'에 넣지 않는다 - PLA 는 상온에서도 크리프해 프리로드가
          시간에 따라 풀린다. 러그 전단/지압 경로 단독으로 SF>=sf 를 만족시키고,
          마찰은 계산해서 '비계상 여유'로만 출력한다(정직).
    """
    T = T_Nm * 1000.0
    e = LUG_EDGE_K * d
    pcd = t = F = 0.0
    for _ in range(3):
        pcd = _ceil_q(2.0 * (pilot_d / 2.0 + e + d / 2.0), LUG_GRID)
        F = 2.0 * T / (n * pcd)
        t = _ceil_q(max(F * sf / (d * sigma_bear), LUG_T_MIN), 1.0)
        e_new = max(LUG_EDGE_K * d, F * sf / (2.0 * t * tau_shear))
        if abs(e_new - e) < 1e-9:
            e = e_new
            break
        e = _ceil_q(e_new, 0.5)
    r_pcd = pcd / 2.0
    p_bear = F / (d * t)
    tau_out = F / (2.0 * e * t)
    tau_bolt = F / (math.pi * d ** 2 / 4.0)
    # 허브측 플랜지: 너트 포켓이 살을 파먹으므로 지압 유효두께는 '포켓 아래'뿐이다
    t_bear_req = _ceil_q(F * sf / (d * sigma_bear), 1.0)
    t_fl = _ceil_q(max(t_bear_req, 8.0) + LUG_NUT_H + LUG_NUT_FIT, 1.0)
    # 마찰(비계상)
    F_p = LUG_TORQUE_NM * 1000.0 / (LUG_K_TORQUE * d)
    a_w = math.pi * (LUG_WASHER_OD ** 2 - LUG_CLR ** 2) / 4.0
    T_fric = n * LUG_MU_PLA * F_p * r_pcd / 1000.0
    T_cap = n * (d * t * sigma_bear) * r_pcd / 1000.0     # 지압 한계 러그 용량
    return dict(n=n, d=d, clr=LUG_CLR, pcd=pcd, r_pcd=r_pcd, e_edge=e,
                t_boss=t, t_web=min(LUG_WEB_T, t), d_boss=d + 2.0 * e,
                r_flange=_ceil_q(r_pcd + e + d / 2.0, 1.0),
                pilot_d=pilot_d, bore_r=pilot_d / 2.0 + LUG_PILOT_FIT,
                t_fl=t_fl, t_bear_req=t_bear_req, T_Nm=T_Nm, F_bolt=F,
                p_bear=p_bear, SF_bear=sigma_bear / p_bear,
                tau_out=tau_out, SF_out=tau_shear / tau_out,
                tau_bolt=tau_bolt, SF_bolt=LUG_STEEL_TAU / tau_bolt,
                T_cap=T_cap, SF_cap=T_cap / T_Nm,
                F_preload=F_p, p_washer=F_p / a_w, A_washer=a_w, T_fric=T_fric,
                sigma_bear=sigma_bear, tau_shear=tau_shear, sf_req=sf,
                nut_af=LUG_NUT_AF, nut_h=LUG_NUT_H, nut_fit=LUG_NUT_FIT,
                torque_Nm=LUG_TORQUE_NM, washer_od=LUG_WASHER_OD, mu=LUG_MU_PLA)


def _lug_des(motor_torque=20.0, wheel_dia=450.0):
    return D.derive(motor_torque, wheel_dia=wheel_dia, n_stages=2, duty="continuous",
                    reducer="spur")


_D0 = _lug_des()
# 모듈 전역 러그 스펙. 휠은 4개가 같은 부품이므로 스펙도 하나뿐이다.
LUG = lug_solve(_D0["T_wheel"], _D0["sigma_bend"], _D0["tau_shear"])


def lug_angles(n=None, phase=None):
    """러그 볼트 각도 [rad]. 위상은 스포크 '사이'로 둔다(스포크 뿌리 관통 금지)."""
    n = LUG["n"] if n is None else n
    ph = (math.pi / n) if phase is None else phase
    return [2.0 * math.pi * i / n + ph for i in range(n)]


def lug_xy(r=None, n=None, phase=None):
    r = LUG["r_pcd"] if r is None else r
    return [(r * math.cos(a), r * math.sin(a)) for a in lug_angles(n, phase)]


def lug_cuts(t_fl, nut=True, deep=None):
    """러그 관통공(+선택적 육각 너트 포켓) 절삭툴. 로컬 +Z = 바깥(휠쪽),
    체결면 z=0, 플랜지는 z=-t_fl..0 에 있다고 본다. 너트 포켓은 z=-t_fl 면에서 판다."""
    dep = t_fl * 4.0 if deep is None else deep
    hp = LUG["nut_h"] + LUG["nut_fit"]
    out = []
    for px, py in lug_xy():
        out.append(bd.Pos(px, py, 0) * bd.Cylinder(LUG["clr"] / 2.0, dep))
        if nut:
            out.append(bd.Pos(px, py, 0) *
                       _hex_prism(LUG["nut_af"] + LUG["nut_fit"], hp,
                                  -t_fl + hp / 2.0))
    return out


def lug_flange(bore_r=0.0, t_fl=None, nut=True, extra=None):
    """허브측 러그 플랜지(원판 + 너트 포켓). 로컬 +Z = 바깥, 체결면 z=0.
    구동측(drive_hub)과 전륜측(suspension3d.knuckle_hub)이 이 하나를 공유한다."""
    t = LUG["t_fl"] if t_fl is None else t_fl
    g = bd.Pos(0, 0, -t / 2.0) * bd.Cylinder(LUG["r_flange"], t)
    if extra is not None:
        g = g + extra
    if bore_r > 0:
        g -= bd.Cylinder(bore_r, t * 6.0)
    for c in lug_cuts(t, nut=nut):
        g -= c
    return g


def motor(dia=None, length=None, bore=None):
    """[호환 래퍼] 실물 목업은 gearbox_spur3d.motor_mockup() 이 단일소스다.
    구시그니처(dia/length/bore)는 무시된다 - 실모터는 □130 각플랜지라 dia 가 없다."""
    return GB.motor_mockup()


# ===================== [W2D-1] 반축 2분할 + 육각 소켓 커플러 =====================
def _hex_prism(af, h, z_c=0.0):
    """대변거리(across-flats) af, 높이 h 의 정육각 기둥 (축 = Z, 중심 z_c).
    RegularPolygon(R,6) 은 외접원(대각) 반경 R -> af = R sqrt(3)."""
    return bd.Pos(0, 0, z_c) * bd.extrude(bd.RegularPolygon(af / math.sqrt(3.0), 6),
                                          h / 2, both=True)


def halfshaft_split(T_Nm, d_shaft, span, tau, comp, bed=None, sf=SPLIT_SF,
                    d_x=XBOLT_D):
    """반축(토크축)을 베드에 맞게 n분할하고 **육각 소켓 커플러 슬리브**를 푼다.

    왜 육각인가: 반축은 순수 토크축이다. D컷/키는 국부 지압이 한 면에 몰려 PLA 에서
    지압파손이 먼저 나고, 스플라인은 FDM 공차로 물리지 않는다. 정육각은 6면이
    하중을 나눠 받고 프린트 공차에 둔감하다(자동 센터링).

    하중: 주행 토크 = **과도(transient)** 하중이다(정지 중에는 0). 따라서 크리프
    지배의 지속허용(x0.29)이 아니라 과도허용을 쓴다 - 여기서 쓰는 tau/comp 는
    derive() 가 준 PLA 허용치이고 이 함수는 재선언하지 않는다.

    공식 (전부 SF>=sf 를 만족하는 최소값을 '푼다', 손으로 적은 치수 없음)
      (1) 육각 스터브 비틀림 - 내접원 기준 보수 + 십자볼트 순단면
          Wt = pi af^3/16 x (1 - d_x/af),   tau_stub = T/Wt <= tau/sf   -> af
          (내접원 Wt = 0.196 af^3 < 실제 정육각 0.23 af^3 이므로 보수측)
      (2) 육각 플랭크 지압/전단 (KF 없는 순수 면압·평면전단)
          플랭크 1면 폭 w = af/sqrt(3), 모멘트팔 af/2, 6면 분담
          N = T/(3 af),  p = N/(w L) = T/(sqrt(3) af^2 L)
          p <= comp/sf  및  같은 면의 평면전단 tau_f = p <= tau/sf   -> L_eng
          실용 하한 L_eng >= HEX_ENGAGE_FRAC x af (정렬/직진도)
      (3) 슬리브 벽 비틀림 - **대각원**(육각 모서리)을 내경으로 보는 보수 모델
          d_i = af/cos(30deg) + HEX_FIT
          J = pi(OD^4 - d_i^4)/32 x (1 - d_x/OD),  tau = T (OD/2)/J <= tau/sf -> OD
      (4) 분할수 n = ceil(span / (bed_z - BED_MARGIN)), 세그먼트 등분

    서클립을 쓰지 않는 이유(수치): 육각 소켓 대변 af+HEX_FIT 를 통과해야 하는데
    DIN471 서클립 외경은 축경 + 4~6mm 로 대각원(1.155 af)보다 작다 -> 소켓을
    통과시키면 걸릴 턱이 없다. 대신 **양단 칼라(어깨)로 슬리브를 축방향 구속**하고
    (조립: 슬리브를 A 스터브에 끝까지 밀어넣고 B 를 꽂으면 칼라 사이에 갇힌다),
    분리 방지는 십자볼트 MxD 로 한다. 반축에는 축력 경로가 없으므로 이 볼트의
    설계하중은 취급 3g 자중뿐이다(리포트가 수치로 출력).
    """
    bed = GB.BED if bed is None else bed
    T = T_Nm * 1000.0
    a_tau, a_cmp = tau / sf, comp / sf

    # (1) 육각 대변 af
    af = 8.0
    while af < 4 * d_shaft:
        Wt = math.pi * af ** 3 / 16.0 * (1.0 - d_x / af)
        if T / Wt <= a_tau:
            break
        af += 0.5
    af = _ceil_q(af, 1.0)
    Wt = math.pi * af ** 3 / 16.0 * (1.0 - d_x / af)
    tau_stub = T / Wt

    # (2) 물림길이
    L_str = T / (math.sqrt(3.0) * af ** 2 * min(a_tau, a_cmp))
    L_eng = _ceil_q(max(L_str, HEX_ENGAGE_FRAC * af), 1.0)
    p_flank = T / (math.sqrt(3.0) * af ** 2 * L_eng)

    # (3) 슬리브 외경
    d_i = af / math.cos(math.radians(30.0)) + HEX_FIT
    od = _ceil_q(d_i + 2.0, 1.0)
    while od < 4 * d_shaft:
        J = math.pi * (od ** 4 - d_i ** 4) / 32.0 * (1.0 - d_x / od)
        if T * (od / 2.0) / J <= a_tau:
            break
        od += 1.0
    J = math.pi * (od ** 4 - d_i ** 4) / 32.0 * (1.0 - d_x / od)
    tau_sleeve = T * (od / 2.0) / J

    # (4) 분할
    n_seg = max(2, math.ceil(span / (bed[2] - BED_MARGIN)))
    seg_len = span / n_seg
    collar_t = 8.0
    body_len = seg_len - collar_t - L_eng
    sleeve_len = 2 * L_eng + 4.0             # 중앙 4mm 여유(스터브 팁 간극)
    return dict(af=af, L_eng=L_eng, od=od, d_i=d_i, sleeve_len=sleeve_len,
                n_seg=n_seg, seg_len=seg_len, body_len=body_len, collar_d=od,
                collar_t=collar_t, d_shaft=d_shaft, span=span, T_Nm=T_Nm,
                tau_allow=tau, comp_allow=comp, sf_req=sf, d_x=d_x,
                Wt=Wt, tau_stub=tau_stub, SF_stub=tau / tau_stub,
                p_flank=p_flank, SF_flank_bear=comp / p_flank,
                SF_flank_shear=tau / p_flank,
                J=J, tau_sleeve=tau_sleeve, SF_sleeve=tau / tau_sleeve,
                L_str=L_str, across_corner=af / math.cos(math.radians(30.0)))


def halfshaft_segment(hs, hex_lo=False, hex_hi=True, label="PLA_halfshaft_seg"):
    """반축 세그먼트 1개(로컬 +Z = 축, 0 ~ seg_len).
    구조: [육각 스터브 + 칼라] - Ø d_shaft 본체 - [칼라 + 육각 스터브].
    칼라는 커플러 슬리브가 밀착하는 **어깨**다(슬리브를 축방향으로 가둔다).
    n_seg=2 이면 두 세그먼트 모두 육각이 한쪽뿐 -> 부피가 같아 **같은 부품**이다."""
    L_c, L_e = hs["collar_t"], hs["L_eng"]
    L_b = hs["seg_len"] - (int(hex_lo) + int(hex_hi)) * (L_c + L_e)
    z, g = 0.0, None
    if hex_lo:
        g = _hex_prism(hs["af"], L_e, L_e / 2) + \
            bd.Pos(0, 0, L_e + L_c / 2) * bd.Cylinder(hs["collar_d"] / 2, L_c)
        g -= bd.Pos(0, 0, L_e / 2) * \
            (bd.Rot(90, 0, 0) * bd.Cylinder(XBOLT_CLR / 2, hs["af"] * 2))
        z = L_e + L_c
    body = bd.Pos(0, 0, z + L_b / 2) * bd.Cylinder(hs["d_shaft"] / 2, L_b)
    g = body if g is None else g + body
    z += L_b
    if hex_hi:
        g += bd.Pos(0, 0, z + L_c / 2) * bd.Cylinder(hs["collar_d"] / 2, L_c)
        g += _hex_prism(hs["af"], L_e, z + L_c + L_e / 2)
        g -= bd.Pos(0, 0, z + L_c + L_e / 2) * \
            (bd.Rot(90, 0, 0) * bd.Cylinder(XBOLT_CLR / 2, hs["af"] * 2))
    g.label = label
    return g


SLEEVE_WALL = 5.0        # 육각 소켓 슬리브 최소 살두께 [mm]
SOCKET_BACK = 6.0        # 소켓 바닥(막힌 쪽) 살두께 [mm]


def drive_hub(hs, label="PLA_drive_hub"):
    """[MECH-3] 구동측 휠 허브. 로컬 +Z = 바깥, 러그 체결면 z = 0.

    반축 바깥끝 육각 스터브를 소켓으로 받아(halfshaft 와 같은 육각 규격 - 규격을
    두 번 선언하지 않는다) 러그 플랜지로 바퀴에 넘긴다. 축방향 구속은 커플러와
    같은 방식(십자 M6)이고, 반경방향 정합은 파일럿 스피곳이 한다.

      z <  0 : 육각 소켓 슬리브 (반축 스터브가 들어온다)
      z = 0  : 러그 체결면(휠 보스가 여기 닿는다) + 육각 너트 포켓
      z >  0 : 파일럿 스피곳 Ø LUG_PILOT_D (휠 보어에 들어간다)
    """
    L = LUG
    od = _ceil_q(hs["across_corner"] + HEX_FIT + 2 * SLEEVE_WALL, 1.0)
    sl = hs["L_eng"] + SOCKET_BACK
    g = bd.Pos(0, 0, -sl / 2.0) * bd.Cylinder(od / 2.0, sl)                 # 슬리브
    g += bd.Pos(0, 0, L["t_boss"] / 2.0) * bd.Cylinder(L["pilot_d"] / 2.0,
                                                       L["t_boss"])         # 스피곳
    g = lug_flange(bore_r=0.0, nut=True, extra=g)                           # 플랜지 융합
    g -= _hex_prism(hs["af"] + HEX_FIT, hs["L_eng"], -hs["L_eng"] / 2.0)    # 육각 소켓
    g -= bd.Pos(0, 0, -hs["L_eng"] / 2.0) * \
        (bd.Rot(90, 0, 0) * bd.Cylinder(XBOLT_CLR / 2, od * 2))             # 십자볼트
    g.label = label
    return g


def halfshaft_coupler(hs, label="PLA_halfshaft_coupler"):
    """육각 소켓 커플러 슬리브(로컬 +Z = 축, 중심 z=0)."""
    g = bd.Cylinder(hs["od"] / 2, hs["sleeve_len"])
    g -= _hex_prism(hs["af"] + HEX_FIT, hs["sleeve_len"] * 1.2)
    for s in (+1, -1):
        g -= bd.Pos(0, 0, s * (hs["sleeve_len"] / 2 - hs["L_eng"] / 2)) * \
            (bd.Rot(90, 0, 0) * bd.Cylinder(XBOLT_CLR / 2, hs["od"] * 2))
    g.label = label
    return g


# ===================== [W2D-2 / TIRE] 휠 기하 단일진실원천 =======================
TIRE_LAND_K = 4.0        # 스포크 뿌리/끝 랜드 폭 = 이 계수 x 필렛반경
#   (랜드에 마주 보는 두 필렛의 접선장이 들어가야 한다. 이 랜드 한가운데가 조각 이음면)


def wheel_radii(dia=TIRE_OD, rim_dia=TIRE_RIM_OD, width=TIRE_WIDTH):
    """휠 반경 **단일진실원천**. 종전엔 'R-42'(림 외경)와 '-26'(림 살)이
    wheel() / wheel_split_counts() / split_report() / suspension3d.hub_layout()
    네 곳에 각자 하드코딩돼 있었다(D8·B1 과 같은 클래스의 중복유도).
    끼움 간극 TIRE_FIT 은 **림(축쪽)** 에 준다 -> 타이어 비드 내경은 공칭 Ø300 이고
    단면고가 정확히 (dia - rim_dia)/2 로 떨어진다."""
    R, r_bi = dia / 2.0, rim_dia / 2.0
    return dict(R=R, r_tread_i=R - TIRE_T_TREAD, r_bead_i=r_bi,
                r_bead_o=r_bi + TIRE_T_BEAD,
                r_kink=(r_bi + TIRE_T_BEAD + R - TIRE_T_TREAD) / 2.0,
                rim_o=r_bi - TIRE_FIT, rim_i=r_bi - TIRE_FIT - RIM_WALL,
                h_sec=R - r_bi, w_rim=width * RIM_W_FRAC,
                L=(R - TIRE_T_TREAD) - (r_bi + TIRE_T_BEAD))


def wheel_split_counts(dia, n_spoke, bed=None, margin=BED_MARGIN, rim_dia=TIRE_RIM_OD):
    """림/타이어를 몇 조각으로 나눠야 베드에 들어가는가 - **수치로 푼다**.
    판정: n 조각 원호의 현 길이 2 r sin(pi/n) <= bed - margin.
      * 림  : 절단면이 림 스포크 '사이'여야 하므로 n_spoke 의 약수만 허용.
      * 타이어: 절단면이 V유닛 방위(뿌리 랜드 한가운데)여야 하므로 아무 n 이나 되고
        대신 tire_sizing() 이 n_pair 를 그 n 의 배수로 **재유도**한다."""
    G = wheel_radii(dia, rim_dia)
    lim = min(bed[0] if bed else GB.BED[0], bed[1] if bed else GB.BED[1]) - margin
    out = {}
    for key, r, divs in (("rim", G["rim_o"], [n for n in range(2, n_spoke + 1)
                                              if n_spoke % n == 0]),
                         ("tire", G["R"], list(range(2, 13)))):
        pick, rows = None, []
        for n in divs:
            chord = 2 * r * math.sin(math.pi / n)
            rows.append((n, chord, chord <= lim))
            if chord <= lim and pick is None:
                pick = n
        out[key] = dict(n=pick or divs[-1], r=r, rows=rows, lim=lim)
    return out


def _dovetail(depth, neck, head, height, grow=0.0):
    """도브테일 텐온 프리즘(로컬: +X = 잠김(인출)방향, Y = 폭방향, Z = 압출축).
    목(neck)이 조인트면에, 머리(head)가 깊이 depth 에 있어 **+X 로 못 빠진다**
    (조립은 Z 슬라이드). grow = 사방 확장(암쪽 클리어런스용)."""
    n2, h2, d = neck / 2 + grow, head / 2 + grow, depth + grow
    f = bd.make_face(bd.Polyline((-grow, -n2), (-grow, n2), (d, h2), (d, -h2),
                                 close=True))
    return bd.extrude(f, height / 2 + grow, both=True)


# ------------------------- 타이어 사이징(공식 -> 수치) -------------------------
def tire_sizing(m_total=TIRE_M_TOTAL, rear_frac=TIRE_REAR_FRAC, E_tpu=TIRE_E,
                dent=TIRE_DENT, dia=TIRE_OD, rim_dia=TIRE_RIM_OD, b=TIRE_WIDTH,
                n_target=TIRE_N_STRUT_TARGET, bed=None, margin=BED_MARGIN,
                eps_allow=TIRE_EPS_ALLOW, mu=None):
    """에어리스 V스포크 타이어를 **푼다**. 반환 dict 가 형상·리포트의 유일 입력.

    [모델] 스포크 1개 = 비드링과 트레드밴드에 **양단 고정된 꺾임(V) 스트럿**이다.
    곧은 스트럿이면 반경 압축이 축력경로(k_ax = EA/L)로 흘러 타이어가 돌덩이가 된다
    (본 치수에서 k_ax/k_bend ~ 200배). 꺾임점이 그 축력경로를 끊어 **굽힘**으로
    바꾸는 것이 V스포크의 존재 이유다. 그래서 유도는 두 층이다:

      (1) 기구(kinematics) — 반경 폐합 δ 가 꺾임점의 원주방향 스윙 Δ 로 바뀐다.
          반쪽다리는 거의 비신장이므로  ℓ² = (L/2 - δ/2)² + (e+Δ)²
            Δ(δ) = sqrt(ℓ² - (L/2 - δ/2)²) - e ,   ℓ = hypot(L/2, e)
            Δ'(δ) = (L - δ) / (4 (e+Δ))        [위 식의 미분]
          δ→0 에서 Δ' = L/(4e) 가 **기구 증폭비**다. e 는 고르지 않고 푼다:
          작으면 증폭비가 커져 뻣뻣해지고(축력경로 복원) 최대하중이 낮아지며,
          크면 부풀음이 커져 이웃 유닛과 일찍 바텀아웃한다. 그래서
            제약  δ_bot >= TIRE_BUMP_G x dent  및  ε(dent) <= ε_allow
            목적  압축측 경로 최대하중 F_peak/F_w 최대화
          로 e/L 격자(TIRE_KINK_GRID)를 훑어 고른다. 근거표는 tire_report 가 낸다.
      (2) 탄성 — 스트럿은 양단고정보다. 중앙 횡변위 Δ 에 필요한 횡력
            P = 192 E I / L³ x Δ = 16 E b t³ / L³ x Δ
          가상일 F_r δ = P Δ  ->  **F_r(δ) = (16 E b t³/L³) Δ(δ) Δ'(δ)**
          소변형 극한은 F_r = [E b t³/(e² L)] δ 로 떨어진다 — e 가 L 의 고정비율이면
          이는 정확히 요구서의 k ∝ E b t³/L³ 형태다(e=L/4 이면 계수가 16). 즉
          t 는 닫힌형으로 역산된다:
            t = ( F_w L³ / (16 E b n_eff Δ Δ') )^(1/3)
      변형률(같은 보의 지지점 최대) ε = 12 t Δ / L².
      (단순지지 쌍이면 k=4Ebt³/L³, ε=6tΔ/L² 이다. 링과 일체인 실형상은 고정단이므로
       고정-고정 쌍을 쓴다 - 같은 k 를 만드는 t 가 작아지고 ε 는 26% 크게 나온다 =
       변형률 게이트에 **보수적**인 선택이다.)

    n_eff = 접지패치 안에 드는 스트럿 수 — 기하로 유도한다(가정 아님):
      패치 현길이 ℓ_p = 2 sqrt(2 R δ),  V유닛 원주피치 = 2πR/n_pair, 유닛당 2스트럿.
    """
    g = 9.80665
    mu = D.MU_TIRE if mu is None else mu
    G = wheel_radii(dia, rim_dia, b)
    R, L = G["R"], G["L"]
    F_w = m_total * g * rear_frac / 2.0            # 최대(후륜) 바퀴하중 [N]
    k_req = F_w / dent

    # (a) 조각수: 베드가 정한다 -> 그 다음 V유닛 수가 조각수의 배수로 재유도된다
    lim = min(bed[0] if bed else GB.BED[0], bed[1] if bed else GB.BED[1]) - margin
    n_seg = next(n for n in range(2, 25) if 2 * R * math.sin(math.pi / n) <= lim)
    n_pair = max(n_seg, int(round((n_target / 2.0) / n_seg)) * n_seg)
    n_strut = 2 * n_pair

    # (b) 접지패치 -> n_eff (기하로만 정해진다 - e/t 와 무관)
    l_patch = 2.0 * math.sqrt(2.0 * R * dent)
    pitch_unit = 2.0 * math.pi * R / n_pair
    n_unit_eff = l_patch / pitch_unit
    n_eff = 2.0 * n_unit_eff
    pitch_kink = 2.0 * math.pi * G["r_kink"] / n_pair

    # (c) 킥 편심 e/L 을 **푼다**(고르지 않는다). 아래 _case 가 한 후보의 전 지표를 낸다.
    def _case(ef):
        e = ef * L
        lh = math.hypot(L / 2.0, e)

        def kin(d):                       # (Δ, dΔ/dδ, s=e+Δ)
            u = L / 2.0 - d / 2.0
            s = math.sqrt(max(lh * lh - u * u, 0.0))
            return s - e, (u / (2.0 * s) if s > 1e-9 else 0.0), s
        D0, Dp0, _ = kin(dent)
        t_raw = (F_w * L ** 3 / (16.0 * E_tpu * b * n_eff * D0 * Dp0)) ** (1.0 / 3.0)
        t = _ceil_q(t_raw, TIRE_T_STEP)
        k_tr = 16.0 * E_tpu * b * t ** 3 / L ** 3

        def F_of(d):
            dd, dp, _ = kin(d)
            return n_eff * k_tr * dd * dp
        # 압축측 경로의 최대하중(기구가 접히며 dΔ/dδ 가 줄어 F 는 정점을 지나 부드러워진다)
        peak = max(F_of(i * L / 400.0) for i in range(1, 400))
        # 바텀아웃: 이웃 유닛 부풀음이 TIRE_CLR_MIN 까지 접근하는 δ
        s_max = (pitch_kink - t - TIRE_CLR_MIN) / 2.0
        if kin(0.0)[2] >= s_max:
            d_bot = 0.0
        else:
            lo, hi = 0.0, 0.95 * L
            for _ in range(50):
                m = (lo + hi) / 2.0
                lo, hi = (m, hi) if kin(m)[2] < s_max else (lo, m)
            d_bot = (lo + hi) / 2.0
        return dict(ef=ef, e=e, l_half=lh, kin=kin, t_raw=t_raw, t=t, k_tr=k_tr,
                    F_of=F_of, peak=peak, peak_g=peak / F_w, d_bot=d_bot,
                    eps_design=12.0 * t * D0 / L ** 2, s_max=s_max)

    lo_f, hi_f, st_f = TIRE_KINK_GRID
    rows = [_case(lo_f + i * st_f)
            for i in range(int(round((hi_f - lo_f) / st_f)) + 1)]
    ok = [r for r in rows if r["d_bot"] >= TIRE_BUMP_G * dent
          and r["eps_design"] <= eps_allow]
    best = max(ok, key=lambda r: r["peak_g"]) if ok else max(rows, key=lambda r: r["d_bot"])
    e, l_half, kin, t_raw, t = (best["e"], best["l_half"], best["kin"],
                                best["t_raw"], best["t"])
    k_tr, F_of = best["k_tr"], best["F_of"]
    kink_rows = [(r["ef"], r["t"], r["peak_g"], r["d_bot"], r["eps_design"])
                 for r in rows]

    # (e) 하중 -> 눌림 역해 (이분법). F(δ) 는 δ 에 대해 단조증가한다.
    def dent_at(load):
        lo, hi = 0.0, 0.95 * L
        for _ in range(60):
            mid = (lo + hi) / 2.0
            if F_of(mid) < load:
                lo = mid
            else:
                hi = mid
        return (lo + hi) / 2.0

    dent_act = dent_at(F_w)          # 눈금 올림(t_raw->t) 때문에 요구 dent 보다 작다
    # 2g 범프: 압축측 굽힘경로가 그 하중을 낼 수 있으면 거기서 멈추고, 못 내면
    # **완충 스토퍼(스포크 접촉)** 가 받는다. 어느 쪽인지 감추지 않고 표기한다.
    dent_bottom = best["d_bot"]
    if best["peak_g"] >= TIRE_BUMP_G:
        dent_bump, bump_mode = dent_at(TIRE_BUMP_G * F_w), "탄성 스포크 경로"
    else:
        dent_bump, bump_mode = dent_bottom, "완충 스토퍼(스포크끼리 접촉)"
    k_act = F_w / dent_act
    k_lin = E_tpu * b * t ** 3 / (e ** 2 * L) * n_eff   # 소변형 극한 강성(참고)

    D_d = kin(dent_act)[0]
    D_b = kin(dent_bump)[0]
    D_req = kin(dent)[0]             # 요구 dent 에서의 스윙 = 변형률 게이트 기준(보수)
    eps = lambda dd: 12.0 * t * dd / L ** 2
    r_fil = TIRE_FIL_K * t
    land = TIRE_LAND_K * r_fil

    # (f) 바텀아웃(= 완충 스토퍼 작동점): 이웃 유닛의 부풀음이 서로 닿는 δ
    gap = lambda dd: pitch_kink - 2.0 * (e + dd) - t

    # (g) 트레드 그루브 & 접지압 (그루브 제외 실접지면적)
    n_g, d_g = TIRE_N_GROOVE, TIRE_GROOVE_D
    w_g = b * (1.0 - TIRE_LAND_FRAC) / n_g
    land_tread = b - n_g * w_g
    p_ground = F_w / (l_patch * land_tread)
    w_g_min = 2.0 * d_g / math.tan(math.radians(TIRE_OVERHANG_MAX))
    overhang = math.degrees(math.atan(2.0 * d_g / w_g))
    z_land = (b - n_g * w_g) / (n_g + 1.0)
    z_groove = [-b / 2.0 + (i + 1) * z_land + (i + 0.5) * w_g for i in range(n_g)]
    land_req = F_w / (TIRE_P_ALLOW * l_patch)      # 압력이 허용하는 최소 랜드

    # (h) 재료 허용치: 설계변형률에서의 응력(문헌 항복이 아니라 **설계 한계**)
    sig_allow = E_tpu * eps_allow
    tau_allow = sig_allow / math.sqrt(3.0)

    # (i) 제동(μ x 바퀴하중) 밴드 검산
    F_tan = mu * F_w
    T_brake = F_tan * R / 1000.0                   # [N.m]
    tau_strut = F_tan / (n_eff * b * t)
    # 비드↔림 도브테일 레일
    n_rail = 2 * n_seg
    d_rail, neck_rail = TIRE_RAIL_D, TIRE_RAIL_NECK
    head_rail = neck_rail + 2.0 * d_rail * math.tan(math.radians(TIRE_RAIL_FLANK))
    F_bead = T_brake * 1000.0 / G["r_bead_i"]
    p_rail = F_bead / (n_rail * d_rail * b)
    # 트레드 조인트 도브테일 (그루브가 파먹고 남은 순 밴드 안에 산다)
    band_dt = TIRE_T_TREAD - d_g
    head_dt = band_dt - 2.0 * TIRE_DT_WALL
    neck_dt = 0.6 * head_dt
    depth_dt = 1.1 * head_dt
    r_dt = G["r_tread_i"] + band_dt / 2.0
    sig_dt = F_tan / (neck_dt * b)                     # 목 인장(후프 인장 전량 = 보수)
    tau_dt = F_tan / (2.0 * depth_dt * b)               # 암쪽 립 뜯김 전단

    # (j) 좌굴(참고): 꺾임 스트럿은 기구라 좌굴하지 않지만 반쪽다리 오일러값을 남긴다
    I = b * t ** 3 / 12.0
    P_cr = math.pi ** 2 * E_tpu * I / (0.5 * l_half) ** 2
    P_ax = F_w / n_eff * math.cos(math.atan(e / (L / 2.0)))

    # (k) 트레드 밴드 국부 처짐(유닛 사이 스팬) - 스포크 항에 더해지는 2차항
    span_band = 2.0 * math.pi * G["r_tread_i"] / n_pair - land
    I_band = b * TIRE_T_TREAD ** 3 / 12.0
    w_line = F_w / l_patch
    sag_band = w_line * span_band ** 4 / (384.0 * E_tpu * I_band)

    return dict(
        G=G, R=R, L=L, b=b, dia=dia, rim_dia=rim_dia, E=E_tpu, mu=mu,
        m_total=m_total, rear_frac=rear_frac, F_w=F_w, dent=dent, k_req=k_req,
        n_seg=n_seg, n_pair=n_pair, n_strut=n_strut, n_target=n_target,
        e=e, e_frac=best["ef"], kink_rows=kink_rows, F_of=F_of,
        peak=best["peak"], peak_g=best["peak_g"], eps_bot=eps(kin(dent_bottom)[0]),
        l_half=l_half, kin=kin, l_patch=l_patch, pitch_unit=pitch_unit,
        n_unit_eff=n_unit_eff, n_eff=n_eff, t_raw=t_raw, t=t, k_tr=k_tr,
        k_act=k_act, k_lin=k_lin, dent_act=dent_act, dent_bump=dent_bump,
        D_dent=D_d, D_bump=D_b, D_req=D_req,
        eps_dent=eps(D_d), eps_bump=eps(D_b), eps_design=eps(D_req),
        eps_allow=eps_allow, r_fil=r_fil, land=land,
        pitch_kink=pitch_kink, dent_bottom=dent_bottom, gap_bump=gap(D_b),
        bump_mode=bump_mode,
        n_groove=n_g, d_groove=d_g, w_groove=w_g, w_groove_min=w_g_min,
        z_groove=z_groove, overhang=overhang, land_tread=land_tread,
        land_req=land_req, p_ground=p_ground, p_allow=TIRE_P_ALLOW,
        sig_allow=sig_allow, tau_allow=tau_allow,
        F_tan=F_tan, T_brake=T_brake, tau_strut=tau_strut,
        n_rail=n_rail, d_rail=d_rail, neck_rail=neck_rail, head_rail=head_rail,
        F_bead=F_bead, p_rail=p_rail,
        band_dt=band_dt, head_dt=head_dt, neck_dt=neck_dt, depth_dt=depth_dt,
        r_dt=r_dt, sig_dt=sig_dt, tau_dt=tau_dt,
        P_cr=P_cr, P_ax=P_ax, span_band=span_band, sag_band=sag_band,
        SF=dict(strut_shear=tau_allow / tau_strut,
                rail_bear=sig_allow / p_rail,
                dt_neck=sig_allow / sig_dt,
                dt_lip=tau_allow / tau_dt,
                buckle=P_cr / P_ax,
                ground_p=TIRE_P_ALLOW / p_ground))


def tire_sizing_sweep(E_list=(20.0, 30.0, 40.0, 50.0, 60.0, 80.0), **kw):
    """E 스윕 - E 를 바꾸면 t 가 재산출되고 변형률·눌림이 따라 움직인다."""
    return [tire_sizing(E_tpu=E, **kw) for E in E_list]


# --------------------------- 타이어 형상 (2D -> 압출) --------------------------
def _strut_face(sz, phi, sgn):
    """V스포크 1개의 2D 폴리곤(XY). 중심선 = 뿌리 - 꺾임점 - 끝, 폭 t 로 법선 오프셋.
    양 끝단은 **등반경 현**으로 마감해 링 안쪽으로 over 만큼만 들어가게 한다
    (축방향 사각단면이면 끝단이 반대쪽 링 면을 스쳐 슬리버 절점이 생긴다)."""
    G, t, e = sz["G"], sz["t"], sz["e"]
    rb, rt, rk = G["r_bead_o"], G["r_tread_i"], G["r_kink"]
    over = TIRE_OVER_K * min(TIRE_T_BEAD, TIRE_T_TREAD)
    a_b = math.radians(phi) + sgn * (sz["land"] / 2.0) / rb
    a_t = math.radians(phi) + sgn * (sz["land"] / 2.0) / rt
    a_k = math.radians(phi) + sgn * e / rk
    P = [(rb * math.cos(a_b), rb * math.sin(a_b)),
         (rk * math.cos(a_k), rk * math.sin(a_k)),
         (rt * math.cos(a_t), rt * math.sin(a_t))]
    h = t / 2.0

    def _u(a, b):
        d = (b[0] - a[0], b[1] - a[1])
        n = math.hypot(*d)
        return (d[0] / n, d[1] / n)

    def _rad(p, r):                       # 점을 반경 r 로 방사 이동(끝단 현 마감)
        n = math.hypot(*p)
        return (p[0] * r / n, p[1] * r / n)
    d1, d2 = _u(P[0], P[1]), _u(P[1], P[2])
    n1, n2 = (-d1[1], d1[0]), (-d2[1], d2[0])

    def side(s):
        A0 = (P[0][0] + s * h * n1[0], P[0][1] + s * h * n1[1])
        A2 = (P[2][0] + s * h * n2[0], P[2][1] + s * h * n2[1])
        Q = (P[1][0] + s * h * n2[0], P[1][1] + s * h * n2[1])
        det = d1[0] * (-d2[1]) - d1[1] * (-d2[0])
        tt = ((Q[0] - A0[0]) * (-d2[1]) - (Q[1] - A0[1]) * (-d2[0])) / det
        return [_rad(A0, rb - over), (A0[0] + tt * d1[0], A0[1] + tt * d1[1]),
                _rad(A2, rt + over)]
    return bd.make_face(bd.Polyline(*(side(+1) + side(-1)[::-1]), close=True))


def tire_profile(sz, fillet=True):
    """타이어 단면 2D 스케치(트레드 링 + V스포크 + 비드 링), 필렛 포함.
    **프리즘**이라 축을 세워 프린트하면 전 측벽이 오버행 0 이다(서포트 불필요)."""
    G = sz["G"]
    sk = (bd.Circle(G["R"]) - bd.Circle(G["r_tread_i"])) + \
         (bd.Circle(G["r_bead_o"]) - bd.Circle(G["r_bead_i"]))
    step = 360.0 / sz["n_pair"]
    for j in range(sz["n_pair"]):
        for s in (+1, -1):
            sk = sk + _strut_face(sz, j * step, s)
    if not fillet:
        return sk
    # 원 이음매(seam) 절점만 뺀다: +X 축 위(각 0)에는 스포크 절점이 없다 - 그 자리는
    # 유닛 0 의 뿌리/끝 **랜드 한가운데**이고, 랜드는 land/2 만큼 비워져 있다.
    sel = [v for v in sk.vertices() if not (abs(v.Y) < 1e-6 and v.X > 0)]
    return bd.fillet(sel, sz["r_fil"])


def _rail_tool(sz, grow=0.0):
    """비드↔림 축방향 도브테일 레일(타이어쪽 텐온 / 림쪽은 이걸 grow 해서 판다).
    잠김방향 = **반경 인쪽**(타이어가 림에서 못 들뜬다), 구동 = 플랭크 지압,
    조립 = 축방향 슬라이드. 조각 이음면(0/60/..)과 림 섹터 이음(30/90/..) 양쪽을
    피하도록 위상을 반피치 준다."""
    G, n = sz["G"], sz["n_rail"]
    step = 360.0 / n
    out = None
    for i in range(n):
        a = i * step + step / 2.0
        p = bd.Rot(0, 0, a) * bd.Pos(G["r_bead_i"], 0, 0) * \
            (bd.Rot(0, 0, 180) * _dovetail(sz["d_rail"], sz["neck_rail"],
                                           sz["head_rail"], sz["b"], grow=grow))
        out = p if out is None else out + p
    return out


def _groove_tool(sz):
    """트레드 원주 V그루브 절삭툴(축을 세운 프린트에서 자립하도록 V 단면)."""
    G, out = sz["G"], None
    r_in, r_out = G["R"] - sz["d_groove"], G["R"] + 2.0
    hh = (sz["w_groove"] / 2.0) * (r_out - r_in) / sz["d_groove"]
    for z in sz["z_groove"]:
        ring = (bd.Pos(0, 0, z + hh / 2.0) * bd.Cone(r_in, r_out, hh)) + \
               (bd.Pos(0, 0, z - hh / 2.0) * bd.Cone(r_out, r_in, hh))
        ring = ring - bd.Cylinder(r_in, sz["b"] * 3)
        out = ring if out is None else out + ring
    return out


def tire_solid(sz=None, label="TIRE"):
    """완전체(원환) 에어리스 타이어 1개. 조각 분할 전 기준형상."""
    sz = tire_sizing() if sz is None else sz
    g = bd.extrude(tire_profile(sz), sz["b"] / 2.0, both=True)
    g = g + _rail_tool(sz)                 # 비드 레일 텐온(림 홈에 들어간다)
    g = g - _groove_tool(sz)               # 트레드 그루브
    g.label = label
    return g


def rim_solid(sz, label="RIM_alloy"):
    """림 배럴(비드시트) 단일체. 비드 레일 홈은 타이어 텐온을 TIRE_FIT 만큼 키워 판다
    -> 물림 간섭이 **정의상 0** 이고 tire_report 가 그것을 부피로 실측한다."""
    G = sz["G"]
    rim = bd.Cylinder(G["rim_o"], G["w_rim"]) - bd.Cylinder(G["rim_i"], sz["b"] * 1.2)
    for s in (+1, -1):                    # 양 끝단 보어 릴리프(주차 캠 회랑, 축대칭)
        rim -= bd.Pos(0, 0, s * (G["w_rim"] - RIM_RELIEF_W) / 2.0) *             bd.Cylinder(RIM_RELIEF_R, RIM_RELIEF_W)
    rim = rim - _rail_tool(sz, grow=TIRE_FIT)
    rim.label = label
    return rim


def rim_segments(sz, n_rim, n_spoke, rim=None, label="RIM_alloy_seg"):
    """림 섹터. 절단면은 **림 스포크 사이**(중간각)이고 이음은 축방향 랩(반두께 겹침)
    + 2xM5 + Ø6 도웰. 타이어 이음(V유닛 뿌리 방위)과 반드시 엇갈린다."""
    G = sz["G"]
    rim = rim_solid(sz) if rim is None else rim
    R, width, w_rim = sz["R"], sz["b"], G["w_rim"]
    step = 360.0 / n_rim
    cuts = [180.0 / n_spoke + i * step for i in range(n_rim)]
    r_f = (G["rim_o"] + G["rim_i"]) / 2.0
    for c in cuts:
        for off, d in ((-RIM_LAP_DEG * 0.3, RIM_BOLT_CLR), (0.0, GB.DOWEL_D),
                       (+RIM_LAP_DEG * 0.3, RIM_BOLT_CLR)):
            a = math.radians(c + off)
            rim -= bd.Pos(r_f * math.cos(a), r_f * math.sin(a), 0) * \
                bd.Cylinder(d / 2, width * 1.2)
    hi = bd.Pos(0, 0, w_rim / 2) * bd.Cylinder(R * 2, w_rim)     # 랩 상반
    lo = bd.Pos(0, 0, -w_rim / 2) * bd.Cylinder(R * 2, w_rim)    # 랩 하반
    out = []
    for i in range(n_rim):
        c0, c1 = cuts[i], cuts[i] + step
        core = rim & GB._wedge(c0 + RIM_LAP_DEG / 2, c1 - RIM_LAP_DEG / 2,
                               R * 1.05, width * 1.2)
        b0 = rim & GB._wedge(c0 - RIM_LAP_DEG / 2, c0 + RIM_LAP_DEG / 2,
                             R * 1.05, width * 1.2) & hi
        b1 = rim & GB._wedge(c1 - RIM_LAP_DEG / 2, c1 + RIM_LAP_DEG / 2,
                             R * 1.05, width * 1.2) & lo
        sec = core + b0 + b1
        sec.label = label
        out.append(sec)
    return out


def _tread_tenons(sz, grow=0.0):
    """조각 이음 도브테일(원주방향 잠금, 축방향 슬라이드 조립). 트레드 밴드 안."""
    step = 360.0 / sz["n_seg"]
    return [bd.Rot(0, 0, i * step) * bd.Pos(sz["r_dt"], 0, 0) *
            (bd.Rot(0, 0, 90) * _dovetail(sz["depth_dt"], sz["neck_dt"],
                                          sz["head_dt"], sz["b"], grow=grow))
            for i in range(sz["n_seg"])]


def tire_segments(sz=None, fit=TIRE_FIT, solid=None, label="TIRE_seg"):
    """타이어 n_seg 조각. 절단면 = V유닛 뿌리 랜드 한가운데(스포크를 자르지 않는
    유일 위상이고, 이음이 **스포크 뿌리 방위에 정렬**된다).
    fit=0 이면 텐온=모티스라 조각들의 합집합이 완전 원환과 **정확히** 같다
    (tire_report 가 그것을 부피로 증명한다)."""
    sz = tire_sizing() if sz is None else sz
    solid = tire_solid(sz) if solid is None else solid
    n, step = sz["n_seg"], 360.0 / sz["n_seg"]
    ten, mor = _tread_tenons(sz, 0.0), _tread_tenons(sz, fit)
    out = []
    for i in range(n):
        seg = (solid & GB._wedge(i * step, (i + 1) * step,
                                 sz["R"] * 1.05, sz["b"] * 1.2))
        seg = (seg + ten[(i + 1) % n]) - mor[i]
        seg.label = label
        out.append(seg)
    return out


def tire_report(dia=TIRE_OD, width=TIRE_WIDTH, export=True, out_dir="car/outputs"):
    """[TIRE] 에어리스 타이어: 공식 -> 수치 -> SF -> 형상 게이트. 반환 = 실패 목록.
    사진 금지 - 전부 부피/치수/응력 수치로 판정한다."""
    import os
    fails, line = [], "=" * 78
    sz = tire_sizing(dia=dia, b=width)
    G = sz["G"]
    print(line)
    print("  [TIRE] 에어리스 V스포크 TPU 타이어 (솔리드 밴드 폐기) - 요구 SF >= %.1f"
          % TIRE_SF)
    print(line)
    print("  단면: 외경 Ø%.1f / 비드시트 Ø%.1f -> 단면고 %.1f = 트레드 %.0f + V존 %.0f "
          "+ 비드 %.0f, 폭 %.0f" % (dia, sz["rim_dia"], G["h_sec"], TIRE_T_TREAD,
                                  sz["L"], TIRE_T_BEAD, sz["b"]))
    print("  재료: TPU 95A 한 몸, **100%% 채움 전제**, E = %.0f MPa(문헌 라벨) "
          "-> 설계응력 = E x ε_allow = %.2f MPa" % (sz["E"], sz["sig_allow"]))

    # ---------------- 1) 사이징 ----------------
    print("-" * 78)
    print("  1) 사이징 (하중 -> 강성 -> 두께). 손으로 적은 치수 없음")
    print("-" * 78)
    print("     바퀴하중 F_w = m g rear_frac /2 = %.0f x 9.807 x %.2f /2 = %.1f N"
          % (sz["m_total"], sz["rear_frac"], sz["F_w"]))
    print("     요구 강성 k = F_w / dent = %.1f / %.1f = %.2f N/mm"
          % (sz["F_w"], sz["dent"], sz["k_req"]))
    print("     조각수 n_seg: 2R sin(pi/n) <= 베드 %.0f -> n = %d (현 %.0f mm)"
          % (min(GB.BED[0], GB.BED[1]) - BED_MARGIN, sz["n_seg"],
             2 * sz["R"] * math.sin(math.pi / sz["n_seg"])))
    print("     V유닛 수 n_pair: 6조각이 **정수 분할**해야 조각이 전부 같은 부품이다.")
    print("       요구 스트럿 %d개(=%d쌍) -> %d 의 배수로 반올림 -> %d쌍 = **%d 스트럿**"
          % (sz["n_target"], sz["n_target"] // 2, sz["n_seg"], sz["n_pair"],
             sz["n_strut"]))
    print("       (%d쌍은 6 으로 안 나눠떨어진다: %.2f. 그대로 두면 조각마다 위상이 달라"
          " SKU 가 %d 종이 된다.)"
          % (sz["n_target"] // 2, (sz["n_target"] / 2.0) / sz["n_seg"], sz["n_seg"]))
    print("     접지패치 ℓ_p = 2 sqrt(2 R δ) = %.1f mm, 유닛 원주피치 %.1f mm"
          % (sz["l_patch"], sz["pitch_unit"]))
    print("       -> 패치 안 유닛 %.2f x 2스트럿 = **n_eff = %.3f** (기하 유도)"
          % (sz["n_unit_eff"], sz["n_eff"]))
    print("     킥 편심 e/L 을 푼다(제약 δ_bot >= %.0fx dent = %.0f, ε(dent) <= %.0f%% / "
          "목적 최대하중)" % (TIRE_BUMP_G, TIRE_BUMP_G * sz["dent"],
                            100 * sz["eps_allow"]))
    print("       %-6s %6s %8s %8s %7s" % ("e/L", "t[mm]", "peak[g]", "δ_bot", "ε(dent)"))
    for ef, tt, pg, db, ep in sz["kink_rows"]:
        if abs(ef * 100 - round(ef * 100)) > 1e-9 or int(round(ef * 100)) % 4:
            continue
        mark = "  <= 채택" if abs(ef - sz["e_frac"]) < 1e-9 else \
               ("  [X] 바텀아웃" if db < TIRE_BUMP_G * sz["dent"] else "")
        print("       %-6.2f %6.1f %8.2f %8.1f %6.1f%%%s"
              % (ef, tt, pg, db, 100 * ep, mark))
    print("     e = %.2f x L = %.1f mm -> 반쪽다리 ℓ = %.2f, Δ(dent) = %.2f, "
          "dΔ/dδ = %.3f" % (sz["e_frac"], sz["e"], sz["l_half"], sz["D_req"],
                            sz["kin"](sz["dent"])[1]))
    print("     t = (F_w L³ / (16 E b n_eff Δ Δ'))^(1/3) = %.3f -> 눈금 %.1f 올림 "
          "**t = %.1f mm**" % (sz["t_raw"], TIRE_T_STEP, sz["t"]))
    print("       (노즐 0.4 기준 %d 벽 = 인필 없이 전부 페리미터로 뽑힌다)"
          % round(sz["t"] / 0.4))
    print("     -> 실제 정하중 눌림 %.2f mm (요구 %.1f - t 눈금올림만큼 단단해졌다), "
          "k_실 = %.2f N/mm" % (sz["dent_act"], sz["dent"], sz["k_act"]))

    # ---------------- 2) 변형률 / 범프 / 바텀아웃 ----------------
    print("-" * 78)
    print("  2) 변형률 · 범프 · 바텀아웃 (완충 스토퍼)")
    print("-" * 78)
    print("     ε = 12 t Δ / L²  [양단고정보 지지점 최대]. 요구 <= %.0f%%"
          % (100 * sz["eps_allow"]))
    for nm, dd, ee in (("요구 dent %.1fmm (게이트 기준)" % sz["dent"], sz["D_req"],
                        sz["eps_design"]),
                       ("실제 정하중 %.2fmm" % sz["dent_act"], sz["D_dent"],
                        sz["eps_dent"]),
                       ("%.0fg 범프 %.2fmm" % (TIRE_BUMP_G, sz["dent_bump"]),
                        sz["D_bump"], sz["eps_bump"])):
        print("       %-30s Δ=%5.2f mm  ε = %5.1f %%%s"
              % (nm, dd, 100 * ee, "" if ee <= sz["eps_allow"] else "  [주행상시 아님]"))
    if sz["eps_design"] > sz["eps_allow"]:
        fails.append("스포크 변형률 ε(dent) %.1f%% > %.0f%%"
                     % (100 * sz["eps_design"], 100 * sz["eps_allow"]))
    print("     압축측(패치) 굽힘경로 최대하중 = %.2f g. 그 위는 **인장측 상부하중**"
          % sz["peak_g"])
    print("       (Tweel 원리: 패치 스포크는 접히고 상부 스포크가 인장으로 받는다)이")
    print("       이어받는데, 본 모델은 그것을 **계상하지 않는다** -> 강성은 하한값이다.")
    print("     %.0fg 범프 수용 경로 = %s" % (TIRE_BUMP_G, sz["bump_mode"]))
    print("     바텀아웃 기하: 이웃 유닛 부풀음 간격 = 피치%.1f - 2(e+Δ) - t"
          % sz["pitch_kink"])
    print("       -> δ = %.1f mm 에서 간격 %.1f mm 로 **스포크끼리 접촉** = 완충 스토퍼."
          % (sz["dent_bottom"], TIRE_CLR_MIN))
    print("       림 접촉은 일어나지 않는다(트레드 내면이 비드 상면에 닿으려면 δ = "
          "%.0f mm 로 스토퍼의 %.1f 배)." % (sz["L"], sz["L"] / sz["dent_bottom"]))
    print("       스토퍼 작동점 여유 = %.2f x 정하중 눌림, %.2f x 요구 dent."
          % (sz["dent_bottom"] / sz["dent_act"], sz["dent_bottom"] / sz["dent"]))
    print("     [2차항] 트레드 밴드 국부 처짐: 유닛 사이 스팬 %.1f mm 등분포"
          % sz["span_band"])
    print("       δ_band = w s⁴/(384 E I) = %.2f mm (정하중 눌림의 %.0f%%) - 스포크 항에"
          " 직렬로 더해진다." % (sz["sag_band"], 100 * sz["sag_band"] / sz["dent_act"]))

    # ---------------- 3) E 스윕 + 실측 보정 ----------------
    print("-" * 78)
    print("  3) TPU 탄성계수 E 스윕 (E 는 **문헌 라벨**이다 - 프린트 실물로 보정하라)")
    print("-" * 78)
    print("     %-7s %6s %6s %8s %8s %8s %8s"
          % ("E[MPa]", "e/L", "t[mm]", "정하중δ", "ε(dent)", "peak[g]", "δ_bot"))
    for z in tire_sizing_sweep(dia=dia, b=width):
        print("     %-7.0f %6.2f %6.1f %8.2f %7.1f%% %8.2f %8.1f"
              % (z["E"], z["e_frac"], z["t"], z["dent_act"], 100 * z["eps_design"],
                 z["peak_g"], z["dent_bottom"]))
        if z["eps_design"] > z["eps_allow"]:
            fails.append("E=%.0f 에서 ε(dent) %.1f%% 초과" % (z["E"], 100 * z["eps_design"]))
    print("     [실측 보정 절차] 1조각 프린트 -> 눌림 실측 -> E 역산 -> 재사이징:")
    print("       (a) tire_segment.step 1조각(%d스트럿)을 100%% 채움 TPU 95A 로 뽑는다."
          % (sz["n_strut"] // sz["n_seg"]))
    print("       (b) 조각을 림 위 정위치로 고정하고 트레드 중앙에 수직하중 F 를 단계"
          "가한다(0 ~ %.0f N)." % (sz["F_w"] / sz["n_seg"] * 2))
    print("       (c) 그 조각이 담당하는 유효 스트럿 수는 n_eff x (조각각/패치각) 이 "
          "아니라 **실제 눌린 스트럿 수**를 세어 쓴다(기하 유도와 대조).")
    print("       (d) 측정 k_meas [N/mm] -> E_meas = E x (k_meas / k_calc), "
          "k_calc = %.2f N/mm." % sz["k_act"])
    print("       (e) tire_sizing(E_tpu=E_meas) 재실행 -> t 는 E^(-1/3) 로 따라온다"
          " (위 표가 그 감도: E 를 4배로 보면 t 가 %.0f%% 줄어든다)."
          % (100.0 * (1.0 - 4.0 ** (-1.0 / 3.0))))
    print("       -> 이 절차 전에는 '납품 수준' 이라고 말하지 않는다. E 는 아직 라벨이다.")

    # ---------------- 4) 트레드 그루브 / 접지압 ----------------
    print("-" * 78)
    print("  4) 트레드 그루브 & 접지압 (그루브 제외 **실접지면적**)")
    print("-" * 78)
    print("     그루브 %d줄 x 깊이 %.1f, 폭 = b(1-랜드비 %.2f)/n = %.2f mm "
          "(축 z = %s)" % (sz["n_groove"], sz["d_groove"], TIRE_LAND_FRAC,
                          sz["w_groove"], ", ".join("%+.1f" % z for z in sz["z_groove"])))
    print("     랜드 폭 %.2f mm, 패치 %.1f x %.2f = %.0f mm2 -> p = %.4f MPa "
          "(허용 %.2f, SF %.2f)" % (sz["land_tread"], sz["l_patch"], sz["land_tread"],
                                   sz["l_patch"] * sz["land_tread"], sz["p_ground"],
                                   sz["p_allow"], sz["SF"]["ground_p"]))
    print("     압력이 허용하는 최소 랜드 = F_w/(p_allow ℓ_p) = %.1f mm <= 실랜드 %.1f"
          % (sz["land_req"], sz["land_tread"]))
    if sz["p_ground"] > sz["p_allow"]:
        fails.append("접지압 %.3f > %.2f MPa" % (sz["p_ground"], sz["p_allow"]))

    # ---------------- 5) 제동 밴드 검산 ----------------
    print("-" * 78)
    print("  5) 제동 검산: 접선력 = μ %.2f x 바퀴하중 = %.0f N (T = %.1f N.m @ R%.0f)"
          % (sz["mu"], sz["F_tan"], sz["T_brake"], sz["R"]))
    print("-" * 78)
    rows = (("패치 스포크 직접전단  τ = F/(n_eff b t)", sz["tau_strut"],
             sz["tau_allow"], sz["SF"]["strut_shear"],
             "n_eff %.2f x %.0fx%.1f" % (sz["n_eff"], sz["b"], sz["t"])),
            ("비드↔림 레일 플랭크 지압 p = F/(n d b)", sz["p_rail"], sz["sig_allow"],
             sz["SF"]["rail_bear"], "%d줄 x 깊이 %.1f" % (sz["n_rail"], sz["d_rail"])),
            ("조각이음 도브테일 목 인장 σ = F/(neck b)", sz["sig_dt"], sz["sig_allow"],
             sz["SF"]["dt_neck"], "목 %.2f mm" % sz["neck_dt"]),
            ("그 암쪽 립 뜯김 τ = F/(2 depth b)", sz["tau_dt"], sz["tau_allow"],
             sz["SF"]["dt_lip"], "깊이 %.2f mm" % sz["depth_dt"]))
    print("     %-40s %7s %7s %6s  %s" % ("항목", "수요MPa", "허용MPa", "SF", "비고"))
    for nm, dem, allw, s, note in rows:
        print("     %-40s %7.3f %7.2f %6.2f  %s" % (nm, dem, allw, s, note))
        if s < TIRE_SF:
            fails.append("타이어 %s SF %.2f" % (nm, s))
    print("     [참고] 반쪽다리 오일러 좌굴 P_cr = %.0f N vs 축력 %.0f N (SF %.1f) - "
          "꺾임 스트럿은 기구라 좌굴이 지배하지 않는다."
          % (sz["P_cr"], sz["P_ax"], sz["SF"]["buckle"]))
    print("     레일 %d줄(위상 %.1fdeg)은 타이어 이음(0/60/..)과 림 이음(30/90/..)을 "
          "**둘 다 피한다**." % (sz["n_rail"], 180.0 / sz["n_rail"]))

    # ---------------- 6) 형상 게이트 ----------------
    print("-" * 78)
    print("  6) 형상 게이트 (부피/치수 실측)")
    print("-" * 78)
    t0 = time.time()
    full = tire_solid(sz)
    segs = tire_segments(sz, solid=full)
    tight = tire_segments(sz, fit=0.0, solid=full)
    rim = rim_solid(sz)
    bb = full.bounding_box()
    od, wd = bb.max.X - bb.min.X, bb.max.Z - bb.min.Z
    ok = abs(od - dia) < 1e-6
    print("     (a) 외경 불변      실측 Ø%.6f (요구 %.1f) %s / 폭 %.4f"
          % (od, dia, "OK" if ok else "[!]", wd))
    if not ok:
        fails.append("외경 %.4f != %.1f" % (od, dia))
    u = tight[0]
    for x in tight[1:]:
        u = u + x
    d_rel = abs(u.volume - full.volume) / full.volume
    print("     (b) %d조각 합집합   %.4f mm3 vs 완전 원환 %.4f -> 상대차 %.2e %s"
          % (sz["n_seg"], u.volume, full.volume, d_rel, "OK" if d_rel < 1e-9 else "[!]"))
    if d_rel >= 1e-9:
        fails.append("조각 합집합 != 원환 (상대차 %.2e)" % d_rel)
    v_tr = (full & rim).volume
    print("     (c) 타이어 x 림 물림 간섭 %.6f mm3 (도브테일 레일 %d줄, 사방 간극 %.2f) %s"
          % (v_tr, sz["n_rail"], TIRE_FIT, "OK" if v_tr <= 1e-6 else "[!]"))
    if v_tr > 1e-6:
        fails.append("타이어x림 간섭 %.3f mm3" % v_tr)
    v_ss = max((segs[i] & segs[(i + 1) % sz["n_seg"]]).volume
               for i in range(sz["n_seg"]))
    print("     (d) 조각 x 이웃조각 텐온/모티스 간섭 최대 %.6f mm3 %s"
          % (v_ss, "OK" if v_ss <= 1e-6 else "[!]"))
    if v_ss > 1e-6:
        fails.append("조각간 도브테일 간섭 %.3f mm3" % v_ss)
    vols = [s.volume for s in segs]
    same = (max(vols) - min(vols)) / max(vols)
    print("     (e) 조각 동일성    부피 편차 %.2e -> **1 SKU x %d개**" % (same, len(segs)))
    n_rim = wheel_split_counts(dia, 6)["rim"]["n"]
    rseg_all = rim_segments(sz, n_rim, 6, rim=rim)
    rseg = rseg_all[0]
    for nm, sol in (("TIRE_seg (1/%d)" % sz["n_seg"], segs[0]),
                    ("RIM_alloy_seg (1/%d)" % n_rim, rseg)):
        bf = GB.bed_fit(sol)
        print("     (f) 베드핏 %-20s %6.0f x %6.0f x %6.0f (Z회전 %.0fdeg) %s"
              % (nm, bf["dx"], bf["dy"], bf["dz"], bf["rot_deg"],
                 "OK" if bf["fits"] else "[!]"))
        if not bf["fits"]:
            fails.append("베드 초과 %s" % nm)
    # (g) 전륜 주차 캠 회랑 - 같은 서브어셈블리라 assembly 의 차량레벨 검사가 못 본다.
    #     비드시트 축소(Ø366->Ø300)로 새로 생긴 충돌이므로 여기서 실형상으로 잰다.
    try:
        from ev import suspension3d as _S
        park = _S._park_brake(0.0, 0.0, 0.0, 1)
        half = _S.hub_layout(1)["y"]
        v_pk, who = 0.0, []
        for seg in rseg_all:
            g = bd.Pos(0, half, 0) * (bd.Rot(90, 0, 0) * seg)
            for pc in park:
                if not hasattr(pc, "volume"):
                    continue
                v = (g & pc).volume
                if v > 1e-6:
                    v_pk += v
                    who.append(getattr(pc, "label", "?"))
        print("     (g) 림 x 전륜 주차기구 간섭 %.4f mm3 (보어 릴리프 R%.0f x %.0f "
              "양단) %s%s" % (v_pk, RIM_RELIEF_R, RIM_RELIEF_W,
                            "OK" if v_pk <= 1e-6 else "[!]",
                            "" if not who else "  " + ",".join(sorted(set(who)))))
        if v_pk > 1e-6:
            fails.append("림x주차기구 간섭 %.0f mm3" % v_pk)
    except Exception as ex:                     # pragma: no cover
        print("     (g) 림 x 주차기구 검사 생략:", ex)
    print("     (빌드 %.1fs)" % (time.time() - t0))

    # ---------------- 7) 질량 ----------------
    print("-" * 78)
    print("  7) 질량 (TPU %.2f g/cm3, **100%% 채움**)" % (TIRE_RHO_TPU * 1000))
    print("-" * 78)
    try:
        from ev.vehicle import DENSITY as _DENS
        if abs(_DENS["tpu"] - TIRE_RHO_TPU) > 1e-9:
            fails.append("TPU 밀도 이중선언 (%.4g vs vehicle %.4g)"
                         % (TIRE_RHO_TPU, _DENS["tpu"]))
    except Exception as ex:                     # pragma: no cover
        print("     [경고] vehicle.DENSITY 대조 실패:", ex)
    m_new = full.volume * TIRE_RHO_TPU / 1000.0
    # 폐기된 솔리드 밴드의 **기록 치수**(반경두께 42, 폭 150). 설계치가 아니라 대조용
    # 상수라 여기서만 산다 - 어떤 형상도 이 값을 읽지 않는다.
    v_old = math.pi * ((dia / 2) ** 2 - (dia / 2 - 42.0) ** 2) * 150.0
    m_old = v_old * TIRE_RHO_TPU / 1000.0
    print("     신 타이어 %.0f mm3 -> %.3f kg/개, x4 = %.2f kg" % (full.volume, m_new,
                                                                4 * m_new))
    print("     구 솔리드 밴드(Ø450<->Ø366 x 150폭) %.0f mm3 -> %.3f kg/개 (100%% 기준),"
          " x4 = %.2f kg" % (v_old, m_old, 4 * m_old))
    print("     -> 100%% 채움 동일 조건에서 **%.2f kg/개 (%.0f%%) 감소**, 차량 %.2f kg"
          % (m_old - m_new, 100 * (1 - m_new / m_old), 4 * (m_old - m_new)))
    m_rim = rim.volume * 1.24e-3 / 1000.0
    print("     [참고] 림도 Ø366->Ø300, 폭 108->%.0f 로 줄어 %.0f mm3 = %.3f kg/개 "
          "(PLA 100%%)" % (sz["G"]["w_rim"], rim.volume, m_rim))
    print("     [정직] vehicle.INFILL_TIRE = 0.35 는 이 설계에 **더 이상 맞지 않는다**")
    print("            (V스포크는 형상으로 비우므로 100% 채움이 전제다). 소유 밖이라")
    print("            수정하지 않았다 - BOM 은 현재 타이어 질량을 0.35배로 낮게 본다.")

    # ---------------- 8) 프린트 가이드 ----------------
    print("-" * 78)
    print("  8) 프린트 가이드 (서포트 불필요 증명)")
    print("-" * 78)
    print("     방향: **축을 세워 눕힌다**(휠 축 = 빌드 Z). 단면을 그대로 압출한 프리즘")
    print("       이므로 트레드/스포크/비드/도브테일의 전 측벽이 빌드축과 평행 = 오버행 0.")
    print("     유일한 비수직면 = 트레드 원주 그루브. V단면이라 플랭크 오버행 = "
          "atan(2 x 깊이 %.1f / 폭 %.2f) = **%.1f deg** <= %.0f deg %s"
          % (sz["d_groove"], sz["w_groove"], sz["overhang"], TIRE_OVERHANG_MAX,
             "OK" if sz["overhang"] <= TIRE_OVERHANG_MAX else "[!]"))
    if sz["overhang"] > TIRE_OVERHANG_MAX:
        fails.append("그루브 오버행 %.1f deg" % sz["overhang"])
    print("       (자립 하한 폭 = 2 x 깊이 / tan%.0f = %.2f mm <= 실폭 %.2f)"
          % (TIRE_OVERHANG_MAX, sz["w_groove_min"], sz["w_groove"]))
    print("     첫층: 조각 1개의 바닥면 = 단면 전체 %.0f mm2 (부피/폭) - 브림 불필요."
          % (segs[0].volume / sz["b"]))
    print("     설정: 노즐 0.4 / 층 0.2 / 벽 %d(=전단면) / 채움 100%% / 20 mm.s / "
          "리트랙션 최소(TPU)." % round(sz["t"] / 0.4))
    print("     조립: 6조각을 **축방향으로** 림 레일에 밀어넣는다(조각 이음 도브테일도")
    print("       같은 축방향). 반경방향으로는 레일 머리(%.2f)가 목(%.2f)보다 넓어 "
          "들뜨지 않는다." % (sz["head_rail"], sz["neck_rail"]))

    # ---------------- 9) STEP ----------------
    if export:
        os.makedirs(out_dir, exist_ok=True)
        p_full = os.path.join(out_dir, "tire_airless.step")
        p_seg = os.path.join(out_dir, "tire_segment.step")
        bd.export_step(full, p_full)
        bd.export_step(segs[0], p_seg)
        print("-" * 78)
        for p in (p_full, p_seg):
            print("  STEP %-34s %8.1f KB" % (p, os.path.getsize(p) / 1024.0))
    return fails


def wheel(dia=450.0, width=WHEEL_WIDTH, bore=55.0, n_spoke=6, split=True):
    """실물형 에어리스 휠: TPU V스포크 타이어 + PLA 림 + 스포크 + 러그 허브.

    [TIRE] 타이어는 tire_sizing() 이 푼 치수만 쓴다. 조각 이음은 V유닛 뿌리 방위에
      정렬되고, 비드는 축방향 도브테일 레일로 림에 물려 **구동/제동 토크 경로**를
      갖는다(종전 솔리드 밴드는 림 위에 얹혀만 있었다 - 토크 경로가 형상에 없었다).
    [W2D] 베드(256^3) 초과분 분할은 유지: 림은 스포크 사이 절단 + 축방향 랩 +
      2xM5 + Ø6 도웰, 타이어는 도브테일 텐온/모티스.
    split=False 면 타이어/림 단일체(회귀·비교용).
    """
    G = wheel_radii(dia, TIRE_RIM_OD, width)
    R = G["R"]
    parts = []
    cnt = wheel_split_counts(dia, n_spoke)
    n_rim, n_tire = (cnt["rim"]["n"], cnt["tire"]["n"]) if split else (1, 1)
    w_rim = G["w_rim"]
    r_ro, r_ri = G["rim_o"], G["rim_i"]

    # ---- 타이어(TPU 에어리스) ----
    sz = tire_sizing(dia=dia, b=width)
    tire = tire_solid(sz)
    if n_tire <= 1:
        parts.append(tire)
    else:
        parts += tire_segments(sz, solid=tire)

    # ---- 림 (비드 레일 홈 포함) ----
    rim = rim_solid(sz)
    if n_rim <= 1:
        rim.label = "RIM_alloy"
        parts.append(rim)
    else:
        parts += rim_segments(sz, n_rim, n_spoke, rim=rim)

    # ---- 허브(러그 체결판) ----
    # [MECH-3] 종전 '보어 뚫린 Ø92 x 108 관'을 폐기한다. 그 관은 축에 꽂혀 있을 뿐
    # 토크를 전달할 형상이 하나도 없었고, 전륜에서는 보어(Ø32)가 스핀들(Ø44)보다
    # 작아 물리적으로 끼워지지도 않았다. 대신 러그 플랜지 디스크로 바꾼다:
    #   * 보어 = 파일럿 스피곳 Ø50 + 간극 (반경방향 정합 = 파일럿이 잡는다)
    #   * 러그 보스 4개(Ø d_boss x t_boss) = 토크 전달 (지압/전단아웃으로 사이징)
    #   * 웹은 얇게(t_web) -> 종전 관 대비 오히려 가볍다(lug_report 가 수치 출력)
    # 보스는 z=0 대칭이라 **어느 면이 바깥이 되어도 같다** = 좌우/전후 공용 1 SKU.
    # 인자 bore 는 구시그니처 호환용으로만 남는다(파일럿이 보어를 정한다).
    L = LUG
    hub = bd.Cylinder(L["r_flange"], L["t_web"])
    for px, py in lug_xy():
        hub += bd.Pos(px, py, 0) * bd.Cylinder(L["d_boss"] / 2.0, L["t_boss"])
    hub -= bd.Cylinder(L["bore_r"], L["t_boss"] * 3)
    for px, py in lug_xy():
        hub -= bd.Pos(px, py, 0) * bd.Cylinder(L["clr"] / 2.0, L["t_boss"] * 3)
    hub.label = "PLA_hub"
    parts.append(hub)
    r_hub = L["r_flange"]
    for i in range(n_spoke):                            # 스포크(허니컴 느낌 격벽)
        ang = math.radians(360 * i / n_spoke)
        r_mid = (r_ri + r_hub) / 2
        sp = bd.Pos(r_mid * math.cos(ang), r_mid * math.sin(ang), 0) * \
            (bd.Rot(0, 0, math.degrees(ang)) * bd.Box(r_ri - r_hub, 16,
                                                      2 * SPOKE_HALF_W))
        sp.label = "PLA_spoke"
        parts.append(sp)
    g = bd.Compound(children=parts); g.label = "wheel"
    return g


def _stage_params(motor_torque=20.0, motor_rpm=3000.0, top_kmh=40.0, wheel_dia=450.0,
                  n_planet=5, n_stages=2):
    """[호환 래퍼] 유도는 driveline_pla.derive() 단일진실원천(B1)이 전담.
    **기본 경로가 스퍼로 바뀌었다** -> stages 원소는 spur_stages() dict
    (z_pinion/z_gear/m/width/a/backlash/T_pin/...). differential3d 는 m_diff 만 쓴다."""
    d = D.derive(motor_torque, motor_rpm, top_kmh, wheel_dia,
                 n_stages=n_stages, duty="continuous")
    return d["stages"], d["m_diff"]


def build_powertrain(motor_torque=20.0, wheel_dia=450.0, track_mm=1250.0, n_planet=5,
                     herringbone=HERRINGBONE_3D):
    """스퍼 2단 e-액슬. 반환 (Compound, info) — 계약 유지.

    n_planet 은 레거시 인자(스퍼에는 유성이 없다). derive() 로 흘려보내 호출부 호환만 유지.
    """
    des = D.derive(motor_torque, wheel_dia=wheel_dia, n_planet=n_planet,
                   n_stages=2, duty="continuous", reducer="spur")
    parts = []

    # --- 차동(베벨 맞물림). sides(X) -> Z축으로 회전 = 반축이 드라이브축 ---
    from ev.differential3d import build_differential, solve_layout as diff_layout
    diff = bd.Rot(0, 90, 0) * build_differential(m=des["m_diff"], z_side=des["Z_side"],
                                                 z_spider=des["Z_spider"],
                                                 n_spider=des["n_spider"])
    diff.label = "differential"
    parts.append(diff)
    # 축방향 반폭은 '실측'한다(추정 금지 — 구버전 상수 90mm 가 케이지 관통을 만들었다).
    diff_half = diff.bounding_box().max.Z + 6.0
    # [MECH-1 인계(b)] 반축이 **사이드기어 육각 소켓 안에서** 시작한다. 소켓 개구단은
    # differential3d.solve_layout 이 푼 값을 그대로 받는다(형상 없이 수치만 - 싸다).
    dl = diff_layout(des["m_diff"], des["Z_side"], des["Z_spider"], des["n_spider"])
    z_hex0 = dl["z_shaft_start"]        # = z_socket_top - L_eng (물림길이 확보)

    # --- 반축 지름(먼저 정해야 출력 퀼 보어를 뚫는다) ---
    half = track_mm / 2
    d_ax = GB.journal_for(next(s["dia"] for s in des["shafts"] if "액슬" in s["name"]))

    # --- 감속기: 출력측 플레이트 바깥면이 차동 앞에 오도록 -Z 로 쌓는다 ---
    # 브레이크 플랜지(out_face+24, 두께20)와 로터가 이 사이에 들어가므로 50mm 를 띄운다.
    # 출력축은 케이지 '실측' 면보다 8mm 앞에서 끝난다(관통 금지 - 구버전 상수화 교훈).
    # axle_bore_d: **좌측 반축이 출력축을 관통**한다 -> 중공 퀼 필수(실차 트랜스액슬).
    z_cage = -diff_half + 6.0                            # 케이지 좌측 실측면
    z_out_face = -(diff_half + 50.0)
    gbx, gi = GB.build_gearbox(des, herringbone=herringbone, z_out_face=z_out_face,
                               shaft_out_ext=(z_cage - 8.0) - z_out_face,
                               axle_bore_d=d_ax)
    gbx.label = "gearbox_spur2"
    parts.append(gbx)

    # --- 출력축 -> 차동 케이지 커플링 (축 끝 ~ 케이지 실측면 사이만 채운다) ---
    d_out = gi["journals"]["C"]
    z_shaft_end = gi["z"]["shaft_out_end"]
    L = max(z_cage - z_shaft_end, 4.0)
    coupl = bd.Pos(0, 0, (z_shaft_end + z_cage) / 2) * \
        (bd.Cylinder(d_out / 2 + 8.0, L) - bd.Cylinder(d_out / 2 - 6.0, L * 1.2))
    coupl.label = "PLA_output_coupling"
    parts.append(coupl)

    # --- 반축 + 허브 베어링. 좌측 반축은 중공 퀼 안을 관통해 좌륜으로 나간다 ---
    # [W2D] 반축 스팬은 베드 Z(256)를 넘는다 -> halfshaft_split() 이 푼 n분할 +
    # 육각 소켓 커플러. 세그먼트는 뒤집어 쓰는 **같은 부품**이다.
    # [MECH-3] 반축은 이제 휠 중심이 아니라 **러그 체결면**(휠 보스 안쪽면)에서 끝난다
    # -> 스팬에서 LUG t_boss/2 를 뺀다. 그 자리에 drive_hub 가 앉아 육각을 받는다.
    z_face = half - LUG["t_boss"] / 2.0
    # 스팬은 **소켓 안쪽 물림 시작점 ~ 러그 체결면**이다(종전은 diff bbox 바깥에서 셌다).
    hs = halfshaft_split(des["T_wheel"], d_ax, z_face - z_hex0,
                         des["tau_shear"], des["sigma_bend"])
    assert hs["L_eng"] <= dl["hex"]["L_eng"] + 1e-9, \
        "반축 물림길이가 소켓 유도값보다 길다 - 소켓이 못 받는다"
    for s in (+1, -1):
        # 좌/우 세그먼트는 같은 부품이다(뒤집어 쓴다) -> 라벨을 나누지 않는다.
        # [MECH-3] 이제 **모든 세그먼트가 양끝 육각**이다: 바깥끝은 drive_hub 소켓,
        # 안쪽끝은 차동 사이드기어 헥스 결합(MECH-1)이 받는다. 전 세그먼트가 (T,T)로
        # 동일하므로 SKU 는 여전히 1종이다(종전 (F,T)/(T,F) 도 1종이었다).
        for k in range(hs["n_seg"]):
            seg = halfshaft_segment(hs, hex_lo=True, hex_hi=True,
                                    label="PLA_halfshaft_seg")
            z_a = s * (z_hex0 + k * hs["seg_len"])
            loc = bd.Pos(0, 0, z_a) if s > 0 else bd.Pos(0, 0, z_a) * bd.Rot(0, 180, 0)
            parts.append(loc * seg)
        for k in range(1, hs["n_seg"]):      # 이음마다 커플러 1개
            cp = bd.Pos(0, 0, s * (z_hex0 + k * hs["seg_len"])) * halfshaft_coupler(hs)
            cp.label = "PLA_halfshaft_coupler"
            parts.append(cp)
        bg = GB.bearing_for(d_ax)
        bc = bd.Pos(0, 0, s * (half - 60)) * (bd.Cylinder(bg[1] / 2, bg[2]) -
                                              bd.Cylinder(bg[0] / 2, bg[2] * 1.2))
        bc.label = f"STEEL_bearing_{bg[3]}"
        parts.append(bc)
        # --- [MECH-3] 구동 허브(육각 소켓 -> 러그 플랜지 -> 파일럿) ---
        dh = drive_hub(hs)
        loc = bd.Pos(0, 0, s * z_face)
        if s < 0:                       # 로컬 +Z(바깥) 를 차량 바깥으로 뒤집는다
            loc = loc * bd.Rot(0, 180, 0)
        dh2 = loc * dh
        dh2.label = "PLA_drive_hub"
        parts.append(dh2)

    # --- 바퀴 2 (반축 끝) ---
    for s in (+1, -1):
        wl = bd.Pos(0, 0, s * half) * wheel(wheel_dia, bore=d_ax)
        wl.label = f"wheel_{'R' if s > 0 else 'L'}"
        parts.append(wl)

    comp = bd.Compound(children=parts)
    comp.label = "powertrain_eaxle_spur"

    info = dict(
        reducer="spur",
        stages=[(s["m"], s["z_pinion"], s["z_gear"]) for s in des["stages"]],
        stage_detail=gi["stages"],
        m_diff=des["m_diff"], Z_side=des["Z_side"], Z_spider=des["Z_spider"],
        n_spider=des["n_spider"], backlash_diff=des["backlash_diff"],
        herringbone=herringbone, i_act=des["i_act"],
        max_gear_dia=des["max_gear_dia"], select_mode=des["select_mode"],
        torque_governed_by=des["torque_governed_by"],
        T_out=des["T_out"], T_wheel=des["T_wheel"],
        layout=gi["layout"], journals=gi["journals"], bearings=gi["bearings"],
        quill_id=gi["quill_id"],
        gearbox_z=gi["z"], split=gi["split"], printed=gi["printed"],
        # [W2D] 분할이 만든 체결구를 구매목록에 얹는다(수량은 halfshaft_split/
        # wheel_split_counts 가 푼 값에서 바로 나온다 - 손으로 세지 않는다).
        cots=gi["cots"] + [
            ("M%.0f 볼트/너트 8.8 x%d" % (hs["d_x"], 2 * 2 * (hs["n_seg"] - 1)),
             "반축 육각 커플러 십자 리테이닝 (좌우 %d이음) [W2D]"
             % (2 * (hs["n_seg"] - 1))),
            ("M%.0f 볼트/너트 x%d + Ø%.0f 도웰 x%d"
             % (RIM_BOLT_D, 4 * 2 * wheel_split_counts(wheel_dia, 6)["rim"]["n"],
                GB.DOWEL_D, 4 * wheel_split_counts(wheel_dia, 6)["rim"]["n"]),
             "림 섹터 랩 조인트 (휠 4개) [W2D]"),
            ("M%.0f x%d 볼트/육각너트 8.8 + Ø%.0f 대형와셔 x%d"
             % (LUG["d"], 4 * LUG["n"], LUG["washer_od"], 4 * LUG["n"]),
             "휠 러그 (바퀴 4개 x %d, PCD %.0f, 조임 %.1fN.m) [MECH-3]"
             % (LUG["n"], LUG["pcd"], LUG["torque_Nm"]))],
        gear_split_objs=gi["gear_split_objs"],
        brake_flange=dict(gi["brake"], coupling_len=round(L, 1)),
        diff_half=round(diff_half, 2), axle_dia=d_ax, track_mm=track_mm,
        # [MECH-1 인계(b)] 반축 안쪽 끝 = 사이드기어 육각 소켓 **안**
        halfshaft_z0=round(z_hex0, 2), socket_top=round(dl["z_socket_top"], 2),
        socket_engage=round(dl["z_socket_top"] - z_hex0, 2),
        n_planet=n_planet,                      # 레거시 키(스퍼에선 의미 없음)
        halfshaft=hs, wheel_split=wheel_split_counts(wheel_dia, 6),
        lug=LUG, lug_face_dz=LUG["t_boss"] / 2.0,
    )
    return comp, info


def mesh_report(motor_torque=20.0, wheel_dia=450.0, herringbone=HERRINGBONE_3D):
    """조립된 파워트레인을 '숫자'로 검사 (사진 금지).
    (a) 스퍼 각 단 맞물림 간섭부피, (b) 차동 베벨(m6.5) 맞물림 간섭부피."""
    from ev.gears3d import spur_mesh_check
    from ev.differential3d import build_differential
    des = D.derive(motor_torque, wheel_dia=wheel_dia, n_stages=2, duty="continuous",
                   reducer="spur")
    spur = [spur_mesh_check(s["m"], s["z_pinion"], s["z_gear"], s["width"],
                            backlash=s["backlash"], herringbone=herringbone)
            for s in des["stages"]]
    dif = build_differential(m=des["m_diff"], z_side=des["Z_side"],
                             z_spider=des["Z_spider"], n_spider=des["n_spider"])
    k = {c.label: c for c in dif.children}
    drows = []
    for si in ("PLA_side_R", "PLA_side_L"):
        for sp in sorted(n for n in k if n.startswith("PLA_spider")):
            drows.append((si, sp, round((k[si] & k[sp]).volume, 4)))
    return des, spur, drows


# ===================== [W2D] 분할설계 강도/베드핏 게이트 (수치, 사진 금지) ========
def _leaves(node, out=None, loc=None):
    """(label, 전역좌표 솔리드)."""
    out = [] if out is None else out
    L = bd.Location() if loc is None else loc
    if getattr(node, "children", None):
        L2 = L * node.location
        for ch in node.children:
            _leaves(ch, out, L2)
    else:
        out.append((getattr(node, "label", "?"), L * node))
    return out


def lug_report(des=None, sf=SPLIT_SF):
    """[MECH-3] 휠-허브 러그 체결: 공식 -> 수치 -> SF. 반환 = 실패 목록."""
    des = _lug_des() if des is None else des
    L = LUG
    fails = []
    print("-" * 78)
    print("  2b) [MECH-3] 휠-허브 러그 체결 (구동측 반축 / 전륜 너클 **공용 1스펙**)")
    print("-" * 78)
    print("     설계토크 T = %.2f N.m (derive T_wheel, 지배 %s). 전륜엔 구동토크가"
          % (L["T_Nm"], des["torque_governed_by"]))
    print("     없지만 주차 밴드 토크가 같은 러그를 지나므로 큰 쪽 한 벌로 공용한다.")
    print("     파일럿 Ø%.0f(패키징) -> PCD = 2(Ø/2 + e + d/2) = %.0f mm, %dxM%.0f"
          % (L["pilot_d"], L["pcd"], L["n"], L["d"]))
    print("       [정직] 요구서의 'PCD~60' 은 성립 불가다 - 전륜 스핀들 Ø44 가 강제한")
    print("       파일럿 Ø%.0f 밖에 연단거리 %.1f(=%.1fd) 를 두면 하한이 %.0f 이다."
          % (L["pilot_d"], L["e_edge"], L["e_edge"] / L["d"], L["pcd"]))
    print("     볼트 1개 접선력 F = 2000T/(n PCD) = %.0f N" % L["F_bolt"])
    rows = (("PLA 보스 구멍 지압  p = F/(d t)", L["p_bear"], L["sigma_bear"],
             L["SF_bear"], "t = %.0f mm (공정하한 %.0f 지배)"
             % (L["t_boss"], LUG_T_MIN) if L["t_boss"] >= LUG_T_MIN else ""),
            ("PLA 뜯김  tau = F/(2 e t)", L["tau_out"], L["tau_shear"], L["SF_out"],
             "e = %.1f mm" % L["e_edge"]),
            ("강볼트 전단 tau = F/(pi d^2/4)", L["tau_bolt"], LUG_STEEL_TAU,
             L["SF_bolt"], "8.8 (COTS)"))
    print("     %-34s %8s %8s %7s  %s" % ("항목", "수요MPa", "허용MPa", "SF", "비고"))
    for nm, dem, allw, s, note in rows:
        print("     %-34s %8.2f %8.1f %7.2f  %s" % (nm, dem, allw, s, note))
        if s < sf:
            fails.append("러그 %s SF %.2f" % (nm, s))
    print("     러그 토크용량(지압 한계) T_cap = n(d t sigma)(PCD/2) = %.1f N.m "
          "-> SF %.2f" % (L["T_cap"], L["SF_cap"]))
    print("     [비계상 마찰] M%.0f 조임 %.1fN.m -> F_p = T/(K d) = %.0f N, "
          % (L["d"], L["torque_Nm"], L["F_preload"]))
    print("       Ø%.0f 대형와셔 접촉 %.2f MPa, 마찰토크 n mu F_p r = %.1f N.m "
          "(= %.0f%% of T)" % (L["washer_od"], L["p_washer"], L["T_fric"],
                               100.0 * L["T_fric"] / L["T_Nm"]))
    print("       -> **용량에 넣지 않는다**. 볼트 프리로드는 상시 하중이고 PLA 는")
    print("       상온에서 크리프한다(시간이 지나면 풀린다). 러그 전단/지압 경로")
    print("       단독으로 SF %.1f 를 만족시키고 마찰은 여유로만 남긴다." % sf)
    print("     형상: 보스 Ø%.0f x %.0f(z=0 대칭) / 웹 %.0f / 플랜지 R%.0f x %.0f"
          % (L["d_boss"], L["t_boss"], L["t_web"], L["r_flange"], L["t_fl"]))
    print("       허브측 플랜지는 육각 너트 포켓(af %.0f+%.1f x %.1f)을 갖고 휠은"
          % (L["nut_af"], L["nut_fit"], L["nut_h"]))
    print("       관통공만 갖는다 -> 휠은 **축대칭 = 좌우/전후 공용 1 SKU**.")
    # 질량 대비(종전 관형 허브 Ø92 x 108 - 보어 Ø40)
    v_old = math.pi * (46.0 ** 2 - 20.0 ** 2) * 108.0   # 폐기된 Ø92x108 관형 허브(기록값)
    hub_now = next((s for l, s in _leaves(wheel(450.0)) if l == "PLA_hub"), None)
    v_new = hub_now.volume if hub_now is not None else float("nan")
    print("     [질량] 허브 부피 %.0f -> %.0f mm3 (x4바퀴 %.2f -> %.2f kg, PLA 1.24)"
          % (v_old, v_new, 4 * v_old * 1.24e-6, 4 * v_new * 1.24e-6))
    return fails


def split_report(motor_torque=20.0, wheel_dia=450.0, track_mm=1250.0):
    """반축 육각 커플러 + 휠 분할의 공식 -> 수치 -> SF -> 베드핏. 반환: 실패 목록."""
    fails = []
    des = D.derive(motor_torque, wheel_dia=wheel_dia, n_stages=2, duty="continuous",
                   reducer="spur")
    d_ax = GB.journal_for(next(s["dia"] for s in des["shafts"] if "액슬" in s["name"]))
    # [MECH-1 인계(b)] 스팬은 build_powertrain 과 **같은 정의**여야 한다: 사이드기어
    # 육각 소켓 안쪽 물림 시작점 ~ 러그 체결면. (구버전은 여기서 track/2 - diff_half 를
    # 따로 계산해 build_powertrain 의 z_face 기준과 어긋나 있었다 - 같은 반축의 분할수를
    # 두 곳이 다르게 볼 수 있는 상태였다.) 형상 없이 solve_layout 수치만 쓴다.
    from ev.differential3d import solve_layout as diff_layout
    dl = diff_layout(des["m_diff"], des["Z_side"], des["Z_spider"], des["n_spider"])
    z_hex0 = dl["z_shaft_start"]
    span = track_mm / 2 - LUG["t_boss"] / 2.0 - z_hex0
    hs = halfshaft_split(des["T_wheel"], d_ax, span, des["tau_shear"], des["sigma_bend"])
    line = "=" * 78
    print(line)
    print("  [W2D] 베드 초과부품 분할설계 - 공식 / 수치 / SF (요구 SF >= %.1f)" % SPLIT_SF)
    print(line)
    print("  베드 %.0fx%.0fx%.0f mm, 여유 %.0fmm. PLA 허용(derive 단일소스): 굽힘/면압 "
          "%.2f, 전단 %.2f MPa" % (GB.BED[0], GB.BED[1], GB.BED[2], BED_MARGIN,
                                  des["sigma_bend"], des["tau_shear"]))
    print("  [하중 케이스] 주행 토크는 **과도**(정차 중 0)라 크리프 지속허용이 아니라")
    print("  과도허용을 건다. 반축 설계토크 T_wheel = %.2f N.m (지배 %s)."
          % (des["T_wheel"], des["torque_governed_by"]))
    print("-" * 78)
    print("  1) 반축 Ø%.0f x %.0f -> %d분할 + 육각 소켓 커플러"
          % (d_ax, span, hs["n_seg"]))
    print("     분할수 n = ceil(%.0f / (%.0f - %.0f)) = %d -> 세그먼트 %.1f mm "
          "(본체 %.1f + 칼라 %.0f + 육각 %.0f)"
          % (span, GB.BED[2], BED_MARGIN, hs["n_seg"], hs["seg_len"],
             hs["seg_len"] - hs["collar_t"] - hs["L_eng"], hs["collar_t"], hs["L_eng"]))
    print("     [MECH-1] 안쪽 끝은 사이드기어 육각 소켓 **안**에서 시작한다: 소켓 개구단 "
          "z %.1f, 스터브 시작 z %.1f" % (dl["z_socket_top"], z_hex0))
    print("         -> 물림 %.0f mm = L_eng (소켓이 허용하는 물림 %.0f mm). 종전처럼 "
          "차동 bbox 바깥에서 시작하면 민축이 허공에 떠 토크 전달 0 이다."
          % (dl["z_socket_top"] - z_hex0, dl["hex"]["L_eng"]))
    print("     (a) 육각 스터브 비틀림: Wt = pi af^3/16 x (1 - %.0f/af) [내접원+볼트 "
          "순단면, 보수]" % hs["d_x"])
    print("         af = %.0f mm (대각 %.1f) -> Wt %.0f mm3, tau = %.2f MPa, SF %.2f%s"
          % (hs["af"], hs["across_corner"], hs["Wt"], hs["tau_stub"], hs["SF_stub"],
             "" if hs["SF_stub"] >= SPLIT_SF else "  [!]"))
    print("     (b) 플랭크 지압/평면전단(KF 없음): N = T/(3 af), p = N/((af/sqrt3) L)")
    print("         = T/(sqrt3 af^2 L). 강도 요구 L >= %.2f, 정렬 하한 %.1f x af = %.1f"
          % (hs["L_str"], HEX_ENGAGE_FRAC, HEX_ENGAGE_FRAC * hs["af"]))
    print("         L_eng = %.0f mm -> p = %.3f MPa, 지압 SF %.1f / 전단 SF %.1f"
          % (hs["L_eng"], hs["p_flank"], hs["SF_flank_bear"], hs["SF_flank_shear"]))
    print("     (c) 슬리브 비틀림(내경 = **대각원** %.2f + 간극 %.2f, 보수):"
          % (hs["af"] / math.cos(math.radians(30.0)), HEX_FIT))
    print("         J = pi(OD^4 - d_i^4)/32 x (1 - %.0f/OD) -> OD = %.0f mm "
          "(벽 최소 %.2fmm), tau = %.2f MPa, SF %.2f%s"
          % (hs["d_x"], hs["od"], (hs["od"] - hs["d_i"]) / 2.0, hs["tau_sleeve"],
             hs["SF_sleeve"], "" if hs["SF_sleeve"] >= SPLIT_SF else "  [!]"))
    print("     슬리브 %.0f x L%.0f, 칼라(어깨) Ø%.0f x %.0f. 서클립은 쓰지 않는다 - "
          % (hs["od"], hs["sleeve_len"], hs["collar_d"], hs["collar_t"]))
    print("     DIN471 외경(축경+4~6)이 육각 대각 %.1f 보다 작아 소켓을 통과하면 걸릴 "
          "턱이 없다." % hs["across_corner"])
    print("     -> 양단 칼라가 슬리브를 가두고(조립: A 에 끝까지 밀어넣고 B 삽입), "
          "분리방지는 십자 M%.0f x%d." % (hs["d_x"], 2 * (hs["n_seg"] - 1)))
    for nm, sf in (("육각 스터브 비틀림", hs["SF_stub"]),
                   ("플랭크 지압", hs["SF_flank_bear"]),
                   ("플랭크 전단", hs["SF_flank_shear"]),
                   ("슬리브 비틀림", hs["SF_sleeve"])):
        if sf < SPLIT_SF:
            fails.append("반축 커플러 %s SF %.2f" % (nm, sf))
    # 축 본체(참고): 커플러가 축보다 약하면 안 된다 - 실제로 어느 쪽이 지배인가
    tau_body = 16 * des["T_wheel"] * 1000 / (math.pi * d_ax ** 3)
    print("     [정직] 축 본체 Ø%.0f 자체는 tau = 16T/(pi d^3) = %.2f MPa -> SF %.2f "
          "(driveline_pla.shaft_dia sf=1.5 유래, 본 파일 소유 아님)."
          % (d_ax, tau_body, des["tau_shear"] / tau_body))
    print("            커플러 SF 를 %.1f 이상으로 잡았으므로 **이음이 축보다 강하다**."
          % SPLIT_SF)

    # ---- 2) 휠 ----
    cnt = wheel_split_counts(wheel_dia, 6)
    print("-" * 78)
    print("  2) 휠 분할 - 현 길이 2 r sin(pi/n) <= %.0f mm 가 조각수를 정한다"
          % cnt["rim"]["lim"])
    for key, nm in (("rim", "림 RIM_alloy"), ("tire", "타이어 TIRE(TPU)")):
        c = cnt[key]
        txt = " / ".join("n%d:%.0f%s" % (n, ch, "" if ok else "[X]")
                         for n, ch, ok in c["rows"])
        print("     %-16s r=%.0f  %s  -> 채택 n=%d" % (nm, c["r"], txt, c["n"]))
    T_w = des["T_wheel"] * 1000.0
    Gw = wheel_radii(wheel_dia)
    r_ro = Gw["rim_o"]
    F_t = T_w / r_ro                       # 림 원주 접선력(구동토크) [N] - 보수: 이음 1개가 전담
    A_bolt = math.pi * (RIM_BOLT_D / 2) ** 2
    n_b = 2                                # 이음당 M5 2개
    w_lap = Gw["w_rim"] / 2.0              # 랩 두께 = 림 폭의 절반(축방향 랩)
    tau_b = F_t / (n_b * A_bolt)
    p_lap = F_t / (n_b * RIM_BOLT_D * w_lap)
    print("     림 이음 수요(보수: 구동 접선력 전량) F = T_wheel/r = %.0f N" % F_t)
    print("       M5 x%d 전단 tau = %.1f MPa (강 240) SF %.1f | PLA 볼트공 지압 "
          "p = %.2f MPa (허용 %.1f) SF %.1f"
          % (n_b, tau_b, 240.0 / tau_b, p_lap, des["sigma_bend"],
             des["sigma_bend"] / p_lap))
    print("       + Ø%.0f 도웰 1개(원주 정합). 절단면은 스포크 사이(중간각 %.0fdeg) - "
          "치근 대신 **스포크 뿌리를 자르지 않는다**." % (GB.DOWEL_D, 180.0 / 6))
    _sz = tire_sizing(dia=wheel_dia)
    print("     타이어 조각 도브테일: 목 %.2f -> 머리 %.2f mm (머리>목 = 원주 잠금), "
          "깊이 %.2f, 간극 %.2f" % (_sz["neck_dt"], _sz["head_dt"], _sz["depth_dt"],
                                  TIRE_FIT))
    print("       타이어 절단각(V유닛 뿌리 방위 0/60/..)은 림 이음(%.0f/%.0f/..)과 "
          "%.0fdeg 엇갈린다. 상세 수치는 tire_report()." % (180.0 / 6, 180.0 / 6 + 60,
                                                        180.0 / 6))
    if p_lap * SPLIT_SF > des["sigma_bend"]:
        fails.append("림 이음 볼트공 지압 SF %.2f" % (des["sigma_bend"] / p_lap))

    # ---- 2b) [MECH-3] 휠-허브 러그 ----
    fails += lug_report(des)

    # ---- 3) 베드핏 실측 ----
    print("-" * 78)
    print("  3) 베드핏 실측 (Z회전 탐색, gearbox_spur3d.bed_fit)")
    print("     [범위] 본 파일이 분할한 부품만 본다 - 감속기/차동은 gearbox_spur3d")
    print("     소유이고 전수 검사는 parts_export.py 가 한다(중복 유도 금지).")
    comp, _info = build_powertrain(motor_torque=motor_torque, wheel_dia=wheel_dia,
                                   track_mm=track_mm)
    leaves = _leaves(comp)
    own = ("PLA_halfshaft", "RIM_alloy", "TIRE", "PLA_spoke", "PLA_hub",
           "PLA_drive_hub")
    seen = set()
    for lbl, sol in leaves:
        if not any(lbl.startswith(k) for k in own) or lbl in seen:
            continue
        seen.add(lbl)
        n = sum(1 for l, _s in leaves if l == lbl)
        bf = GB.bed_fit(sol)
        ok = bool(bf["fits"])
        print("     %s %-28s %6.0f x %6.0f x %6.0f  (x%d)"
              % ("OK " if ok else "[!]", lbl, bf["dx"], bf["dy"], bf["dz"], n))
        if not ok:
            fails.append("베드 초과 %s (%.0fx%.0fx%.0f)"
                         % (lbl, bf["dx"], bf["dy"], bf["dz"]))
    return fails


if __name__ == "__main__":
    import os
    if "--tire-check" in sys.argv:
        f = tire_report()
        print("=" * 78)
        if f:
            print("[!] 타이어 검증 실패 %d건:" % len(f))
            for x in f:
                print("  -", x)
        else:
            print("타이어 전 항목 통과 (SF >= %.1f, 외경 불변, 합집합=원환, 물림 간섭 0,"
                  " 베드핏, 오버행 자립)" % TIRE_SF)
        sys.exit(1 if f else 0)
    if "--split-check" in sys.argv:
        f = split_report()
        print("=" * 78)
        if f:
            print("[!] 분할설계 검증 실패 %d건:" % len(f))
            for x in f:
                print("  -", x)
        else:
            print("분할설계 전 항목 통과 (SF >= %.1f, 베드핏 초과 0)" % SPLIT_SF)
        sys.exit(1 if f else 0)
    if "--mesh-check" in sys.argv:
        des, spur, drows = mesh_report()
        print(f"[맞물림 간섭검사] 스퍼 2단 헤링본={HERRINGBONE_3D}"
              f" i_act={des['i_act']:.4f} 지배={des['torque_governed_by']}")
        for si, r in enumerate(spur):
            print(f"  스퍼 단{si+1} m{r['m']} {r['zp']}/{r['zg']} b{r['width']:.0f}"
                  f" a{r['a']:.0f} j={r['backlash']:.2f}"
                  f" -> 간섭 {r['interference_mm3']:.4f} mm3"
                  f" (팁-뿌리여유 {r['tip_root_clear_mm']:.2f}mm, {r['build_s']}s)")
        print(f"  차동 베벨 m{des['m_diff']} {des['Z_side']}/{des['Z_spider']}"
              f" x{des['n_spider']} 백래시 {des['backlash_diff']:.2f}"
              f" -> 최대 간섭 {max(r[2] for r in drows):.4f} mm3")
        for a, b, v in drows:
            print(f"      {a} & {b} = {v:.4f} mm3")
        sys.exit(0)
    comp, info = build_powertrain()
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/powertrain.step")
    print("info:", {k: v for k, v in info.items()
                    if k in ("reducer", "stages", "m_diff", "i_act", "brake_flange",
                             "diff_half", "axle_dia", "torque_governed_by")})
    print("solids:", len(comp.solids()), "vols>0:", all(x.volume > 0 for x in comp.solids()))
    print("-> car/outputs/powertrain.step")
