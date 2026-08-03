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
DOVETAIL_DEPTH = 22.0    # TPU 트레드 도브테일 깊이(원주방향) [mm]
DOVETAIL_NECK = 16.0     # 도브테일 목 폭(반경방향) [mm]
DOVETAIL_HEAD = 26.0     # 도브테일 머리 폭(반경방향) [mm] - head>neck 이 잠금 조건
DOVETAIL_FIT = 0.35      # TPU 도브테일 사방 간극 [mm]
WHEEL_WIDTH = 150.0      # 휠 폭 [mm] - wheel() 기본값이자 분할 리포트의 유일 선언
RIM_W_FRAC = 0.72        # 림 폭 / 휠 폭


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


# ===================== [W2D-2] 휠 분할 (림 섹터 + TPU 트레드 세그먼트) ===========
def wheel_split_counts(dia, n_spoke, bed=None, margin=BED_MARGIN):
    """림/타이어를 몇 조각으로 나눠야 베드에 들어가는가 - **수치로 푼다**.
    절단면은 스포크 '사이'여야 하므로 조각수는 n_spoke 의 약수만 허용한다
    (림 절단각 = 스포크 중간, 타이어 절단각 = 스포크 정면 -> 두 조인트가 엇갈린다).
    판정: n 조각 원호의 현 길이 2 r sin(pi/n) <= bed - margin."""
    R = dia / 2.0
    r_rim = R - 42.0
    lim = min(bed[0] if bed else GB.BED[0], bed[1] if bed else GB.BED[1]) - margin
    divs = [n for n in range(2, n_spoke + 1) if n_spoke % n == 0]
    out = {}
    for key, r in (("rim", r_rim), ("tire", R)):
        pick, rows = None, []
        for n in divs:
            chord = 2 * r * math.sin(math.pi / n)
            rows.append((n, chord, chord <= lim))
            if chord <= lim and pick is None:
                pick = n
        out[key] = dict(n=pick or divs[-1], r=r, rows=rows, lim=lim)
    return out


def _dovetail(depth=DOVETAIL_DEPTH, neck=DOVETAIL_NECK, head=DOVETAIL_HEAD,
              height=10.0, grow=0.0):
    """도브테일 텐온 프리즘(로컬: +X = 원주 삽입방향, Y = 반경, Z = 축).
    목(neck)이 조인트면에, 머리(head)가 깊이 depth 에 있어 **원주방향으로 잠긴다**
    (조립은 축방향 슬라이드). grow = 사방 확장(암쪽 클리어런스용)."""
    n2, h2, d = neck / 2 + grow, head / 2 + grow, depth + grow
    f = bd.make_face(bd.Polyline((-grow, -n2), (-grow, n2), (d, h2), (d, -h2),
                                 close=True))
    return bd.extrude(f, height / 2 + grow, both=True)


def wheel(dia=450.0, width=WHEEL_WIDTH, bore=55.0, n_spoke=6, split=True):
    """실물형 비공기압 휠: 타이어 + 림 + 허니컴 스포크 + 허브.

    [W2D] 베드(256^3) 초과분을 분할한다 - API/질량 계약은 유지한다.
      * RIM_alloy: n 섹터 링. 절단면은 **스포크 사이**이고, 각 이음은
        축방향 랩(반두께 겹침) + 2xM5 + 1xØ6 도웰. 섹터는 회전대칭이라 전부 같은 부품.
      * TIRE (TPU): n 원호 세그먼트. 절단면은 **스포크 정면**(림 이음과 엇갈림),
        이음은 도브테일 텐온/모티스(원주방향 잠금) + 림 위 스트레치 끼움(원주 구속).
    split=False 면 종전 단일체(회귀·비교용).
    """
    R = dia / 2
    parts = []
    cnt = wheel_split_counts(dia, n_spoke)
    n_rim, n_tire = (cnt["rim"]["n"], cnt["tire"]["n"]) if split else (1, 1)
    w_rim = width * RIM_W_FRAC
    r_ro, r_ri = R - 42, R - 42 - 26              # 림 외/내경 반경

    # ---- 타이어(TPU 트레드) ----
    tire = bd.Cylinder(R, width) - bd.Cylinder(R - 42, width + 2)
    if n_tire <= 1:
        tire.label = "TIRE"
        parts.append(tire)
    else:
        step = 360.0 / n_tire
        r_mid = (R + (R - 42)) / 2.0
        ten = [bd.Rot(0, 0, i * step) * bd.Pos(r_mid, 0, 0) *
               (bd.Rot(0, 0, 90) * _dovetail(height=width)) for i in range(n_tire)]
        mor = [bd.Rot(0, 0, i * step) * bd.Pos(r_mid, 0, 0) *
               (bd.Rot(0, 0, 90) * _dovetail(height=width, grow=DOVETAIL_FIT))
               for i in range(n_tire)]
        for i in range(n_tire):
            a0, a1 = i * step, (i + 1) * step
            seg = (tire & GB._wedge(a0, a1, R * 1.05, width * 1.2)) + ten[(i + 1) % n_tire]
            seg = seg - mor[i]
            seg.label = "TIRE_seg"
            parts.append(seg)

    # ---- 림 ----
    rim = bd.Cylinder(r_ro, w_rim) - bd.Cylinder(r_ri, width)
    if n_rim <= 1:
        rim.label = "RIM_alloy"
        parts.append(rim)
    else:
        step = 360.0 / n_rim
        cuts = [180.0 / n_spoke + i * step for i in range(n_rim)]   # 스포크 '사이'
        r_f = (r_ro + r_ri) / 2.0                                   # 체결구 반경
        for c in cuts:                       # 랩 안에 2xM5 + 1xØ6 도웰
            for off, d in ((-RIM_LAP_DEG * 0.3, RIM_BOLT_CLR), (0.0, GB.DOWEL_D),
                           (+RIM_LAP_DEG * 0.3, RIM_BOLT_CLR)):
                a = math.radians(c + off)
                rim -= bd.Pos(r_f * math.cos(a), r_f * math.sin(a), 0) * \
                    bd.Cylinder(d / 2, width)
        hi = bd.Pos(0, 0, w_rim / 2) * bd.Cylinder(R * 2, w_rim)     # 랩 상반
        lo = bd.Pos(0, 0, -w_rim / 2) * bd.Cylinder(R * 2, w_rim)    # 랩 하반
        for i in range(n_rim):
            c0, c1 = cuts[i], cuts[i] + step
            core = rim & GB._wedge(c0 + RIM_LAP_DEG / 2, c1 - RIM_LAP_DEG / 2,
                                   R * 1.05, width * 1.2)
            b0 = rim & GB._wedge(c0 - RIM_LAP_DEG / 2, c0 + RIM_LAP_DEG / 2,
                                 R * 1.05, width * 1.2) & hi
            b1 = rim & GB._wedge(c1 - RIM_LAP_DEG / 2, c1 + RIM_LAP_DEG / 2,
                                 R * 1.05, width * 1.2) & lo
            sec = core + b0 + b1
            sec.label = "RIM_alloy_seg"
            parts.append(sec)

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
    v_old = math.pi * (46.0 ** 2 - 20.0 ** 2) * (WHEEL_WIDTH * RIM_W_FRAC)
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
    r_ro = wheel_dia / 2 - 42
    F_t = T_w / r_ro                       # 림 원주 접선력(구동토크) [N] - 보수: 이음 1개가 전담
    A_bolt = math.pi * (RIM_BOLT_D / 2) ** 2
    n_b = 2                                # 이음당 M5 2개
    w_lap = WHEEL_WIDTH * RIM_W_FRAC / 2.0  # 랩 두께 = 림 폭의 절반(축방향 랩)
    tau_b = F_t / (n_b * A_bolt)
    p_lap = F_t / (n_b * RIM_BOLT_D * w_lap)
    print("     림 이음 수요(보수: 구동 접선력 전량) F = T_wheel/r = %.0f N" % F_t)
    print("       M5 x%d 전단 tau = %.1f MPa (강 240) SF %.1f | PLA 볼트공 지압 "
          "p = %.2f MPa (허용 %.1f) SF %.1f"
          % (n_b, tau_b, 240.0 / tau_b, p_lap, des["sigma_bend"],
             des["sigma_bend"] / p_lap))
    print("       + Ø%.0f 도웰 1개(원주 정합). 절단면은 스포크 사이(중간각 %.0fdeg) - "
          "치근 대신 **스포크 뿌리를 자르지 않는다**." % (GB.DOWEL_D, 180.0 / 6))
    print("     타이어 도브테일: 목 %.0f -> 머리 %.0f mm (머리>목 = 원주방향 잠금), "
          "깊이 %.0f, 간극 %.2f" % (DOVETAIL_NECK, DOVETAIL_HEAD, DOVETAIL_DEPTH,
                                  DOVETAIL_FIT))
    print("       조립: 축방향 슬라이드 -> 림 위 스트레치 끼움(TPU 신율)이 원주 구속을 "
          "보조. 타이어 절단각은 림과 %.0fdeg 엇갈린다(이음 정렬 금지)." % (180.0 / 6))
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
