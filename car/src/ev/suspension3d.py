"""기능형 전륜 서스펜션+조향 코너 3D (build123d) -> STEP.  **전(全) PLA/TPU 판**

재료 헌법(AUTONOMOUS_QUEUE 결정 1): 알루미늄 프레임(척추 8080 + 축 크로스 4080)을
제외하면 금속 부품 제로. 구조 프린트 부품은 전부 PLA, 스프링은 TPU 엘라스토머.
금속으로 남는 것은 '구매 COTS 하드웨어'뿐이다 - 볼트/너트, 볼베어링. 이들은 3D 리프
솔리드로 모델링하지 않으므로 이 모듈이 만드는 라벨에는 STEEL_/METAL_ 이 하나도 없다
(label_audit() 가 매 실행마다 수치로 감시한다).

설계질량(결정 2): 150kg(사람 포함). 코너 동하중 F_w = 150 x 9.81 x 2.0 / 4 = 736 N.
종전 337kg(1653N) 기준으로 잡혀 있던 강재 단면을 이 하중 + PLA 허용응력으로 전부
재유도했다. 사이징 공식은 sizing_report() 가 전부 출력한다(뇌피셜 금지).

[R1 채택 2026-07-31] PLA 허용치 이원화. 종전에는 2g 과도하중에 17MPa 한 값만 걸었다.
FDM PLA 는 상온에서도 크리프하므로 '수 시간 지속되는 하중'에는 5MPa 를 걸어야 한다
(문헌: 항복의 ~1/4). 이제 모든 부재를 과도(2g x 17MPa) / 지속(1g x 5MPa) 두 케이스로
평가하고 SF 가 낮은 쪽을 지배로 본다. 단면은 손으로 적지 않고 derive_sections() 가
두 케이스를 동시에 만족하는 최소값으로 '푼다'.

브레이크: 전륜 마찰 브레이크(로터/캘리퍼/브래킷) 삭제 - 상용제동은 회생(결정 1).
        대신 정차 유지용 기계식 주차 브레이크(PLA 드럼 + PLA 밴드)를 둔다. 주차
        브레이크는 '정지 유지'만 하므로 에너지 소산 = 0 -> PLA Tg 57C 문제 없음.

더블위시본: 상/하 A암은 PLA 삼각 판재(PLA 부싱 + COTS 볼트, PLA 볼조인트),
너클/업라이트는 PLA 가공체 느낌, 스프링/댐퍼는 TPU 블록 스트럿(PLA 포스트/튜브 가이드),
PLA 스핀들/허브(COTS 볼베어링) + 조향암/타이로드(PLA). 지오메트리 실제 정렬.
좌표: 전축 x, 트랙 ±half, 바퀴중심 z=axle_z. side=+1(우)/-1(좌).
"""
from __future__ import annotations
import math
import os
import sys
import numpy as np
import build123d as bd

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
# 프레임측 기준값은 재선언 금지 - frame3d 공개상수를 읽기전용으로 받는다(단일 진실원천).
from ev.frame3d import PROFILES, CROSS_PROFILE, SPINE_HALF_W, Z_TOP, SADDLE
# 프린터 공정값도 재선언 금지 - 베드는 gearbox_spur3d, 베드여유/분할 SF 는 powertrain3d
# (반축 분할)가 이미 선언한 값을 그대로 쓴다.
from ev.gearbox_spur3d import BED as PRINT_BED
from ev.powertrain3d import BED_MARGIN, SPLIT_SF
# [MECH-3] 휠 러그 체결 스펙은 powertrain3d 가 유일 선언(휠을 소유하는 파일).
# 전륜 너클도 **같은 스펙**을 쓴다 - 여기서 PCD/두께를 다시 적지 않는다.
from ev.powertrain3d import LUG, lug_flange, lug_xy, LUG_PILOT_WALL, SPOKE_HALF_W
# [TIRE 인계청산 2026-08-07] 림 보어도 마찬가지다 - 주차 기구가 쓸 수 있는 반경은
# **휠을 소유한 파일의 형상**이 정한다. 여기서 손계산 리터럴로 다시 적지 않는다.
from ev.powertrain3d import wheel_radii, RIM_RELIEF_R, RIM_RELIEF_W


# ============================ 재료 상수 (문헌 라벨값) ==========================
# 전부 문헌/벤더 라벨. 실측 시험치가 나오면 여기만 교체한다.
#
# [R1 채택 2026-07-31] PLA 허용치 이원화 - 이 파일에서 가장 중요한 안전 결정.
#   FDM PLA 는 상온에서도 크리프한다. 문헌(프린트 PLA 장기하중/크리프)은 '수 시간~수 일
#   지속되는 하중'의 실용 허용치를 항복(50~60MPa)의 약 1/4 = 5MPa 로 잡는다. 반면
#   범프/충격처럼 수십~수백 ms 만 걸리는 과도하중은 크리프가 개입하지 않으므로 종전
#   17MPa(항복의 ~1/3)를 유지한다. 따라서 모든 부재를 두 케이스로 본다:
#       과도 : 하중 x DYN(2.0)      허용 = PLA_BEND / PLA_SHEAR / PLA_BEAR_SLIDE
#       지속 : 하중 x DYN_SUS(1.0)  허용 = PLA_SUS_*  (= 위 값 x SUS_RATIO)
#   지배 = 둘 중 SF 가 낮은 쪽. 요구 SF_MIN 은 '지배 케이스'에 건다.
#   따름정리: 하중이 정확히 절반으로 주는 부재는 SF_지속 = SF_과도 x SUS_RATIO/SUS_LOAD
#   = SF_과도 x 0.588. 즉 과도 SF 가 3.40 미만이면 지속이 지배한다(리포트가 출력).
PLA_BEND = 17.0      # MPa 과도(충격/범프) 허용 굽힘/인장 (100% 인필, 평적층)
PLA_SHEAR = 9.4      # MPa 과도 허용 전단 (층간 전단이 지배)
PLA_COMP = 17.0      # MPa 과도 면압/베어링 허용
PLA_BEAR_SLIDE = 10.0  # MPa 미끄럼/회전 접촉 허용 면압 (볼조인트 컵·부싱) - 크리프+마모
PLA_E = 3300.0       # MPa 인장탄성계수 (FDM PLA 3.0~3.6GPa 중앙)

PLA_SUS_BEND = 5.0   # MPa 지속하중 허용 굽힘/인장 (문헌 라벨: 항복의 ~1/4, 크리프 지배)
SUS_RATIO = PLA_SUS_BEND / PLA_BEND        # <- 5/17 정책이 사는 유일한 지점 (0.294)
PLA_SUS_SHEAR = PLA_SHEAR * SUS_RATIO            # 2.76 MPa
PLA_SUS_COMP = PLA_COMP * SUS_RATIO              # 5.00 MPa
PLA_SUS_BEAR_SLIDE = PLA_BEAR_SLIDE * SUS_RATIO  # 2.94 MPa
# 허용치 쌍 (과도, 지속). 사이징 행은 '종류'만 지정하고 케이스별 허용치는 여기서 온다.
ALLOW = dict(bend=(PLA_BEND, PLA_SUS_BEND),
             shear=(PLA_SHEAR, PLA_SUS_SHEAR),
             comp=(PLA_COMP, PLA_SUS_COMP),
             bear=(PLA_BEAR_SLIDE, PLA_SUS_BEAR_SLIDE))

TPU_SIG = 2.0        # MPa TPU 95A 압축 사용응력 (문헌 1.5~2.5 중앙)
TPU_EPS = 0.25       # 위 응력에서의 압축변형률
TPU_ESEC = TPU_SIG / TPU_EPS       # = 8.0 MPa 할선탄성계수
# TPU 지속허용은 PLA 의 5MPa 을 그대로 쓰면 안 된다. TPU 95A 는 열가소성 엘라스토머라
# 지속압축의 파괴 모드가 '크리프 파단'이 아니라 '압축 세트(영구변형)'이고, 문헌 관리
# 기준도 응력이 아니라 지속 압축변형률 10~15% 이하다. 같은 할선계수로 응력 환산한다.
TPU_SUS_EPS = 0.15
TPU_SUS_SIG = TPU_ESEC * TPU_SUS_EPS             # = 1.20 MPa
TPU_MU_BAND = 0.35   # 밴드 브레이크 마찰계수 (PLA 드럼 x TPU/PLA 밴드, 건조 문헌 하한)
PIN_STEEL_TAU = 384.0  # MPa 8.8 강 핀/볼트 전단 허용 (0.6 x 640, 문헌 라벨)
SF_MIN = 2.0         # 요구 안전율 (지배 케이스 기준)

# ---- 하중 기준 (결정 2: 설계질량 150kg, 사람 포함) ----
DESIGN_MASS_KG = 150.0
DYN = 2.0            # 과도 동하중 계수 (범프 2g)
DYN_SUS = 1.0        # 지속 하중 계수 (주차/착석 = 정적 1g)
SUS_LOAD = DYN_SUS / DYN   # 지속/과도 하중비 (수직하중 계열 부재에만 성립) = 0.5
MU_TIRE = 0.75       # 트랙션 캡 마찰계수 (결정 2와 동일 값)
LONG_G = 0.30        # 전륜 전후하중 케이스 (전륜은 비구동·비제동 -> 범프/구름 저항 대역)
SF_TR_FOR_SUS = SF_MIN * SUS_LOAD / SUS_RATIO    # 지속이 지배하지 않는 과도 SF 문턱(3.40)


def corner_load(m_total_kg=DESIGN_MASS_KG, dyn=DYN):
    """코너 하중 [N] = m g dyn / 4. 이 모듈의 모든 사이징이 이 한 값에서 나온다."""
    return m_total_kg * 9.81 * dyn / 4.0


def tie_force():
    """타이로드 축력 [N] - subsystems3d.rack_mount_report 단일 진실원천(재계산 금지).
    순환 import 회피를 위해 호출시점 import."""
    from ev.subsystems3d import rack_mount_report
    return rack_mount_report()["F_tie"]


def load_set(sustained=False, m_total_kg=DESIGN_MASS_KG):
    """케이스별 하중 집합 - '무엇이 실제로 지속되는가'의 유일한 선언.

    지속 케이스(주차/착석/직진 순항, 수 시간 단위)에 남는 하중:
      * 수직 F_w   : 남는다(1g). 정지 스프링 프리로드도 이 하중의 결과이므로
                     스트럿-타워-프레임 경로 전체가 지속하중 부재다.
      * 횡 F_y     : 코너링 관성력. 주차/직진 중 0 -> **과도 전용**.
      * 전후 F_x   : 제동/구름저항. 정차 중 0 -> **과도 전용**.
      * 조향 F_tie : 조향 토크 반력. 정차 중 0 -> **과도 전용**
                     (=> 타이로드/조향암/조향 볼조인트는 지속 케이스가 없다).
    예외: 주차 브레이크는 '경사면에서 수 시간 유지'라 그 자체가 지속하중이다 ->
          park_sizing() 이 같은 하중에 지속 허용치를 건다(이 함수 밖에서 처리)."""
    dyn = DYN_SUS if sustained else DYN
    F_w = corner_load(m_total_kg, dyn)
    F_y = 0.0 if sustained else MU_TIRE * F_w
    F_x = 0.0 if sustained else LONG_G * F_w
    return dict(sustained=sustained, dyn=dyn, F_w=F_w, F_y=F_y, F_x=F_x,
                F_res=math.hypot(F_w, F_y),
                F_tie=0.0 if sustained else tie_force())


# ---- COTS(구매) 금속 예외 목록: 프린트 구조부품이 아니어서 결정 1의 대상이 아니다 ----
# 3D 리프 솔리드로 모델링하지 않으므로 라벨에도 나타나지 않는다(그래서 별도 선언).
COTS_METAL = (
    ("M12x1.75 볼트/너트 8.8", 4, "상/하암 인보드 피벗 축 (PLA 부싱 안을 관통)"),
    ("M8 볼트/T너트 8.8", 12, "타워 발판 U스트랩 클램프 + Y타이 랩 (프레임 T슬롯)"),
    ("6008 深溝 볼베어링 (40x68x15)", 4, "휠 허브 베어링 (코너당 2) - PLA 스핀들 시트에 압입"),
    ("M6 볼트", 6, "스트럿 아이/타워 판재 체결"),
    ("주차 브레이크 케이블 + 조정 너트", 2, "밴드 브레이크 액추에이션 (콕핏 -> 코너)"),
    # [MECH-3] 러그/캠 기구 하드웨어 - 수량은 LUG/park_mech() 가 푼 값이 근거다.
    ("M8 볼트/육각너트 8.8 + Ø24 대형와셔", 8, "전륜 휠 러그 (코너당 4) [MECH-3]"),
    ("M8 핀 + 강 부싱 Ø14 숄더슬리브", 2, "주차 캠 피벗 (코너당 1) [MECH-3]"),
    ("M8 핀 + 강 부싱 Ø8", 4, "주차 캠 풀링크 / 밴드 고정단 핀 [MECH-3]"),
    ("M6 볼트/너트 8.8", 8, "주차 드럼 웹 -> 허브 배럴 (코너당 4) [MECH-3]"),
    ("볼 디텐트 플런저 M8", 2, "주차 캠 조정 디텐트 (코너당 1) [MECH-3]"),
    # [W2D] 베드 초과 부재 분할이 만든 체결구 - 수량은 splice_plan() 이 푼 값이
    # 유일 진실원천이고 splice_report() 가 매 실행 출력한다(여기 숫자는 코너 1개 기준).
    ("M8 볼트/너트 + 와셔 8.8", 10, "하암 랩 스플라이스(스팬 6 + 밑변 4) [W2D]"),
    ("M8 볼트/너트 + 와셔 8.8", 6, "상암 랩 스플라이스(이음 2개) [W2D]"),
    ("M8 볼트/너트 8.8", 1, "Y타이 랩 스플라이스 [W2D]"),
    ("M6 볼트/너트 8.8", 4, "쇼크타워 다리C 플러그 이음 [W2D]"),
)

# ============================ 단면/치수 상수 ==================================
# 값의 근거는 전부 sizing_report() 가 공식과 함께 출력한다.
# [R1] '하중이 정하는 치수'는 여기서 선언하지 않는다 - derive_sections() 가 과도/지속
# 두 케이스를 풀어 정하고 모듈 전역에 채운다(선언-구현 간극 금지). 아래에 남은 것은
# 유도의 입력이거나, 하중과 무관한 패키징/COTS 치수뿐이다.
#   유도 대상: LCA_T, LCA_PIVOT_DZ, UCA_T, SPINDLE_R, LEGA_SEC, TOWER_SEC,
#              TOWER_PLATE[2], FOOT_STRAP["pad_t"], BRACE_PAD["t"], PARK band_t/band_w
LCA_BUSH_R, LCA_BUSH_L = 18.0, 36.0
UCA_BUSH_R, UCA_BUSH_L = 16.0, 30.0
PIVOT_BOLT_R = 6.5              # COTS M12 볼트 반경(부싱 내경)
LCA_BALL_R, UCA_BALL_R = 16.0, 13.0
HUB_R, HUB_W = 40.0, 30.0
# [MECH-3] HUB_W 42 -> 30. 러그 플랜지(t_fl)와 러그 보스(t_boss/2)가 휠 평면 안쪽
# 축방향 공간을 먹는데, 인보드 한계는 업라이트 보스 바깥면(휠평면 -38mm)이다.
# 6008 x2 를 스페이서 없이 배면조합(15x2 = 30)하면 배럴이 30 으로 줄어 전부 들어간다.
# 배열 간격이 30 으로 좁아진 대가는 hub_layout() 리포트가 베어링 반력으로 출력한다.
BEARING = (40.0, 15.0)          # COTS 6008 내경 Ø x 폭 [mm] (스핀들 베어링 시트)
UPRIGHT_SEC = (64.0, 58.0)      # 업라이트 박스 단면 (w, h) - 3D 와 사이징의 단일 선언
SPINDLE_ARM = 55.0              # 휠 하중작용선 -> 스핀들 뿌리 거리 [mm]
UPRIGHT_ARM = 50.0              # 합력 -> 업라이트 뿌리 모멘트 팔 [mm]
UCA_GEOM = dict(b_u=236.0, h_u=342.0,   # 상암 삼각판 밑변 / 높이
                s_hole=156.0,           # 볼조인트 -> 스트럿 관통구 중심 거리
                d_bj=170.0, h_lo=147.0,  # 상/하 볼조인트 Z간격 / 접지면->하부 볼조인트
                v_frac=0.25)            # 상암에 유입되는 수직분 가정(킹핀오프셋/범프 비대칭)

# ---- 코너 하드포인트 기준값 (사이징이 쓰는 '기본 어셈블리' 치수, 단일 선언) ------
X_AXLE_REF, TRACK_REF, AXLE_Z_REF = 1050.0, 1250.0, 225.0
CROSS_TOP_DZ = Z_TOP            # 전축 크로스/척추 상면 Z - 휠축 Z (frame3d 단일 선언)
CROSS_TOP_Z_REF = AXLE_Z_REF + CROSS_TOP_DZ      # 265
X_CROSS_REF, X_SADDLE_REF = 900.0, SADDLE["x"]
SADDLE_FOOT_Y = SADDLE["foot_y"]
# 새들 상면 Z 는 '호출부(assembly)가 주는 값'이고 frame3d 가 유일 선언이다 - SADDLE["t"]
# 가 두꺼워지면(강재 t8 -> PLA t16) 같이 올라간다. 여기 기준값은 그 식을 그대로 재사용
# 하고(리터럴 273 금지), 브레이스 발판 두께는 이 값에 **상대적으로만** 유도된다.
SADDLE_TOP_Z_REF = AXLE_Z_REF + Z_TOP + SADDLE["t"]
LCA_HP = dict(dx=155.0, y_in=120.0)   # 하암 인보드 피벗: X스팬 반값 / 피벗 |Y|
LCA_PIVOT_DZ0 = -52.0           # 하암 피벗 Z 오프셋의 '기하 상한'(종전 설계값)
BJ_LO_DY, BJ_UP_DY = 80.0, 105.0      # 하/상 볼조인트: 트랙 반값에서 인보드 |Y|
STRUT_PICKUP_DY = 265.0         # 스트럿 하단 픽업: 트랙 반값에서 인보드 |Y|
# ---- 간섭 수정 (2026-07-31, 차량 조립 실측에서 나온 두 건) --------------------
# (a) 하암 인보드 부싱이 전축 크로스멤버(AL4080, 하면 z=185)를 6,419mm3 관통했다.
#     부싱 상단 = axle_z + dz + LCA_BUSH_R = 225-52+18 = 191 > 185. LCA_T 를 키우면
#     판재 상단(= axle_z+dz+LCA_T/2)도 같이 올라가 더 나빠진다. -> 피벗 Z 를 내린다.
# (b) 쇼크타워 다리C 의 미터컷(축직교) 끝단 최저 코너가 척추 새들 상판을 987mm3
#     파고들었다. -> 브레이스 발판 두께를 '실제 딥 + 여유'로 유도한다(BRACE_PAD).
LCA_CROSS_CLEAR = 3.0           # 하암 상단 -> 크로스 하면 요구 여유 [mm]
BRACE_CLEAR = 3.0               # 다리C 미터컷 최저코너 -> 새들 상면 요구 여유 [mm]
PAD_T_MAX = 11.0                # 발판 두께 상한(타이로드가 발A 발판 위를 스침)

TOWER_SEC_W = 28.0              # 쇼크타워 다리 B/C 각관 폭 [mm] (타이로드 스윕이 정한 상한)
# ---- 타이로드 스윕이 지배하는 다리 배치 (본 세션에서 수치로 다시 푼 항목) ----
# 타이로드는 랙(x=855, z=287)에서 너클(x~930, z=285)까지 '전축 크로스 상면(z=265)
# 바로 위 20mm'를 지나며, 조향 스윕(랙 ±65) 동안 y 155~579 를 부채꼴로 쓸고 간다.
# 즉 크로스 상면에 발을 딛는 타워 다리는 전부 이 부채꼴을 피해야 한다. 종전 코드는
# 레그A 만 검사했는데, 실측해보니 **레그B 도 풀록에서 타이로드와 겹쳐 있었다**
# (30x30 강관 기준 -13mm). lega_dogleg_report() 가 이제 3다리 전부를 스윕한다.
# 해법(전부 수치로 확정):
#   * 레그A : 발을 x_cross(900) -> U스트랩 후면 웹 중심 x=877 로 물리고, z=296
#             (로드 상단 295 바로 위)까지 '수직 스텁'으로 세운 뒤 상판으로 킥크.
#             수직 스텁이라 x가 로드 평면을 지나는 동안 877 로 고정된다.
#             y=460 에서 로드 최소 x = 906.7 -> 여유 = 906.7-8-16 = 5.2mm.
#   * 레그B : 발을 x_cross(900) -> U스트랩 '전면' 웹 중심 x=923 으로 옮긴다. y=250
#             에서 로드 최대 x = 895.3 이므로 전면 웹 쪽은 통째로 비어 있다.
#             (발을 인보드 y<216 으로 빼는 안은 폐기 - 하암 판재 뒷날이 y=216 에서
#              x=930 까지 밀려와 U스트랩 전면 웹을 때린다. 실측 간섭 14,569mm3.)
#   * 단면 : 위 여유가 다리 반폭을 14mm 로 묶는다 -> 폭 28 고정(TOWER_SEC_W),
#            벽두께만 유도한다. 레그A 는 스텁 편심(e~16mm)이 있어 중실이고, 폭 자체를
#            결합응력(축력+편심굽힘)으로 유도한다 - 다만 폭이 커지면 타이로드 여유가
#            줄어드므로 lega_dogleg_report() 가 매 실행 수치로 감시한다.
LEGA_KINK_Z = 296.0             # 킥크 높이(타이로드 상단 295 바로 위). e = 15.9mm
# ---- [MECH-3b] 다리C 상단 절점: 조향 칼럼 회랑 회피 (판재 로컬 오프셋) --------------
# 문제(실측 2026-08-03): 다리C(척추 새들 -> 타워) 축선이 **랙 피니언 축을 10.3mm 옆으로
# 스치며 지나간다**. 칼럼 하단 U조인트 중심(z=322.9)에서 35.7mm 위가 바로 그 최근접점
# 이라, 칼럼을 어느 방향으로 꺾어도(카르단 등속 β1=β2 유지 시 β<=30deg) 35.7*tan β
# 밖으로 못 나간다 - 방향 스윕 실측 결과 β=45deg 에서도 축선간 34.5mm 로 Ø34 튜브가
# 안 들어간다. 즉 **칼럼 라우팅만으로는 풀 수 없는 패키징 충돌**이다(수치 증명 완료).
# 해법: 다리C 상단 절점을 판재 평면에서 '인보드+전방'으로 옮겨 회랑을 비운다.
#   (a_out, a_aft) = 판재 로컬 (아웃보드, 후방) 성분. C 는 종전 (-50, 0) = 순인보드.
#   스윕(6x4x3 = xs/foot_y/절점, 칼럼 축선-다리C 솔리드 실측거리 기준) 채택값:
#       (-56, -30) + 새들 발 Y 35->20 -> 축선-다리C 15.7mm (종전 1.6mm)
#   -56 은 '다리 각관(28)이 판재(140) 밖으로 안 나가는' 한계(70-14). 절점 오프셋이
#   50 -> 63.5 로 커지므로 판재 국부굽힘 팔도 같이 커진다 -> PLATE_T 재유도로 흡수
#   (derive_sections (6c) 가 max 절점오프셋을 쓴다. 손으로 안 적는다).
LEGC_NODE = (-56.0, -30.0)
CROSS_SEC = (PROFILES[CROSS_PROFILE]["w"], PROFILES[CROSS_PROFILE]["h"])   # 40 x 80
TOWER_PLATE_W = 140.0           # 상단 마운트 판재 평면치수 (w = d) [mm]
PLATE_HOLE_D = 32.0             # 판재 스트럿 관통구 Ø (순폭 = TOWER_PLATE_W - 이 값)
BRACE_PAD_LX = 60.0             # 새들 위 브레이스 발판 X 길이 [mm]
BRACE_PAD_LY_MAX = 60.0         # 발판 Y 폭 상한 - 실제 폭은 좌우 발판이 중심선에서
BRACE_PAD_CTR_GAP = 4.0         #   서로 닿지 않도록 foot_y 에서 유도한다(아래).
BRACE_PAD_COVER = 6.0           # 발판이 다리 발자국보다 최소 이만큼은 넓어야 한다

# 유도 단면의 '자리'만 미리 만든다(0.0 = 아직 안 풀렸다는 뜻). derive_sections() 가
# 채우고, 채워졌는지는 같은 함수가 assert 로 확인한다 - 손으로 적은 시드값은 없다.
TOWER_SEC = [TOWER_SEC_W, TOWER_SEC_W, 0.0]        # 다리 B/C 각관 (w, h, t)
LEGA_SEC = [0.0, 0.0, 0.0]                         # 다리 A 중실 각봉 (w, h, t=w/2)
TOWER_PLATE = [TOWER_PLATE_W, TOWER_PLATE_W, 0.0]  # 상단 마운트 판재 (w, d, t)
# 새들 브레이스 발판: X 길이는 고정, Y 폭은 발 Y(=frame3d.SADDLE["foot_y"])에서
# 유도한다 - 발이 중심선으로 오면 좌우 발판이 서로 겹치기 때문이다. t 는 미터컷 딥.
BRACE_PAD = dict(lx=BRACE_PAD_LX,
                 ly=max(min(BRACE_PAD_LY_MAX,
                            2.0 * (SADDLE_FOOT_Y - BRACE_PAD_CTR_GAP / 2.0)),
                        TOWER_SEC_W + BRACE_PAD_COVER))
LCA_T = UCA_T = SPINDLE_R = LCA_PIVOT_DZ = 0.0     # derive_sections() 가 채운다

# ---- TPU 엘라스토머 스프링 스트럿 (코일오버 폐기) ----
# 환형 TPU 디스크 스택을 PLA 포스트(내측 좌굴 가이드) 둘레에 끼우고 PLA 외통이 감싼다.
# 자유 벌지면을 남겨야 형상계수 S 가 작아지고(=구속 강성증가 없음) TPU_ESEC 가 성립한다.
STRUT = dict(post_d=32.0,       # PLA 가이드 포스트 Ø (하단 아이에 고정, 정지 부재)
             tpu_id=36.0,       # TPU 환형 내경 (포스트와 2mm/측 벌지 간극)
             tpu_od=48.0,       # TPU 환형 외경 (2g 사용응력 <= TPU_SIG 가 정한 값)
             n_disc=4, disc_h=50.0, shim_t=5.0,   # 4단 x 50 + PLA 심 3장 x 5 = 215
             tube_id=55.0, tube_t=5.0,            # PLA 외통 (OD 65)
             piston_od=51.0,    # PLA 피스톤관 (외통 안에서 활동, TPU 상단을 누른다)
             eye_r=18.0, eye_l=24.0, eye_bore=6.5,
             hat_r=30.0, hat_t=12.0)

# ---- 주차 브레이크 (기계식, 정차 유지 전용) ----
# [R1] 주차 브레이크는 '경사면에서 수 시간 유지'한다 -> 하중 자체가 지속하중이다.
# 2g 를 곱하지 않는 대신 허용치를 지속(5.0MPa)으로 낮춘다 -> 밴드 단면을 재유도.
# band_w/band_t 는 derive_sections() 가 정한다(밴드는 드럼 폭 안에 들어와야 한다).
# [MECH-3] 드럼 치수는 **패키징이 정한다**(강도는 압도적 여유 - park_sizing 참조).
#   drum_od 180 -> 150 : 드럼 셸은 휠평면 -29 ~ -61 축방향 구간에 살아야 한다
#     (인보드 한계 = 업라이트 박스 바깥면 -63). Ø180 은 그 구간에서 업라이트를
#     반경 84~90 으로 관통했다(업라이트 박스 반경 max ~105). Ø150 은 관통하지
#     않으면서 밴드 외경 84.5 로 림 내경 157 사이에 기구 공간 72mm 를 남긴다.
#   wrap 270 -> 300 : 밴드 끝단을 상단 60deg 틈으로 모으면 앵커/레버가 한자리에
#     모이고, 캡스턴 비가 5.20 -> 6.24 로 올라 인장단 T1 이 내려간다.
PARK = dict(grade=0.20,         # 유지 등판 구배 20%
            drum_od=150.0, drum_t=6.0, drum_w=32.0, web_t=6.0,
            band_side_gap=4.0,  # 밴드 양측 여유(드럼 폭 - 2 x 이 값 = 밴드 폭)
            wrap_deg=300.0)

# ---- [MECH-3] 주차 밴드 액추에이션 기구 (캠 레버 + 케이블 + 리턴 + 래칫) --------
# 좌표계: 코너 로컬 (x_rel, z_rel) = 휠축을 원점으로 한 차량 X-Z 평면. dz = 휠 평면
# 기준 축방향 오프셋(바깥 +). 기구는 밴드 바깥 환형(밴드 외경 ~ 림 보어)에 산다 -
# 두 반경은 전부 hub_layout() 이 유도한다(여기에 숫자를 적지 않는다).
# 각도 규약: 밴드 틈은 상단 중심(90deg), 끝단은 90 +- wrap 여각/2 = 60deg / 120deg.
PARK_CAM = dict(
    ear_r=100.0,        # 밴드 끝단 러그(귀)의 핀 반경 [mm] - 밴드 밖으로 세운 탭
    link_len=80.0,      # 인장단 <-> 캠 핀 풀링크 길이 [mm] (밴드 접선방향)
    a_band=30.0,        # 캠 피벗 -> 풀링크선 수직거리 [mm] (= 밴드측 모멘트팔)
    arm_c=(5.0, 40.0),  # 피벗 -> 케이블 핀 벡터 (x_rel, z_rel) [mm]
    t_lever=27.0,       # 캠 레버 판 두께(축방향) [mm] - 축방향 여유 전량을 쓴다
    pin_d=8.0,          # COTS M8 피벗/핀 (지압은 강 부싱이 받는다 - park_mech 가 푼다)
    lever_gap=2.0,      # 앵커판 <-> 레버 축방향 간극 [mm]
    plate_t=12.0,       # 앵커 브래킷 판 두께
    ratchet_r=45.0,     # 래칫 피치반경 [mm]
    n_tooth=16,         # 래칫 잇수(유지 각도 분해능)
    tooth_h=6.0,        # 래칫 이 높이 [mm]
    ret_frac=0.12,      # 리턴 스프링이 잡아먹는 캠 모멘트 비율(작용력 대비) - 설계 목표
    ret_eps=0.06, ret_h=28.0,   # TPU 블록 사용변형률/높이 -> 단면은 park_mech 가 푼다
    stroke_clear=0.5,   # 해제시 밴드가 벌어져야 하는 반경 간극 [mm]
)

# ---- T슬롯 홈 치수 (frame3d.profile_face 의 Rectangle(8,12) 슬롯홈) -----------
# frame3d 는 이 값을 상수로 노출하지 않고 함수 안 리터럴로 갖고 있다(그 파일은 본
# 세션 소유가 아니라 상수화하지 않았다). 여기 재선언한 값이 실제 홈과 일치하는지는
# strap_closure_report() 의 솔리드 실측(스트랩 키 vs AL 간섭 0 + 접촉거리 0)이
# 감시한다 - 값이 틀리면 키가 AL 솔리드를 파고들어 간섭>0 으로 즉시 드러난다.
SLOT_W, SLOT_D = 8.0, 6.0        # 홈 폭 / 부재 안쪽 유효 깊이
# 척추 8080 하면 홈 중심 |Y|: frame3d 는 cy = -w/2 + 20 + i*40 (nx=2 -> -20, +20)
SPINE_SLOT_CY = SPINE_HALF_W - 20.0

# ---- J1/J2 조인트 폐합 지오메트리 (2026-07-30 J1/J2 처방 유지, PLA 재사이징) ----
# 처방 자체(면베어링 + 하중 직교 슬롯의 전단 키 + 좌우 자기평형 Y타이)는 하중경로가
# 옳으므로 그대로 두고, 재료만 강재 -> PLA 로 바꾸며 단면을 재유도했다.
#   * bot_t 8 -> 20 : 하판 굽힘이 PLA 17MPa 에서 SF2 를 내려면 t>=13.3 (공식 아래).
#   * pad_w 70 -> 78 : 하면 전단 키의 '뿌리 전단'(PLA 9.4MPa)이 지배 -> 키 길이 확보.
#                      발A(y=460) 발판이 크로스 끝(y=500) 안에 들어오는 상한이 78.
#   * yt.t 8 -> 14  : Y타이 압축 좌굴이 PLA E=3300 에서 지배(강재 E의 1/64).
#   * Y타이 키 : 종전엔 z_bot(스트랩 하면)에서 척추 하면까지 20mm 를 '가느다란 탭'
#                하나로 세우고 있었다. PLA 로는 탭 뿌리 굽힘 SF 0.33 -> 파탄. 그래서
#                척추 하면까지 올라가는 PLA 페데스탈(28x26x20)로 받치고, 그 위에
#                물림깊이 5mm 짜리 '짧은 키'만 남겼다(모멘트 팔 = key_d/2 = 2.5mm).
# 배치 제약(전부 솔리드 실측으로 확인 - strap_closure_report):
#   * 하암(LCA) 인보드 부싱이 x 877~913 을 점유 -> Y타이 바는 x 844~872 로 물러선다.
#   * 하암 판재 앞날은 y=215 에서 x=930 -> U스트랩 전면 웹(x 920~926)과 3.6mm 이격
#     (그래서 fl_t 는 6.0 을 유지한다 - 키우면 하암을 때린다. 강도는 SF 4 로 충분).
#   * 타이로드가 발A 발판 위를 스친다 -> pad_t 는 11mm 가 상한(그 이상이면 간섭).
#     lega_dogleg_report()/strap_closure_report() 가 매번 수치로 감시한다.
# [R1] pad_t 는 여기서 선언하지 않는다 - 발판 캔틸레버를 지속/과도 두 케이스로 풀어
#      derive_sections() 가 채운다(상한 PAD_T_MAX 로 클램프하고 SF 를 수치로 감시).
#      bot_t/fl_t/키 치수의 용량 공식은 joints.py 가 갖고 있으므로 여기서 재유도하지
#      않는다. 지속 케이스는 '과도 요구치 x sqrt(SUS_LOAD/SUS_RATIO) = x1.304' 로
#      환산되며(하중 절반, 허용 0.294배, 용량 t^2) sizing_report 가 수치로 출력한다.
FOOT_STRAP = dict(fl_t=6.0,      # 전/후면 웹(플랜지) 두께 [mm]
                  bot_t=20.0,    # 하면 스트랩 판 두께 (강성 = 압력 재분배 전제)
                  pad_w=78.0,    # 발판/스트랩 Y폭
                  aft=30.0,      # 하판이 크로스 후면 밖으로 뻗는 길이(Y타이 랩면)
                  key_w=7.0,     # 하면 슬롯 전단 키 폭(홈 8 - 사방 0.5 간극)
                  key_d=5.0)     # 키 물림 깊이(홈 유효깊이 6 중 5)
YTIE = dict(t=16.0,              # Y타이 바 두께 [mm] (PLA 좌굴 지배, 스팬 280)
            w=28.0,             # Y타이 바 X폭 (x 844~872, LCA 부싱 x877 회피)
            key_w=7.0, key_d=5.0,   # 척추 하면 슬롯 전단 키
            key_inset=1.0,       # 키 X 양끝 인셋
            ped_y=26.0,          # 척추 하면까지 받치는 PLA 페데스탈 Y길이
            y_in=14.0,           # 바 인보드 끝 |Y| (좌우 바 28mm 이격)
            n_bolt_foot=2)       # 발판 랩 볼트 수(측당 발마다, COTS M8)


FILLET_R = 3.0                   # 프로파일 외곽 라운드 (frame3d.profile_face: fillet r=3)


def strap_geom(x_cross=X_CROSS_REF, cross_top_z=CROSS_TOP_Z_REF,
               cross_w=CROSS_SEC[0], cross_h=CROSS_SEC[1]):
    """U스트랩/Y타이 파생좌표 + 유효 베어링 치수 단일 진실원천.

    소비자: shock_tower(형상), strap_closure_report(실측검증), joints.py(J1/J2 용량).
    어떤 수치도 두 파일에서 계산하지 않는다(E 지침)."""
    sw, yt = FOOT_STRAP, YTIE
    z_cross_bot = cross_top_z - cross_h              # 크로스 하면 = 척추 하면 (185)
    z_bot = z_cross_bot - sw["bot_t"]                # 스트랩 하판 하면 (165) = Y타이 상면
    x_r, x_f = x_cross - cross_w / 2.0, x_cross + cross_w / 2.0      # 후면 880 / 전면 920
    x_b1 = x_f + sw["fl_t"]                          # 하판 전단 (926)
    x_b0 = x_r - sw["fl_t"] - sw["aft"]              # 하판 후단 (844) = Y타이 후단
    x_web_r = x_r - sw["fl_t"] / 2.0                 # 후면 웹 중심 (877) = 레그A 스텁 축
    return dict(z_cross_bot=z_cross_bot, z_bot=z_bot, x_r=x_r, x_f=x_f,
                x_b0=x_b0, x_b1=x_b1, x_t0=x_b0, x_t1=x_b0 + yt["w"],
                x_web_r=x_web_r,
                z_key_top=z_cross_bot + yt["key_d"],
                # 하면 순접촉 폭: 외곽 라운드 2개 + 하면 슬롯홈을 뺀 실접촉
                brg_w=cross_w - 2 * FILLET_R - SLOT_W,
                # 전/후면 순접촉 높이: 라운드 2개 + 그 면의 슬롯홈 2줄(각 SLOT_W 높이)
                face_h=cross_h - 2 * FILLET_R - 2 * SLOT_W,
                key_len=yt["w"] - 2 * yt["key_inset"],
                ped_h=sw["bot_t"], ped_y=yt["ped_y"],
                strap_w=sw["pad_w"])


def _orient_z_to(a, d, x_dir=None):
    """원점에서 +Z로 만든 물체를, 점 a에서 방향 d를 향하도록 놓는 Location.

    [2026-07-30 결함수정] 종전 구현 `Pos(a)*Rot(0, 90-pitch, yaw)` 는 틀렸다.
    build123d의 Rot(X,Y,Z)는 Z회전을 먼저 적용(Rx.Ry.Rz)하므로 yaw가 pitch보다
    먼저 먹어 결과 방향이 d가 아니라 'XZ평면으로 기울어진' 벡터가 된다. 오일러 순서
    의존을 없애려 Plane(z_dir=)로 직접 지정한다."""
    d = np.array(d, float)
    d = d / (np.linalg.norm(d) + 1e-12)
    if x_dir is None:
        return bd.Plane(origin=tuple(np.array(a, float)), z_dir=tuple(d)).location
    return bd.Plane(origin=tuple(np.array(a, float)),
                    x_dir=tuple(np.array(x_dir, float)), z_dir=tuple(d)).location


def _rod(p1, p2, r, label, cap=0.0, caps=(True, True)):
    """p1->p2 원통 로드. cap>0 이면 지정한 단(caps)에 볼조인트 구.
    caps=(True,False): p1측만 구를 만든다(상대 부재가 이미 볼을 갖고 있을 때 -
    같은 볼조인트를 두 번 모델링하지 않기 위함)."""
    a, b = np.array(p1, float), np.array(p2, float)
    L = float(np.linalg.norm(b - a))
    if L < 1e-6:
        return []
    d = (b - a) / L
    rod = _orient_z_to(a + (b - a) / 2, d) * bd.Cylinder(r, L)
    rod.label = label
    out = [rod]
    if cap > 0:
        for c, want in zip((a, b), caps):
            if not want:
                continue
            s = bd.Pos(*c) * bd.Sphere(cap)
            s.label = label
            out.append(s)
    return out


def _bar(p1, p2, h, t, label, up=(0.0, 0.0, 1.0)):
    """p1->p2 직사각 봉. h = up 과 직교하는 폭(=굽힘 깊이), t = up 방향 두께.
    조향암처럼 '하중이 한 평면 안에서만 걸리는' 부재는 원봉보다 직사각이 효율적이다."""
    a, b = np.array(p1, float), np.array(p2, float)
    L = float(np.linalg.norm(b - a))
    d = (b - a) / L
    obj = _orient_z_to(a + (b - a) / 2, d, x_dir=up) * bd.Box(t, h, L)
    obj.label = label
    return obj


# ============ [W2D] 베드 초과 부재 분할 (랩 스플라이스 / 플러그 스플라이스) ========
# 왜 필요한가: parts_export 가 베드 256^3(Z회전 탐색)에 대해 PLA_LCA 414 / PLA_UCA 386 /
# PLA_tower_ytie 368 / PLA_tower_leg_C 260x189 을 OVERSIZE 로 잡았다. 이 절은 그 넷을
# **수치로** 나눈다 - 조각수·절단위치·랩길이·텅 두께비를 전부 '푼다'(손으로 적지 않는다).
#
# 랩 스플라이스의 물리(왜 반두께 랩이 아닌가):
#   판재를 절단면에서 t/2 씩 겹치면 각 텅의 단면계수가 Z=b(t/2)^2/6 = 원단면의 1/4 이
#   되어 응력이 4배가 된다. 등강도 삼각판은 스팬 전체에서 sigma 가 일정하므로(=SF 2)
#   4배는 곧 SF 0.5 다. 그래서 텅 두께비 f = t_tongue/t 를 **강도식으로 푼다**:
#       sigma = 6 M / (b (f t)^2) <= allow  ->  f = sqrt(6 M SF /(b t^2 allow))
#   f 가 1.0 이면 랩 대역 총두께가 2t 인 '국부 보스'가 된다(질량 증가는 리포트가 출력).
BOLT_EDGE_K = 1.5        # 볼트 연단거리 = 이 계수 x 볼트경 (판재 관용값)
ARM_BOLT_D = 8.0         # 상/하암 스플라이스 볼트 M8 (COTS)
TIE_BOLT_D = 8.0         # Y타이 스플라이스 볼트 M8 (랩이 짧아 1개/열로 간다)
LEG_BOLT_D = 6.0         # 타워 다리 스플라이스 볼트 M6
LEG_PLUG_FIT = 0.30      # 각관 플러그 사방 간극 [mm]
SPLICE_LAP_REQ = 80.0    # 요구 랩 길이 [mm] (베드가 허용하는 한 이 값을 쓴다)
BED_LIM = min(PRINT_BED[0], PRINT_BED[1]) - BED_MARGIN     # 평면 조각 한계 [mm]


def _big(axis, c, sgn, B=4000.0):
    """반공간 박스: sgn=-1 -> axis <= c, +1 -> axis >= c."""
    i = {"x": 0, "y": 1, "z": 2}[axis]
    o = [0.0, 0.0, 0.0]
    o[i] = c + sgn * B / 2
    return bd.Pos(*o) * bd.Box(B, B, B)


def _slab(axis, c, w, B=4000.0):
    """축 axis 방향 폭 w 의 무한 슬래브(중심 c)."""
    i = {"x": 0, "y": 1, "z": 2}[axis]
    o = [0.0, 0.0, 0.0]
    o[i] = c
    s = [B, B, B]
    s[i] = w
    return bd.Pos(*o) * bd.Box(*s)


def _plane_side(origin, n_hat, sgn, B=4000.0):
    """판재 중립면 기준 반공간(sgn=+1 = 법선쪽)."""
    return bd.Plane(origin=tuple(np.array(origin, float)),
                    z_dir=tuple(sgn * np.array(n_hat, float))).location * \
        bd.Pos(0, 0, B / 2) * bd.Box(B, B, B)


def _split_plate(face, plate, t, specs, cut=None, n_hat=None, origin=None):
    """평판(중립면 face, 두께 t)을 랩 스플라이스 목록 specs 로 나눈다.

    spec = dict(parent, axis, c, lap, f, lo, hi, limit=None)
      parent : 나눌 조각의 접미(최초 조각은 "")
      axis/c : 절단면(전역 X 또는 Y = 상수)
      lap    : 겹침 길이, f : 텅 두께비
      lo/hi  : 새 조각 접미 (lo = axis 좌표가 작은 쪽)
      limit  : (axis, c, sgn) - 이 반공간 **안에서만** 랩을 만들고, 밖에서는 맞대기.
               (LCA 밑변 절단이 주 랩대역까지 침범하지 않게 하는 장치)
    반환 [(접미, 솔리드), ...]"""
    pts = np.array([(v.X, v.Y, v.Z) for v in face.vertices()], float)
    if n_hat is None:
        n_hat = np.cross(pts[1] - pts[0], pts[2] - pts[0])
        n_hat = n_hat / np.linalg.norm(n_hat)
    if origin is None:
        origin = pts.mean(axis=0)
    # [지상고 보존] 랩 대역(총두께 2ft)을 중립면에 대칭으로 두면 판재 하면보다
    # ft - t/2 만큼 **아래로** 내려간다. 하암은 그 값이 17.5mm 라 전축 최저점이
    # 129.5 -> 119.0 으로 떨어져 지상고 요구(frame3d.GROUND_CLEAR_MIN)를 깼다
    # (test_geom3d 실측). 그래서 랩 보스는 **판재 하면에 맞춰 위로만** 키운다:
    #   보스 = [하면, 하면 + 2ft]  ->  최저점이 분할 전과 정확히 같다.
    n_up = n_hat if n_hat[2] >= 0 else -n_hat

    def thick(f, sh):
        s = bd.extrude(bd.Pos(*(n_up * sh)) * face, amount=f * t, both=True)
        return (s - cut) if cut is not None else s

    pieces = {"": plate}
    for sp in specs:
        src = pieces.pop(sp["parent"])
        ax, c, L, f = sp["axis"], sp["c"], sp["lap"], sp["f"]
        sh = f * t - t / 2.0                       # 랩 대역 중심의 상방 오프셋
        og = origin + n_up * sh
        side = {+1: _plane_side(og, n_hat, +1), -1: _plane_side(og, n_hat, -1)}
        band = _slab(ax, c, L)
        tk = thick(f, sh) & band
        lim = sp.get("limit")
        R = _big(lim[0], lim[1], lim[2]) if lim else None
        made = {}
        for sgn, key in ((-1, "lo"), (+1, "hi")):
            body = src & _big(ax, c + sgn * L / 2, sgn)
            tongue = tk & side[sgn]
            if R is not None:
                body = (body & R) + (src & _big(ax, c, sgn) & _big(lim[0], lim[1],
                                                                   -lim[2]))
                tongue = tongue & R
            made[sp[key]] = body + tongue
        for h in _splice_holes(sp, n_hat, origin):     # 랩 볼트 관통공(양쪽 동시)
            for k in made:
                made[k] = made[k] - h
        pieces.update(made)
    return list(pieces.items())


def _splice_holes(sp, n_hat, origin, depth=600.0):
    """스플라이스 랩 볼트 관통공(판재 법선 방향). 위치는 splice_check 가 푼
    n_row x n_per_row 와 열간거리 d_row 를 그대로 쓴다(재유도 금지)."""
    ck = sp["check"]
    ax, cr = sp["axis"], sp["cross"]
    rows = [sp["c"]] if ck["n_row"] == 1 else \
        [sp["c"] - ck["d_row"] / 2, sp["c"] + ck["d_row"] / 2]
    n = ck["n_per_row"]
    qs = [sp["cross_c"] + sp["cross_w"] * 0.8 * ((i + 0.5) / n - 0.5)
          for i in range(n)]
    out = []
    for r in rows:
        for q in qs:
            p = {ax: r, cr: q}
            o = np.array([p.get("x", origin[0]), p.get("y", origin[1]), origin[2]],
                         float)
            out.append(bd.Plane(origin=tuple(o), z_dir=tuple(n_hat)).location *
                       bd.Cylinder(ck["d_bolt"] * 0.8 / 2 + 0.4, depth))
    return out


def _splice_bolts(axis, c, lap, cross_axis, cross_pos, d_bolt, n_hat, origin,
                  depth=400.0):
    """스플라이스 볼트 관통공(판재 법선 방향). 2열 x len(cross_pos) 개.
    열 간격 d_row = lap - 2 x 연단거리 -> 이 값이 모멘트 커플의 팔이다."""
    edge = BOLT_EDGE_K * d_bolt
    d_row = max(lap - 2 * edge, 4.0)
    holes = []
    for s in (-1, +1):
        for q in cross_pos:
            p = {axis: c + s * d_row / 2, cross_axis: q}
            o = np.array([p.get("x", 0.0), p.get("y", 0.0), 0.0], float)
            o[2] = origin[2]
            holes.append(bd.Plane(origin=tuple(o), z_dir=tuple(n_hat)).location *
                         bd.Cylinder(d_bolt * 0.8 / 2 + 0.4, depth))
    return holes, d_row


def _bolt_area(d):
    """M5/M6/M8/M10 응력단면적 [mm2] (ISO 898-1 표값)."""
    return {5: 14.2, 6: 20.1, 8: 36.6, 10: 58.0}[int(round(d))]


def _bolt_tau_allow():
    """COTS 볼트 전단허용 [MPa]. 선언은 joints.py 하나뿐이다(재선언 금지) - joints 가
    이 파일을 import 하므로 순환을 피해 **호출시점**에 읽는다."""
    from ev.joints import TAU_ALLOW
    return TAU_ALLOW


def splice_check(name, M_tr, V_tr, b, t, lap, d_bolt, n_per_row=None, n_row=2,
                 N_tr=0.0, sus=SUS_LOAD, f_max=1.0, n_max=4):
    """랩 스플라이스 1개의 이원(과도/지속) 판정 - **텅 두께비 f 와 볼트 수를 푼다**.

    (1) 텅 두께비 f : 굽힘 sigma=6M/(b(ft)^2) 과 축응력 N/(b f t) 가 과도/지속 양쪽
        에서 SF_MIN 을 만족하는 최소값(0.05 눈금, 상한 f_max=1 -> 랩 총두께 2t)
    (2) 볼트군 : 모멘트 커플 F_row = M/d_row (d_row = lap - 2 x 연단거리),
        볼트 1개 하중 F_b = hypot(F_row/n_per_row, (V+N)/n_tot).
        n_per_row 를 주지 않으면 **SF_MIN 을 만족하는 최소 개수를 푼다**.
    (3) 판정 모드 : 텅 굽힘+축 / 볼트공 지압 / 텅 연단 전단(인발) / 볼트 전단
    지속 하중은 수직하중 계열이므로 X_sus = X_tr x SUS_LOAD (load_set 과 같은 규약)."""
    tau_bolt = _bolt_tau_allow()
    M_su, V_su, N_su = M_tr * sus, V_tr * sus, N_tr * sus
    f = 0.0
    for M, N, allow in ((M_tr, N_tr, PLA_BEND), (M_su, N_su, PLA_SUS_BEND)):
        if M > 0:
            f = max(f, math.sqrt(SF_MIN * 6.0 * M / (b * t ** 2 * allow)))
        if N > 0:
            f = max(f, SF_MIN * N / (b * t * allow))
    f = min(max(_ceil_q(f, 0.05), 0.5), f_max)
    # 연단거리는 '요구값'이 아니라 **실제로 확보 가능한 값**이다 - 랩이 짧으면
    # lap/2 로 잘린다(이 클램프가 없으면 인발 전단 SF 를 과대평가한다).
    edge = min(BOLT_EDGE_K * d_bolt, lap / 2.0)
    d_row = max(lap - 2 * edge, 4.0)
    A_s = _bolt_area(d_bolt)

    def eval_n(n_pr):
        n_tot = n_row * n_pr
        F_t = math.hypot(M_tr / d_row / n_pr, (V_tr + N_tr) / n_tot)
        F_s = math.hypot(M_su / d_row / n_pr, (V_su + N_su) / n_tot)
        rows = [("텅 굽힘+축 sigma=6M/(b(ft)^2)+N/(b f t)",
                 6.0 * M_tr / (b * (f * t) ** 2) + N_tr / (b * f * t), PLA_BEND,
                 6.0 * M_su / (b * (f * t) ** 2) + N_su / (b * f * t), PLA_SUS_BEND),
                ("볼트공 지압 p=F/(d f t)", F_t / (d_bolt * f * t), PLA_COMP,
                 F_s / (d_bolt * f * t), PLA_SUS_COMP),
                ("텅 연단 전단 tau=F/(2 e f t)", F_t / (2 * edge * f * t), PLA_SHEAR,
                 F_s / (2 * edge * f * t), PLA_SUS_SHEAR),
                ("볼트 전단 tau=F/As (강8.8)", F_t / A_s, tau_bolt,
                 F_s / A_s, tau_bolt)]
        out = []
        for nm, dt, at, ds, asu in rows:
            sf_t = at / dt if dt > 1e-12 else float("inf")
            sf_s = asu / ds if ds > 1e-12 else float("inf")
            out.append(dict(mode=nm, sig_tr=dt, allow_tr=at, sig_sus=ds,
                            allow_sus=asu, sf_tr=sf_t, sf_sus=sf_s,
                            sf=min(sf_t, sf_s),
                            gov="과도" if sf_t <= sf_s else "지속"))
        return out, F_t
    if n_per_row is None:
        n_per_row = 1
        while n_per_row < n_max:
            out, _F = eval_n(n_per_row)
            if min(r["sf"] for r in out) >= SF_MIN:
                break
            n_per_row += 1
    rows, F_b = eval_n(n_per_row)
    return dict(name=name, f=f, lap=lap, d_row=d_row, edge=edge, n_row=n_row,
                n_per_row=n_per_row, n_bolt=n_row * n_per_row, d_bolt=d_bolt,
                M_tr=M_tr, V_tr=V_tr, N_tr=N_tr, b=b, t=t, F_bolt=F_b, rows=rows,
                sf=min(r["sf"] for r in rows))


def _fit_cuts(H, lim, lap_req, keepout=(), clear=4.0, step=2.0, n_min=1):
    """길이 H 의 부재를 조각 <= lim 로 나누는 (절단위치[], 랩). n 최소 -> 랩 최대 ->
    조각 균형 순으로 고른다. keepout = 절단 밴드가 걸치면 안 되는 [(a,b),...]."""
    def ok(u, lap):
        a, b = u - lap / 2 - clear, u + lap / 2 + clear
        return a >= 0 and b <= H and all(b <= k0 or a >= k1 for k0, k1 in keepout)

    def spans(us, lap):
        e = [0.0] + [u - lap / 2 for u in us]
        g = [u + lap / 2 for u in us] + [H]
        return [g[i] - e[i] for i in range(len(us) + 1)]
    for n in range(max(1, n_min), 4):
        lap = float(lap_req)
        while lap >= 12.0:
            cand = [u for u in np.arange(lap / 2 + clear, H - lap / 2 - clear + 1e-9,
                                         step) if ok(u, lap)]
            best = None
            if n == 1:
                for u in cand:
                    p = spans([u], lap)
                    if max(p) <= lim and (best is None or max(p) < best[1]):
                        best = ([u], max(p))
            elif n == 2:
                for i, u0 in enumerate(cand):
                    for u1 in cand[i + 1:]:
                        if u1 - u0 < lap:
                            continue
                        p = spans([u0, u1], lap)
                        if max(p) <= lim and (best is None or max(p) < best[1]):
                            best = ([u0, u1], max(p))
            else:
                q = (H + 3 * lap) / 4.0
                us = [q - lap / 2, 2 * q - 1.5 * lap, 3 * q - 2.5 * lap]
                if all(ok(u, lap) for u in us) and max(spans(us, lap)) <= lim:
                    best = (us, max(spans(us, lap)))
            if best:
                return best[0], lap
            lap -= 2.0
    return None, None


_SPLICE_CACHE = {}


def uca_points(side=1, x_axle=X_AXLE_REF, track_mm=TRACK_REF, axle_z=AXLE_Z_REF):
    """상암 삼각판 3정점 (단일 진실원천 - front_corner 와 splice_plan 이 같은 값을 본다)."""
    yi = side * LCA_HP["y_in"]
    _lo, up = bj_points(side, x_axle, track_mm, axle_z)
    return ((x_axle + 118.0, yi - side * 22.0, axle_z + 90.0),
            (x_axle - 118.0, yi - side * 22.0, axle_z + 90.0),
            tuple(float(v) for v in up))


def uca_strut_hole(side=1, x_axle=X_AXLE_REF, track_mm=TRACK_REF, axle_z=AXLE_Z_REF):
    """상암 판재를 관통하는 스트럿 클리어런스 홀 (front_corner 와 같은 선언) +
    그 홀이 판재에서 점유하는 Y구간 **실측**(스트럿이 기울어 단면이 타원이라 해석식
    대신 솔리드로 잰다). 반환 (hole, (y_min, y_max), r_hole)."""
    p_low, p_up = strut_axis(side, x_axle, track_mm, axle_z)
    r_hole = STRUT["tube_id"] / 2 + STRUT["tube_t"] + 4.0
    hole = _orient_z_to(p_low, p_up - p_low) * bd.Cylinder(r_hole, 900)
    face = bd.Face(bd.Wire(bd.Polyline(*uca_points(side, x_axle, track_mm, axle_z),
                                       close=True)))
    b = (bd.extrude(face, amount=UCA_T, both=True) & hole).bounding_box()
    return hole, (float(b.min.Y), float(b.max.Y)), r_hole


def _piece_names(k):
    return (["_in"] + ["_mid%d" % (i + 1) for i in range(k - 2)] + ["_out"]) \
        if k > 1 else [""]


def _plate_splice(kind, pts_in, p_out, base, t, F_tr, v_frac, keepout_y=(),
                  d_bolt=ARM_BOLT_D):
    """삼각 판재 1장의 스팬방향 랩 스플라이스를 푼다(조각수는 강도가 통과할 때까지 증가).

    모멘트: 팁(볼조인트) 하중 V 가 피벗선까지 캔틸레버 -> M(u) = V x (H - u),
    폭 b(u) = base x (H-u)/H (등강도 삼각판). 즉 절단면이 볼조인트에 가까울수록
    M 은 작지만 폭도 같이 줄어 sigma 는 스팬 전체에서 같다 - 그래서 '어디를 자르든'
    텅 두께비 f 는 거의 같고, 조각수를 정하는 것은 **베드**다."""
    y0 = float(pts_in[0][1])
    y1 = float(p_out[1])
    H = abs(y1 - y0)
    s = 1.0 if y1 > y0 else -1.0
    ko = []
    for a, b in keepout_y:
        u0, u1 = sorted((s * (a - y0), s * (b - y0)))
        ko.append((u0, u1))
    V = v_frac * F_tr
    x_c = (float(pts_in[0][0]) + float(pts_in[1][0])) / 2.0
    us = chk = None
    for n_min in (1, 2, 3):
        us, lap = _fit_cuts(H, BED_LIM, SPLICE_LAP_REQ, keepout=ko, n_min=n_min)
        if us is None:
            continue
        chk = [splice_check("%s 스팬 이음%d" % (kind, i + 1),
                            M_tr=V * (H - u), V_tr=V, b=base * (H - u) / H, t=t,
                            lap=lap, d_bolt=d_bolt) for i, u in enumerate(us)]
        if all(c["sf"] >= SF_MIN for c in chk):
            break
    if us is None:
        raise RuntimeError("%s: 베드 %.0f 에 맞는 분할을 찾지 못했다" % (kind, BED_LIM))
    names = _piece_names(len(us) + 1)
    specs, rest = [], ""
    for i, u in enumerate(us):
        c = y0 + s * u
        inner = names[i]
        outer = names[i + 1] if i == len(us) - 1 else "_r%d" % i
        lo, hi = (inner, outer) if s > 0 else (outer, inner)
        specs.append(dict(parent=rest, axis="y", c=c, lap=lap, f=chk[i]["f"],
                          lo=lo, hi=hi, cross="x", check=chk[i],
                          cross_c=x_c, cross_w=base * (H - u) / H))
        rest = outer
    return dict(kind=kind, H=H, s=s, y0=y0, y1=y1, base=base, t=t, cuts=us, lap=lap,
                specs=specs, checks=list(chk), names=names)


def splice_plan(side=1, x_axle=X_AXLE_REF, track_mm=TRACK_REF, axle_z=AXLE_Z_REF):
    """[W2D] 베드 초과 부재(하암/상암/Y타이/타워 다리C) 분할 계획을 **푼다**.
    front_corner / shock_tower / 리포트가 전부 이 결과 하나만 본다(재유도 금지)."""
    key = (side, x_axle, track_mm, axle_z)
    if key in _SPLICE_CACHE:
        return _SPLICE_CACHE[key]
    F_tr = corner_load(dyn=DYN)
    out = {}

    # ---------------- 하암 LCA (등강도 삼각판, 팁하중 = 코너 수직하중) ------------
    pv1, pv2 = lca_pivots(side, x_axle, axle_z)
    lo_bj, _up = bj_points(side, x_axle, track_mm, axle_z)
    base = abs(pv1[0] - pv2[0])
    lca = _plate_splice("LCA", (pv1, pv2), lo_bj, base, LCA_T, F_tr, 1.0)
    # 밑변(310)이 베드를 넘으면 인보드 조각을 X 로 한 번 더 나눈다 - 이 이음이 받는
    # 것은 '팁 전단을 두 피벗으로 배분하는' 횡방향 굽힘이다(M = V x base/4 보수).
    if base > BED_LIM:
        lap2 = min(SPLICE_LAP_REQ, 2.0 * (BED_LIM - base / 2.0))
        d_in = abs(lca["cuts"][0] - lca["lap"] / 2.0)        # 인보드 조각의 Y깊이
        c2 = splice_check("LCA 밑변 이음", M_tr=F_tr * base / 4.0, V_tr=F_tr / 2.0,
                          b=d_in, t=LCA_T, lap=lap2, d_bolt=ARM_BOLT_D)
        s = lca["s"]
        y_lim = lca["y0"] + s * (lca["cuts"][0] - lca["lap"] / 2.0)
        lca["specs"].append(dict(parent="_in", axis="x",
                                 c=(pv1[0] + pv2[0]) / 2.0, lap=lap2, f=c2["f"],
                                 lo="_in_r", hi="_in_f", cross="y", check=c2,
                                 cross_c=(lca["y0"] + y_lim) / 2.0, cross_w=d_in,
                                 limit=("y", y_lim, -1 if s > 0 else +1)))
        lca["checks"].append(c2)
        lca["names"] = [n for n in lca["names"] if n != "_in"] + ["_in_r", "_in_f"]
    out["LCA"] = lca

    # ---------------- 상암 UCA (스트럿 관통구가 절단금지 구간) --------------------
    up_pts = uca_points(side, x_axle, track_mm, axle_z)
    _h, y_hole, r_hole = uca_strut_hole(side, x_axle, track_mm, axle_z)
    uca = _plate_splice("UCA", up_pts, up_pts[2], abs(up_pts[0][0] - up_pts[1][0]),
                        UCA_T, F_tr, UCA_GEOM["v_frac"], keepout_y=[y_hole])
    uca["hole_y"] = y_hole
    uca["r_hole"] = r_hole
    out["UCA"] = uca

    # ---------------- Y타이 바 (축부재: 굽힘 없음, 축력만) -----------------------
    yt = YTIE
    n = tower_nodes(side=side, x_axle=x_axle, track_mm=track_mm, axle_z=axle_z)
    yr = ytie_report(side=side, x_axle=x_axle, track_mm=track_mm, axle_z=axle_z)
    ya = yt["y_in"]
    yb = abs(float(n["feet"][0][1])) + FOOT_STRAP["pad_w"] / 2.0
    H = yb - ya
    for n_min in (1, 2, 3):
        us, lap = _fit_cuts(H, BED_LIM, SPLICE_LAP_REQ, n_min=n_min)
        if us is None:
            continue
        # 볼트 수는 **푼다**(종전 n_per_row=1 고정). 축부재라 텅 두께비 f 는 하한
        # 0.5 에 붙는데, 그러면 볼트공 지압(지속 5MPa)이 유일한 지배모드가 되고
        # 1개로는 F_span 이 조금만 늘어도 SF 가 2 밑으로 떨어진다 - 실제로 새들 발
        # Y 이동(MECH-3b)으로 F_span 이 커지자 SF 1.97 로 내려갔다. 개수를 풀면
        # 같은 랩 안에서 2개로 흡수된다(splice_report 가 실수량을 출력한다).
        chk = [splice_check("Y타이 이음%d" % (i + 1), M_tr=0.0, V_tr=0.0,
                            N_tr=yr["F_span"], b=yt["w"], t=yt["t"], lap=lap,
                            d_bolt=TIE_BOLT_D, n_row=1)
               for i in range(len(us))]
        if all(c["sf"] >= SF_MIN for c in chk):
            break
    out["YTIE"] = dict(kind="YTIE", y0=ya, H=H, cuts=us, lap=lap, checks=chk,
                       names=_piece_names(len(us) + 1), N=yr["F_span"])

    # ---------------- 쇼크타워 다리 (직선 각관: 길이만 보면 된다) -----------------
    legs = {}
    N, nd, _L = leg_forces(side=side, x_axle=x_axle, track_mm=track_mm, axle_z=axle_z)
    for i in (1, 2):
        f_, tp = np.array(nd["feet"][i], float), np.array(nd["tops"][i], float)
        Ln = float(np.linalg.norm(tp - f_))
        if Ln <= BED_LIM:
            continue
        legs["ABC"[i]] = leg_splice_check("ABC"[i], abs(float(N[i])), Ln, TOWER_SEC)
    out["LEG"] = legs
    _SPLICE_CACHE[key] = out
    return out


def leg_splice_check(name, N_tr, length, sec, d_bolt=LEG_BOLT_D, fit=LEG_PLUG_FIT):
    """각관 다리의 '플러그(스피곳) 이음' - 압축은 어깨 면지압, 인장/역전은 볼트.

    n = ceil(L/BED_LIM) 등분. 이음마다 내부 플러그(단면 = 관 보어 - 사방 간극)가
    양쪽 세그먼트에 걸쳐 들어가고, 관 벽을 관통하는 볼트가 축력을 잡는다.
      어깨 면지압 : sigma = N/A_sec           (압축 - 관 단면 그대로 전달)
      플러그 압축 : sigma = N/A_plug
      볼트 지압   : p = N/(n_bolt d 2 t_wall) (벽 2장이 받는다)
      볼트 2면전단: tau = N/(n_bolt 2 As)
      플러그 길이 : 볼트 2개/측 x 연단거리 -> L_plug = 4 x BOLT_EDGE_K x d (측당)"""
    w, h, t = sec
    n_seg = max(2, math.ceil(length / BED_LIM))
    A_sec = w * h - (w - 2 * t) * (h - 2 * t)
    a_in = w - 2 * t - 2 * fit
    A_plug = a_in * (h - 2 * t - 2 * fit)
    L_plug = _ceil_q(4.0 * BOLT_EDGE_K * d_bolt, 2.0)
    A_s = _bolt_area(d_bolt)
    tau_bolt = _bolt_tau_allow()
    n_b = 2
    while n_b <= 8:
        rows = [("어깨 면지압 sigma=N/A_sec", N_tr / A_sec, PLA_COMP,
                 N_tr * SUS_LOAD / A_sec, PLA_SUS_COMP),
                ("플러그 압축 sigma=N/A_plug", N_tr / A_plug, PLA_COMP,
                 N_tr * SUS_LOAD / A_plug, PLA_SUS_COMP),
                ("볼트공 지압 p=N/(n d 2t)", N_tr / (n_b * d_bolt * 2 * t), PLA_COMP,
                 N_tr * SUS_LOAD / (n_b * d_bolt * 2 * t), PLA_SUS_COMP),
                ("볼트 2면전단 tau=N/(n 2As)", N_tr / (n_b * 2 * A_s), tau_bolt,
                 N_tr * SUS_LOAD / (n_b * 2 * A_s), tau_bolt)]
        out = []
        for nm, dt, at, ds, asu in rows:
            sf_t = at / dt if dt > 1e-12 else float("inf")
            sf_s = asu / ds if ds > 1e-12 else float("inf")
            out.append(dict(mode=nm, sig_tr=dt, allow_tr=at, sig_sus=ds,
                            allow_sus=asu, sf_tr=sf_t, sf_sus=sf_s,
                            sf=min(sf_t, sf_s),
                            gov="과도" if sf_t <= sf_s else "지속"))
        if min(r["sf"] for r in out) >= SF_MIN:
            break
        n_b += 2
    return dict(name=name, n_seg=n_seg, length=length, sec=sec, L_plug=L_plug,
                a_in=a_in, n_bolt=n_b, d_bolt=d_bolt, N_tr=N_tr, rows=out,
                sf=min(r["sf"] for r in out), seg_len=length / n_seg)


def _tube_frame(a, b):
    """_tube 와 **같은** 로컬 프레임(축 d, 로컬 x)."""
    a, b = np.array(a, float), np.array(b, float)
    d = (b - a) / np.linalg.norm(b - a)
    xh = np.array([1.0, 0.0, 0.0]) - d * float(np.dot(d, [1.0, 0.0, 0.0]))
    if np.linalg.norm(xh) < 1e-6:
        xh = np.array([0.0, 1.0, 0.0]) - d * float(np.dot(d, [0.0, 1.0, 0.0]))
    return d, xh / np.linalg.norm(xh)


def _tube_split(a, b, sec, label, plan):
    """각관을 plan(leg_splice_check) 대로 n등분 + 내부 플러그 이음. [(solid), ...]"""
    a, b = np.array(a, float), np.array(b, float)
    d, x_dir = _tube_frame(a, b)
    L = float(np.linalg.norm(b - a))
    n = plan["n_seg"]
    pts = [a + d * (L * i / n) for i in range(n + 1)]
    segs = [_tube(pts[i], pts[i + 1], sec, label=label) for i in range(n)]
    w, h, t = sec
    lp, ai = plan["L_plug"], plan["a_in"]
    n_side = max(1, plan["n_bolt"] // 2 // (n - 1))
    for j in range(1, n):
        plug = _orient_z_to(pts[j], d, x_dir) * bd.Box(ai, h - 2 * t - 2 * LEG_PLUG_FIT,
                                                       2 * lp)
        segs[j] = segs[j] + plug
        for sgn in (-1, +1):
            for k in range(n_side):
                off = sgn * lp * (0.3 + 0.45 * k / max(n_side - 1, 1))
                o = pts[j] + d * off
                hole = bd.Plane(origin=tuple(o), z_dir=tuple(x_dir)).location * \
                    bd.Cylinder(plan["d_bolt"] * 0.8 / 2 + 0.4, w * 3)
                m = j - 1 if sgn < 0 else j
                segs[m] = segs[m] - hole
                segs[j] = segs[j] - hole
    for sgm in segs:
        sgm.label = label
    return segs


def _tri_wishbone(p_in1, p_in2, p_out, thick, bush_r, bush_len, ball_r,
                  label="PLA_arm", cut=None, bore_r=PIVOT_BOLT_R, splices=None):
    """삼각 판재형 위시본(PLA): 두 인보드 피벗(PLA 부싱 + COTS 볼트) -> 아웃보드
    볼조인트(PLA 볼). cut: 판재에서 빼낼 솔리드(스트럿 관통 클리어런스 등).
    splices: splice_plan() 이 푼 스플라이스 spec 목록 - 주어지면 판재를 랩 스플라이스로 나눈다."""
    parts = []
    face = bd.Face(bd.Wire(bd.Polyline(p_in1, p_in2, p_out, close=True)))
    plate = bd.extrude(face, amount=thick / 2, both=True)
    if cut is not None:
        plate = plate - cut
    if splices:
        for sfx, piece in _split_plate(face, plate, thick, splices, cut=cut):
            piece.label = label + sfx
            parts.append(piece)
        plate = None
    else:
        plate.label = label
        parts.append(plate)
    # 인보드 부싱 (전후 X축). 내경 = COTS 볼트 관통구.
    for p in (p_in1, p_in2):
        b = bd.Pos(*p) * (bd.Rot(0, 90, 0) *
                          (bd.Cylinder(bush_r, bush_len) -
                           bd.Cylinder(bore_r, bush_len + 2)))
        b.label = label
        parts.append(b)
    # 아웃보드 볼조인트
    bj = bd.Pos(*p_out) * bd.Sphere(ball_r)
    bj.label = label
    parts.append(bj)
    return parts


# ===================== TPU 엘라스토머 스프링 스트럿 ============================
def spring_sizing(m_total_kg=DESIGN_MASS_KG, dyn=DYN, side=1, **kw):
    """TPU 블록 스프링 사이징 (공식 전개는 sizing_report 가 출력).

    A     = pi/4 (od^2 - id^2)                 환형 유효 압축면적
    sig2g = F_s / A          <= TPU_SIG        2g 에서 사용응력
    k     = E_sec A / H                        블록 강성 (H = 자유높이 = n x disc_h)
    d_st  = F_s_static / k ,  eps_st = d_st/H  정적 변형률(크리프 관측점)
    k_w   = k MR^2                             휠레이트 (가상일)
    f_n   = 1/2pi sqrt(k_w / m_sprung)         승차 고유진동수
    """
    s = STRUT
    A = math.pi / 4.0 * (s["tpu_od"] ** 2 - s["tpu_id"] ** 2)
    H = s["n_disc"] * s["disc_h"]
    MR, lever, cosang = motion_ratio(side=side, **kw)
    F_w = corner_load(m_total_kg, dyn)
    F_s = F_w / MR
    F_s_st = F_s / dyn
    k = TPU_ESEC * A / H
    d_2g, d_st = F_s / k, F_s_st / k
    k_w = k * MR ** 2
    m_corner = m_total_kg / 4.0
    m_uns = 6.0                                  # 비스프렁 추정(휠+업라이트+암 절반)
    m_spr = max(m_corner - m_uns, 1.0)
    f_n = math.sqrt(k_w * 1000.0 / m_spr) / (2 * math.pi)     # k_w N/mm -> N/m
    # 형상계수 S = 하중면적 / 자유벌지면적 (디스크 1장). S<<1 이면 구속 강성증가 없음
    S = A / (math.pi * (s["tpu_od"] + s["tpu_id"]) * s["disc_h"])
    return dict(A=A, H=H, MR=MR, F_w=F_w, F_s=F_s, F_s_st=F_s_st,
                sig_2g=F_s / A, sig_st=F_s_st / A, k=k, k_w=k_w,
                d_2g=d_2g, d_st=d_st, eps_2g=d_2g / H, eps_st=d_st / H,
                travel_wheel=(d_2g - d_st) / MR, f_n=f_n, S=S,
                m_spr=m_spr, SF_stress=TPU_SIG / (F_s / A))


def strut_lower_root(side=1, x_axle=X_AXLE_REF, track_mm=TRACK_REF,
                     axle_z=AXLE_Z_REF, clear=3.0, z0=20.0):
    """[W2D] 외통/포스트 하단이 시작해야 하는 스트럿 축 로컬좌표 [mm].

    하암 랩 보스는 '판재 하면 기준 위로 2ft' 로 자란다(지상고 보존). 그 보스가
    스트럿 픽업 바로 위에 서므로, 종전처럼 로컬 z=20 에서 외통을 시작하면 외통이
    보스 안에 파묻힌다(실측 +22,667mm3). 보스 상면 평면과 스트럿 축의 교점을
    풀어 거기서 clear 만큼 위를 뿌리로 삼는다 - 리터럴 없이 스플라이스 해에서 나온다.
    스트럿 축은 기울어 있으므로 반경 r 인 부재의 하단 림은 축 교점보다 k*r 만큼
    더 아래로 내려간다 - k = sqrt(1-(u.n)^2)/|u.n|. 그래서 평면 교점 s 와 k 를 함께
    돌려주고, 부재별로 z = s + k*r + clear 로 뿌리를 잡는다.
    (아이는 하암에 '결합'되는 부재라 그대로 둔다 - 그 겹침은 의도 접촉이다.)
    반환 dict(s, k, clear, z0)."""
    p_low, p_up = strut_axis(side, x_axle, track_mm, axle_z)
    d = p_up - p_low
    u = d / np.linalg.norm(d)
    out = dict(s=z0, k=0.0, clear=clear, z0=z0)
    try:
        sp = splice_plan(side, x_axle, track_mm, axle_z)["LCA"]["specs"][0]
    except Exception:
        return out
    f = sp["f"]
    pts = np.array([np.array(p, float) for p in
                    (lca_pivots(side, x_axle, axle_z)[0],
                     lca_pivots(side, x_axle, axle_z)[1],
                     bj_points(side, x_axle, track_mm, axle_z)[0])])
    n = np.cross(pts[1] - pts[0], pts[2] - pts[0])
    n = n / np.linalg.norm(n)
    n_up = n if n[2] >= 0 else -n
    p0 = pts.mean(axis=0) + n_up * ((2.0 * f - 0.5) * LCA_T)      # 보스 상면
    den = float(u @ n)
    if abs(den) < 1e-9:
        return out
    out["s"] = float((p0 - p_low) @ n) / den
    out["k"] = math.sqrt(max(1.0 - den ** 2, 0.0)) / abs(den)
    return out


def strut_root_z(root, r):
    """반경 r 부재의 스트럿 축 로컬 뿌리좌표 [mm] (strut_lower_root 결과 사용)."""
    return max(root["z0"], root["s"] + root["k"] * r + root["clear"])


def _strut(p_low, p_up, root=None):
    """TPU 블록 스프링 스트럿 (코일오버 대체). 축 = p_low -> p_up.

    하단 아이(LCA 볼트) -> PLA 외통(가이드) + 중심 PLA 포스트(좌굴 방지) ->
    TPU 환형 디스크 4단(사이 PLA 심) -> PLA 피스톤관 -> 상단 톱햇(타워 판재 접촉).
    포스트/피스톤이 TPU 를 반경방향으로 '완전 구속'하지 않도록 사방 간극을 둔다
    (구속하면 비압축성 잠김으로 강성이 폭증 -> spring_sizing 의 E_sec 가정 붕괴)."""
    s = STRUT
    parts = []
    a, b = np.array(p_low, float), np.array(p_up, float)
    L = float(np.linalg.norm(b - a))
    u = (b - a) / L
    loc = _orient_z_to(p_low, u)                      # 로컬 +Z = 스프링 축

    def place(zc, obj):
        return loc * bd.Pos(0, 0, zc) * obj

    z_stack0 = 25.0
    stack_h = s["n_disc"] * s["disc_h"] + (s["n_disc"] - 1) * s["shim_t"]
    z_stack1 = z_stack0 + stack_h
    z_hat = 0.99 * L                                  # 톱햇 중심(= tower_nodes 전제)

    # 하단 클레비스 아이(하암에 COTS 볼트) - 볼트축 X
    eye = bd.Pos(*a) * (bd.Rot(0, 90, 0) *
                        (bd.Cylinder(s["eye_r"], s["eye_l"]) -
                         bd.Cylinder(s["eye_bore"], s["eye_l"] + 2)))
    eye.label = "PLA_strut_eye"; parts.append(eye)

    # PLA 외통(하단 고정) - 피스톤관을 안내한다. 하단 뿌리는 하암 랩 보스 위
    # (strut_lower_root 가 푼 값). 상단 250 은 고정 -> 길이만 줄어든다.
    root = dict(s=20.0, k=0.0, clear=0.0, z0=20.0) if root is None else root
    r_tube = s["tube_id"] / 2 + s["tube_t"]
    z_tube = strut_root_z(root, r_tube)
    L_tube = 250.0 - z_tube
    tube = place(z_tube + L_tube / 2,
                 bd.Cylinder(s["tube_id"] / 2 + s["tube_t"], L_tube) -
                 bd.Cylinder(s["tube_id"] / 2, L_tube + 2))
    tube.label = "PLA_strut_tube"; parts.append(tube)

    # 중심 가이드 포스트(하단 고정, 정지) - TPU 스택의 좌굴 억제
    z_post = strut_root_z(root, s["post_d"] / 2)
    L_post = 290.0 - z_post
    post = place(z_post + L_post / 2, bd.Cylinder(s["post_d"] / 2, L_post))
    post.label = "PLA_strut_post"; parts.append(post)

    # TPU 환형 디스크 4단 + 사이 PLA 심
    for i in range(s["n_disc"]):
        z0 = z_stack0 + i * (s["disc_h"] + s["shim_t"])
        d = place(z0 + s["disc_h"] / 2,
                  bd.Cylinder(s["tpu_od"] / 2, s["disc_h"]) -
                  bd.Cylinder(s["tpu_id"] / 2, s["disc_h"] + 2))
        d.label = "TPU_spring_block"; parts.append(d)
        if i < s["n_disc"] - 1:
            sh = place(z0 + s["disc_h"] + s["shim_t"] / 2,
                       bd.Cylinder(s["piston_od"] / 2, s["shim_t"]) -
                       bd.Cylinder(s["tpu_id"] / 2, s["shim_t"] + 2))
            sh.label = "PLA_strut_shim"; parts.append(sh)

    # 피스톤관(상단 고정) - 스택 상면을 누르고 외통 안에서 활동
    pl = z_hat - z_stack1
    piston = place(z_stack1 + pl / 2,
                   bd.Cylinder(s["piston_od"] / 2, pl) -
                   bd.Cylinder(s["tpu_id"] / 2, pl + 2))
    piston.label = "PLA_strut_piston"; parts.append(piston)

    # 상단 톱햇(타워 판재에 면접촉) - p0 산출의 기준면
    top = place(z_hat, bd.Cylinder(s["hat_r"], s["hat_t"]))
    top.label = "PLA_strut_hat"; parts.append(top)
    return parts


# ===================== 조향 하드포인트 단일 진실원천 (B4 후속) =====================
# STEER_GEOM + steer_hardpoints() 가 유일한 선언이고 세 소비자(front_corner,
# subsystems3d.steering_rack, steering_kin)가 전부 이것만 읽는다.
#  - arm_dz=+60 : 타이로드가 상/하암 순간중심을 겨냥 -> 범프스티어 1차항 0.
#  - rod_end_y=220 : 타이로드를 최대한 '횡방향'으로(302mm). 패키징 한계값.
#  - arm_len=120 : 조향게인 완화 + 범프스티어 감도 감소.
#  - arm_detune_deg=-8 : 실사용역 평균 애커만 77.6%, 록에서 100%.
#  - rod_r / arm_h,arm_t : 종전 강재 봉을 PLA 로 바꾸며 재유도(sizing_report 참조).
#    타이로드는 좌굴이, 조향암은 뿌리 굽힘이 지배한다.
STEER_GEOM = dict(
    rack_dx=-195.0,        # 랙 축 X = x_axle + rack_dx  (=855)  -> assembly.STEER_DX
    rack_dz=+62.0,         # 랙 축 Z = axle_z + rack_dz  (=287)  -> assembly.STEER_DZ
    rod_end_y=220.0,       # 랙 로드엔드(=타이로드 인보드 볼) 중심 |Y|, 중립
    rack_travel=65.0,      # 편측 랙 병진 한계(스토퍼). inner 40deg = 62mm
    arm_len=120.0,         # 조향축 -> 조향암 볼 (조향암 평면 투영 길이)
    arm_dz=+60.0,          # 조향암 평면 Z = axle_z + arm_dz (=285)
    arm_detune_deg=-8.0,   # 100% 애커만 기하각에서의 디튠(+ = 더 인보드)
    ball_r=11.0,           # 볼조인트(로드엔드) 반경
    rod_r=8.0,             # 타이로드 봉 반경 (PLA Ø16 - 오일러 좌굴 SF 2.09)
    arm_r=10.0,            # (구) 조향암 원봉 반경 - 하위호환 키. 실제는 arm_h/arm_t
    arm_h=44.0,            # 조향암 수평 깊이(굽힘 방향) [mm]
    arm_t=26.0,            # 조향암 수직 두께 [mm] (상암 z 하면과 5mm 이격 상한)
)


def bj_points(side=1, x_axle=X_AXLE_REF, track_mm=TRACK_REF, axle_z=AXLE_Z_REF):
    """너클 볼조인트(=킹핀축 양단) 단일 진실원천: (하부, 상부)."""
    y = side * track_mm / 2.0
    lo = np.array([x_axle, y - side * BJ_LO_DY, axle_z - 78.0])
    up = np.array([x_axle, y - side * BJ_UP_DY, axle_z + 92.0])
    return lo, up


def steer_hardpoints(side=1, x_axle=X_AXLE_REF, track_mm=TRACK_REF,
                     axle_z=AXLE_Z_REF):
    """조향 링크 하드포인트(차량좌표 3D). 소비자: front_corner(조향암·타이로드),
    subsystems3d.steering_rack(로드엔드/랙 길이), steering_kin(애커만 솔버)."""
    g = STEER_GEOM
    lo, up = bj_points(side, x_axle, track_mm, axle_z)
    z_arm = axle_z + g["arm_dz"]
    t = (z_arm - lo[2]) / (up[2] - lo[2])
    kp = lo + t * (up - lo)                          # 조향축 위 조향암 뿌리
    ack_deg = math.degrees(math.atan2(abs(kp[1]), 2.0 * x_axle))
    arm_deg = ack_deg + g["arm_detune_deg"]
    a = math.radians(arm_deg)
    ball = np.array([kp[0] - g["arm_len"] * math.cos(a),
                     kp[1] - side * g["arm_len"] * math.sin(a), z_arm])
    rod_end = np.array([x_axle + g["rack_dx"], side * g["rod_end_y"],
                        axle_z + g["rack_dz"]])
    d = rod_end - ball
    return dict(kp=kp, ball=ball, rod_end=rod_end, lo_bj=lo, up_bj=up,
                tie_len=float(np.linalg.norm(d)),
                tie_len_top=float(np.linalg.norm(d[:2])),
                ack_deg=ack_deg, arm_deg=arm_deg, z_arm=z_arm, side=side)


def strut_axis(side=1, x_axle=X_AXLE_REF, track_mm=TRACK_REF, axle_z=AXLE_Z_REF):
    """스트럿 하드포인트 단일 진실원천: (하단 아이 p_low, 상단 아이 p_up).
    front_corner(스트럿 생성)와 shock_tower(상단 마운트 구조)가 이것만 쓴다."""
    y = side * track_mm / 2.0
    yi = side * LCA_HP["y_in"]
    p_low = np.array([x_axle - 10.0, y - side * STRUT_PICKUP_DY, axle_z - 60.0])
    p_up = np.array([x_axle - 25.0, yi + side * 85.0, axle_z + 250.0])
    return p_low, p_up


coilover_axis = strut_axis          # 하위호환 별칭(구 이름으로 부르는 소비자 대비)


def lca_geom(track_mm=TRACK_REF):
    """하암 사이징 기하 단일 진실원천 - base/height 를 두 곳에서 선언하지 않는다.
    front_corner 의 실제 하드포인트(LCA_HP / bj_points / strut_axis)에서만 나온다."""
    y_piv = LCA_HP["y_in"]
    y_bj = track_mm / 2.0 - BJ_LO_DY          # 하부 볼조인트 |Y| (하중점)
    y_sh = track_mm / 2.0 - STRUT_PICKUP_DY   # 스프링 픽업 |Y|
    base = 2.0 * LCA_HP["dx"]                 # 인보드 피벗 X스팬
    height = y_bj - y_piv                     # 피벗선 -> 볼조인트 Y거리
    return dict(base=base, height=height, a_sh=y_sh - y_piv,
                k=base / (6.0 * height))      # 등강도 삼각판 Z(s) = k s t^2


def motion_ratio(side=1, x_axle=X_AXLE_REF, track_mm=TRACK_REF, axle_z=AXLE_Z_REF):
    """스트럿 모션비(휠 변위 -> 스프링 축 변위). 하암 평면투영 레버비 x cos(경사).
    Y 좌표만 쓰므로 하암 피벗 Z(LCA_PIVOT_DZ)를 내려도 값이 바뀌지 않는다 -
    __main__ 의 lca_cross_clearance_report() 가 이 불변성을 수치로 출력한다."""
    p_low, p_up = strut_axis(side, x_axle, track_mm, axle_z)
    g = lca_geom(track_mm)
    lever = g["a_sh"] / g["height"]                   # 평면 레버비
    u = (p_up - p_low) / np.linalg.norm(p_up - p_low)
    return lever * abs(u[2]), lever, float(u[2])     # MR, 레버비, cos(경사)


def _sec_props(sec):
    """(w, h, t) -> (A, I_min, Z_min). t*2 >= min(w,h) 이면 중실로 본다.
    비정사각 단면(레그 B/C 는 20x34)에서는 어느 축으로 휘거나 좌굴할지 단정할 수
    없으므로 두 주축 중 '약축'을 쓴다(보수)."""
    w, h, t = sec
    wi, hi = w - 2 * t, h - 2 * t
    if wi <= 0.1 or hi <= 0.1:
        wi = hi = 0.0
    A = w * h - wi * hi
    Ih = (w * h ** 3 - wi * hi ** 3) / 12.0        # 중립축 // w
    Iw = (h * w ** 3 - hi * wi ** 3) / 12.0        # 중립축 // h
    return A, min(Ih, Iw), min(Ih / (h / 2.0), Iw / (w / 2.0))


def _tube(p1, p2, sec=None, label="PLA_tube", x_dir=None):
    """p1->p2 각관(양단 개방). sec=(w,h,t). t*2>=w 이면 중실봉.
    x_dir 미지정이면 '차량 X를 관축에 직교투영한 방향'을 로컬 x로 쓴다 - 비정사각
    단면을 쓸 때 폭 w 가 반드시 차량 X를 향하게(=간섭이 생기는 축) 고정하기 위함.
    현재 단면은 전부 정사각이라 결과는 같지만, 방향이 build123d 기본값에 좌우되지
    않게 못박아 둔다."""
    a, b = np.array(p1, float), np.array(p2, float)
    L = float(np.linalg.norm(b - a))
    w, h, t = TOWER_SEC if sec is None else sec      # 유도 단면은 늦게 묶는다
    if x_dir is None:
        d = (b - a) / L
        xh = np.array([1.0, 0.0, 0.0]) - d * float(np.dot(d, [1.0, 0.0, 0.0]))
        if np.linalg.norm(xh) > 1e-6:
            x_dir = xh / np.linalg.norm(xh)
    box = bd.Box(w, h, L)
    if w - 2 * t > 0.1 and h - 2 * t > 0.1:
        box = box - bd.Box(w - 2 * t, h - 2 * t, L + 2)
    obj = _orient_z_to(a, b - a, x_dir) * bd.Pos(0, 0, L / 2) * box
    obj.label = label
    return obj


def _plate_frame(origin, u):
    """상단 마운트 판재 로컬 프레임: 로컬 z=u(스트럿 축), x=e1(대략 -X), y=e2."""
    u = np.array(u, float); u = u / np.linalg.norm(u)
    e1 = np.cross(u, np.array([0.0, 0.0, 1.0]))
    e1 = e1 / np.linalg.norm(e1)
    if e1[0] > 0:                                    # e1은 항상 차량 -X 쪽을 보게 고정
        e1 = -e1
    e2 = np.cross(u, e1)
    return e1, e2


def tower_nodes(side=1, x_axle=X_AXLE_REF, track_mm=TRACK_REF, axle_z=AXLE_Z_REF,
                x_cross=X_CROSS_REF, cross_top_z=CROSS_TOP_Z_REF, pad_t=None,
                x_saddle=X_SADDLE_REF, saddle_top_z=SADDLE_TOP_Z_REF,
                saddle_pad_t=None,
                saddle_foot_y=SADDLE_FOOT_Y, foot_y=(460.0, 250.0), node_off=50.0,
                plate_t=None, plate_w=TOWER_PLATE_W,
                hat_half=STRUT["hat_t"] / 2):
    """쇼크타워 절점 기하(단일 진실원천). 반환 dict:
      p0   : 상단 판재 하면 중심(= 스트럿 톱햇 상면 접촉점)
      feet : 3다리 발 좌표 [A(크로스 아웃보드), B(크로스 인보드), C(척추 새들)]
      tops : 각 다리의 판재측 절점(판재 하면에서 node_off 만큼 벌린 위치)
      u    : 스트럿 축 단위벡터

    pad_t / saddle_pad_t / plate_t 는 None 이면 derive_sections() 가 푼 값을 늦게
    묶는다(모듈 로드 중 유도가 끝나기 전에는 0 - 그 때는 유도 루프가 명시로 넘긴다)."""
    if pad_t is None:
        pad_t = FOOT_STRAP.get("pad_t", 0.0)
    if saddle_pad_t is None:
        saddle_pad_t = BRACE_PAD.get("t", 0.0)
    if plate_t is None:
        plate_t = TOWER_PLATE[2]
    p_low, p_up = strut_axis(side, x_axle, track_mm, axle_z)
    d = p_up - p_low
    L = float(np.linalg.norm(d))
    u = d / L
    # 톱햇(=상단 아이) 마운트는 축 0.99L 위치의 두께 hat_t 원판 -> 그 상면에 판재가 앉는다
    p0 = p_low + (0.99 * L + hat_half) * u
    e1, e2 = _plate_frame(p0, u)
    e_out = e2 if np.dot(e2, [0.0, side, 0.0]) > 0 else -e2      # 판면 내 아웃보드 방향
    e_aft = e1                                                   # 판면 내 후방(-X) 방향
    # 타이로드 부채꼴 회피(위 상수 주석 참조): 발A 는 U스트랩 '후면' 웹 중심선,
    # 발B 는 '전면' 웹 중심선 위에 선다. 둘 다 웹 = 하중을 하판까지 내리는 지지선이다.
    x_web_r = x_cross - CROSS_SEC[0] / 2.0 - FOOT_STRAP["fl_t"] / 2.0
    x_web_f = x_cross + CROSS_SEC[0] / 2.0 + FOOT_STRAP["fl_t"] / 2.0
    feet = [np.array([x_web_r, side * foot_y[0], cross_top_z + pad_t]),
            np.array([x_web_f, side * foot_y[1], cross_top_z + pad_t]),
            np.array([x_saddle, side * saddle_foot_y, saddle_top_z + saddle_pad_t])]
    # 판재측 절점 배정: A=아웃보드, B=후방, C=인보드.
    # (B 를 인보드 절점으로 보내면 다리B 가 상암 판재의 인보드 뒷모서리
    #  x = 932 + 118(y-98)/422 를 z 302~330 구간에서 뚫는다 - assembly.verify_mounts
    #  실측 200~295mm3. 절점을 후방으로 바꾸면 여유 14.3mm 로 열린다. 트러스 축력은
    #  '발 위치'만으로 정해지므로 이 재배정은 하중을 바꾸지 않고 배관만 바꾼다.)
    # 다리C 는 조향 칼럼 회랑 회피로 '인보드+전방' 성분을 갖는다(LEGC_NODE 주석 참조).
    tops = [p0 + node_off * e_out, p0 + node_off * e_aft,
            p0 + LEGC_NODE[0] * e_out + LEGC_NODE[1] * e_aft]
    offs = [node_off, node_off, math.hypot(*LEGC_NODE)]
    return dict(p0=p0, feet=feet, tops=tops, u=u, L=L, p_low=p_low, p_up=p_up,
                e1=e1, e2=e2, plate_t=plate_t, plate_w=plate_w, node_off=node_off,
                node_offs=offs, node_off_max=max(offs))


def leg_forces(side=1, m_total_kg=DESIGN_MASS_KG, dyn=DYN, **kw):
    """쇼크타워 3다리 축력 [N] (+인장 / -압축). **단면과 무관**하다 - 그래서
    derive_sections() 가 단면을 풀기 전에도 부를 수 있다(순환 회피의 핵심)."""
    n = tower_nodes(side=side, **kw)
    MR, lever, cosang = motion_ratio(side=side,
                                     x_axle=kw.get("x_axle", X_AXLE_REF),
                                     track_mm=kw.get("track_mm", TRACK_REF),
                                     axle_z=kw.get("axle_z", AXLE_Z_REF))
    F_w = corner_load(m_total_kg, dyn)
    F_s = F_w / MR                                   # 스프링 축력 [N] (가상일)
    E = np.stack([(f - n["p0"]) / np.linalg.norm(f - n["p0"]) for f in n["feet"]], axis=1)
    N = np.linalg.solve(E, -F_s * n["u"])            # 절점 평형
    return N, n, dict(F_w=F_w, F_s=F_s, MR=MR, lever=lever, cos=cosang)


def tower_report(side=1, m_total_kg=DESIGN_MASS_KG, dyn=DYN, sec=None, **kw):
    """쇼크타워 3다리 트러스 강도(공식): 절점 평형 -> 다리 축력 -> 항복/좌굴 SF.

    하중: 코너 동하중 F_w = m g dyn/4 (150kg -> 736N) 를 모션비로 스프링축 하중으로
    환산(가상일: F_s = F_w / MR). 3다리를 p0 에 동심 집중으로 이상화(다리 절점
    오프셋 node_off 는 판재가 국부모멘트로 받음 -> 판재 굽힘으로 별도 확인).
    다리A 는 도글레그 전용 단면(LEGA_SEC), B/C 는 sec.

    [R1] 스트럿은 정지 상태에서도 차량 중량을 계속 떠받친다 -> 타워 전 부재가
    지속하중 부재다. 축력은 하중에 선형이므로 지속 축력 = 과도 축력 x SUS_LOAD.
    SF_yield(과도) 와 SF_sus(지속), 그리고 지배 케이스를 함께 돌려준다."""
    sec = TOWER_SEC if sec is None else sec
    N, n, L = leg_forces(side=side, m_total_kg=m_total_kg, dyn=dyn, **kw)
    F_s = L["F_s"]
    legs = []
    for i, (f, tp) in enumerate(zip(n["feet"], n["tops"])):
        s_i = LEGA_SEC if i == 0 else sec
        A, I, Z = _sec_props(s_i)
        Ln = float(np.linalg.norm(f - tp))
        sig = abs(N[i]) / A
        Pcr = math.pi ** 2 * PLA_E * I / Ln ** 2     # 오일러(양단 핀, 보수)
        sf_t, sf_s = PLA_BEND / sig, PLA_SUS_BEND / (sig * SUS_LOAD)
        legs.append(dict(name="ABC"[i], N=float(N[i]), L=Ln, sigma=sig, sec=s_i,
                         A=A, I=I, Z=Z, SF_yield=sf_t, SF_sus=sf_s,
                         SF=min(sf_t, sf_s), gov="과도" if sf_t <= sf_s else "지속",
                         SF_buckle=(Pcr / abs(N[i]) if N[i] < 0 else float("inf")),
                         SF_buckle_sus=(Pcr / (abs(N[i]) * SUS_LOAD) if N[i] < 0
                                        else float("inf"))))
    A0, I0, Z0 = _sec_props(sec)
    # 상단 판재: 다리 절점 오프셋의 국부 굽힘. 스트럿 관통구를 뺀 순폭이 지배.
    # 절점 오프셋은 다리마다 다르다(다리C 는 칼럼 회랑 회피로 더 멀다) -> **최댓값**이
    # 판재를 지배한다. 여기서 max 를 다시 계산하지 않고 tower_nodes 가 준 값을 쓴다.
    w_net = n["plate_w"] - PLATE_HOLE_D
    Zp = w_net * n["plate_t"] ** 2 / 6.0
    sig_p = F_s * n["node_off_max"] / Zp
    p_t, p_s = PLA_BEND / sig_p, PLA_SUS_BEND / (sig_p * SUS_LOAD)
    return dict(F_w=L["F_w"], F_s=F_s, MR=L["MR"], lever=L["lever"], cos=L["cos"],
                legs=legs, A=A0, I=I0, plate_sigma=sig_p,
                plate_SF=min(p_t, p_s), plate_SF_tr=p_t, plate_SF_sus=p_s,
                plate_gov="과도" if p_t <= p_s else "지속",
                plate_w_net=w_net, nodes=n)


def ytie_report(side=1, **kw):
    """Y타이 바(발A<->발B 를 묶어 순 Y분력만 척추로 넘긴다)의 지속/과도 검증.

    다리 i 가 발에 가하는 힘 = N_i x u_i (u = 발->판재절점 단위벡터). 그 Y성분이
    Y타이 바의 축력이 된다. 발A 성분이 발B 로 흐르는 구간(y_B ~ y_A)이 최대구간,
    잔차만 인보드 키 구간으로 간다. 압축이면 오일러 좌굴이 지배(PLA E=3300)."""
    N, n, _L = leg_forces(side=side, **kw)
    fy = []
    for i in (0, 1):
        u = (n["tops"][i] - n["feet"][i])
        u = u / np.linalg.norm(u)
        fy.append(float(N[i] * u[1]) * (1 if side > 0 else -1))   # 아웃보드 +
    F_span = abs(fy[0])                       # 발A 성분 -> 발B 까지 바를 타고 간다
    F_res = abs(fy[0] + fy[1])                # 잔차 -> 페데스탈/척추 키
    y_a, y_b = abs(float(n["feet"][0][1])), abs(float(n["feet"][1][1]))
    span = abs(y_a - y_b)
    yt = YTIE
    A = yt["w"] * yt["t"]
    I = yt["w"] * yt["t"] ** 3 / 12.0         # 약축(두께 방향)
    Pcr = math.pi ** 2 * PLA_E * I / span ** 2
    sig = F_span / A
    return dict(F_span=F_span, F_res=F_res, span=span, A=A, I=I, Pcr=Pcr,
                sigma=sig, SF_tr=PLA_COMP / sig,
                SF_sus=PLA_SUS_COMP / (sig * SUS_LOAD),
                SF_buckle_tr=Pcr / F_span, SF_buckle_sus=Pcr / (F_span * SUS_LOAD))


# ================ [R1] 이원 허용치 단면 유도 (단일 진실원천, 손계산 금지) ==========
def _ceil_q(x, q=1.0):
    """제작 가능한 눈금 q 로 올림(프린트 치수)."""
    return math.ceil(x / q - 1e-9) * q


def _req_pow(cases, n, q=1.0):
    """sigma = C / x^n 꼴에서 SF_MIN 을 만족하는 최소 치수 x.
    cases = [(C, allow), ...] (케이스별 계수/허용치) -> x = max((SF_MIN C/allow)^(1/n))."""
    x = 0.0
    for C, allow in cases:
        if C > 0:
            x = max(x, (SF_MIN * C / allow) ** (1.0 / n))
    return _ceil_q(x, q)


def _req_solve(sig_of, cases, lo, hi, q=1.0):
    """sigma 가 치수 x 에 단조감소인 일반형에서 SF_MIN 을 만족하는 최소 x (이분법).
    sig_of(x, F) -> MPa,  cases = [(F, allow), ...]."""
    def over(x):
        return max(sig_of(x, F) * SF_MIN - allow for F, allow in cases)
    if over(hi) > 0:
        return _ceil_q(hi, q)          # 상한으로도 못 맞춤 -> 리포트가 SF<2 로 드러낸다
    a, b = lo, hi
    for _ in range(80):
        m = 0.5 * (a + b)
        if over(m) > 0:
            a = m
        else:
            b = m
    return _ceil_q(b, q)


def mitre_dip(sec_w, sec_h, a, b):
    """a->b 각관의 '시작 단면'(축에 수직 = 미터컷)이 시작점 a 보다 얼마나 아래로
    내려가는지 [mm]. _tube 와 **같은 로컬 프레임**(로컬 x = 차량 X 의 축직교 투영,
    로컬 y = d x x)을 쓴다 - 형상과 검사가 같은 식을 보게 하기 위함.
    수직 다리면 0, 눕힐수록 커진다(단면이 서기 때문)."""
    a, b = np.array(a, float), np.array(b, float)
    dv = b - a
    dh = dv / np.linalg.norm(dv)
    xh = np.array([1.0, 0.0, 0.0]) - dh * float(dh @ np.array([1.0, 0.0, 0.0]))
    nx = float(np.linalg.norm(xh))
    ex = xh / nx if nx > 1e-6 else np.array([0.0, 1.0, 0.0])
    ey = np.cross(dh, ex)
    return 0.5 * sec_w * abs(float(ex[2])) + 0.5 * sec_h * abs(float(ey[2]))


def brace_pad_t(side=1, sec_w=TOWER_SEC_W, margin=BRACE_CLEAR, q=1.0, **kw):
    """다리C 미터컷 최저 코너가 척추 새들 상면을 파고들지 않는 최소 발판 두께 [mm].

    간섭 (b) 의 수치 해법. 발판을 두껍게 하면 발이 올라가 다리가 더 눕고 -> 딥이
    **커진다**(단조증가, 기울기 ~0.03). 그래서 고정점 반복으로 푼다.
    새들 상면 Z 는 인자로만 들어온다 -> frame3d 의 SADDLE 두께가 바뀌어도 성립한다.
    반환: (두께, 그 두께에서의 실제 딥)."""
    t = 0.0
    for _ in range(20):
        n = tower_nodes(side=side, saddle_pad_t=t, pad_t=FOOT_STRAP.get("pad_t", 0.0),
                        **kw)
        dip = mitre_dip(sec_w, sec_w, n["feet"][2], n["tops"][2])
        t_new = _ceil_q(dip + margin, q)
        if abs(t_new - t) < 1e-9:
            break
        t = t_new
    n = tower_nodes(side=side, saddle_pad_t=t, pad_t=FOOT_STRAP.get("pad_t", 0.0), **kw)
    return t, mitre_dip(sec_w, sec_w, n["feet"][2], n["tops"][2])


def _park_hold(m_total_kg=DESIGN_MASS_KG, wheel_r_mm=225.0, n_wheel=2):
    """주차 브레이크 '유지 요구' - 밴드 단면과 무관한 부분(유도 순환 회피)."""
    P = PARK
    ang = math.atan(P["grade"])
    F_slope = m_total_kg * 9.81 * math.sin(ang)
    T_hold = F_slope * (wheel_r_mm / 1000.0) / n_wheel           # N.m per wheel
    th = math.radians(P["wrap_deg"])
    ratio = math.exp(TPU_MU_BAND * th)                           # 캡스턴
    T1 = T_hold / ((P["drum_od"] / 2000.0) * (1.0 - 1.0 / ratio))
    return dict(ang_deg=math.degrees(ang), F_slope=F_slope, T_hold=T_hold,
                th=th, ratio=ratio, T1=T1)


def derive_sections(iters=8):
    """과도(2g x 17MPa) / 지속(1g x 5MPa) 두 케이스를 동시에 만족하는 최소 단면을
    **푼다**. 반환 dict 가 모듈 전역을 채우는 유일한 경로다(손으로 적지 않는다).

    타워는 '발판 두께 -> 발 Z -> 다리 축력 -> 발판 두께' 가 닫힌 고리라 고정점
    반복으로 푼다(3회 이내 수렴, 반복 상태를 리포트가 출력)."""
    d = {}
    F_tr, F_su = corner_load(dyn=DYN), corner_load(dyn=DYN_SUS)
    F_res_tr = math.hypot(F_tr, MU_TIRE * F_tr)      # 과도 볼조인트 합력
    F_res_su = F_su                                  # 지속엔 횡력이 없다 -> 수직만

    # (1) 하암 LCA 판 두께 : 등강도 삼각판, sigma = F/(k t^2) -> C = F/k, n=2
    g = lca_geom()
    d["LCA_T"] = _req_pow([(F_tr / g["k"], PLA_BEND),
                           (F_su / g["k"], PLA_SUS_BEND)], 2)
    # (2) 하암 인보드 피벗 Z : 강도가 아니라 '크로스멤버 하면 관통 회피'가 지배한다.
    #     부싱 상단(r) 과 판재 상단(t/2) 중 높은 쪽이 크로스 하면에서 LCA_CROSS_CLEAR
    #     아래에 있어야 한다. 전부 axle_z 상대값이라 축 높이가 바뀌어도 성립한다.
    z_cross_bot_rel = CROSS_TOP_DZ - CROSS_SEC[1]                # -40 (휠축 상대)
    d["LCA_PIVOT_DZ"] = min(LCA_PIVOT_DZ0,
                            math.floor(z_cross_bot_rel - LCA_CROSS_CLEAR
                                       - max(LCA_BUSH_R, d["LCA_T"] / 2.0)))
    # (3) 상암 UCA 판 두께 : 스트럿 관통구 순단면 굽힘, sigma = 6 V s /(b_net t^2)
    u = UCA_GEOM
    r_hole = STRUT["tube_id"] / 2 + STRUT["tube_t"] + 4.0
    b_net = u["b_u"] * u["s_hole"] / u["h_u"] - 2 * r_hole
    d["UCA_b_net"] = b_net
    d["UCA_T"] = _req_pow([(6.0 * u["v_frac"] * F_tr * u["s_hole"] / b_net, PLA_BEND),
                           (6.0 * u["v_frac"] * F_su * u["s_hole"] / b_net,
                            PLA_SUS_BEND)], 2)
    # (4) 스핀들 : 중실 원봉 굽힘 sigma = 32 M/(pi d^3) -> C = 32 F a/pi, n=3
    d["SPINDLE_R"] = _req_pow([(32.0 * F_res_tr * SPINDLE_ARM / math.pi, PLA_BEND),
                               (32.0 * F_res_su * SPINDLE_ARM / math.pi,
                                PLA_SUS_BEND)], 3) / 2.0
    # (5) 브레이스 발판(간섭 b) - 하중이 아니라 미터컷 기하가 정한다
    d["BRACE_T"], d["BRACE_DIP"] = brace_pad_t()

    # (6) 타워 : 발판 두께 <-> 발 Z <-> 다리 축력 고정점
    sg = strap_geom()
    pad, lega_w, wall, plate_t = 0.0, 0.0, 0.0, 0.0
    hist = []
    for _ in range(iters):
        N, n, L = leg_forces(pad_t=pad, saddle_pad_t=d["BRACE_T"])
        # (6a) 다리A : 수직스텁 편심 결합응력 sigma = P(1/w^2 + 6e/w^3), 중실 정사각
        f0, tp0 = n["feet"][0], n["tops"][0]
        kink = np.array([f0[0], f0[1], LEGA_KINK_Z])
        dv = tp0 - f0
        e = float(np.linalg.norm(np.cross(kink - f0, dv)) / np.linalg.norm(dv))
        P0 = abs(float(N[0]))
        lega_w = _req_solve(lambda w, F: F * (1.0 / w ** 2 + 6.0 * e / w ** 3),
                            [(P0, PLA_BEND), (P0 * SUS_LOAD, PLA_SUS_BEND)],
                            8.0, TOWER_SEC_W, 1.0)
        # (6b) 다리B/C : 폭은 타이로드 여유가 28 로 묶었다 -> 벽두께만 푼다.
        #      A(t) = W^2 - (W-2t)^2 = 4t(W-t) -> t = (W - sqrt(W^2 - A_req))/2
        A_req = 0.0
        for i in (1, 2):
            A_req = max(A_req, SF_MIN * abs(N[i]) / PLA_BEND,
                        SF_MIN * abs(N[i]) * SUS_LOAD / PLA_SUS_BEND)
        W = TOWER_SEC_W
        wall = min(_ceil_q((W - math.sqrt(max(W ** 2 - A_req, 0.0))) / 2.0, 0.5), W / 2)
        while wall < W / 2:                       # 압축 다리 오일러 좌굴도 만족시킨다
            _A, I_, _Z = _sec_props((W, W, wall))
            ok = True
            for i in (1, 2):
                if N[i] >= 0:
                    continue
                Ln = float(np.linalg.norm(n["feet"][i] - n["tops"][i]))
                if math.pi ** 2 * PLA_E * I_ / Ln ** 2 < SF_MIN * abs(N[i]):
                    ok = False
            if ok:
                break
            wall += 0.5
        # (6c) 상단 판재 : 절점 오프셋 국부굽힘 sigma = 6 F_s off/(w_net t^2)
        C_p = 6.0 * L["F_s"] * n["node_off_max"] / (TOWER_PLATE_W - PLATE_HOLE_D)
        plate_t = _req_pow([(C_p, PLA_BEND), (C_p * SUS_LOAD, PLA_SUS_BEND)], 2)
        # (6d) 발판 상판 캔틸레버 : 지지선 밖 돌출이 등분포로 매달린다
        pad_new = 0.0
        for i, (s0, s1) in enumerate(((sg["x_r"], None), (sg["x_f"], sg["x_b1"]))):
            wi = lega_w if i == 0 else TOWER_SEC_W
            fx = float(n["feet"][i][0])
            ov = max(max(s0 - (fx - wi / 2.0), 0.0),
                     0.0 if s1 is None else max((fx + wi / 2.0) - s1, 0.0))
            M = (abs(float(N[i])) / wi) * ov ** 2 / 2.0
            C_f = 6.0 * M / FOOT_STRAP["pad_w"]
            pad_new = max(pad_new, _req_pow([(C_f, PLA_BEND),
                                             (C_f * SUS_LOAD, PLA_SUS_BEND)], 2))
        pad_new = min(pad_new, PAD_T_MAX)
        hist.append((pad_new, lega_w, wall, plate_t))
        if abs(pad_new - pad) < 1e-9:
            pad = pad_new
            break
        pad = pad_new
    d.update(PAD_T=pad, LEGA_W=lega_w, TOWER_WALL=wall, PLATE_T=plate_t,
             iters=len(hist), lega_e=e)

    # (7) 주차 브레이크 밴드 : 하중 자체가 지속 -> 지속 허용치가 항상 지배한다.
    #     밴드 폭은 드럼 폭 안에 들어와야 하고, 그 폭에서 두께를 푼다.
    ph = _park_hold()
    band_w = PARK["drum_w"] - 2 * PARK["band_side_gap"]
    d["BAND_W"] = band_w
    d["BAND_T"] = _req_pow([(ph["T1"] / band_w, PLA_BEND),
                            (ph["T1"] / band_w, PLA_SUS_BEND)], 1, q=0.5)
    return d


_D = derive_sections()
LCA_T = _D["LCA_T"]                        # 하암 판 두께 [mm] (지속 굽힘 지배)
LCA_PIVOT_DZ = _D["LCA_PIVOT_DZ"]          # 하암 인보드 피벗 Z 오프셋 (크로스 여유 지배)
UCA_T = _D["UCA_T"]                        # 상암 판 두께 [mm] (관통구 순단면 지배)
SPINDLE_R = _D["SPINDLE_R"]                # PLA 스핀들 반경 [mm]
LEGA_SEC[:] = [_D["LEGA_W"], _D["LEGA_W"], _D["LEGA_W"] / 2.0]      # 중실
TOWER_SEC[2] = _D["TOWER_WALL"]
TOWER_PLATE[2] = _D["PLATE_T"]
BRACE_PAD["t"] = _D["BRACE_T"]
BRACE_PAD["dip"] = _D["BRACE_DIP"]
FOOT_STRAP["pad_t"] = _D["PAD_T"]
PARK["band_w"], PARK["band_t"] = _D["BAND_W"], _D["BAND_T"]
assert min(LCA_T, UCA_T, SPINDLE_R, TOWER_SEC[2], TOWER_PLATE[2], LEGA_SEC[0],
           BRACE_PAD["t"], FOOT_STRAP["pad_t"], PARK["band_t"]) > 0, "유도 누락"


def shock_tower(side=1, x_axle=X_AXLE_REF, track_mm=TRACK_REF, axle_z=AXLE_Z_REF,
                x_cross=X_CROSS_REF, cross_top_z=CROSS_TOP_Z_REF,
                cross_w=CROSS_SEC[0], cross_h=CROSS_SEC[1],
                pad_t=None, x_saddle=X_SADDLE_REF, saddle_top_z=SADDLE_TOP_Z_REF,
                plate=None, sec=None, split=True):
    """스트럿 상단 마운트 -> 프레임 하중경로(3다리 PLA 각관 트러스 + 상단 PLA 판재).

    A: 전축 크로스(x=900) 아웃보드 발, B: 같은 크로스 인보드 발,
    C: 척추 새들(x=790) 후방 브레이스 -> 전후 모멘트 반력.
    발판은 크로스 프로파일을 상면-전/후면-하면까지 감싸는 U스트랩(J1) + 하면 슬롯
    전단 키(X 정지), 좌우 자기평형 Y타이 + 페데스탈 + 척추 하면 슬롯 전단 키(J2)."""
    plate = TOWER_PLATE if plate is None else plate
    sec = TOWER_SEC if sec is None else sec
    n = tower_nodes(side=side, x_axle=x_axle, track_mm=track_mm, axle_z=axle_z,
                    x_cross=x_cross, cross_top_z=cross_top_z, pad_t=pad_t,
                    x_saddle=x_saddle, saddle_top_z=saddle_top_z,
                    plate_t=plate[2], plate_w=plate[0])
    parts = []
    u, p0, e1, e2 = n["u"], n["p0"], n["e1"], n["e2"]

    # --- 상단 마운트 판재(스트럿 축에 수직, 체결/조정 관통구 Ø32) ---
    slab = bd.Box(plate[0], plate[1], plate[2]) - bd.Cylinder(16.0, plate[2] + 40)
    top = _orient_z_to(p0, u, x_dir=e1) * bd.Pos(0, 0, plate[2] / 2) * slab
    top.label = "PLA_tower_plate"
    parts.append(top)

    sg = strap_geom(x_cross=x_cross, cross_top_z=cross_top_z, cross_w=cross_w,
                    cross_h=cross_h)
    sw = FOOT_STRAP

    # --- 다리 3개 ---
    # 레그A 도글레그: 타이로드가 발판 위를 스치므로 뿌리를 -X 로 물린 수직 스텁으로
    # 세우고 킥크에서 상판으로 간다. 스텁 축을 U스트랩 후면 웹 중심에 맞춰 발판
    # 캔틸레버 모멘트를 최소화했다(= pad_t 를 11mm 로 유지할 수 있는 이유).
    sp = splice_plan(side, x_axle, track_mm, axle_z) if split else {}
    for i, (f, tp) in enumerate(zip(n["feet"], n["tops"])):
        if i == 0:
            kink = np.array([f[0], f[1], LEGA_KINK_Z])
            parts.append(_tube(f, kink, LEGA_SEC, label="PLA_tower_leg_A"))
            parts.append(_tube(kink, tp, LEGA_SEC, label="PLA_tower_leg_A"))
        else:
            lb = f"PLA_tower_leg_{'ABC'[i]}"
            lp = sp.get("LEG", {}).get("ABC"[i])
            if lp:      # [W2D] 길이가 베드를 넘는 다리 -> 플러그 이음으로 n등분
                parts += _tube_split(f, tp, sec, lb, lp)
            else:
                parts.append(_tube(f, tp, sec, label=lb))

    # --- J1: 크로스멤버 U스트랩 발판 (상면 발판 + 전/후면 웹 + 하면 스트랩 + 전단 키) ---
    for i in (0, 1):
        fy = n["feet"][i][1]
        # 발A(i==0) 발판은 하판 후단(x_b0)까지 -X로 확장해 도글레그 스텁을 받는다
        # 발판은 다리 발자국(발 x +- 반폭 + 3)을 전부 덮어야 한다
        fx = float(n["feet"][i][0])
        hw = (LEGA_SEC[0] if i == 0 else sec[0]) / 2.0 + 3.0
        px0 = min(sg["x_b0"] if i == 0 else sg["x_r"], fx - hw)
        px1 = max(sg["x_f"], fx + hw)
        pad = bd.Pos((px0 + px1) / 2, fy, cross_top_z + sw["pad_t"] / 2) * \
            bd.Box(px1 - px0, sw["pad_w"], sw["pad_t"])          # 상면 발판(하중 유입)
        for sx in (+1, -1):                           # 전/후면 감싸는 웹(X 면베어링)
            pad = pad + bd.Pos(x_cross + sx * (cross_w + sw["fl_t"]) / 2, fy,
                               (sg["z_bot"] + cross_top_z) / 2) * \
                bd.Box(sw["fl_t"], sw["pad_w"], cross_top_z - sg["z_bot"])
        pad = pad + bd.Pos((sg["x_b0"] + sg["x_b1"]) / 2, fy,
                           sg["z_cross_bot"] - sw["bot_t"] / 2) * \
            bd.Box(sg["x_b1"] - sg["x_b0"], sw["pad_w"], sw["bot_t"])  # 하면 스트랩 판
        pad = pad + bd.Pos(x_cross, fy, sg["z_cross_bot"] + sw["key_d"] / 2) * \
            bd.Box(sw["key_w"], sw["pad_w"], sw["key_d"])        # 하면 슬롯 전단 키(X 정지)
        pad.label = "PLA_tower_foot"
        parts.append(pad)

    # --- J2: Y타이 (발A/발B 를 묶고 순 Y분력을 척추 하면 슬롯 전단 키로 넘긴다) ---
    yt = YTIE
    y0, y1 = yt["y_in"], abs(n["feet"][0][1]) + sw["pad_w"] / 2.0     # 14 ~ 499
    x_t = (sg["x_t0"] + sg["x_t1"]) / 2
    z_bar = sg["z_bot"] - yt["t"] / 2                     # 바 중심 Z

    def _bar(th):
        return bd.Pos(x_t, side * (y0 + y1) / 2, z_bar) * \
            bd.Box(yt["w"], y1 - y0, th)
    tie = _bar(yt["t"])
    # 페데스탈: Y타이 상면(z_bot) -> 척추 하면(z_cross_bot) 을 solid 로 채운다.
    # (종전 강재판에선 가느다란 탭 하나로 20mm 를 세웠으나 PLA 로는 뿌리굽힘 파탄)
    tie = tie + bd.Pos(x_t, side * (yt["y_in"] + yt["ped_y"] / 2),
                       (sg["z_bot"] + sg["z_cross_bot"]) / 2) * \
        bd.Box(yt["w"], yt["ped_y"], sg["ped_h"])
    tie = tie + bd.Pos(x_t, side * SPINE_SLOT_CY,
                       (sg["z_cross_bot"] + sg["z_key_top"]) / 2) * \
        bd.Box(sg["key_len"], yt["key_w"], yt["key_d"])   # 척추 하면 슬롯 전단 키(Y 정지)
    yp = sp.get("YTIE") if sp else None
    if yp and yp["cuts"]:
        # [W2D] 바 길이 %.0f 가 베드를 넘는다 -> 랩 스플라이스로 n등분(축부재라 SF 여유).
        pieces = [tie]
        for i, u in enumerate(yp["cuts"]):
            ck = yp["checks"][i]
            c = side * (y0 + u)
            th = _bar(2 * ck["f"] * yt["t"]) & _slab("y", c, yp["lap"])
            src = pieces.pop()
            new = []
            for sgn in (-1, +1):
                new.append((src & _big("y", c + sgn * yp["lap"] / 2, sgn)) +
                           (th & _big("z", z_bar, sgn)))
            for q in (0,) if ck["n_per_row"] == 1 else \
                    (-yt["w"] * 0.25, yt["w"] * 0.25):
                hole = bd.Pos(x_t + q, c, z_bar) * bd.Cylinder(
                    ck["d_bolt"] * 0.8 / 2 + 0.4, yt["t"] * 4)
                new = [p - hole for p in new]
            # side<0 이면 y 감소방향이 바깥 -> 조각 순서를 뒤집어 '안쪽 우선'을 유지
            inner, rest = (new[0], new[1]) if side > 0 else (new[1], new[0])
            pieces += [inner, rest]
        for p in pieces:
            p.label = "PLA_tower_ytie"
        parts += pieces
    else:
        tie.label = "PLA_tower_ytie"
        parts.append(tie)

    # 새들 위 브레이스 발판(간섭 b 수정): 종전에는 여기서 Box(60,60,8)/z+4 를 하드코딩
    # 하고 tower_nodes 는 saddle_pad_t=8.0 을 따로 갖고 있었다 - 같은 치수를 두 곳에서
    # 선언한 것이라 한쪽만 바꾸면 발이 공중에 뜬다. 이제 BRACE_PAD 한 곳만 본다.
    fc = n["feet"][2]                                 # 발 Y = frame3d.SADDLE["foot_y"]
    bp = BRACE_PAD
    padc = bd.Pos(fc[0], fc[1], saddle_top_z + bp["t"] / 2.0) * \
        bd.Box(bp["lx"], bp["ly"], bp["t"])           # Box = (X, Y, Z)
    padc.label = "PLA_brace_foot"
    parts.append(padc)

    g = bd.Compound(children=parts)
    g.label = f"shock_tower_{'R' if side > 0 else 'L'}"
    return g


# ===================== J1/J2 스트랩 폐합 검증 (수치, 사진 금지) =====================
try:
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    _HAVE_DIST = True
except Exception:                                  # pragma: no cover
    _HAVE_DIST = False

NEW_STRAP = ("PLA_tower_foot", "PLA_tower_ytie")
# 타워 자신의 용접/접합 부재(다리/판재/브레이스 발판)는 발판과 '겹쳐서 접합'되는 것이
# 정상이므로 간섭검사 상대에서 제외한다(assembly.NEW_LABELS 와 같은 취급).
TOWER_OWN = ("PLA_tower_", "PLA_brace_foot")


def _leaves(node, out=None, loc=None):
    """(label, 전역좌표 솔리드). Compound 자식은 부모 로컬좌표이므로 위치를 합성한다."""
    out = [] if out is None else out
    L = bd.Location() if loc is None else loc
    if getattr(node, "children", None):
        L2 = L * node.location
        for ch in node.children:
            _leaves(ch, out, L2)
    else:
        out.append((getattr(node, "label", "?"), L * node))
    return out


def _dist(a, b):
    if not _HAVE_DIST:
        return float("nan")
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    return d.Value() if d.IsDone() else float("nan")


def _bbox_hit(a, b, pad=0.1):
    ba, bb = a.bounding_box(), b.bounding_box()
    for lo, hi, lo2, hi2 in ((ba.min.X, ba.max.X, bb.min.X, bb.max.X),
                             (ba.min.Y, ba.max.Y, bb.min.Y, bb.max.Y),
                             (ba.min.Z, ba.max.Z, bb.min.Z, bb.max.Z)):
        if lo - pad > hi2 or lo2 - pad > hi:
            return False
    return True


def _ivol(a, b):
    try:
        r = a & b
        return 0.0 if r is None else float(r.volume)
    except Exception:
        return -1.0


def _seg_dist(a0, a1, b0, b1):
    """두 3D 선분 최단거리 [mm]."""
    a0, a1, b0, b1 = map(lambda p: np.array(p, float), (a0, a1, b0, b1))
    d1, d2, r = a1 - a0, b1 - b0, a0 - b0
    A, B, C = d1 @ d1, d1 @ d2, d2 @ d2
    D, E = d1 @ r, d2 @ r
    den = A * C - B * B
    s = min(1.0, max(0.0, (B * E - C * D) / den)) if den > 1e-9 else 0.0
    t = min(1.0, max(0.0, (A * E - B * D) / den)) if den > 1e-9 else \
        min(1.0, max(0.0, E / C))
    # 한 번 상호 클램프 보정
    t = min(1.0, max(0.0, (B * s + E) / C)) if C > 1e-9 else 0.0
    s = min(1.0, max(0.0, (B * t - D) / A)) if A > 1e-9 else 0.0
    return float(np.linalg.norm((a0 + s * d1) - (b0 + t * d2)))


def lega_dogleg_report(side=1):
    """(1) 도글레그 레그A 편심 결합응력 SF (PLA)
       (2) 조향 스윕 전체에 대한 타이로드 x 타워 3다리 전부의 클리어런스.
    간섭수정의 수치 게이트. 사진 아님, 숫자."""
    n = tower_nodes(side=side)
    sg = strap_geom()
    f, tp = np.array(n["feet"][0]), np.array(n["tops"][0])
    kink = np.array([f[0], f[1], LEGA_KINK_Z])
    # (1) 편심: 킥크가 직선 하중선(foot->top)에서 벗어난 수직거리 e -> M = P*e
    d = tp - f
    e = float(np.linalg.norm(np.cross(kink - f, d)) / np.linalg.norm(d))
    rep = tower_report(side=side)
    P = abs(rep["legs"][0]["N"])                      # 레그A 축력(압축, 과도 2g)
    A, I, Z = _sec_props(LEGA_SEC)
    sig = P / A + P * e / Z
    sf_t, sf_s = PLA_BEND / sig, PLA_SUS_BEND / (sig * SUS_LOAD)
    SF, gov = min(sf_t, sf_s), ("과도" if sf_t <= sf_s else "지속")
    w = LEGA_SEC[0]
    print(f"[레그A 수직스텁 PLA {w:.0f}x{LEGA_SEC[1]:.0f} 중실] 발 x={f[0]:.0f}(후면 웹 "
          f"중심) 킥크 z={LEGA_KINK_Z:.0f} 편심 e={e:.1f}mm P={P:.0f}N(과도)")
    print(f"  sig = P/A + P e/Z = {P:.0f}/{A:.0f} + {P:.0f}x{e:.1f}/{Z:.0f} "
          f"= {sig:.2f}MPa | 과도 SF {sf_t:.2f} / 지속 SF {sf_s:.2f}"
          f" -> 지배 {gov} SF {SF:.2f}" + ("" if SF >= SF_MIN else "  [!] SF<2"))
    # (1b) 발판 상판 캔틸레버: 다리 발자국 중 지지선(발A=크로스 후면 x_r 상면,
    #      발B=전면 웹) 밖으로 나간 부분이 등분포로 매달린다 -> 뿌리 굽힘.
    Z_pad = FOOT_STRAP["pad_w"] * FOOT_STRAP["pad_t"] ** 2 / 6.0
    SF_pad = float("inf")
    # 지지선/지지대: 발A(압축)는 크로스 상면(x >= x_r), 발B(인장)는 전면 웹띠
    # (x_f ~ x_b1 = 920~926, 이 웹이 하판까지 인상을 내린다).
    for i, (nm, s0, s1) in enumerate((("A", sg["x_r"], 1e9),
                                      ("B", sg["x_f"], sg["x_b1"]))):
        wi = (LEGA_SEC if i == 0 else TOWER_SEC)[0]
        fx = float(n["feet"][i][0])
        Pi = abs(rep["legs"][i]["N"])
        ov_i = max(max(s0 - (fx - wi / 2.0), 0.0),
                   max((fx + wi / 2.0) - s1, 0.0) if s1 < 1e8 else 0.0)
        M_i = (Pi / wi) * ov_i ** 2 / 2.0
        s_i = M_i / Z_pad
        t_i = PLA_BEND / s_i if s_i > 0 else float("inf")
        u_i = PLA_SUS_BEND / (s_i * SUS_LOAD) if s_i > 0 else float("inf")
        sf_i = min(t_i, u_i)
        SF_pad = min(SF_pad, sf_i)
        print(f"  발판{nm} 캔틸레버(지지선 x={s0:.0f}, 돌출 {ov_i:.0f}mm 등분포, "
              f"P={Pi:.0f}N): M={M_i:.0f}N.mm t{FOOT_STRAP['pad_t']:.0f} "
              f"Z={Z_pad:.0f}mm3 -> {s_i:.2f}MPa 과도 {t_i:.2f}/지속 {u_i:.2f} "
              f"-> {'과도' if t_i <= u_i else '지속'} SF {sf_i:.2f}"
              + ("" if sf_i >= SF_MIN else "  [!] SF<2"))
    # (2) 타이로드 스윕: 랙 +-70mm 전 구간에서 로드축-다리축 거리 - (로드r + 관 반폭)
    from ev import steering_kin as SKN                # 지연 import(순환 회피)
    g = SKN.geom(side)
    h3 = steer_hardpoints(side)
    zb, ze = float(h3["ball"][2]), float(h3["rod_end"][2])
    segs = [("A", f, kink, LEGA_SEC[0] / 2.0), ("A", kink, tp, LEGA_SEC[0] / 2.0)]
    for i in (1, 2):
        segs.append(("ABC"[i], np.array(n["feet"][i]), np.array(n["tops"][i]),
                     TOWER_SEC[0] / 2.0))
    worst = {k: 1e9 for k in ("A", "B", "C")}
    rr = STEER_GEOM["rod_r"]
    for disp in range(-70, 71, 5):
        r = SKN.solve_wheel(g, float(disp))
        if r is None:
            continue
        _, ball_xy = r
        ball = np.array([ball_xy[0], ball_xy[1], zb])
        rod_end = np.array([g["rack0"][0], g["rack0"][1] + disp, ze])
        for nm, s0, s1, half in segs:
            clr = _seg_dist(s0, s1, ball, rod_end) - rr - half
            worst[nm] = min(worst[nm], clr)
    wmin = min(worst.values())
    print(f"  타이로드(r{rr:.0f}) 스윕(랙 +-70, 5mm 스텝) 최소 클리어런스: "
          + " ".join(f"다리{k} {v:.1f}mm" for k, v in worst.items())
          + ("" if wmin >= 5.0 else "  [!] <5mm"))
    return dict(SF=SF, SF_pad=SF_pad, clearance=wmin, e=e)


def leg_arm_clearance_report(side=1):
    """타워 3다리 vs 상/하암 판재 솔리드 실측 간섭·최소거리.

    왜 별도 게이트인가: 종전 코드는 타워 다리를 '타워 자신의 부재'로 묶어 간섭검사에서
    제외했고(TOWER_OWN), 타이로드 스윕도 레그A 만 봤다. 그 사각지대에서 레그B 가
    상암(UCA) 판재를 z 302~330 구간에서 뚫고 있었다(assembly 실측 200~295mm3).
    다리는 정지 부재이고 암은 '움직이는' 부재이므로, 여기서 0 이 나와도 서스펜션
    스트로크 전체를 본 것은 아니다 - 정적 위치 기준임을 명시한다(정직한 천장)."""
    n = tower_nodes(side=side)
    sg = strap_geom()
    legs = []
    f0 = np.array(n["feet"][0])
    legs.append(("A", _tube(f0, np.array([f0[0], f0[1], LEGA_KINK_Z]), LEGA_SEC, "A")))
    legs.append(("A'", _tube(np.array([f0[0], f0[1], LEGA_KINK_Z]),
                             np.array(n["tops"][0]), LEGA_SEC, "A")))
    for i in (1, 2):
        legs.append(("ABC"[i], _tube(np.array(n["feet"][i]), np.array(n["tops"][i]),
                                     TOWER_SEC, "L")))
    arms = {}
    for lbl, sol in _leaves(front_corner(side, tower=False)):
        if lbl.startswith(("PLA_LCA", "PLA_UCA")):
            arms.setdefault(lbl, []).append(sol)
    print("[타워 다리 vs 암 판재] 정적 위치 솔리드 실측 (간섭 mm3 / 최소거리 mm)")
    worst, tot = 1e9, 0.0
    for nm, leg in legs:
        for lbl, sols in sorted(arms.items()):
            v = sum(max(_ivol(leg, s), 0.0) for s in sols if _bbox_hit(leg, s, 0.5))
            d = min(_dist(leg, s) for s in sols)
            tot += v
            worst = min(worst, d)
            flag = "" if v <= 1.0 else "  [!]"
            print("  다리%-2s x %-8s 간섭 %7.1f  최소거리 %7.2f%s" % (nm, lbl, v, d, flag))
    return dict(interf=tot, min_dist=worst)


def strap_closure_report(axle_z=AXLE_Z_REF, x_axle=X_AXLE_REF,
                         track_mm=TRACK_REF, x_cross=X_CROSS_REF):
    """J1/J2 스트랩의 하중경로 폐합 + 비간섭을 솔리드 실측으로 확인.

      (a) U스트랩 하판이 크로스 '하면'에 접촉(거리 0.000) + 간섭 0  <- J1 면베어링
      (b) 하면 전단 키(축Y홈) / 척추 하면 전단 키(축X홈)가 홈 안에 물림
      (c) Y타이 페데스탈이 척추 하면에 접촉(거리 0) <- J2 키 모멘트팔 제거의 전제
      (d) 신설부재 vs 바퀴·암·랙·차체·프레임 boolean = 0 mm3
    반환: 실패 목록."""
    from ev.frame3d import build_frame
    from ev.subsystems3d import steering_rack
    from ev.powertrain3d import wheel
    from ev.bodyshell3d import build_body

    sg = strap_geom(cross_top_z=axle_z + 40.0)
    nd = tower_nodes(side=+1, x_axle=x_axle, track_mm=track_mm, axle_z=axle_z)
    # 발B 의 Y는 실측 절점에서 받되, 하면 전단 키의 X는 '크로스 슬롯 중심'(x_cross)
    # 이다 - 발 자체는 전면 웹선(x=923)에 서 있으므로 절점 X를 쓰면 안 된다.
    y_fB = float(nd["feet"][1][1])
    fails = []
    others, new = [], []
    for s in (+1, -1):                                   # 서스펜션 코너(타워 포함)
        for lbl, sol in _leaves(front_corner(s, x_axle=x_axle, track_mm=track_mm,
                                             axle_z=axle_z)):
            if lbl in NEW_STRAP:
                new.append((f"{lbl}[{s:+d}]", sol))
            elif not any(lbl.startswith(p) for p in TOWER_OWN):
                others.append((f"{lbl}[{s:+d}]", sol))
    frame = bd.Pos(0, 0, axle_z) * build_frame()          # assembly 와 동일 변환
    others += [(lbl, sol) for lbl, sol in _leaves(frame)]
    others += [(lbl, sol) for lbl, sol in
               _leaves(bd.Pos(x_axle + STEER_GEOM["rack_dx"], 0,
                              axle_z + STEER_GEOM["rack_dz"]) * steering_rack())]
    for s in (+1, -1):
        wl = bd.Pos(x_axle, s * track_mm / 2, axle_z) * (bd.Rot(90, 0, 0) *
                                                        wheel(450.0, bore=32))
        others += [(f"{lbl}[{s:+d}]", sol) for lbl, sol in _leaves(wl)]
    # 차체 패널은 '컷 전' 원형으로 넣는다(보수: 실제는 assembly.carve_body 가 더 깎는다)
    others += [(lbl, sol) for lbl, sol in _leaves(build_body())]

    print("=" * 78)
    print("  J1/J2 스트랩 폐합 검증 - 접촉거리(mm) / 간섭부피(mm3), 솔리드 실측")
    print("=" * 78)
    al4080 = [s for l, s in others if "AL4080" in l]
    al8080 = [s for l, s in others if "AL8080" in l]
    probes = [
        ("(a) U스트랩 하판 상면 -> 크로스 하면(z=%.0f)" % sg["z_cross_bot"],
         bd.Pos((sg["x_b0"] + sg["x_b1"]) / 2, y_fB,
                sg["z_cross_bot"] - FOOT_STRAP["bot_t"] / 2) *
         bd.Box(sg["x_b1"] - sg["x_b0"], sg["strap_w"], FOOT_STRAP["bot_t"]),
         al4080, 0.0),
        ("(b1) 하면 전단 키(발B) -> 크로스 하면 슬롯홈",
         bd.Pos(x_cross, y_fB, sg["z_cross_bot"] + FOOT_STRAP["key_d"] / 2) *
         bd.Box(FOOT_STRAP["key_w"], sg["strap_w"], FOOT_STRAP["key_d"]),
         al4080, (SLOT_W - FOOT_STRAP["key_w"]) / 2),
        ("(b2) Y타이 전단 키 -> 척추 하면 슬롯홈",
         bd.Pos((sg["x_t0"] + sg["x_t1"]) / 2, SPINE_SLOT_CY,
                (sg["z_cross_bot"] + sg["z_key_top"]) / 2) *
         bd.Box(sg["key_len"], YTIE["key_w"], YTIE["key_d"]),
         al8080, (SLOT_W - YTIE["key_w"]) / 2),
        ("(c) Y타이 페데스탈 상면 -> 척추 하면",
         bd.Pos((sg["x_t0"] + sg["x_t1"]) / 2,
                YTIE["y_in"] + sg["ped_y"] / 2,
                (sg["z_bot"] + sg["z_cross_bot"]) / 2) *
         bd.Box(YTIE["w"], sg["ped_y"], sg["ped_h"]),
         al8080, 0.0),
    ]
    for name, probe, targets, d_exp in probes:
        d = min(_dist(probe, t) for t in targets)
        ov = sum(max(_ivol(probe, t), 0.0) for t in targets if _bbox_hit(probe, t))
        ok = abs(d - d_exp) < 0.05 and ov <= 1.0
        print("  %s%-46s 거리 %6.3f (기대 %.2f) 간섭 %7.1f"
              % ("OK " if ok else "NG ", name, d, d_exp, ov))
        if not ok:
            fails.append("%s (거리 %.3f != %.2f, 간섭 %.0f)" % (name, d, d_exp, ov))
    print("  하면 순접촉 %0.0f x %0.0f = %0.0f mm2 / 전후면 순접촉높이 %0.0f mm / "
          "키 물림 %0.0f mm(홈 %0.0f) / 페데스탈 %0.0fx%0.0f"
          % (sg["brg_w"], sg["strap_w"], sg["brg_w"] * sg["strap_w"], sg["face_h"],
             FOOT_STRAP["key_d"], SLOT_D, YTIE["w"], sg["ped_y"]))

    print("-" * 78)
    print("  신설부재(%d개) vs 그 외 전부(%d개) boolean 간섭" % (len(new), len(others)))
    print("-" * 78)
    tot, hits, checked = 0.0, 0, 0
    for l1, a in new:
        for l2, b in others:
            if not _bbox_hit(a, b, pad=0.5):
                continue
            checked += 1
            v = _ivol(a, b)
            if v > 1.0:
                tot += v
                hits += 1
                print("  [!] %s x %s = %.0f mm3" % (l1, l2, v))
            elif "AL" in l2 or "saddle" in l2:
                print("  OK  %s x %s: 접촉 거리 %.3fmm 간섭 %.1f"
                      % (l1, l2, _dist(a, b), max(v, 0.0)))
    print("  bbox 후보 %d쌍 -> 간섭 %d건, 총 %.0f mm3" % (checked, hits, tot))
    if tot > 1.0:
        fails.append("신설부재 간섭 %.0f mm3" % tot)
    # 회전/이동부와의 최소거리(간섭 0 이어도 여유를 숫자로 남긴다)
    print("-" * 78)
    for key in ("PLA_LCA", "PLA_UCA", "PLA_tie_rod", "TIRE", "RIM",
                "STEEL_rack_mount", "rack_housing", "PLA_floorpan"):
        grp = [s for l, s in others if key in l]
        if not grp:
            continue
        d = min(_dist(a, b) for _l, a in new for b in grp)
        print("  신설부재 <-> %-20s 최소거리 %7.2f mm" % (key, d))
    print("=" * 78)
    return fails


def _upright(x, y, z_lo, z_hi, side, label="PLA_upright"):
    """가공체 느낌 너클/업라이트: 챔퍼 박스 + 허브 보스."""
    cx, cz = x, (z_lo + z_hi) / 2.0
    h = z_hi - z_lo
    body = bd.Pos(cx, y, cz) * bd.Box(64, 58, h)
    boss = bd.Pos(cx, y + side * 24, cz) * (bd.Rot(0, 90, 0) * bd.Cylinder(30, 60))
    solid = body + boss
    try:
        solid = bd.chamfer(solid.edges().filter_by(bd.Axis.Z), 7)
    except Exception:
        pass
    solid.label = label
    return solid


def hub_layout(side=1, track_mm=TRACK_REF):
    """[MECH-3] 휠축 축방향 배치 단일 진실원천. dz = 휠 평면 기준 오프셋(바깥 +).

    바깥 -> 안쪽 순서 (전부 LUG/HUB_W/PARK 에서 유도, 리터럴 좌표 없음):
      파일럿 스피곳  dz  +t_boss/2 .. -t_boss/2   (휠 보어에 들어간다)
      러그 체결면    dz  -t_boss/2                (휠 보스가 여기 닿는다)
      러그 플랜지    dz  -t_boss/2-t_fl .. -t_boss/2
      베어링 배럴    dz  -t_boss/2-HUB_W .. -t_boss/2   (플랜지가 이 안에 겹친다)
      드럼 웹        dz  플랜지 안쪽면 -web_t .. 플랜지 안쪽면
      드럼 셸        dz  웹 안쪽면 -drum_w .. 웹 안쪽면
    한계(둘 다 실측 유도):
      업라이트 보스 바깥면 -38  >= 배럴 안쪽끝
      업라이트 몸통 바깥면 -63  <= 드럼 셸 안쪽끝
      휠 스포크 반폭 SPOKE_HALF_W  <= 드럼 웹 바깥면 (겹침 금지)
    """
    P = PARK
    t_b, t_fl = LUG["t_boss"], LUG["t_fl"]
    face = -t_b / 2.0
    d = dict(side=side, y=side * track_mm / 2.0, face=face,
             pilot=(face, face + t_b),
             flange=(face - t_fl, face),
             barrel=(face - HUB_W, face),
             web=(face - t_fl - P["web_t"], face - t_fl),
             shell=(face - t_fl - P["web_t"] - P["drum_w"], face - t_fl - P["web_t"]))
    g = P["band_side_gap"]
    d["band"] = (d["shell"][0] + g, d["shell"][1] - g)
    d["band_w"] = d["band"][1] - d["band"][0]
    # 업라이트 실측 한계 (_upright 가 만드는 형상에서 그대로 유도)
    d["lim_boss"] = -(92.0 - 24.0 - 30.0)          # 보스 바깥면 dz = -38
    d["lim_body"] = -(92.0 - UPRIGHT_SEC[1] / 2.0)  # 몸통 바깥면 dz = -63
    d["clr_boss"] = d["barrel"][0] - d["lim_boss"]
    d["clr_body"] = d["shell"][0] - d["lim_body"]
    d["clr_spoke"] = (-SPOKE_HALF_W) - d["web"][1]
    d["r_band_out"] = P["drum_od"] / 2.0 + 0.5 + P["band_t"]
    # ---- 림 보어(주차 기구가 사는 환형의 바깥벽) : powertrain3d 형상에서 유도 ----
    # [결함 청산 2026-08-07] 종전엔 `225 - 42 - 26 = 157` 이라는 **손계산 리터럴**이었다.
    # 그 식의 42(=구 솔리드 타이어 반경두께)는 V스포크 타이어로 폐기됐고 비드시트가
    # Ø366 -> Ø300 으로 줄면서 실제 배럴 보어는 R123.75 다. 34mm 어긋난 상수가
    # '림 내경 - 기구 최대반경 = 13.0mm OK' 라고 보고하는 동안 실제로는 캠 레버가
    # 림 살을 10,689mm3 파고들고 있었다(휠과 주차기구가 같은 서브어셈블리라
    # assembly 의 차량레벨 간섭검사에는 잡히지 않는 사각지대였다).
    # 림 보어는 **단일 반경이 아니다**: 배럴 살(rim_i)에 양단 보어 릴리프(RIM_RELIEF_R,
    # 축방향 폭 RIM_RELIEF_W)가 파여 있다. 두 반경과 릴리프 창을 모두 노출해서
    # 소비자가 '어느 dz 대역을 쓰는가'로 판정하게 한다(rim_bore_r).
    Gr = wheel_radii()
    d["r_rim_in"] = Gr["rim_i"]                     # 배럴 실보어 반경 (R123.75)
    d["r_rim_relief"] = RIM_RELIEF_R                # 양단 보어 릴리프 반경 (R146)
    d["rim_dz"] = (-Gr["w_rim"] / 2.0, Gr["w_rim"] / 2.0)
    d["relief_dz"] = ((d["rim_dz"][0], d["rim_dz"][0] + RIM_RELIEF_W),
                      (d["rim_dz"][1] - RIM_RELIEF_W, d["rim_dz"][1]))
    # 캠 레버(가동부) 축방향 자리 = 앵커판 바깥면 + 간극. _park_brake 가 이 값을 쓴다
    # (형상과 검사가 같은 수를 보게 하는 유일한 방법 - 리터럴 재선언 금지).
    d0 = d["lim_body"] + PARK_CAM["plate_t"] + PARK_CAM["lever_gap"]
    d["cam"] = (d0, d0 + PARK_CAM["t_lever"])
    return d


def rim_bore_r(dz0, dz1, H=None):
    """[dz0, dz1] 을 점유하는 부품이 쓸 수 있는 **림 보어 반경 상한** [mm].

    림 축방향 범위 밖이면 제약 없음(inf). 릴리프 창 안에만 있으면 릴리프 반경,
    배럴 살 대역을 조금이라도 지나면 배럴 보어 반경이 지배한다.
    반환 (r_limit, 근거문자열).
    """
    H = hub_layout() if H is None else H
    a, b = sorted((float(dz0), float(dz1)))
    lo, hi = H["rim_dz"]
    if b <= lo or a >= hi:
        return float("inf"), "림 축방향 범위 밖 (제약 없음)"
    a, b = max(a, lo), min(b, hi)                   # 림과 겹치는 구간만
    for r0, r1 in H["relief_dz"]:
        if a >= r0 - 1e-9 and b <= r1 + 1e-9:
            return H["r_rim_relief"], "보어 릴리프 창 R%.1f (dz %.1f..%.1f)" % (
                H["r_rim_relief"], r0, r1)
    return H["r_rim_in"], "배럴 살 보어 R%.2f (릴리프 창 밖 대역 포함)" % H["r_rim_in"]


def _wedge_xy(a0, a1, r, h):
    """로컬 XY 평면 각도 [a0,a1] deg, 반경 r, 두께 h 의 부채꼴 프리즘(중심 z=0)."""
    n = max(2, int(abs(a1 - a0) / 5.0) + 1)
    pts = [(0.0, 0.0)] + [(r * math.cos(math.radians(a0 + (a1 - a0) * i / n)),
                           r * math.sin(math.radians(a0 + (a1 - a0) * i / n)))
                          for i in range(n + 1)]
    return bd.extrude(bd.make_face(bd.Polyline(*pts, close=True)), h / 2, both=True)


def _ax(side, d0, d1):
    """dz 구간 -> (로컬 Z 중심, 높이). 로컬 Z 는 Rot(90,0,0) 으로 차량 -Y 가 된다."""
    a, b = sorted((-side * d0, -side * d1))
    return (a + b) / 2.0, (b - a)


def _bar2d(p0, p1, w, h, label=None):
    """로컬 XY 평면의 두 점을 잇는 바(면내 폭 w, 축방향 두께 h, 중심 z=0)."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    L = math.hypot(dx, dy)
    g = bd.Pos((p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2, 0) * \
        (bd.Rot(0, 0, math.degrees(math.atan2(dy, dx))) * bd.Box(L, w, h))
    if label:
        g.label = label
    return g


def park_cam_geom():
    """[MECH-3] 캠 기구 기하를 **푼다**(코너 로컬 x_rel/z_rel, 단위 mm).

    밴드 틈은 상단 중심, 끝단 각 = 90 -+ (360-wrap)/2.
      인장단(T1)  : 밴드 접선방향으로 풀링크 -> 캠 레버 핀
      캠 피벗     : 그 링크선에서 수직거리 a_band (= 밴드측 모멘트팔)
      케이블 핀   : 피벗에서 arm_c 만큼 (= a_cable, 케이블은 이 팔에 수직으로 당긴다)
    링크를 접선 '앞쪽'으로 놓으면 링크는 압축 스트럿이 되고 피벗이 드럼 전방으로
    나와 고정단(후상방)과 자리가 겹치지 않는다 - 그래서 이 방향을 택했다.
    """
    P, C = PARK, PARK_CAM
    half_gap = (360.0 - P["wrap_deg"]) / 2.0
    a_t, a_f = math.radians(90.0 - half_gap), math.radians(90.0 + half_gap)
    ear_t = (C["ear_r"] * math.cos(a_t), C["ear_r"] * math.sin(a_t))
    ear_f = (C["ear_r"] * math.cos(a_f), C["ear_r"] * math.sin(a_f))
    tan_t = (math.sin(a_t), -math.cos(a_t))          # 랩 안쪽으로 감기는 접선
    rad_t = (math.cos(a_t), math.sin(a_t))
    pin = (ear_t[0] + C["link_len"] * tan_t[0], ear_t[1] + C["link_len"] * tan_t[1])
    piv = (pin[0] - C["a_band"] * rad_t[0], pin[1] - C["a_band"] * rad_t[1])
    cab = (piv[0] + C["arm_c"][0], piv[1] + C["arm_c"][1])
    a_cable = math.hypot(*C["arm_c"])
    return dict(a_t_deg=math.degrees(a_t), a_f_deg=math.degrees(a_f),
                ear_t=ear_t, ear_f=ear_f, tan_t=tan_t, pin=pin, piv=piv, cab=cab,
                a_band=C["a_band"], a_cable=a_cable, ratio=a_cable / C["a_band"],
                r_piv=math.hypot(*piv), r_cab=math.hypot(*cab),
                r_pin=math.hypot(*pin))


def park_mech(m_total_kg=DESIGN_MASS_KG, wheel_r_mm=225.0, n_wheel=2, n_corner=2):
    """[MECH-3] 케이블 장력 -> 밴드 토크 **체인 공식**(캡스턴 포함) + 부재 SF.

    (1) 유지요구   T_hold = m g sin(atan(grade)) r_wheel / n_wheel
    (2) 캡스턴     T1/T2 = e^(mu theta),  T_hold = T1(1 - e^-mu.theta) r_drum
    (3) 캠 레버    F_cable = T1 a_band / a_cable        (모멘트 평형)
    (4) 이퀄라이저 F_lever = n_corner x F_cable          (좌우 병렬)
    (5) 스트로크   해제 반경간극 c -> 밴드 끝 이동 = theta c
                   -> 캠 회전 = 그것/a_band -> 케이블 행정 = 회전 x a_cable
    부재는 전부 **지속하중**으로 본다(경사면 유지는 수 시간) -> 지속 허용치 지배.
    """
    C, G = PARK_CAM, park_cam_geom()
    ph = _park_hold(m_total_kg, wheel_r_mm, n_wheel)
    T1 = ph["T1"]
    F_cable = T1 * G["a_band"] / G["a_cable"]
    F_lever = n_corner * F_cable
    d_end = ph["th"] * C["stroke_clear"]              # 밴드 끝단 이동량 [mm]
    rot = d_end / G["a_band"]                         # 캠 회전 [rad]
    s_cable = rot * G["a_cable"]                      # 케이블 행정 [mm]
    # 캠 레버 뿌리 굽힘 : M = T1 a_band (= F_cable a_cable), Z = t w^2/6  -> w 를 푼다
    M = F_cable * G["a_cable"]
    t_lv = C["t_lever"]
    w_lv = _ceil_q(math.sqrt(6.0 * SF_MIN * M / (t_lv * PLA_SUS_BEND)), 1.0)
    sig_lv = 6.0 * M / (t_lv * w_lv ** 2)
    # 핀 조인트: 강 핀은 전단이 압도적 여유지만 **PLA 보어 지압이 지배**한다.
    # -> COTS 강 부싱(숄더 슬리브) OD 를 지압으로 푼다(손으로 적지 않는다).
    d_pin = C["pin_d"]
    R_piv = F_cable * (1.0 + G["ratio"])              # 피벗 반력 상한(동일선상 보수)
    tau_pin = R_piv / (math.pi * d_pin ** 2 / 4.0)
    d_bush_piv = _ceil_q(SF_MIN * R_piv / (t_lv * PLA_SUS_COMP), 2.0)
    d_bush_pin = _ceil_q(SF_MIN * T1 / (t_lv * PLA_SUS_COMP), 2.0)
    p_piv = R_piv / (d_bush_piv * t_lv)
    p_pin = T1 / (d_bush_pin * t_lv)
    # 밴드 귀(탭) 뿌리 전단 : 밴드 폭 x 두께
    HL = hub_layout()
    p_ear = T1 / (HL["band_w"] * PARK["band_t"])
    # TPU 리턴 스프링 : 해제 방향 복원. 캠 회전을 되돌릴 만큼의 힘 + 케이블 처짐 흡수
    F_ret = C["ret_frac"] * F_cable
    A_ret = F_ret / (TPU_ESEC * C["ret_eps"])
    ret_od = _ceil_q(math.sqrt(4.0 * A_ret / math.pi), 1.0)
    M_ret = F_ret * G["a_cable"]
    return dict(T_hold=ph["T_hold"], ratio_cap=ph["ratio"], T1=T1, T2=T1 / ph["ratio"],
                a_band=G["a_band"], a_cable=G["a_cable"], lever_ratio=G["ratio"],
                F_cable=F_cable, F_lever=F_lever, n_corner=n_corner,
                d_end=d_end, rot_deg=math.degrees(rot), s_cable=s_cable,
                M_lever=M, t_lever=t_lv, w_lever=w_lv, sig_lever=sig_lv,
                SF_lever=PLA_SUS_BEND / sig_lv,
                R_piv=R_piv, tau_pin=tau_pin, SF_pin=PIN_STEEL_TAU / tau_pin,
                d_bush_piv=d_bush_piv, d_bush_pin=d_bush_pin,
                p_piv=p_piv, SF_piv=PLA_SUS_COMP / p_piv,
                p_pin=p_pin, SF_pin_bore=PLA_SUS_COMP / p_pin,
                p_ear=p_ear, SF_ear=PLA_SUS_BEND / p_ear,
                F_ret=F_ret, M_ret=M_ret, ret_od=ret_od,
                ret_frac=M_ret / (T1 * G["a_band"]),
                geom=G, band_w=HL["band_w"], band_t=PARK["band_t"],
                r_band_out=HL["r_band_out"], r_rim_in=HL["r_rim_in"],
                r_rim_relief=HL["r_rim_relief"])


def park_sizing(m_total_kg=DESIGN_MASS_KG, wheel_r_mm=225.0, n_wheel=2):
    """주차 브레이크(PLA 드럼 + PLA 밴드) 사이징. 정지 유지 전용 -> 소산에너지 0.

    요구:  T_hold = m g sin(atan(grade)) x r_wheel / n_wheel
    밴드:  캡스턴식  T1/T2 = exp(mu theta),  F_fric = T1 (1 - 1/exp(mu theta))
           T_hold = F_fric x r_drum   ->  T1 = T_hold / (r_drum (1-e^-mu.theta))

    [R1] 주차 브레이크는 경사면에서 수 시간을 버틴다 = 그 자체가 지속하중이다.
    범프 2g 를 곱할 대상이 아니므로 **하중은 두 케이스가 같고 허용치만 다르다**
    -> 지속 허용치가 항상 지배한다. 밴드 단면은 그 조건으로 유도됐다."""
    P = PARK
    ph = _park_hold(m_total_kg, wheel_r_mm, n_wheel)
    T_hold, th, T1 = ph["T_hold"], ph["th"], ph["T1"]
    A_band = P["band_t"] * P["band_w"]
    sig_band = T1 / A_band
    # 드럼 원통벽 비틀림 전단 : tau = T / (2 pi r^2 t)
    r_dm = P["drum_od"] / 2.0
    tau_drum = T_hold * 1000.0 / (2 * math.pi * r_dm ** 2 * P["drum_t"])
    # 드럼 웹(허브 접합부) 비틀림 전단
    tau_web = T_hold * 1000.0 / (2 * math.pi * HUB_R ** 2 * P["web_t"])
    # 라이닝 면압 : F_fric 를 접촉면(원호길이 x 폭)에 균등분포로 본 평균
    F_fric = T_hold * 1000.0 / r_dm
    A_lin = r_dm * th * P["band_w"]
    return dict(ang_deg=ph["ang_deg"], F_slope=ph["F_slope"], T_hold=T_hold,
                ratio=ph["ratio"], T1=T1, sig_band=sig_band,
                SF_band=PLA_BEND / sig_band, SF_band_sus=PLA_SUS_BEND / sig_band,
                tau_drum=tau_drum, SF_drum=PLA_SHEAR / tau_drum,
                SF_drum_sus=PLA_SUS_SHEAR / tau_drum,
                tau_web=tau_web, SF_web=PLA_SHEAR / tau_web,
                SF_web_sus=PLA_SUS_SHEAR / tau_web,
                p_lining=F_fric / A_lin, F_fric=F_fric)


def knuckle_hub(side=1, x_axle=X_AXLE_REF, track_mm=TRACK_REF, axle_z=AXLE_Z_REF):
    """[MECH-3] 전륜 허브: 베어링 배럴 + **러그 플랜지**(powertrain3d 와 공용 스펙)
    + 파일럿 스피곳. 종전엔 '보어 뚫린 관' 하나뿐이라 휠이 물릴 데가 없었다."""
    assert LUG["pilot_d"] >= 2 * SPINDLE_R + 2 * LUG_PILOT_WALL, (
        "LUG_PILOT_D %.1f 가 스핀들 Ø%.1f + 살 2x%.1f 를 못 담는다"
        % (LUG["pilot_d"], 2 * SPINDLE_R, LUG_PILOT_WALL))
    H = hub_layout(side, track_mm)
    zc, h = _ax(side, *H["barrel"])
    g = bd.Pos(0, 0, zc) * bd.Cylinder(HUB_R, h)                      # 베어링 배럴
    # 러그 플랜지: 로컬 +Z 가 '바깥'이 되도록 side 에 맞춰 세운다
    fl = lug_flange(bore_r=0.0, nut=True)
    if side > 0:                       # 로컬 +Z -> 차량 -Y : side=+1 이면 뒤집는다
        fl = bd.Rot(0, 180, 0) * fl
    g += bd.Pos(0, 0, -side * H["face"]) * fl
    g += bd.Pos(0, 0, _ax(side, *H["pilot"])[0]) * \
        bd.Cylinder(LUG["pilot_d"] / 2.0, LUG["t_boss"])              # 파일럿 스피곳
    g -= bd.Cylinder(SPINDLE_R, 400)                                  # 스핀들 관통
    g = bd.Pos(x_axle, H["y"], axle_z) * (bd.Rot(90, 0, 0) * g)
    g.label = "PLA_knuckle_hub"
    return g


def _park_brake(x, y_c, z, side, track_mm=TRACK_REF):
    """[MECH-3] 주차 드럼 + 밴드 + 앵커 브래킷 + **캠 레버/풀링크/리턴/디텐트**.

    좌표: 로컬 XY = 차량 (x_rel, z_rel), 로컬 +Z 는 Rot(90,0,0) 으로 차량 -Y.
    축방향 자리는 전부 hub_layout(dz) -> _ax(side, ...) 로 나온다(리터럴 금지).
    y_c 인자는 하위호환용으로만 남는다 - 실제 축방향은 hub_layout 이 정한다.
    """
    P, C = PARK, PARK_CAM
    H = hub_layout(side, track_mm)
    G = park_cam_geom()
    at = lambda d0, d1: _ax(side, d0, d1)
    place = lambda g: bd.Pos(x, H["y"], z) * (bd.Rot(90, 0, 0) * g)
    ro, ri = P["drum_od"] / 2.0, P["drum_od"] / 2.0 - P["drum_t"]
    out = []

    # --- 드럼(회전부): 셸 + 웹. 웹은 러그 플랜지 안쪽면에 볼트로 물린다 ---
    zc, h = at(*H["shell"])
    drum = bd.Pos(0, 0, zc) * (bd.Cylinder(ro, h) - bd.Cylinder(ri, h + 2))
    zc, h = at(*H["web"])
    web = bd.Pos(0, 0, zc) * (bd.Cylinder(ri, h) - bd.Cylinder(HUB_R, h + 2))
    for px, py in lug_xy(r=(HUB_R + ri) / 2.0, n=4, phase=0.0):   # 웹->허브 볼트공
        web -= bd.Pos(px, py, zc) * bd.Cylinder(3.4, h + 2)
    drum = drum + web
    drum.label = "PLA_park_drum"
    out.append(place(drum))

    M = park_mech()
    w_lv = M["w_lever"]

    # --- 밴드(고정부): 랩 sector + 양끝 귀(핀 러그) ---
    bi, bo = ro + 0.5, ro + 0.5 + P["band_t"]
    zc, h = at(*H["band"])
    ring = bd.Cylinder(bo, h) - bd.Cylinder(bi, h + 2)
    ring -= _wedge_xy(G["a_t_deg"], G["a_f_deg"], bo * 1.2, h + 2)     # 상단 틈
    band = bd.Pos(0, 0, zc) * ring
    for ear, ang in ((G["ear_t"], G["a_t_deg"]), (G["ear_f"], G["a_f_deg"])):
        eb = _bar2d((bi * math.cos(math.radians(ang)), bi * math.sin(math.radians(ang))),
                    ear, 22.0, h)
        band += bd.Pos(0, 0, zc) * eb
        band -= bd.Pos(ear[0], ear[1], zc) * bd.Cylinder(C["pin_d"] / 2 + 0.2, h + 2)
    band.label = "PLA_park_band"
    out.append(place(band))

    # --- 앵커 브래킷(고정부): 밴드 귀 바깥 환형 부채꼴. 업라이트 바깥면(dz=-63)에
    #     면접촉으로 앉아 볼트로 물린다. 내경은 밴드 귀(ear_r) 밖으로 물러선다. ---
    r0 = C["ear_r"] + 4.0
    r1 = max(G["r_piv"], G["r_cab"]) + 14.0
    zc, h = at(H["lim_body"], H["lim_body"] + C["plate_t"])
    anc = bd.Pos(0, 0, zc) * (_wedge_xy(-14.0, G["a_f_deg"] + 10.0, r1, h)
                              - bd.Cylinder(r0, h + 2))
    for p, r in ((G["ear_f"], C["pin_d"]), (G["piv"], M["d_bush_piv"] / 2 + 5.0)):
        anc += bd.Pos(p[0], p[1], zc) * bd.Cylinder(r, h)
        anc -= bd.Pos(p[0], p[1], zc) * bd.Cylinder(C["pin_d"] / 2 + 0.2, h + 2)
    # 디텐트(래칫 자리): 피벗 둘레 톱니 섹터. **유지 하중은 여기가 아니라 콕핏
    # 레버의 래칫이 받는다** - 캠 행정이 3.3deg 뿐이라 코너 래칫은 분해능이 없다.
    # 여기 톱니는 케이블 조정(초기 물림) 위치를 잠그는 자리다.
    for i in range(C["n_tooth"]):
        a = math.radians(-24.0 + 48.0 * i / max(C["n_tooth"] - 1, 1))
        px = G["piv"][0] + C["ratchet_r"] * math.cos(a)
        py = G["piv"][1] + C["ratchet_r"] * math.sin(a)
        if math.hypot(px, py) < r0 + C["tooth_h"]:
            continue
        anc -= bd.Pos(px, py, zc) * bd.Cylinder(C["tooth_h"] / 2, h + 2)
    anc.label = "PLA_park_anchor"
    out.append(place(anc))

    # --- 캠 레버(가동부) + 풀링크(압축 스트럿) ---
    zc, h = at(*H["cam"])                    # 축방향 자리는 hub_layout 이 유일 선언
    lev = bd.Pos(0, 0, zc) * (_bar2d(G["pin"], G["piv"], w_lv, h)
                              + _bar2d(G["piv"], G["cab"], w_lv, h))
    for p in (G["pin"], G["piv"], G["cab"]):
        lev -= bd.Pos(p[0], p[1], zc) * bd.Cylinder(C["pin_d"] / 2 + 0.2, h + 2)
    lev.label = "PLA_park_cam"
    out.append(place(lev))

    link = bd.Pos(0, 0, zc) * _bar2d(G["ear_t"], G["pin"], 22.0, h * 0.5)
    link.label = "PLA_park_link"
    out.append(place(link))

    # --- TPU 리턴 스프링 블록: 캠을 해제방향으로 되민다(앵커판 <-> 레버 사이) ---
    rp = (G["cab"][0] - C["arm_c"][0] * 0.5, G["cab"][1] - C["arm_c"][1] * 0.5)
    ret = bd.Pos(rp[0], rp[1], zc) * bd.Cylinder(M["ret_od"] / 2, C["ret_h"])
    ret.label = "TPU_park_return"
    out.append(place(ret))

    # --- 케이블 스톱(아우터 하우징 정지 + 조정 너트 자리) : 앵커 판재 위 ---
    ang = math.radians(-8.0)
    rr = (r0 + r1) / 2.0
    zc, h = at(H["lim_body"], H["lim_body"] + C["plate_t"] * 1.8)
    ca = bd.Pos(rr * math.cos(ang), rr * math.sin(ang), zc) * \
        (bd.Cylinder(9.0, h) - bd.Cylinder(3.2, h + 2))
    ca.label = "PLA_park_cable_stop"
    out.append(place(ca))
    return out


def lca_pivots(side=1, x_axle=X_AXLE_REF, axle_z=AXLE_Z_REF):
    """하암 인보드 피벗 2점(단일 진실원천). Z 는 derive_sections() 가 크로스멤버
    하면 클리어런스로 푼 LCA_PIVOT_DZ 를 쓴다 - 리터럴 -52 를 쓰는 곳은 없다."""
    yi = side * LCA_HP["y_in"]
    z = axle_z + LCA_PIVOT_DZ
    return ((x_axle + LCA_HP["dx"], yi, z), (x_axle - LCA_HP["dx"], yi, z))


def front_corner(side=1, x_axle=X_AXLE_REF, track_mm=TRACK_REF, axle_z=AXLE_Z_REF,
                 rotor_dia=None, tower=True, x_cross=X_CROSS_REF,
                 cross_top_z=CROSS_TOP_Z_REF, x_saddle=X_SADDLE_REF,
                 saddle_top_z=SADDLE_TOP_Z_REF, split=True):
    """전륜 코너 1개(전 PLA/TPU). rotor_dia 인자는 마찰브레이크 삭제로 무시된다
    (구 호출부 하위호환용으로만 남긴다).
    split=False 면 [W2D] 베드 분할 전 단일체(회귀·질량비교용)."""
    y = side * track_mm / 2                            # 바퀴중심 Y
    yi = side * LCA_HP["y_in"]                         # 인보드(섀시측) Y
    parts = []
    p_low, p_up = strut_axis(side, x_axle, track_mm, axle_z)       # 단일 진실원천

    # --- 볼조인트 위치(암<->너클) = 킹핀축 양단 (단일 진실원천) ---
    # 상부 볼조인트는 uca_points() 가 상암 3정점의 하나로 이미 돌려주므로 여기서
    # 따로 꺼내지 않는다(같은 값을 두 경로로 쓰지 않는다).
    lo_bj = tuple(bj_points(side, x_axle, track_mm, axle_z)[0])

    # --- 하부 A암(PLA 판재): 전후 피벗 -> 하부 볼조인트 ---
    # 등강도 삼각판: 팁하중에서 sigma = F_w/(k t^2), k = base/(6 x height) -> 두께 지배
    # [W2D] 베드 초과(414mm) -> splice_plan() 이 푼 랩 스플라이스로 나눈다.
    sp = splice_plan(side, x_axle, track_mm, axle_z) if split else {}
    pv1, pv2 = lca_pivots(side, x_axle, axle_z)
    parts += _tri_wishbone(pv1, pv2,
                           lo_bj, thick=LCA_T, bush_r=LCA_BUSH_R,
                           bush_len=LCA_BUSH_L, ball_r=LCA_BALL_R,
                           label="PLA_LCA",
                           splices=sp["LCA"]["specs"] if sp else None)
    # --- 상부 A암(PLA 판재) ---
    # 스트럿이 상암 평면을 통과한다 -> 판재에 관통 클리어런스(외통 OD + 4mm/측)
    up_pts = uca_points(side, x_axle, track_mm, axle_z)
    co_hole, _hy, _rh = uca_strut_hole(side, x_axle, track_mm, axle_z)
    parts += _tri_wishbone(up_pts[0], up_pts[1], up_pts[2],
                           thick=UCA_T, bush_r=UCA_BUSH_R,
                           bush_len=UCA_BUSH_L, ball_r=UCA_BALL_R,
                           label="PLA_UCA", cut=co_hole,
                           splices=sp["UCA"]["specs"] if sp else None)

    # --- 너클/업라이트 (하<->상 볼조인트를 잇는 PLA 가공체) ---
    parts.append(_upright(x_axle, y - side * 92, axle_z - 92, axle_z + 100, side))

    # --- TPU 블록 스프링 스트럿: 하암 판재 위 지점 -> 상부 프레임 마운트 ---
    parts += _strut(tuple(p_low), tuple(p_up),
                    root=(strut_lower_root(side, x_axle, track_mm, axle_z)
                          if split else None))

    # --- 스핀들(PLA, 허브축 Y) + 허브 (COTS 6008 볼베어링 2개가 이 시트에 앉는다) ---
    parts += _rod((x_axle, y - side * 45, axle_z), (x_axle, y + side * 55, axle_z),
                  SPINDLE_R, "PLA_spindle")
    parts.append(knuckle_hub(side, x_axle, track_mm, axle_z))

    # --- 주차 브레이크(PLA 드럼 + 밴드 + 캠 기구). 마찰 로터/캘리퍼는 삭제됐다 ---
    parts += _park_brake(x_axle, y, axle_z, side, track_mm)

    # --- 조향암(PLA 직사각봉) + 타이로드(PLA 원봉) ---
    # 인보드 볼(구)은 랙이 이미 갖고 있으므로 여기선 만들지 않는다(이중모델링 금지).
    h = steer_hardpoints(side, x_axle, track_mm, axle_z)
    parts.append(_bar(tuple(h["kp"]), tuple(h["ball"]),
                      STEER_GEOM["arm_h"], STEER_GEOM["arm_t"], "PLA_steer_arm"))
    parts += _rod(tuple(h["ball"]), tuple(h["rod_end"]), STEER_GEOM["rod_r"],
                  "PLA_tie_rod", cap=STEER_GEOM["ball_r"], caps=(True, False))

    # --- B4: 스트럿 상단 마운트 -> 프레임 하중경로(쇼크타워) ---
    if tower:
        parts.append(shock_tower(side, x_axle, track_mm, axle_z, x_cross=x_cross,
                                 cross_top_z=cross_top_z, x_saddle=x_saddle,
                                 saddle_top_z=saddle_top_z, split=split))

    g = bd.Compound(children=[p for p in parts if p is not None])
    g.label = f"front_corner_{'R' if side > 0 else 'L'}"
    return g


# ===================== 사이징 리포트 (공식 -> 수치 -> SF) =======================
def _corner_rows(L, side=1, x_axle=X_AXLE_REF, track_mm=TRACK_REF, axle_z=AXLE_Z_REF):
    """하중집합 L(load_set) 하나에 대한 코너 부재별 (부재, 하중케이스, 공식, 수요,
    허용종류) 목록. **두 케이스가 같은 함수를 통과한다** - 공식이 두 벌 존재하지
    않게 하기 위함. 허용종류가 문자열이면 ALLOW[종류][케이스], 실수면 그대로 쓴다."""
    F_w, F_y, F_x, F_res, F_tie = (L["F_w"], L["F_y"], L["F_x"], L["F_res"],
                                   L["F_tie"])
    rows = []

    # ---- 하암 LCA : 등강도 삼각판 (팁 F_w) ----
    g = lca_geom(track_mm)
    base, height, k = g["base"], g["height"], g["k"]
    rows.append(("하암 LCA 판 t%.0f" % LCA_T, "수직 F_w=%.0fN 팁하중" % F_w,
                 "sig=F/(k t^2), k=base/(6H)=%.4f" % k,
                 F_w / (k * LCA_T ** 2), "bend"))
    # 인플레인(횡/전후)은 판 폭이 워낙 커서 무해 - 수치로 남긴다.
    # [R1] F_x 는 제동/구름저항 -> 지속 케이스에서 0 이다(load_set 참조) => 과도 전용.
    Z_in = LCA_T * base ** 2 / 6.0
    rows.append(("하암 LCA 인플레인", "전후 F_x=%.0fN @ %.0fmm" % (F_x, height),
                 "sig=F_x H/(t b^2/6)", F_x * height / Z_in, "bend"))
    # 볼조인트 컵 면압(미끄럼 접촉)
    rows.append(("하암 볼조인트 R%.0f" % LCA_BALL_R, "합력 %.0fN" % F_res,
                 "p=F/(pi r^2) 투영면적", F_res / (math.pi * LCA_BALL_R ** 2), "bear"))
    # 부싱 면압 (피벗반력: 수직평형 + 전후 커플의 큰 쪽)
    F_sv = F_w * height / g["a_sh"]           # 스프링 픽업에서의 수직반력
    F_piv = abs(F_sv - F_w) / 2.0
    F_cpl = F_x * height / base
    F_bush = math.hypot(F_piv, F_cpl)
    rows.append(("하암 부싱 Ø%.0fxL%.0f" % (2 * PIVOT_BOLT_R, LCA_BUSH_L),
                 "피벗반력 %.0fN" % F_bush, "p=F/(d L) 투영면적",
                 F_bush / (2 * PIVOT_BOLT_R * LCA_BUSH_L), "bear"))

    # ---- 상암 UCA : 스트럿 관통구 순단면이 지배 ----
    u = UCA_GEOM
    F_uca = F_y * u["h_lo"] / u["d_bj"]       # 캠버커플 -> 상암 인플레인 축력(횡력원)
    V_uca = u["v_frac"] * F_w                 # 가정: 킹핀오프셋/범프 비대칭 유입분
    b_net = _D["UCA_b_net"]                   # 유도와 같은 값(재계산 금지)
    Z_net = b_net * UCA_T ** 2 / 6.0
    rows.append(("상암 UCA 판 t%.0f" % UCA_T,
                 "수직 %.0fN(가정 %.2fF_w) @ 관통구" % (V_uca, u["v_frac"]),
                 "sig=V s/(b_net t^2/6), b_net=%.1f" % b_net,
                 V_uca * u["s_hole"] / Z_net, "bend"))
    rows.append(("상암 UCA 순단면 축력", "인플레인 %.0fN(캠버커플)" % F_uca,
                 "sig=F/(b_net t)", F_uca / (b_net * UCA_T), "bend"))
    rows.append(("상암 볼조인트 R%.0f" % UCA_BALL_R, "%.0fN" % F_uca,
                 "p=F/(pi r^2)", F_uca / (math.pi * UCA_BALL_R ** 2), "bear"))

    # ---- 스핀들 (PLA 중실 원봉) ----
    d_sp = 2 * SPINDLE_R
    rows.append(("스핀들 Ø%.0f" % d_sp, "합력 %.0fN x %.0fmm" % (F_res, SPINDLE_ARM),
                 "sig=32M/(pi d^3)",
                 32 * F_res * SPINDLE_ARM / (math.pi * d_sp ** 3), "bend"))
    rows.append(("스핀들 전단", "%.0fN" % F_res, "tau=4V/(3A) 원단면",
                 4 * F_res / (3 * math.pi * SPINDLE_R ** 2), "shear"))
    rows.append(("베어링 시트(6008 Ø%.0fx%.0f)" % BEARING, "%.0fN" % F_res,
                 "p=F/(d B) COTS 강 베어링", F_res / (BEARING[0] * BEARING[1]), "bear"))

    # ---- 업라이트 ----
    Z_up = UPRIGHT_SEC[0] * UPRIGHT_SEC[1] ** 2 / 6.0
    rows.append(("업라이트 %.0fx%.0f" % UPRIGHT_SEC,
                 "합력 %.0fN x %.0fmm" % (F_res, UPRIGHT_ARM), "sig=M/(w h^2/6)",
                 F_res * UPRIGHT_ARM / Z_up, "bend"))

    # ---- 조향 (타이로드 좌굴 / 조향암 굽힘) ----
    # [R1] 조향 하중은 '조향 중'에만 존재한다 -> 지속 케이스에서 F_tie = 0 (load_set).
    #      즉 타이로드/조향암/조향 볼조인트는 지속 케이스가 없고 과도가 항상 지배 ->
    #      단면 불변. 아래 행의 지속 SF 가 inf 로 찍히는 것이 그 증거다.
    hp = steer_hardpoints(side, x_axle, track_mm, axle_z)
    r_t = STEER_GEOM["rod_r"]
    I_t = math.pi * r_t ** 4 / 4.0
    Pcr = math.pi ** 2 * PLA_E * I_t / hp["tie_len"] ** 2
    # 좌굴은 응력이 아니라 하중 비교다 -> 수요/허용 칸에 '하중[N]'을 넣고 라벨에 명시.
    rows.append(("타이로드 Ø%.0f 좌굴[N]" % (2 * r_t),
                 "축력 %.0fN L%.0fmm I=%.0fmm4" % (F_tie, hp["tie_len"], I_t),
                 "Pcr=pi^2 E I/L^2, SF=Pcr/F", F_tie, Pcr))
    rows.append(("타이로드 축응력", "%.0fN" % F_tie, "sig=F/(pi r^2)",
                 F_tie / (math.pi * r_t ** 2), "bend"))
    Z_arm = STEER_GEOM["arm_t"] * STEER_GEOM["arm_h"] ** 2 / 6.0
    rows.append(("조향암 %.0fx%.0f" % (STEER_GEOM["arm_h"], STEER_GEOM["arm_t"]),
                 "%.0fN x 팔 %.0fmm" % (F_tie, STEER_GEOM["arm_len"]),
                 "sig=M/(t h^2/6)", F_tie * STEER_GEOM["arm_len"] / Z_arm, "bend"))
    rows.append(("조향 볼조인트 R%.0f" % STEER_GEOM["ball_r"], "%.0fN" % F_tie,
                 "p=F/(pi r^2)", F_tie / (math.pi * STEER_GEOM["ball_r"] ** 2), "bear"))
    return rows


def _sf(demand, allow):
    return allow / demand if demand > 1e-12 else float("inf")


def corner_sizing(side=1, x_axle=X_AXLE_REF, track_mm=TRACK_REF, axle_z=AXLE_Z_REF):
    """코너 부재별 PLA 이원 사이징. 각 행은 dict:
       name / case_tr / case_sus / formula / sig_tr / allow_tr / sig_sus / allow_sus
       + 파생 sf_tr / sf_sus / gov / sf.
    같은 _corner_rows() 를 두 하중집합으로 통과시키므로 공식이 두 벌 존재하지 않는다."""
    L_tr, L_su = load_set(False), load_set(True)
    a = _corner_rows(L_tr, side, x_axle, track_mm, axle_z)
    b = _corner_rows(L_su, side, x_axle, track_mm, axle_z)
    rows = []
    for (nm, c1, fm, d1, k1), (_n2, c2, _f2, d2, k2) in zip(a, b):
        al1 = ALLOW[k1][0] if isinstance(k1, str) else k1
        al2 = ALLOW[k2][1] if isinstance(k2, str) else k2
        sf1, sf2 = _sf(d1, al1), _sf(d2, al2)
        rows.append(dict(name=nm, case_tr=c1, case_sus=c2, formula=fm,
                         sig_tr=d1, allow_tr=al1, sig_sus=d2, allow_sus=al2,
                         sf_tr=sf1, sf_sus=sf2, sf=min(sf1, sf2),
                         gov=("과도" if sf1 <= sf2 else "지속")))
    return rows, dict(F_w=L_tr["F_w"], F_y=L_tr["F_y"], F_x=L_tr["F_x"],
                      F_res=L_tr["F_res"], F_tie=L_tr["F_tie"],
                      F_w_sus=L_su["F_w"], F_res_sus=L_su["F_res"])


def label_audit(side=1):
    """이 모듈이 만드는 라벨에 STEEL_/METAL_ 이 남아있는지 수치로 감시(결정 1 게이트)."""
    labs = sorted({lbl for lbl, _ in _leaves(front_corner(side))})
    bad = [l for l in labs if l.upper().startswith(("STEEL_", "METAL_"))]
    mats = {}
    for l in labs:
        m = "TPU" if l.startswith("TPU_") else ("PLA" if l.startswith("PLA_") else "기타")
        mats.setdefault(m, []).append(l)
    return labs, bad, mats


def corner_mass(side=1):
    """코너 1개 실물질량(부피 x 밀도 x 형상계수). vehicle.py 의 단일 진실원천을 쓴다."""
    from ev.vehicle import DENSITY, form_factor, _classify_material
    agg, tot = {}, 0.0
    for lbl, sol in _leaves(front_corner(side)):
        m = _classify_material(lbl)
        f = form_factor("front_axle", lbl)
        kg = sol.volume * DENSITY[m] * f / 1000.0
        agg[m] = agg.get(m, 0.0) + kg
        tot += kg
    return tot, agg


# ============ 간섭 수정 (a)(b) 의 수치 게이트 - 솔리드 실측, 사진 금지 ============
def lca_cross_clearance_report(axle_z=AXLE_Z_REF, x_axle=X_AXLE_REF,
                               track_mm=TRACK_REF):
    """(a) 하암(LCA) 인보드 부싱/판재 vs 전축 크로스멤버(AL4080) 실측.

    종전: 부싱 상단 z = axle_z + (-52) + 18 = 191 > 크로스 하면 185 -> 6,419mm3 관통.
    수정: 피벗 Z 를 LCA_PIVOT_DZ 로 내려 (부싱 상단, 판재 상단) 이 크로스 하면에서
    LCA_CROSS_CLEAR 이상 아래에 있게 했다. 여기서는 공식값과 솔리드 실측을 같이 찍는다."""
    from ev.frame3d import build_frame
    z_bot = axle_z + CROSS_TOP_DZ - CROSS_SEC[1]          # 크로스 하면 (185)
    z_piv = axle_z + LCA_PIVOT_DZ
    z_bush, z_plate = z_piv + LCA_BUSH_R, z_piv + LCA_T / 2.0
    gap = z_bot - max(z_bush, z_plate)
    print("[간섭(a) 하암 인보드 피벗 vs 전축 크로스멤버] 공식")
    print("  피벗 Z = axle_z%+.0f = %.1f (종전 %+.0f -> %.0fmm 하강). 부싱 상단 %.1f / "
          "판재 상단(t%.0f/2) %.1f" % (LCA_PIVOT_DZ, z_piv, LCA_PIVOT_DZ0,
                                     LCA_PIVOT_DZ0 - LCA_PIVOT_DZ, z_bush,
                                     LCA_T, z_plate))
    print("  크로스 하면 z=%.1f -> 여유 %.2f mm (요구 %.1f) %s"
          % (z_bot, gap, LCA_CROSS_CLEAR, "OK" if gap >= LCA_CROSS_CLEAR - 1e-6
             else "[!] 부족"))
    arms = [s for l, s in _leaves(front_corner(+1, x_axle=x_axle, track_mm=track_mm,
                                               axle_z=axle_z, tower=False))
            if l.startswith("PLA_LCA")]
    frame = bd.Pos(0, 0, axle_z) * build_frame()
    al = [s for l, s in _leaves(frame) if "AL4080" in l]
    vol = sum(max(_ivol(a, b), 0.0) for a in arms for b in al if _bbox_hit(a, b, 0.5))
    dist = min(_dist(a, b) for a in arms for b in al)
    print("  솔리드 실측: PLA_LCA(%d리프) x AL4080(%d리프) 간섭 %.1f mm3 / 최소거리 "
          "%.2f mm" % (len(arms), len(al), vol, dist))
    # 파급효과: 모션비는 Y좌표만 쓰므로 불변이어야 한다(수치로 확인).
    MR, lever, cosang = motion_ratio(track_mm=track_mm, axle_z=axle_z)
    g = lca_geom(track_mm)
    print("  파급 확인: 모션비 MR %.4f (레버 %.4f x cos %.4f) - Y 좌표만 쓰므로 피벗 Z "
          "하강과 무관. base %.0f / height %.0f (lca_geom 단일 선언)"
          % (MR, lever, cosang, g["base"], g["height"]))
    # 스트럿 하단 아이가 여전히 하암 판재를 물고 있는지(하중경로 폐합) 실측
    eyes = [s for l, s in _leaves(front_corner(+1, x_axle=x_axle, track_mm=track_mm,
                                               axle_z=axle_z, tower=False))
            if l == "PLA_strut_eye"]
    ov = sum(max(_ivol(e, a), 0.0) for e in eyes for a in arms)
    p_low, _p_up = strut_axis(1, x_axle, track_mm, axle_z)
    print("  스트럿 하단 아이 z=%.1f vs 하암 중립면 z=%.1f (편차 %.1fmm) - 결합부피 "
          "%.0f mm3 %s" % (p_low[2], z_piv, p_low[2] - z_piv, ov,
                           "OK(폐합)" if ov > 1.0 else "[!] 떨어짐"))
    return dict(gap=gap, interf=vol, dist=dist, MR=MR, eye_overlap=ov)


def brace_saddle_clearance_report(side=1, saddle_top_z=SADDLE_TOP_Z_REF, **kw):
    """(b) 쇼크타워 다리C 미터컷 끝단 vs 척추 새들 상판 실측.

    다리C 단면은 축에 수직(미터컷)이라 최저 코너가 시작점보다 dip 만큼 내려간다.
    종전엔 발판이 8mm 고정이라 코너가 새들 상판(z=saddle_top_z)을 987mm3 파고들었다.
    이제 BRACE_PAD["t"] 를 dip + BRACE_CLEAR 로 유도한다 - 값은 saddle_top_z 에만
    상대적이므로 frame3d 의 SADDLE 두께가 바뀌어도 그대로 성립한다."""
    from ev.frame3d import build_frame
    n = tower_nodes(side=side, saddle_top_z=saddle_top_z, **kw)
    fc, tc = n["feet"][2], n["tops"][2]
    dip = mitre_dip(TOWER_SEC[0], TOWER_SEC[1], fc, tc)
    z_low = float(fc[2]) - dip
    gap = z_low - saddle_top_z
    print("[간섭(b) 타워 다리C 미터컷 vs 척추 새들 상판] 공식")
    print("  발 z = saddle_top_z(%.1f) + 발판 t%.1f = %.1f. 단면 %0.fx%0.f 미터컷 딥 "
          "%.2fmm -> 최저코너 z=%.2f" % (saddle_top_z, BRACE_PAD["t"], fc[2],
                                      TOWER_SEC[0], TOWER_SEC[1], dip, z_low))
    print("  새들 상면 z=%.1f -> 여유 %.2f mm (요구 %.1f) %s   [발판 유도: dip %.2f + "
          "여유 %.1f -> t %.1f]" % (saddle_top_z, gap, BRACE_CLEAR,
                                  "OK" if gap >= BRACE_CLEAR - 1e-6 else "[!] 부족",
                                  BRACE_PAD["dip"], BRACE_CLEAR, BRACE_PAD["t"]))
    legC = _tube(fc, tc, TOWER_SEC, "C")
    # 새들 상판 점유역 프로브: 발판 발자국 아래 20mm (saddle_top_z 상대, 리터럴 없음)
    probe = bd.Pos(float(fc[0]), float(fc[1]), saddle_top_z - 10.0) * \
        bd.Box(BRACE_PAD["lx"], BRACE_PAD["ly"], 20.0)
    v_probe = max(_ivol(legC, probe), 0.0)
    frame = bd.Pos(0, 0, kw.get("axle_z", AXLE_Z_REF)) * build_frame()
    sad = [s for l, s in _leaves(frame) if "saddle" in l.lower()]
    v_sad = sum(max(_ivol(legC, s), 0.0) for s in sad if _bbox_hit(legC, s, 0.5))
    d_sad = min(_dist(legC, s) for s in sad) if sad else float("nan")
    print("  솔리드 실측: 다리C x '상면아래 프로브' 간섭 %.1f mm3 / 다리C x 새들리프"
          "(%d) 간섭 %.1f mm3 최소거리 %.2f mm" % (v_probe, len(sad), v_sad, d_sad))
    # 좌우 발판이 중심선에서 서로 겹치지 않는지(발 Y = frame3d.SADDLE["foot_y"] 추종)
    y_in = abs(float(fc[1])) - BRACE_PAD["ly"] / 2.0
    y_out = abs(float(fc[1])) + BRACE_PAD["ly"] / 2.0
    print("  발판 Y 범위 |y| %.1f..%.1f (발 y=%.1f = frame3d.SADDLE['foot_y'], Y폭 "
          "%.1f) -> 좌우 발판 중심선 간극 %.1f mm %s"
          % (y_in, y_out, abs(float(fc[1])), BRACE_PAD["ly"], 2 * y_in,
             "OK" if y_in > 0 else "[!] 좌우 겹침"))
    print("     발판 X 범위 %.1f..%.1f (발 x=%.1f = SADDLE['x'])"
          % (fc[0] - BRACE_PAD["lx"] / 2, fc[0] + BRACE_PAD["lx"] / 2, fc[0]))
    cover = BRACE_PAD["ly"] - TOWER_SEC[1]
    if cover < BRACE_PAD_COVER - 1e-6 or y_in <= 0:
        print("     [!] 발판이 다리 발자국(%.0f)을 %.1fmm 밖에 못 덮는다 / 겹침여부 %s"
              % (TOWER_SEC[1], cover, y_in <= 0))
    # 발판 두께의 강도 정당화(지속 허용치): 다리C 축력이 발자국 밖으로 내미는 캔틸레버
    N, _n, _L = leg_forces(side=side, saddle_top_z=saddle_top_z, **kw)
    P = abs(float(N[2]))
    ovh = max((BRACE_PAD["ly"] - TOWER_SEC[1]) / 2.0, 0.0)
    M = (P / BRACE_PAD["ly"]) * ovh ** 2 / 2.0
    Zp = BRACE_PAD["ly"] * BRACE_PAD["t"] ** 2 / 6.0
    sig = M / Zp if Zp > 0 else 0.0
    sf_t = PLA_BEND / sig if sig > 0 else float("inf")
    sf_s = PLA_SUS_BEND / (sig * SUS_LOAD) if sig > 0 else float("inf")
    print("  발판 굽힘 정당화: 다리C 축력 %.0fN(과도) 발자국 %.0f -> 발판 %.0f 돌출 "
          "%.0fmm 등분포" % (P, TOWER_SEC[1], BRACE_PAD["ly"], ovh))
    print("    M=%.0fN.mm Z=%.0fmm3 -> %.3fMPa | 과도 SF %.1f / 지속 SF %.1f -> 지배 "
          "%s SF %.1f %s" % (M, Zp, sig, sf_t, sf_s, "과도" if sf_t <= sf_s else "지속",
                             min(sf_t, sf_s),
                             "" if min(sf_t, sf_s) >= SF_MIN else "[!] SF<2"))
    print("    => 두께를 정한 것은 강도가 아니라 미터컷 기하다(강도는 %.0f배 여유)."
          % min(sf_t, sf_s))
    return dict(dip=dip, gap=gap, interf_probe=v_probe, interf_saddle=v_sad,
                SF=min(sf_t, sf_s))


def _sfs(x):
    """SF 를 표에 넣을 문자열로(무한대 = 그 케이스에 하중이 없다)."""
    return "  -   " if x == float("inf") else "%6.2f" % x


# ================= [W2D] 분할설계 게이트 (공식 -> 수치 -> SF -> 베드핏) =============
def splice_report(side=1, x_axle=X_AXLE_REF, track_mm=TRACK_REF, axle_z=AXLE_Z_REF):
    """베드 초과 부재 분할의 공식/치수/SF 와 **조각별 베드핏 실측**. 반환: 실패목록."""
    from ev.gearbox_spur3d import bed_fit
    fails = []
    sp = splice_plan(side, x_axle, track_mm, axle_z)
    line = "=" * 78
    print(line)
    print("  [W2D] 베드 초과 부재 분할설계 - 공식 / 수치 / SF (요구 SF >= %.1f)" % SF_MIN)
    print(line)
    print("  베드 %.0fx%.0fx%.0f, 여유 %.0f -> 평면조각 한계 %.0f mm. 요구 랩 %.0f mm."
          % (PRINT_BED[0], PRINT_BED[1], PRINT_BED[2], BED_MARGIN, BED_LIM,
             SPLICE_LAP_REQ))
    print("  랩 텅 두께비 f = t_tongue/t 는 강도식으로 푼다(반두께 랩이면 sigma 가 4배")
    print("  -> 등강도 삼각판은 즉시 SF 0.5). f=1.00 이면 랩 대역 총두께 2t 인 보스다.")
    for key, ttl in (("LCA", "하암 LCA 판 t%.0f" % LCA_T),
                     ("UCA", "상암 UCA 판 t%.0f" % UCA_T),
                     ("YTIE", "Y타이 바 %.0fx%.0f" % (YTIE["w"], YTIE["t"]))):
        pl = sp[key]
        print("-" * 78)
        n_piece = len(pl["names"])
        print("  %s -> %d 조각 (절단 %d, 랩 %.0f mm)"
              % (ttl, n_piece, len(pl["cuts"]), pl["lap"]))
        if key == "UCA":
            print("    절단금지 구간(스트럿 관통구 Ø%.0f 실측): Y %.1f ~ %.1f -> 이 구간을"
                  % (2 * pl["r_hole"], pl["hole_y"][0], pl["hole_y"][1]))
            print("    피하려면 2조각(랩 %.0f 이하)으로는 볼트 연단거리를 못 만든다 -> 3조각."
                  % 23)
        if key == "YTIE":
            print("    축부재(굽힘 0, 축력 %.0fN) - 랩 %.0f 는 베드가 정한 상한이고"
                  % (pl["N"], pl["lap"]))
            print("    연단거리는 lap/2 로 클램프해 인발 전단을 정직하게 평가했다.")
        for c in pl["checks"]:
            print("    %s: f=%.2f, 랩 %.0f, 볼트 %dx%d M%d (열간 %.0fmm), 볼트하중 %.0fN"
                  % (c["name"], c["f"], c["lap"], c["n_row"], c["n_per_row"],
                     c["d_bolt"], c["d_row"], c["F_bolt"]))
            for r in c["rows"]:
                flag = "" if r["sf"] >= SF_MIN else "  [!]"
                print("      %-38s 과도 %7.3f/%5.2f SF%6.2f | 지속 %7.3f/%5.2f SF%6.2f"
                      "  -> %s %s%s"
                      % (r["mode"], r["sig_tr"], r["allow_tr"], r["sf_tr"],
                         r["sig_sus"], r["allow_sus"], r["sf_sus"], r["gov"],
                         _sfs(r["sf"]).strip(), flag))
            if c["sf"] < SF_MIN:
                fails.append("%s SF %.2f" % (c["name"], c["sf"]))
    for nm, lp in sorted(sp["LEG"].items()):
        print("-" * 78)
        print("  쇼크타워 다리%s 각관 %.0fx%.0fx%.1f, 길이 %.1f > %.0f -> %d등분 "
              "(세그먼트 %.1f)" % (nm, lp["sec"][0], lp["sec"][1], lp["sec"][2],
                                lp["length"], BED_LIM, lp["n_seg"], lp["seg_len"]))
        print("    플러그(스피곳) %.1f각 x %.0fmm/측 + M%.0f x%d. 축력 %.0fN(과도)."
              % (lp["a_in"], lp["L_plug"], lp["d_bolt"], lp["n_bolt"], lp["N_tr"]))
        print("    압축은 어깨 면지압이 직접 전달한다(볼트는 인장·역전 대비).")
        for r in lp["rows"]:
            flag = "" if r["sf"] >= SF_MIN else "  [!]"
            print("      %-38s 과도 %7.3f/%5.2f SF%6.2f | 지속 %7.3f/%5.2f SF%6.2f"
                  "  -> %s%s" % (r["mode"], r["sig_tr"], r["allow_tr"], r["sf_tr"],
                                 r["sig_sus"], r["allow_sus"], r["sf_sus"],
                                 r["gov"], flag))
        if lp["sf"] < SF_MIN:
            fails.append("타워 다리%s 플러그 이음 SF %.2f" % (nm, lp["sf"]))

    # ---- 베드핏 실측: 분할 전/후 ----
    print("-" * 78)
    print("  베드핏 실측 (Z회전 탐색, gearbox_spur3d.bed_fit) - 분할 전 -> 분할 후")
    print("-" * 78)
    watch = ("PLA_LCA", "PLA_UCA", "PLA_tower_ytie", "PLA_tower_leg")
    vol, zlo, ov_strut = {}, {}, {}
    for tag, sw in (("분할 전", False), ("분할 후", True)):
        agg = {}
        for lbl, sol in _leaves(front_corner(side, x_axle, track_mm, axle_z,
                                             split=sw)):
            agg.setdefault(lbl, []).append(sol)
        vol[sw] = sum(float(s.volume) for l, ss in agg.items() for s in ss
                      if l.startswith(watch))
        # (1) 지상고: 하암 최저점이 분할로 내려가면 안 된다(랩 보스 방향의 근거)
        zlo[sw] = min(float(s.bounding_box().min.Z) for l, ss in agg.items()
                      for s in ss if l.startswith("PLA_LCA"))
        # (2) 랩 보스가 스트럿 외통/포스트를 먹지 않는가(아이는 결합 = 의도 접촉)
        lca = [s for l, ss in agg.items() if l.startswith("PLA_LCA") for s in ss]
        st = [s for l, ss in agg.items()
              if l in ("PLA_strut_tube", "PLA_strut_post") for s in ss]
        ov_strut[sw] = sum(max(_ivol(a, b), 0.0) for a in lca for b in st
                           if _bbox_hit(a, b, 0.2))
        for lbl in sorted(agg):
            if not lbl.startswith(watch):
                continue
            for v in sorted({round(float(s.volume), 1) for s in agg[lbl]}):
                s = next(x for x in agg[lbl] if abs(float(x.volume) - v) < 0.5)
                if v < 3e4:                     # 부싱/볼 등 소품은 생략
                    continue
                bf = bed_fit(s)
                ok = bool(bf["fits"])
                print("   %s %s %-22s %6.0f x %6.0f x %6.0f  %.0f cm3"
                      % (tag, "OK " if ok else "[!]", lbl, bf["dx"], bf["dy"],
                         bf["dz"], v / 1000.0))
                if sw and not ok:
                    fails.append("베드 초과 %s (%.0fx%.0f)" % (lbl, bf["dx"], bf["dy"]))
    from ev.frame3d import GROUND_CLEAR_MIN
    r = strut_lower_root(side, x_axle, track_mm, axle_z)
    print("-" * 78)
    print("  랩 보스 방향의 근거 (수치 게이트)")
    print("  (a) 하암 최저 z: 분할 전 %.1f -> 후 %.1f (요구 지상고 %.0f) %s"
          % (zlo[False], zlo[True], GROUND_CLEAR_MIN,
             "OK 불변" if zlo[True] >= zlo[False] - 1e-3 else "[!] 하강"))
    print("      랩 대역을 중립면 대칭으로 두면 ft - t/2 = %.1fmm 내려가 %.1f 가 된다"
          % (LCA_T / 2, zlo[False] - LCA_T / 2))
    print("      -> 요구 %.0f 미달(test_geom3d 실측 119.0). 그래서 보스를 '판재 하면에"
          % GROUND_CLEAR_MIN)
    print("      맞춰 위로만' 키운다.")
    print("  (b) 그 대가로 보스가 스트럿 하단을 덮는다 -> 외통/포스트 뿌리를 보스 상면")
    print("      교점 s=%.1f + k(%.2f) x r + %.0f 로 올린다(strut_lower_root)."
          % (r["s"], r["k"], r["clear"]))
    print("      하암 x (외통+포스트) 겹침: 분할 전 %.0f -> 후 %.0f mm3 %s"
          % (ov_strut[False], ov_strut[True],
             "OK" if ov_strut[True] <= max(ov_strut[False], 1.0) else "[!] 증가"))
    if zlo[True] < zlo[False] - 1e-3:
        fails.append("분할로 하암 최저 z %.1f -> %.1f 하강" % (zlo[False], zlo[True]))
    if ov_strut[True] > max(ov_strut[False], 1.0):
        fails.append("랩 보스 x 스트럿 겹침 %.0f mm3" % ov_strut[True])
    from ev.vehicle import DENSITY, form_factor
    dv = vol[True] - vol[False]
    dm = dv * DENSITY["pla"] * form_factor("front_axle", "PLA_LCA") / 1000.0
    print("  [질량 대가] 분할 대상 부재 부피 %.0f -> %.0f cm3 (%+.1f%%), 코너당 "
          "%+.3f kg / 전축 %+.3f kg"
          % (vol[False] / 1000, vol[True] / 1000, 100 * dv / vol[False], dm, 2 * dm))
    print("  대부분은 하암 랩 대역(f=1.00 -> 총두께 2t)이다. 상암은 f<1 + 볼트공으로")
    print("  오히려 감소했다. 이 증가는 '텅이 원단면과 같은 굽힘용량을 가져야 한다'는")
    print("  강도식의 직접 결과이고, 반두께 랩으로 줄이면 SF 가 1/4 로 떨어진다.")
    return fails


def mech3_report():
    """[MECH-3] 전륜 허브 러그 정합 + 주차 밴드 액추에이션 체인. 반환: 실패 목록."""
    fails = []
    H, M, G, C = hub_layout(), park_mech(), park_cam_geom(), PARK_CAM
    print("-" * 78)
    print("  [MECH-3] 전륜 허브 축방향 배치 (dz = 휠 평면 기준, 바깥 +)")
    print("-" * 78)
    print("  파일럿 Ø%.0f(powertrain3d 단일선언) vs 스핀들 Ø%.1f + 살 2x%.1f = %.1f "
          "-> %s" % (LUG["pilot_d"], 2 * SPINDLE_R, LUG_PILOT_WALL,
                     2 * SPINDLE_R + 2 * LUG_PILOT_WALL,
                     "OK" if LUG["pilot_d"] >= 2 * SPINDLE_R + 2 * LUG_PILOT_WALL
                     else "[!] 부족"))
    for k, nm in (("pilot", "파일럿 스피곳"), ("flange", "러그 플랜지 R%.0f" % LUG["r_flange"]),
                  ("barrel", "베어링 배럴 R%.0f (6008 x2 배면조합)" % HUB_R),
                  ("web", "드럼 웹"), ("shell", "드럼 셸 Ø%.0f" % PARK["drum_od"]),
                  ("band", "밴드 (폭 %.0f)" % H["band_w"])):
        print("    %-34s dz %7.1f .. %7.1f" % (nm, H[k][0], H[k][1]))
    for nm, v, lim in (("배럴 안쪽끝 vs 업라이트 보스면(-38)", H["clr_boss"], 0.5),
                       ("드럼 셸 안쪽끝 vs 업라이트 몸통면(-63)", H["clr_body"], 0.5),
                       ("드럼 웹 바깥면 vs 휠 스포크(+-%.0f)" % SPOKE_HALF_W,
                        H["clr_spoke"], 0.5)):
        ok = v >= lim
        print("    %-40s 여유 %6.1f mm %s" % (nm, v, "OK" if ok else "[!]"))
        if not ok:
            fails.append("허브 축방향 여유 %s = %.1f mm" % (nm, v))
    # ---- 반경 창: 기구는 '밴드 외경'과 '림 보어' 사이 환형에 산다 -----------------
    # [결함 청산 2026-08-07] 바깥벽을 단일 상수 157 로 보던 검사를 **실형상 기준**으로
    # 바꾼다. 림 보어는 배럴 살에 양단 보어 릴리프가 파인 **계단형**이고, 캠 레버는 그
    # 릴리프 창 안에서만 림 축방향 범위로 들어간다. 어느 반경이 적용되는지는
    # rim_bore_r(부품 dz 구간) 이 판정한다 - 여기서 다시 고르지 않는다(창을 벗어나면
    # 배럴 보어가 반환돼 아래 2mm 판정이 그대로 실패한다).
    r_mech_max = G["r_cab"] + M["w_lever"] / 2
    r_mech_min = G["r_piv"] - M["w_lever"] / 2
    r_lim, why = rim_bore_r(*H["cam"], H=H)
    print("    반경 창: 밴드 외경 %.1f  <  기구 %.1f~%.1f  <  림 보어 %.2f (배럴) / "
          "%.1f (릴리프)" % (H["r_band_out"], r_mech_min, r_mech_max,
                           H["r_rim_in"], H["r_rim_relief"]))
    print("      캠 레버 dz %.1f..%.1f · 림 dz %.1f..%.1f -> 적용 상한 R%.1f  (%s)"
          % (H["cam"][0], H["cam"][1], H["rim_dz"][0], H["rim_dz"][1], r_lim, why))
    for nm, v in (("기구 최소반경 - 밴드 외경", r_mech_min - H["r_band_out"]),
                  ("적용 림 보어 - 기구 최대반경", r_lim - r_mech_max)):
        ok = v >= 2.0
        print("      %-34s %6.1f mm %s" % (nm, v, "OK" if ok else "[!]"))
        if not ok:
            fails.append("주차기구 반경 여유 %s = %.1f mm" % (nm, v))
    # 릴리프가 없었다면 얼마나 파고들었는지 = 이 상수가 은폐하고 있던 양(정직 출력).
    print("      [정직] 릴리프가 없으면 배럴 보어 R%.2f 를 기구가 %.1fmm 파고든다 "
          "(구 상수 157 은 이것을 '여유 %.1fmm' 로 보고했다)"
          % (H["r_rim_in"], r_mech_max - H["r_rim_in"], 157.0 - r_mech_max))

    print("-" * 78)
    print("  [MECH-3] 주차 밴드 액추에이션 체인 (케이블 -> 캠 -> 밴드 -> 드럼 토크)")
    print("-" * 78)
    print("  (1) 유지요구  T_hold = m g sin(atan(%.2f)) r_wheel / %d = %.1f N.m/휠"
          % (PARK["grade"], 2, M["T_hold"]))
    print("  (2) 캡스턴    T1/T2 = e^(mu theta) = e^(%.2f x %.3f) = %.2f"
          % (TPU_MU_BAND, math.radians(PARK["wrap_deg"]), M["ratio_cap"]))
    print("                T_hold = T1 (1 - 1/ratio) r_drum -> T1 = %.0f N, T2 = %.0f N"
          % (M["T1"], M["T2"]))
    print("  (3) 캠 레버   밴드 끝(%.0fdeg) -> 접선 풀링크 %.0fmm -> 캠 핀"
          % (G["a_t_deg"], C["link_len"]))
    print("                a_band = %.0f / a_cable = %.1f -> 레버비 %.2f"
          % (M["a_band"], M["a_cable"], M["lever_ratio"]))
    print("                F_cable = T1 a_band / a_cable = %.0f N (코너당)"
          % M["F_cable"])
    print("  (4) 이퀄라이저 F_lever = %d x F_cable = %.0f N (콕핏 레버/페달 입력측)"
          % (M["n_corner"], M["F_lever"]))
    print("  (5) 스트로크  해제 반경간극 %.1fmm -> 밴드끝 이동 theta c = %.2fmm"
          % (C["stroke_clear"], M["d_end"]))
    print("                -> 캠 회전 %.2fdeg -> 케이블 행정 %.2f mm (코너당)"
          % (M["rot_deg"], M["s_cable"]))
    print("  [정직] 패키징(밴드 외경 %.1f <-> 림 보어 릴리프 %.0f)이 레버비를 %.2f 로 "
          "묶는다." % (H["r_band_out"], H["r_rim_relief"], M["lever_ratio"]))
    print("         부족한 배력은 콕핏 페달/레버비가 담당한다(cockpit3d 가 이 F_lever")
    print("         를 그대로 받아 페달비를 푼다 - 값을 다시 유도하지 않는다).")
    print("         캠 행정이 %.1fdeg 뿐이라 **유지 래칫을 코너에 둘 수 없다**"
          % M["rot_deg"])
    print("         (톱니 1개당 회전이 행정보다 크다). 코너 톱니 %d개는 케이블 초기"
          % C["n_tooth"])
    print("         물림을 잠그는 '조정 디텐트'이고, 유지 래칫은 콕핏 레버가 갖는다.")
    print("  부재 (주차 = 지속하중 -> 지속 허용치로만 판정)")
    print("    %-30s%10s%10s%8s" % ("항목", "수요MPa", "허용MPa", "지속SF"))
    rows = (("캠 레버 뿌리 굽힘 %.0fx%.0f" % (M["w_lever"], M["t_lever"]),
             M["sig_lever"], PLA_SUS_BEND, M["SF_lever"]),
            ("피벗 보어 지압(강부싱 Ø%.0f)" % M["d_bush_piv"], M["p_piv"],
             PLA_SUS_COMP, M["SF_piv"]),
            ("링크 핀 보어 지압(Ø%.0f)" % M["d_bush_pin"], M["p_pin"],
             PLA_SUS_COMP, M["SF_pin_bore"]),
            ("밴드 귀 뿌리 인장 %.0fx%.0f" % (M["band_w"], M["band_t"]),
             M["p_ear"], PLA_SUS_BEND, M["SF_ear"]),
            ("피벗 핀 전단 (강 8.8 M%.0f)" % C["pin_d"], M["tau_pin"],
             PIN_STEEL_TAU, M["SF_pin"]))
    for nm, dem, allw, sf in rows:
        print("    %-30s%10.2f%10.2f%8.2f%s"
              % (nm, dem, allw, sf, "" if sf >= SF_MIN else "  [!]"))
        if sf < SF_MIN:
            fails.append("주차기구 %s SF %.2f" % (nm, sf))
    print("    TPU 리턴 블록 Ø%.0f x %.0f : F_ret = %.0f N = 작용력의 %.0f%% "
          "(해제 복원 전용, 작용을 방해하지 않을 만큼만)"
          % (M["ret_od"], C["ret_h"], M["F_ret"], 100 * C["ret_frac"]))
    return fails


def sizing_report():
    """전 PLA/TPU 재사이징의 공식-수치-SF 를 한 번에 출력. 반환: 실패 목록."""
    fails = []
    line = "=" * 78
    print(line)
    print("  전륜 코너 전(全) PLA/TPU 이원(과도/지속) 재사이징 - 공식 / 수치 / SF")
    print(line)
    print("  설계질량 %.0fkg. 과도 %.1fg -> 코너하중 %.0f N / 지속 %.1fg -> %.0f N"
          % (DESIGN_MASS_KG, DYN, corner_load(dyn=DYN), DYN_SUS,
             corner_load(dyn=DYN_SUS)))
    print("  PLA 과도 허용: 굽힘 %.1f  전단 %.1f  면압 %.1f  미끄럼면압 %.1f MPa"
          % (PLA_BEND, PLA_SHEAR, PLA_COMP, PLA_BEAR_SLIDE))
    print("  PLA 지속 허용: 굽힘 %.1f  전단 %.2f  면압 %.2f  미끄럼면압 %.2f MPa "
          "(= 과도 x %.3f)" % (PLA_SUS_BEND, PLA_SUS_SHEAR, PLA_SUS_COMP,
                             PLA_SUS_BEAR_SLIDE, SUS_RATIO))
    print("  PLA E = %.0f MPa (좌굴 지배 부재의 근거) / TPU 95A sig %.1fMPa @ eps %.2f"
          % (PLA_E, TPU_SIG, TPU_EPS))
    print("  [R1] 지속하중 5.0MPa 는 '수 시간 이상 걸리는 하중'의 문헌 허용치(항복의")
    print("       ~1/4, 크리프 지배)다. 하중이 절반으로 주는 부재는 과도 SF 가 %.2f"
          % SF_TR_FOR_SUS)
    print("       미만이면 지속이 지배한다 -> derive_sections() 가 그 조건까지 풀어")
    print("       단면을 정했다(아래 '지배케이스' 칸이 어느 쪽이 정했는지 보여준다).")

    rows, L = corner_sizing()
    print("-" * 78)
    print("  %-22s%-22s%7s%7s%7s%7s"
          % ("부재", "공식", "과도SF", "지속SF", "지배", "최종SF"))
    print("  (수요/허용 단위: 라벨에 [N] 표시가 없으면 MPa. '-' = 그 케이스에 하중 없음)")
    print("-" * 78)
    for r in rows:
        flag = "" if r["sf"] >= SF_MIN else "  [!]"
        print("  %-22s%-22s%s%s%7s%s%s"
              % (r["name"][:21], r["formula"][:21], _sfs(r["sf_tr"]),
                 _sfs(r["sf_sus"]), r["gov"], _sfs(r["sf"]), flag))
        print("      과도 %s | 수요 %.2f/허용 %.2f -> 지속 수요 %.2f/허용 %.2f"
              % (r["case_tr"], r["sig_tr"], r["allow_tr"], r["sig_sus"],
                 r["allow_sus"]))
        if r["sf"] < SF_MIN:
            fails.append("%s 지배(%s) SF %.2f" % (r["name"], r["gov"], r["sf"]))
    print("  과도 하중: 수직 %.0fN / 횡 %.0fN(mu %.2f) / 전후 %.0fN(%.2fg) / 합력 %.0fN"
          % (L["F_w"], L["F_y"], MU_TIRE, L["F_x"], LONG_G, L["F_res"]))
    print("  지속 하중: 수직 %.0fN / 횡 0N / 전후 0N / 합력 %.0fN  "
          "(주차·착석·직진순항에 남는 것은 중량뿐)" % (L["F_w_sus"], L["F_res_sus"]))
    print("  타이로드 축력 %.0fN 은 subsystems3d.rack_mount_report() 단일 진실원천"
          % L["F_tie"])
    print("  (킹핀모멘트 66N.m 는 337kg 기준의 보수값 - 150kg 물리식 "
          "mu F^1.5/sqrt(pi p) 로는 6.4N.m 이므로 10배 보수적으로 사이징된 셈이다.)")

    # ---- TPU 스프링 ----
    sp = spring_sizing()
    s = STRUT
    print("-" * 78)
    print("  TPU 엘라스토머 블록 스프링 (코일 + 댐퍼 삭제)")
    print("-" * 78)
    print("  환형 %.0f/%.0f x %d단 x %.0fmm : A = pi/4(od^2-id^2) = %.0f mm2, H = %.0f mm"
          % (s["tpu_od"], s["tpu_id"], s["n_disc"], s["disc_h"], sp["A"], sp["H"]))
    print("  모션비 MR %.3f -> 스프링축 하중 F_s = F_w/MR = %.0f N (정적 %.0f N)"
          % (sp["MR"], sp["F_s"], sp["F_s_st"]))
    print("  2g 응력 %.2f MPa (허용 %.1f) SF %.2f%s   정적 응력 %.2f MPa"
          % (sp["sig_2g"], TPU_SIG, sp["SF_stress"],
             "" if sp["SF_stress"] >= 1.0 else "  [!]", sp["sig_st"]))
    # [R1] TPU 지속 검증 - PLA 의 5.0MPa 을 여기 쓰지 않는 이유를 수치와 함께 남긴다.
    ok_tpu = sp["sig_st"] <= TPU_SUS_SIG and sp["eps_st"] <= TPU_SUS_EPS
    print("  [지속] 정적 응력 %.2f <= TPU 지속허용 %.2f MPa (SF %.2f) / 정적 변형률 "
          "%.1f%% <= %.0f%%  -> %s"
          % (sp["sig_st"], TPU_SUS_SIG, TPU_SUS_SIG / sp["sig_st"],
             100 * sp["eps_st"], 100 * TPU_SUS_EPS, "OK" if ok_tpu else "[!] 초과"))
    print("       PLA 지속허용 5.0MPa 를 TPU 에 적용하지 않는다: TPU 95A 는 열가소성")
    print("       엘라스토머로 지속압축의 지배 모드가 크리프 파단이 아니라 압축 세트")
    print("       (영구변형)다. 문헌 관리기준은 지속 압축변형률 %.0f%% 이하 -> 같은"
          % (100 * TPU_SUS_EPS))
    print("       할선계수 E_sec %.1fMPa 로 응력 환산해 %.2fMPa 를 지속허용으로 쓴다."
          % (TPU_ESEC, TPU_SUS_SIG))
    if not ok_tpu:
        fails.append("TPU 지속응력/변형률 초과 (%.2fMPa / %.1f%%)"
                     % (sp["sig_st"], 100 * sp["eps_st"]))
    print("  k = E_sec A/H = %.1f x %.0f / %.0f = %.1f N/mm  ->  휠레이트 k MR^2 = %.2f N/mm"
          % (TPU_ESEC, sp["A"], sp["H"], sp["k"], sp["k_w"]))
    print("  정적 처짐 %.1fmm (eps %.1f%%) / 2g 처짐 %.1fmm (eps %.1f%%) "
          "-> 범프 휠트래블 %.0f mm"
          % (sp["d_st"], 100 * sp["eps_st"], sp["d_2g"], 100 * sp["eps_2g"],
             sp["travel_wheel"]))
    print("  승차 고유진동수 f_n = 1/2pi sqrt(k_w/m_s) = %.2f Hz (스프렁 %.1f kg)"
          % (sp["f_n"], sp["m_spr"]))
    print("  형상계수 S = A/(pi(od+id)h) = %.3f << 1 -> 자유벌지, 구속 강성증가 없음"
          % sp["S"])
    print("  가이드: PLA 포스트 Ø%.0f(내측 좌굴) + PLA 외통 ID %.0f(외측) - TPU 사방 "
          "간극 유지" % (s["post_d"], s["tube_id"]))
    print("  [정직] f_n %.1fHz 는 승용차(1.2~1.5Hz)보다 단단하다. 엘라스토머는 "
          "댐핑(히스테리시스 tan_delta ~0.1)이 내장이라" % sp["f_n"])
    print("        별도 댐퍼가 없다 - 저속 경량차 전제에서만 성립하는 선택이다.")
    if sp["SF_stress"] < 1.0:
        fails.append("TPU 사용응력 초과")

    # ---- 주차 브레이크 ----
    pb = park_sizing()
    P = PARK
    print("-" * 78)
    print("  주차 브레이크 (PLA 드럼 Ø%.0f + PLA 밴드 %.0fx%.0f, 랩 %.0fdeg)"
          % (P["drum_od"], P["band_t"], P["band_w"], P["wrap_deg"]))
    print("-" * 78)
    print("  요구: 구배 %.0f%%(%.1fdeg) 유지 -> 슬로프력 %.0fN -> 휠당 T_hold %.1f N.m"
          % (100 * P["grade"], pb["ang_deg"], pb["F_slope"], pb["T_hold"]))
    print("  캡스턴: T1/T2 = exp(mu.theta) = exp(%.2fx%.3f) = %.2f -> 인장단 T1 %.0f N"
          % (TPU_MU_BAND, math.radians(P["wrap_deg"]), pb["ratio"], pb["T1"]))
    print("  [R1] 경사면 유지는 수 시간 지속된다 -> 하중은 두 케이스가 같고 허용치만")
    print("       다르다. 따라서 지속 허용치가 **항상** 지배한다(2g 를 곱하지 않는다).")
    print("    %-14s%10s%10s%9s%9s%7s" % ("항목", "수요MPa", "과도허용", "과도SF",
                                          "지속허용", "지속SF"))
    for nm, sig, a_t, a_s, sf_t, sf_s in (
            ("밴드 인장", pb["sig_band"], PLA_BEND, PLA_SUS_BEND,
             pb["SF_band"], pb["SF_band_sus"]),
            ("드럼 원통 전단", pb["tau_drum"], PLA_SHEAR, PLA_SUS_SHEAR,
             pb["SF_drum"], pb["SF_drum_sus"]),
            ("드럼 웹 전단", pb["tau_web"], PLA_SHEAR, PLA_SUS_SHEAR,
             pb["SF_web"], pb["SF_web_sus"])):
        print("    %-14s%10.2f%10.2f%9.2f%9.2f%7.2f%s"
              % (nm, sig, a_t, sf_t, a_s, sf_s,
                 "" if sf_s >= SF_MIN else "  [!] 지배(지속) SF<2"))
        if sf_s < SF_MIN:
            fails.append("주차브레이크 %s 지속 SF %.2f" % (nm, sf_s))
    print("    라이닝 평균 면압 %.3f MPa (정지 유지 전용 -> 소산에너지 0, Tg 무관)"
          % pb["p_lining"])

    fails += mech3_report()

    # ---- 라벨 감사 + COTS 예외 ----
    labs, bad, mats = label_audit()
    print("-" * 78)
    print("  재료 라벨 감사 (결정 1: 알루미늄 프레임 외 금속 부품 제로)")
    print("-" * 78)
    for m in ("PLA", "TPU", "기타"):
        if mats.get(m):
            print("  %-4s %2d종: %s" % (m, len(mats[m]), ", ".join(sorted(mats[m]))))
    print("  STEEL_/METAL_ 라벨 %d개%s" % (len(bad), (": " + ", ".join(bad)) if bad else
                                        " -> 0 (통과)"))
    if bad:
        fails.append("금속 라벨 잔존 %d개" % len(bad))
    print("  COTS(구매 금속) 예외 - 프린트 구조부품이 아니어서 결정 1 대상 아님, 3D 미모델:")
    for nm, n, use in COTS_METAL:
        print("    - %-28s x%-3d %s" % (nm, n, use))
    return fails


if __name__ == "__main__":
    import os, sys
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from ev.render import render
    comp = bd.Compound(children=[front_corner(+1), front_corner(-1)])
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/front_suspension.step")

    fails = []
    fails += sizing_report()

    # --- B4 쇼크타워: 하드포인트 + 3다리 트러스 강도(공식, PLA) ---
    r = tower_report(side=+1)
    n = r["nodes"]
    fmt = lambda p: "(" + ", ".join(f"{float(v):.1f}" for v in p) + ")"
    print("-" * 78)
    print("  쇼크타워 (PLA 각관 트러스)")
    print("-" * 78)
    print(f"[스트럿 축] 하단 {fmt(n['p_low'])} -> 상단 {fmt(n['p_up'])} "
          f"길이 {n['L']:.1f}mm")
    print(f"  판재 하면 중심 p0 = {fmt(n['p0'])} (톱햇 상면 접촉)")
    for i, (f, t) in enumerate(zip(n["feet"], n["tops"])):
        print(f"  다리{'ABC'[i]}: 발 {fmt(f)} -> 판재절점 {fmt(t)}")
    print(f"[하중] 코너 동하중 {r['F_w']:.0f}N ({DESIGN_MASS_KG:.0f}kg x{DYN:.0f}g /4) . "
          f"모션비 MR={r['MR']:.3f} (레버 {r['lever']:.3f} x cos {r['cos']:.3f}) "
          f"-> 스프링축 {r['F_s']:.0f}N")
    print(f"[다리 단면] 과도 허용 {PLA_BEND:.1f} / 지속 허용 {PLA_SUS_BEND:.1f} MPa, "
          f"E {PLA_E:.0f}MPa. 스트럿은 정지시에도 중량을 떠받친다 -> 전 부재 지속하중.")
    for lg in r["legs"]:
        kind = "인장" if lg["N"] > 0 else "압축"
        sb = "-" if lg["SF_buckle"] == float("inf") else \
            f"{lg['SF_buckle']:.0f}/{lg['SF_buckle_sus']:.0f}"
        w, h, t = lg["sec"]
        print(f"  다리{lg['name']}: {w:.0f}x{h:.0f}x{t:.1f} A={lg['A']:.0f}mm2 "
              f"축력 {lg['N']:+7.0f}N({kind}) L {lg['L']:5.1f}mm "
              f"응력 {lg['sigma']:5.2f}MPa 과도SF {lg['SF_yield']:5.2f} "
              f"지속SF {lg['SF_sus']:5.2f} -> 지배 {lg['gov']} {lg['SF']:5.2f} "
              f"좌굴SF(과도/지속) {sb}")
        if lg["SF"] < SF_MIN:
            fails.append(f"타워 다리{lg['name']} 지배({lg['gov']}) SF {lg['SF']:.2f}")
    print(f"  상단판재 {n['plate_w']:.0f}x{n['plate_t']:.0f}t (관통구 Ø{PLATE_HOLE_D:.0f} "
          f"제외 순폭 {r['plate_w_net']:.0f}): 절점오프셋 A/B {n['node_off']:.0f} · "
          f"C {n['node_offs'][2]:.1f}(칼럼회랑 회피) -> 지배 {n['node_off_max']:.1f}mm "
          f"국부굽힘 {r['plate_sigma']:.2f}MPa 과도SF {r['plate_SF_tr']:.2f} "
          f"지속SF {r['plate_SF_sus']:.2f} -> 지배 {r['plate_gov']} {r['plate_SF']:.2f}")
    if r["plate_SF"] < SF_MIN:
        fails.append(f"타워 판재 지배({r['plate_gov']}) SF {r['plate_SF']:.2f}")
    yt = ytie_report(side=+1)
    yt_sf = min(yt["SF_tr"], yt["SF_sus"], yt["SF_buckle_tr"], yt["SF_buckle_sus"])
    print(f"  Y타이 바 {YTIE['w']:.0f}x{YTIE['t']:.0f} (스팬 {yt['span']:.0f}mm): "
          f"축력 {yt['F_span']:.0f}N(과도) 잔차 {yt['F_res']:.0f}N -> 응력 "
          f"{yt['sigma']:.2f}MPa 과도SF {yt['SF_tr']:.1f} 지속SF {yt['SF_sus']:.1f} / "
          f"좌굴 Pcr {yt['Pcr']:.0f}N SF {yt['SF_buckle_tr']:.1f}/"
          f"{yt['SF_buckle_sus']:.1f} -> 최저 {yt_sf:.1f} (단면 불변 근거)")
    if yt_sf < SF_MIN:
        fails.append(f"Y타이 SF {yt_sf:.2f}")
    sg = strap_geom()
    print(f"  조인트 수요(joints.py J1/J2가 상세): 다리B 인장 "
          f"{max(l['N'] for l in r['legs']):.0f}N -> U스트랩 하면 면베어링 "
          f"{sg['brg_w']:.0f}x{sg['strap_w']:.0f}mm2 + 하면슬롯 전단 키(X), "
          f"Y분력은 Y타이 -> 페데스탈 -> 척추 하면슬롯 전단 키")
    print(f"  [해소됨 2026-07-31] joints.py 가 J1~J6 전 조인트를 **이원 판정**으로 바꿨다"
          f" (지속 = 스프링 정적 프리로드 x{SUS_LOAD:.2f}, PLA 허용만 x{SUS_RATIO:.3f}).")
    print(f"  종전 경고(과도 SF < {SF_TR_FOR_SUS:.2f} 면 지속이 지배)는 그대로 성립하며,"
          f" 실제로 J1/J2 의 지배 케이스가 '지속'으로 뒤집혔다 - joints.py 요약표 참조.")

    # --- 조향 링크 폐합(이중모델링 제거 검증) ---
    from ev.subsystems3d import steering_rack, rack_layout
    h = steer_hardpoints(+1)
    print("-" * 78)
    print(f"[조향 하드포인트 단일화] 조향축@z{h['z_arm']:.0f} {fmt(h['kp'])} "
          f"-> 너클볼 {fmt(h['ball'])} -> 랙 로드엔드 {fmt(h['rod_end'])}")
    print(f"  조향암 {STEER_GEOM['arm_len']:.0f}mm, 인보드각 {h['arm_deg']:.2f}deg "
          f"(100%애커만 기하각 {h['ack_deg']:.2f} {STEER_GEOM['arm_detune_deg']:+.1f} 디튠), "
          f"타이로드 {h['tie_len']:.1f}mm")
    off = bd.Pos(X_AXLE_REF + STEER_GEOM["rack_dx"], 0,
                 AXLE_Z_REF + STEER_GEOM["rack_dz"])
    ctr = None
    for ch in steering_rack().children:            # Compound 자식은 로컬좌표 -> 직접 이동
        if ch.label == "METAL_rod_end_R":
            b = (off * ch).bounding_box().center()
            ctr = np.array([b.X, b.Y, b.Z])
    dcl = float(np.linalg.norm(ctr - h["rod_end"])) if ctr is not None else float("nan")
    RL = rack_layout()
    print(f"  랙 로드엔드 실측(솔리드 bbox중심) {fmt(ctr)} -> 폐합거리 {dcl:.3f} mm "
          f"({'OK <1mm' if dcl < 1.0 else '[!] 1mm 초과'})")
    if not (dcl < 1.0):
        fails.append("조향 폐합거리 %.3f" % dcl)
    print(f"  랙 하드웨어 유도: 바 {RL['bar_len']:.0f}mm / 하우징 {RL['housing_len']:.0f}mm "
          f"/ 이어 y±{RL['ear_y']:.0f} / 피니언 y{RL['pinion_y']:.0f}")
    sol = comp.solids()
    okv = all(s.volume > 0 for s in sol)
    print("solids:", len(sol), "vols>0:", okv)
    if not okv:
        fails.append("부피<=0 솔리드 존재")

    # --- 레그A 도글레그: 편심 결합응력 + 타이로드 스윕 클리어런스 (간섭수정 게이트) ---
    print("-" * 78)
    lg = lega_dogleg_report()
    if lg["SF"] < SF_MIN:
        fails.append("레그A 결합응력 SF %.2f" % lg["SF"])
    if lg["SF_pad"] < SF_MIN:
        fails.append("발판 캔틸레버 SF %.2f" % lg["SF_pad"])
    if lg["clearance"] < 5.0:
        fails.append("타이로드 클리어런스 %.1fmm" % lg["clearance"])

    # --- 타워 다리 vs 암 판재 (종전 사각지대) ---
    lac = leg_arm_clearance_report()
    if lac["interf"] > 1.0:
        fails.append("타워 다리 x 암 간섭 %.0f mm3" % lac["interf"])

    # --- J1/J2 조인트 폐합: 신설 U스트랩/Y타이 실측 검증 ---
    fails += strap_closure_report()

    # --- [R1] 간섭 수정 (a)(b) 수치 게이트 ---
    print("-" * 78)
    ca = lca_cross_clearance_report()
    if ca["gap"] < LCA_CROSS_CLEAR - 1e-6:
        fails.append("하암-크로스 여유 %.2fmm < %.1f" % (ca["gap"], LCA_CROSS_CLEAR))
    if ca["interf"] > 1.0:
        fails.append("하암 x 크로스멤버 간섭 %.0f mm3" % ca["interf"])
    if ca["eye_overlap"] <= 1.0:
        fails.append("스트럿 아이-하암 결합 소실")
    print("-" * 78)
    cb = brace_saddle_clearance_report()
    if cb["gap"] < BRACE_CLEAR - 1e-6:
        fails.append("다리C-새들 여유 %.2fmm < %.1f" % (cb["gap"], BRACE_CLEAR))
    if max(cb["interf_probe"], cb["interf_saddle"]) > 1.0:
        fails.append("다리C x 새들 간섭 %.0f mm3"
                     % max(cb["interf_probe"], cb["interf_saddle"]))
    if cb["SF"] < SF_MIN:
        fails.append("브레이스 발판 SF %.2f" % cb["SF"])

    # --- [W2D] 베드 초과 부재 분할설계 게이트 ---
    print("-" * 78)
    fails += splice_report()

    # --- [R1] 유도 단면 요약 (구단면 -> 신단면) ---
    print("-" * 78)
    print("  [R1] 이원 허용치 재사이징 - 유도된 단면 (고정점 %d회 수렴)" % _D["iters"])
    print("-" * 78)
    print("  %-22s%12s%12s%s" % ("부재", "구(17MPa)", "신(이원)", "  지배/근거"))
    for nm, old, new, why in (
            ("하암 LCA 판 t", "28", "%.0f" % LCA_T, "지속 굽힘"),
            ("하암 피벗 Z 오프셋", "-52", "%.0f" % LCA_PIVOT_DZ, "크로스 하면 간섭(a)"),
            ("상암 UCA 판 t", "26", "%.0f" % UCA_T, "지속 굽힘(관통구 순단면)"),
            ("스핀들 Ø", "42", "%.0f" % (2 * SPINDLE_R), "지속 굽힘"),
            ("업라이트 wxh", "64x58", "%.0fx%.0f" % UPRIGHT_SEC, "불변(지속 SF 여유)"),
            ("타워 다리A 중실", "26x26", "%.0fx%.0f" % (LEGA_SEC[0], LEGA_SEC[1]),
             "지속 편심결합응력"),
            ("타워 다리B/C 각관 t", "28x28x7", "%.0fx%.0fx%.1f" % tuple(TOWER_SEC),
             "지속 축응력(다리B)"),
            ("타워 상판 t", "24", "%.0f" % TOWER_PLATE[2], "지속 국부굽힘"),
            ("발판 pad_t", "10", "%.0f" % FOOT_STRAP["pad_t"], "지속 발판 캔틸레버"),
            ("브레이스 발판 t", "8", "%.0f" % BRACE_PAD["t"], "미터컷 딥 간섭(b)"),
            ("주차밴드 t x w", "4x20", "%.1fx%.0f" % (PARK["band_t"], PARK["band_w"]),
             "지속 인장(주차=지속하중)"),
            ("타이로드 Ø/조향암", "16 / 44x26", "16 / 44x26", "불변(조향=과도 전용)"),
            ("Y타이 t", "16", "%.0f" % YTIE["t"], "불변(수치 검증 위 참조)"),
            ("U스트랩 bot_t/fl_t", "20 / 6", "%.0f / %.0f" % (FOOT_STRAP["bot_t"],
                                                             FOOT_STRAP["fl_t"]),
             "불변(용량식은 joints.py 소유)")):
        print("  %-22s%12s%12s  %s" % (nm, old, new, why))
    print("  [읽는 법] '구' 열은 17MPa 단일허용 시절 값이다. 타워 다리 단면이 오히려")
    print("  작아진 것은 허용치가 느슨해져서가 아니라, 간섭(b) 수정으로 브레이스 발이")
    print("  올라가고(frame3d 의 새들 x/foot_y/t 변경까지 추종) 트러스 기하가 바뀌어")
    print("  다리 축력 자체가 줄었기 때문이다 - 위 '쇼크타워' 절의 축력이 근거다.")
    print("  모든 값은 매 실행 derive_sections() 가 다시 푼다(frame3d 가 새들을 또")
    print("  바꾸면 자동 추종).")

    # --- 질량 ---
    tot, agg = corner_mass(+1)
    print("-" * 78)
    print("  코너 1개 실물질량 %.2f kg (전축 2코너 %.2f kg)  ["
          % (tot, 2 * tot) + " ".join("%s %.2f" % (k, v) for k, v in sorted(agg.items()))
          + " ]")
    print("  이원 허용치 재사이징 전(17MPa 단일) 3.28 kg/코너 = 6.56 kg -> 델타 "
          "%+.2f kg (%+.0f%%)  <- 단면이 커진 만큼 정직하게 늘었다"
          % (2 * tot - 6.56, 100 * (2 * tot / 6.56 - 1)))
    print("  종전(강재 코너) 31.62 kg/코너 = 63.25 kg -> 델타 %+.2f kg (%.0f%% 감소)"
          % (2 * tot - 63.25, 100 * (1 - 2 * tot / 63.25)))
    render(front_corner(+1), "car/outputs/suspension_render.png", az=52, el=18,
           title="Front corner (all PLA/TPU) + shock tower")
    print("-> car/outputs/front_suspension.step, suspension_render.png")
    print("=" * 78)
    if fails:
        print("[!] 검증 실패 %d건:" % len(fails))
        for f in fails:
            print("  -", f)
    else:
        print("전 항목 통과 (SF >= %.1f, 폐합/간섭 OK, 금속 라벨 0)" % SF_MIN)
    sys.exit(1 if fails else 0)
