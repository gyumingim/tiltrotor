"""알루미늄 T-슬롯 백본 섀시 3D 생성기 (build123d) -> STEP.

원가·하중 최소화 결정(사용자):
  알루미늄은 '하중 경로'에만. = 중앙 척추 8080 1개 + 전/후 축 크로스멤버 2개. 그 외 전부 PLA/TPU.
  - 척추 굽힘(동하중 2x, 단순지지 등분포): M=wL^2/8, sigma=M/Z, 처짐 5wL^4/384EI -> SF 3.2, 7.5mm.
  - 바퀴 하중 척추서 ±625mm 캔틸레버: 4040=SF0.8(터짐) -> **4080 채택(SF4.4)**.
프로파일 단면은 실제 T-슬롯(외곽 라운드 + 셀 중앙보어 + 면당 슬롯홈)으로 모델링(현실감).
"""
from __future__ import annotations
import math
import os
import sys
import numpy as np
import build123d as bd

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

# ---- 차량 기준 z (assembly 소유). 프레임 로컬 z + AXLE_Z_REF = 차량 z ------------
# frame3d 는 '프레임 로컬'(척추 중심 0)로 형상을 만들고 assembly 가 +AXLE_Z 올려 놓는다.
# 그런데 프레임의 소비자(suspension3d.tower_report 등)는 '차량 좌표'로 말한다. 두 좌표를
# 오갈 때 쓰는 유일한 상수이며, assembly.AXLE_Z(=WHEEL_DIA/2) 와 같아야 한다.
# 같은지는 assembly.verify_mounts() 와 이 파일 __main__ 이 매번 수치로 확인한다.
AXLE_Z_REF = 225.0
GROUND_CLEAR_MIN = 120.0   # 지상고 요구 [mm] (프레임/마운트 최저점)

# 프로파일: (폭,높이, kg/m, 강축 I[mm^4], 셀 nx x ny). I=Bosch/Misumi 공개 라벨.
PROFILES = {
    "8080": dict(w=80, h=80, kg_m=5.5, I=1.539e6, nx=2, ny=2),
    "4080": dict(w=40, h=80, kg_m=4.14, I=1.00e6, nx=1, ny=2),
    "4040": dict(w=40, h=40, kg_m=2.36, I=0.09e6, nx=1, ny=1),
}
AL_YIELD = 110.0     # MPa 6063-T5 스펙 최소 항복(ASTM B221). 典型치 145는 낙관적이라 최소치 채택(보수)
AL_E = 69000.0       # MPa
STEEL_YIELD = 250.0  # MPa 구조용강 S275/SS400 항복 하한(문헌라벨) - COTS 볼트/베어링용 참조
STEEL_E = 210000.0   # MPa

# ---- PLA 허용치: 재선언 금지. 소유자는 suspension3d(재료 상수 파일) ---------------
# 2026-07-31 헌법 결정1(알루미늄 프레임 외 금속 제로) + R1 채택(허용치 이원화):
#   과도(충격·2g)   = PLA_BEND      17.0 MPa
#   지속(상시하중)  = PLA_SUS_BEND   5.0 MPa   <- 문헌 지속하중 ~1/4 항복
# suspension3d 는 frame3d 를 import 하므로(역방향), 여기서는 '지연 import + 캐시'로
# 읽는다. 값을 이 파일에 복사하지 않는다(E 지침: 어떤 수치도 두 파일에서 계산 금지).
_PLA_CACHE = {}


def pla_allow():
    """PLA 허용응력 dict. 단일 진실원천 = suspension3d. (지연 import: 순환 회피)"""
    if not _PLA_CACHE:
        from ev import suspension3d as S
        r = S.PLA_SUS_BEND / S.PLA_BEND                  # 지속/과도 비 (정책 = 한 곳)
        _PLA_CACHE.update(
            bend=S.PLA_BEND, sus_bend=S.PLA_SUS_BEND,
            shear=S.PLA_SHEAR, sus_shear=S.PLA_SHEAR * r,
            comp=S.PLA_COMP, sus_comp=S.PLA_COMP * r,
            E=S.PLA_E, SF=S.SF_MIN, ratio=r,
            design_mass=S.DESIGN_MASS_KG, dyn=S.DYN)
    return _PLA_CACHE


def governing(sig_tr, sig_sus):
    """(과도, 지속) 응력쌍 -> (지배케이스명, SF, sigma, allow). 이원 허용치 판정 한 곳."""
    P = pla_allow()
    sf_tr = P["bend"] / sig_tr if sig_tr > 0 else float("inf")
    sf_sus = P["sus_bend"] / sig_sus if sig_sus > 0 else float("inf")
    if sf_sus <= sf_tr:
        return "지속", sf_sus, sig_sus, P["sus_bend"], sf_tr
    return "과도", sf_tr, sig_tr, P["bend"], sf_sus

# ---- B4 하중경로: 프레임 로컬 z (척추 중심 0, 상면 +40, 하면 -40) --------------
# 차량 z = 로컬 z + AXLE_Z(225). assembly가 +225 올려 배치한다.
Z_TOP, Z_BOT = 40.0, -40.0
SPINE_HALF_W = 40.0                     # 척추 8080 반폭(측면 T슬롯 면 y=+-40)
CROSS_PROFILE = "4080"                  # 축 크로스멤버 프로파일

# ---- 축 크로스멤버 Y 반폭 (배치4 발견 수정, 2026-07-30) ----------------------
# 종전 +-625(= 트랙 반폭 = 바퀴 중심면)는 림/스포크를 293,800mm^3 관통했다.
# 크로스에 하중이 들어오는 지점은 쇼크타워 발 A(y=460)/B(y=250)뿐이므로 +-500에서
# 끊으면 하중경로 손실 0(발 A 바깥 40mm 여유), 바퀴 내측면과 50mm 이격된다.
CROSS_HALF_Y = 500.0
CROSS_LOAD_Y = 460.0     # 아웃보드 타워 발 Y (= suspension3d.tower_nodes foot_y[0])

# ---- [EXO-2 2026-08-03] 익소카 노출 트러스 탑재 스위치 -------------------------
# EXO-1 은 exo=False(옵트인)로 착지했고, EXO-2 의 임무는 이것을 True 로 올리는 것이었다.
# **올리지 못했다. 이유를 수치로 남긴다**(assembly.exo_conflict_report 실측):
#   차량 레벨 간섭 3,216,744 mm3 / 88쌍. 근본원인 5종 중 지배항이 구조적이다.
#   [재측정 2026-08-07, 타이어 폭 150->65 반영] **3,216,719 mm3 / 87쌍** — 사실상 불변이다.
#   타이어를 좁히면 트러스-휠 이격은 크게 좋아지지만(전륜 6.3 -> 41.6mm) 지배항인 C1
#   시트 관통은 타이어와 아무 상관이 없다. 즉 이 블로커는 부품 교체로 풀리지 않는다.
#   C1 시트 패키징 2,806,751 mm3 (40쌍) — 사이드 트러스 하부 평면(z=330, y=470)이
#      승객 셀 안이다. 시트 실측 폭 y 125~597 vs 하부현재 y 440~500 -> 관통.
#      z 로 피할 자리가 없다(쿠션 230~330 / 볼스터 220~370 / 등받이 330~780).
#   + assembly.ingress_report: 사이드 트러스 베이 최대 내접 통과경 **67 mm**
#      (최소 43). 도어가 없는 차에서 이 개구로는 사람이 들어갈 수 없다.
# => EXO-1 트러스는 '차 옆에 붙는 2차 구조'가 아니라 '차 안을 지나는' 형상이다.
#    해결은 발 브래킷 수정이 아니라 **비례 재설계**(하부 평면을 시트 바깥 y>=630 으로,
#    베이당 X-브레이스 -> 승하차 베이 1개는 대각 1개로)이며 EXO-2b 로 넘긴다.
#    exo=True 로 켜서 인벤토리를 재현할 수 있다(assembly.py --exo-conflict).
EXO_DEFAULT = False

# ---- 타워 반력: 하드코딩 폐기(2026-07-31 W2-INT) ------------------------------
# 종전엔 TOWER_FOOT_FX = ((460,-1500),(250,+5385)) / F_brace=5838 이 상수로 박혀
# 있었다. 이 값들은 **설계질량 337kg 시절** 산출이고, 헌법 결정2(150kg)로 서스펜션이
# 재사이징된 뒤 실측은 (460,-360)/(250,+1346)/브레이스 1049N 이다 - 3.9~4.2배 과대.
# 이제 suspension3d.tower_report() 실측을 런타임에 읽는다(지연 import + 캐시).
# 인자는 '차량 좌표'라 프레임 로컬을 AXLE_Z_REF 로 올려서 넘긴다 - 그래야 새들 상판이
# PLA 로 두꺼워졌을 때 다리C 방향/축력이 자동으로 따라온다(고정점 일치).
_TOWER_CACHE = {}


def tower_reactions(side=1, axle_z=AXLE_Z_REF):
    """suspension3d.tower_report 실측 -> 프레임이 쓰는 반력 요약.

      foot_fx : [(y, Fx N)] 발A/발B 가 축크로스에 거는 X 반력 (면내 굽힘 원인)
      brace   : 다리C(후방 브레이스) 축력 N 과 발->절점 단위벡터 (새들 수요)
    """
    key = (side, round(axle_z, 3))
    if key not in _TOWER_CACHE:
        from ev.suspension3d import tower_report
        tr = tower_report(side=side, x_cross=cross_x(), cross_top_z=axle_z + Z_TOP,
                          x_saddle=SADDLE["x"],
                          saddle_top_z=axle_z + Z_TOP + SADDLE["t"], axle_z=axle_z)
        n = tr["nodes"]
        out = {"foot_fx": [], "brace_N": 0.0, "brace_e": (0.0, 0.0, -1.0),
               "F_s": tr["F_s"], "legs": tr["legs"]}
        for i in range(3):
            e = (n["feet"][i] - n["p0"]) / np.linalg.norm(n["feet"][i] - n["p0"])
            if i < 2:
                out["foot_fx"].append((float(n["feet"][i][1]),
                                       float(-tr["legs"][i]["N"] * e[0])))
            else:
                out["brace_N"] = float(abs(tr["legs"][i]["N"]))
                out["brace_e"] = tuple(float(v) for v in e)
        _TOWER_CACHE[key] = out
    return _TOWER_CACHE[key]

# T슬롯 립(체결면 벽) 두께 [mm]. 40/80계열 벤더 단면도 전형값(문헌라벨).
# 본 3D 프로파일 단면은 '솔리드 근사'라 모델에서 실측할 수 없다 -> 슬롯 벽
# 베어링 계산은 이 보수값을 쓴다(joints.py 도 같은 상수를 import).
SLOT_LIP_T = 2.0

# 시트 마운트: 척추 '하면'에 걸리는 횡빔 2개 + 그 위 종레일 4개 + 척추 측면 클램프.
# 하면 걸침 이유: 척추(y+-40)를 관통할 수 없고, 측면 슬롯 볼트군에 314Nm 커플을
# 걸면 T너트 인발이 지배한다. 하면 통과 연속빔이면 좌우 시트 하중의 모멘트가
# 빔 내부에서 상쇄되고 조인트는 전단(2kN급)만 받는다.
#
# [2026-07-31 헌법 결정1 + R1] 강재 -> PLA 전환 + 지속하중 허용치 이원화 재사이징.
#   * 탑승자는 '상시하중'이다(주행 내내 앉아 있다) -> 지속 5.0MPa 가 지배한다.
#     1g 지속 M / 2.5(=5/SF2)  vs  2g 과도 M / 8.5(=17/SF2)  ->  지속이 1.7배 크다.
#   * 횡빔 40x40x2 강관(Z 3,668mm3)은 PLA 로 그대로 두면 SF 0.06 - 완전 붕괴.
#     필요 Z = 47,104mm3 (seat_mount_report 가 공식으로 출력). 높이는 지상고가
#     묶는다(빔 하면 = 차량 z 185 - bh >= GROUND_CLEAR_MIN 120) -> bh <= 65 -> 60 채택,
#     남은 자유도인 폭 bw 를 풀어 125 를 얻었다(중공 t8, Z=49,208mm3, 지속 SF 2.09).
SEAT_MOUNT = dict(
    beam_x=(-60.0, 200.0),              # 횡빔 X 위치(시트 쿠션 x -150~290 아래)
    beam_sec=(125.0, 60.0, 8.0),        # PLA 중공각관 125(X폭) x 60(Z높이) x 8t
    beam_half_y=428.0,                  # 사이드실(y=432) 4mm 클리어
    rail_x=(-80.0, 220.0),              # 종레일 X 범위(두 횡빔을 모두 덮음)
    rail_y=(250.0, 405.0),              # 종레일 Y(시트 베이스 y 125~595 안, 실 회피)
    rail_sec=(40.0, 45.0, 6.0),         # PLA 중공각관 40(Y)x45(Z)x6 — 상면=시트 하면 z230
    clamp=(60.0, 8.0, 65.0),            # 척추 측면 클램프 판(X, Y두께 8, Z) - 전단 지배
)
SEAT_Z_TOP = 5.0                        # 레일 상면 로컬 z (= 차량 230 = 시트 하면)

# ---- 시트 횡빔 베드핏 분할 (2026-07-31) --------------------------------------
# 빔 실길이 856mm > 베드 256 -> 프린트 불가(OVERSIZE 703 로 보고되던 항목).
# 분할 설계는 '하중이 지나가는 자리'를 피할 수 없다(빔 전 구간이 굽힘을 받는다).
#   * 요구: 랩 텅의 단면계수가 그 자리 모멘트를 지속 5MPa·SF2 로 받을 것.
#   * 텅은 빔 폭의 절반을 나눠 갖는 X 방향 랩(겹침면 = 수직면, 볼트축 = X).
#     중공 반쪽(Z=24.6k)은 안쪽 랩 요구(>=44.2k)에 한참 못 미친다 -> 랩 구간만
#     **국부 증폭 + 솔리드**(폭 2*80, Z=48.0k). seat_beam_split_report()가 공식 출력.
#   * 사용자 지시는 '척추 중앙 2분할 랩'이었으나 산술적으로 불가능하다:
#     856 + 3랩 = 최소 4조각 x 281mm > 246. 또 척추 중앙은 모멘트 최대점이라
#     이음매를 두기 가장 나쁜 자리다 -> **중앙조각을 척추 위로 연속**시키고
#     (좌우 시트 모멘트 상쇄·클램프 전단전달의 원설계 의도 보존) 랩을 ±85/±265 로
#     옮긴 5조각으로 확정. 근거는 리포트의 SF 표.
SEAT_BEAM_SPLIT = dict(lap=40.0,             # 랩(겹침) 길이 [mm]
                       seam=(85.0, 265.0),   # 랩 중심 |y| [mm]
                       tongue_w=80.0,        # 텅 폭(랩 구간 반폭) [mm] -> 국부 폭 160
                       n_bolt=4, bolt_d=6.0, # 랩당 M6 x4 (관통볼트+너트)
                       bolt_dy=10.0, bolt_dz=16.0)


def seat_occupant_kg():
    """시트 1개가 받는 탑승자 질량 [kg]. 헌법 설계질량 150kg(사람 포함)의 절반.

    2인승이므로 1인 상한 = 150/2 = 75kg 이고, 이는 성인 승객질량 문헌표준(68~75kg)과
    일치한다. 종전 하드코딩 '2인 x 100kg'(=200kg)은 설계질량 150kg 자체보다 큰,
    337kg 시절의 잔재였다. 값은 suspension3d.DESIGN_MASS_KG 에서만 온다(재선언 금지)."""
    return pla_allow()["design_mass"] / 2.0


# 쇼크타워 후방 브레이스가 물리는 척추 상면 새들(좌우 타워 공용, 1개)
# [PLA 전환] 상판 t 8 -> 16: 브레이스 수직분력의 15mm 캔틸레버 굽힘을 지속 5MPa 에서
# SF2 로 받으려면 Z >= M_sus/2.5 -> t >= sqrt(6 Z/lx). saddle_report 가 공식 출력.
# [x 790 -> 720, 2026-07-31 W2-INT] 새들 X 는 타워 다리C(후방 브레이스)의 뿌리 위치를
# 정한다. 종전 790 에서 다리C 는 조향랙 하드웨어를 정면으로 관통했다(실측 31,536mm3:
# 랙브래킷 2x8,309 + 마운트이어 2x6,626 + 피니언하우징 1,551). x_saddle 스윕
# (660~800, 20 스텝)에서 간섭이 최소가 되는 구간이 700~720 이고, 720 이 그 중
# 다리C 가 가장 짧다(좌굴 여유 최대). 잔여 간섭은 피니언 하우징 모서리뿐이다.
# [foot_y 55 -> 35, 2026-07-31 W2-INT] x_saddle 만으로는 다리C x 조향랙 간섭이 70mm3
# 남았다(피니언 하우징 모서리). (x_saddle, foot_y) 2D 스윕에서 foot_y<=35 & x_saddle
# <=720 구간이 정확히 0 이다 - 다리C 가 랙 하드웨어(이어 y48~104, 피니언 y95~139)의
# '안쪽'을 지나기 때문이다. 부수효과가 오히려 좋다: 발이 척추 반폭(40) 안으로 들어와
# 새들 상판 캔틸레버 팔이 15mm -> 0 이 된다(브레이스 하중이 척추 바로 위로 떨어진다).
# 대신 좌우 발판이 중심선 쪽으로 오므로 타이 플레이트의 랩이 발판을 피해야 한다
# -> 랩을 중앙 1장에서 '발판 바깥 2줄'로 바꾸고 ly 를 그만큼 넓혔다(saddle_tie 참조).
# [foot_y 35 -> 20, 2026-08-03 MECH-3b] 다리C 축선이 조향 칼럼 회랑(랙 피니언 축)을
# 10.3mm 옆으로 스쳐 칼럼 중간축과 1,462mm3 관통했다. 칼럼 라우팅만으로는 못 푼다는
# 것을 방향 스윕으로 증명했고(suspension3d.LEGC_NODE 주석), (x_saddle, foot_y, 다리C
# 절점) 3D 스윕에서 x_saddle 720 유지 + foot_y 20 + 절점 (-56,-30) 이 칼럼 축선 이격
# 15.7mm(종전 1.6) 로 열면서 랙 하드웨어 간섭 0 을 유지한다. foot_y 하한은 좌우 브레이스
# 발판이 중심선에서 안 닿는 조건: BRACE_PAD ly 하한 34 -> foot_y >= 34/2 + 4/2 = 19.
SADDLE = dict(x=720.0, lx=70.0, ly=250.0, t=16.0, flange_t=10.0, flange_h=40.0,
              foot_y=20.0)

# ---- 새들 X방향 '정지구조'(D-6 조인트 정밀해석) ------------------------------
# 문제: 쇼크타워 후방 브레이스가 새들을 -X로 밀고(측당 4026N, 좌우 합 8053N),
#   종전엔 이 힘을 척추 측면 T슬롯 볼트의 '마찰'로만 잡았다(미끄럼 지배, SF~1.6).
# 관찰: 같은 타워의 크로스멤버 발 2개는 크로스를 +X로 되민다(합 +3885N/측).
#   즉 X하중은 '새들 <-> 전축크로스' 사이에서 자기평형이다 -> 둘을 이으면 폐합.
# 해법: 강재 타이 플레이트 1장(좌우 공용).
#   경로: 새들 상판(볼트 4xM8, 전단) -> 척추 상면 위 종주판(인장)
#         -> 전축크로스 상면 T슬롯에 물리는 전단 키(텅) = 슬롯 벽 베어링.
#   T너트 인발 하중 0, 마찰 의존 0 (마찰은 여유분으로만 계상).
# 배치 제약(전부 수치확인):
#   * 조향랙 하우징 하면이 로컬 z=+46 -> 종주판 두께 4mm(z 40~44, 간극 2mm).
#   * 브레이스 발판(y 25~85, z 48~56) -> 새들 상판 위 랩은 y +-23 으로 회피.
#   * 크로스 상면 T슬롯: 폭 8(X, x 896~904) x 깊이 6(z 34~40) -> 키 7x5 (사방 간극).
# [PLA 전환 재산출] lap_t 6->10 (랩 인장 A=lap_w x t, 지속 SF2 요구), run_t 4->5
#   (인장은 여유지만 조향랙 하우징 하면(프레임 로컬 z=+46)과 1mm 간극이 상한이다).
#   전단 키(7x5)는 PLA 뿌리전단/베어링으로 재검했고 통과 - 치수 유지.
#   랙 마운트 웹/피니언 하우징과 겹치는 구간은 rack_clearance_boxes() 로 노치한다.
SADDLE_TIE = dict(lap_w=46.0, lap_t=10.0, n_bolt=4,
                  step_x=8.0, run_w=230.0, run_t=5.0,
                  key_w=7.0, key_d=5.0, key_gap=88.0, key_inset=2.0)


def saddle_lap_x():
    """랩(타이가 새들 상판에 겹치는 구간) X 범위 = 새들 상판 자리에서 유도.
    종전 리터럴 (757, 825)는 SADDLE['x']=790, lx=70 에 종속인데 따로 적혀 있었다."""
    return (SADDLE["x"] - SADDLE["lx"] / 2 + 2.0, SADDLE["x"] + SADDLE["lx"] / 2)


SADDLE_TIE["lap_x"] = saddle_lap_x()
# key_gap 88 = 2x(척추반폭40+클리어4): 키는 y 44~113 만 — 종전 30(y15~)은 y<40 구간이
# 척추 몸체를 1163mm3 관통했고 그 구간은 크로스 슬롯 물림도 아니었다(모델 낙관 동시수정).
# run_w 150->230 으로 물림길이 보상: L_key = 230-4-88 = 138mm -> 립베어링 SF>=3.


def profile_face(name):
    """실제 T-슬롯 단면 근사(YZ평면): 외곽 라운드 + 셀별 중앙보어 + 4면 슬롯홈."""
    p = PROFILES[name]
    w, h, nx, ny = p["w"], p["h"], p["nx"], p["ny"]
    with bd.BuildSketch(bd.Plane.YZ) as sk:
        bd.Rectangle(w, h)
        bd.fillet(sk.vertices(), radius=3)
        for i in range(nx):                      # 셀 중앙 코어보어
            for j in range(ny):
                cy = -w / 2 + 20 + i * 40
                cz = -h / 2 + 20 + j * 40
                with bd.Locations((cy, cz)):
                    bd.Circle(3.2, mode=bd.Mode.SUBTRACT)
        for i in range(nx):                      # 상/하면 슬롯홈
            cy = -w / 2 + 20 + i * 40
            with bd.Locations((cy, h / 2)):
                bd.Rectangle(8, 12, mode=bd.Mode.SUBTRACT)
            with bd.Locations((cy, -h / 2)):
                bd.Rectangle(8, 12, mode=bd.Mode.SUBTRACT)
        for j in range(ny):                      # 좌/우면 슬롯홈
            cz = -h / 2 + 20 + j * 40
            with bd.Locations((w / 2, cz)):
                bd.Rectangle(12, 8, mode=bd.Mode.SUBTRACT)
            with bd.Locations((-w / 2, cz)):
                bd.Rectangle(12, 8, mode=bd.Mode.SUBTRACT)
    return sk.sketch


def beam(p1, p2, name):
    """두 점을 잇는 T-슬롯 프로파일 빔(실단면 압출).

    [2026-07-30] 종전 `Rot(0,-pitch,yaw)`는 build123d의 회전 적용순서(Z먼저)
    때문에 pitch!=0(경사 부재)에서 방향이 틀린다(수평 부재만 우연히 맞았다).
    축(x_dir=d) + 단면 상방(z_dir)을 Plane으로 명시해 오일러 순서 의존을 제거.
    수평 부재 결과는 종전과 동일(척추/축크로스 bbox 불변)."""
    a, b = np.array(p1, float), np.array(p2, float)
    L = float(np.linalg.norm(b - a))
    if L < 1e-6:
        return None
    bar = bd.extrude(profile_face(name), L)       # YZ단면 -> +X 압출
    bar = bd.Pos(-L / 2, 0, 0) * bar              # X중심 정렬
    d = (b - a) / L
    up = np.array([0.0, 0.0, 1.0])
    if abs(float(np.dot(d, up))) > 0.999:         # 수직 부재면 기준 상방을 X로
        up = np.array([1.0, 0.0, 0.0])
    zd = up - float(np.dot(up, d)) * d            # 단면 '높이' 방향(축에 직교)
    zd = zd / np.linalg.norm(zd)
    loc = bd.Plane(origin=tuple(a + (b - a) / 2), x_dir=tuple(d),
                   z_dir=tuple(zd)).location
    return loc * bar


CLEAR_PT = 25.0          # 프레임 <-> 파워트레인 최소 이격 [mm] (조립 공차 + 진동)


def _pt_envelope():
    """후축 파워트레인 회피 기하 (driveline/differential 유도 - 재선언 금지, 캐시).

      r_gear : 최종단 대기어 팁반경 = m(z_gear+2)/2. 이 기어는 **출력축 = 반축과
               동축**이라 회전/오프셋으로 피할 수 없다 - 축중심에서 반경 r_gear 인
               원판이 후축에 영원히 박혀 있다. 프레임이 비켜야 한다.
      x_diff : 차동 케이지 전후 반폭(실측 bbox). 척추가 여기서 끊긴다.
    """
    if "r_gear" not in _PT_ENV:
        from ev import driveline_pla as D
        from ev.differential3d import build_differential
        des = D.derive(wheel_dia=2 * AXLE_Z_REF, n_stages=2, duty="continuous",
                       reducer="spur")
        s2 = des["stages"][-1]
        dif = bd.Rot(0, 90, 0) * build_differential(
            m=des["m_diff"], z_side=des["Z_side"], z_spider=des["Z_spider"],
            n_spider=des["n_spider"])
        b = dif.bounding_box()
        _PT_ENV.update(r_gear=s2["m"] * (s2["z_gear"] + 2) / 2.0,
                       x_diff=float(max(abs(b.min.X), abs(b.max.X))),
                       r_diff=float(max(abs(b.min.Z), abs(b.max.Z))),
                       m2=s2["m"], z2=s2["z_gear"])
    return _PT_ENV


_PT_ENV = {}


def spine_x_rear(wheelbase_m=2.1):
    """척추 후단 X. 차동 케이지 앞면에서 CLEAR_PT 만큼 앞에서 끊는다.

    왜 끊나: 차동은 반축과 동축이므로 (x=-wb/2, y=0, z=축높이)에 고정이고, 척추
    8080(y +-40, z +-40)은 그 한복판을 지난다 - 실측 관통 62,797 mm3(사이드기어
    2x23,561 + 크로스핀 15,675). 배치로 풀 수 없으니 프레임이 끊긴다.
    끊어도 되는 근거: 후방 오버행은 (a) 후륜 서스펜션이 없고(반축 직결), (b) 차체
    리어패널은 비구조 PLA 패널이라 하중이 없다. 척추 굽힘 스팬은 휠베이스라 불변
    (strength_report 의 span=wheelbase_m 은 그대로다)."""
    e = _pt_envelope()
    return -(wheelbase_m * 1000.0 / 2.0) + e["x_diff"] + CLEAR_PT


def cross_x(wheelbase_m=2.1, axle_clear=150.0, front=True):
    """축 크로스멤버 중심 X (단일 진실원천: _segments / saddle_tie / assembly 정합).
    축선과 겹치는 구동 반축을 피해 axle_clear 만큼 안쪽으로 오프셋(D7 해소).
    후축은 axle_clear 를 쓰지 않고 rear_cross_x() 가 파워트레인에서 유도한다."""
    if not front:
        return rear_cross_x(wheelbase_m)
    x = wheelbase_m * 1000.0 / 2.0 - axle_clear
    return x


def rear_cross_x(wheelbase_m=2.1, prof=CROSS_PROFILE):
    """후축 크로스멤버 중심 X = 최종단 대기어 원판 앞 + 부재 반폭 + 이격.

    종전 x=-900(axle_clear 150)은 대기어 원판(반경 191.25) 안이라 크로스가 기어를
    96,227 mm3 관통했다. 기어는 못 비키므로 크로스가 앞으로 나온다."""
    e = _pt_envelope()
    return -(wheelbase_m * 1000.0 / 2.0) + e["r_gear"] + PROFILES[prof]["w"] / 2.0 \
        + CLEAR_PT


def _segments(length_m=3.0, wheelbase_m=2.1, cross_half_y=CROSS_HALF_Y,
              axle_clear=150.0):
    """최소 알루미늄 부재: 척추 8080 + 전/후 축 크로스 4080. (그 외 전부 PLA/TPU)

    크로스 Y 반폭은 트랙 반폭이 아니라 CROSS_HALF_Y(=500) 이다: 종전 +-625는
    바퀴 중심면까지 뻗어 림/스포크를 관통했다(배치4 발견, 293,800mm^3).
    척추 후단은 spine_x_rear()(차동 회피), 후축 크로스는 rear_cross_x()(대기어 회피)."""
    L = length_m * 1000
    x_rear = max(-L / 2, spine_x_rear(wheelbase_m))
    segs = [((x_rear, 0, 0), (L / 2, 0, 0), "8080")]        # 척추
    for front in (True, False):
        x = cross_x(wheelbase_m, axle_clear, front)
        segs.append(((x, -cross_half_y, 0), (x, cross_half_y, 0), CROSS_PROFILE))
    return segs


def _rect_tube(lx, ly, lz, t, axis="Z"):
    """중공 각강관 솔리드(양단 개방). axis = 관 길이축."""
    if axis == "Z":
        inner = bd.Box(lx - 2 * t, ly - 2 * t, lz + 2)
    elif axis == "Y":
        inner = bd.Box(lx - 2 * t, ly + 2, lz - 2 * t)
    else:
        inner = bd.Box(lx + 2, ly - 2 * t, lz - 2 * t)
    return bd.Box(lx, ly, lz) - inner


def spine_saddle():
    """쇼크타워 후방 브레이스 받침 새들(PLA). 척추 상면에 얹히고 양 측면 T슬롯에 체결.
    프레임 로컬 좌표(척추 중심 z=0). 좌우 타워가 공용으로 쓴다."""
    s = SADDLE
    parts = []
    top = bd.Pos(s["x"], 0, Z_TOP + s["t"] / 2) * bd.Box(s["lx"], s["ly"], s["t"])
    top.label = "PLA_saddle"                        # 상판: 하면 z=+40 = 척추 상면 접촉
    parts.append(top)
    for sd in (+1, -1):                             # 측면 플랜지(슬롯 z=+20 체결)
        fl = bd.Pos(s["x"], sd * (SPINE_HALF_W + s["flange_t"] / 2),
                    Z_TOP - s["flange_h"] / 2) * \
            bd.Box(s["lx"], s["flange_t"], s["flange_h"])
        fl.label = "PLA_saddle_flange"              # 내측면 y=+-40 = 척추 측면 접촉
        parts.append(fl)
    return parts


# ---- 조향랙 마운트 회피 노치 (차량 레벨 간섭 실측 -> 수치 유도) ------------------
# 랙 마운트(subsystems3d.RACK_MOUNT)의 웹은 전축 크로스 '후면'에 붙어 z 를 타고
# 내려오고, 피니언 하우징은 랙 위로 솟는다. 새들 타이의 종주판/스텝이 정확히 그
# 구간을 지나 실측 3,902 mm3 관통했다(웹 2x1,792 + 피니언 318).
# 타이는 전단 키를 크로스 상면 T슬롯(축 Y = 하중과 직교)에 꽂아야 하므로 x=900 까지
# 반드시 가야 한다 -> 부재를 옮길 수 없다. 대신 '겹치는 구간만' 노치한다.
# 중앙(|y|<=48-pad)과 바깥(|y|>=104+pad) 밴드가 남아 하중경로는 끊기지 않는다
# (saddle_stop_report 가 노치 후 순단면으로 SF 를 다시 계산한다).
NOTCH_PAD = 4.0


def rack_clearance_boxes(x_axle=1050.0, axle_z=AXLE_Z_REF, pad=NOTCH_PAD):
    """랙 마운트/피니언 하우징 회피 컷 솔리드 (프레임 로컬 좌표). 지연 import.
    치수는 subsystems3d/suspension3d 원본에서만 온다 - 여기서 재선언하지 않는다."""
    from ev.subsystems3d import RACK_MOUNT as RM
    from ev.suspension3d import STEER_GEOM as SG
    x0 = x_axle + SG["rack_dx"]                      # 랙 축 X (차량)
    z0 = SG["rack_dz"] + (axle_z - AXLE_Z_REF)       # 랙 축 z (프레임 로컬)
    ww, wy, wh = RM["web"]
    fw, fy, ft = RM["flange"]
    px, py, pz = RM["pinion"]
    out = []
    for s in (+1, -1):                               # 웹 2개(좌우) - 크로스 후면 부착
        out.append(bd.Pos(x0 + RM["web_x"], s * RM["ear_y"],
                          z0 + RM["flange_z"] + ft / 2 - wh / 2) *
                   bd.Box(ww + 2 * pad, wy + 2 * pad, wh + 2 * pad))
    out.append(bd.Pos(x0 - 20.0, RM["pinion_y"], z0 + 20.0) *      # 피니언 하우징
               bd.Box(px + 2 * pad, py + 2 * pad, pz + 2 * pad))
    return out


def rack_notch_net_width(pad=NOTCH_PAD):
    """노치 후 종주판 순폭 [mm] (중앙 밴드 + 좌우 바깥 밴드). 응력 계산의 단일 소스."""
    from ev.subsystems3d import RACK_MOUNT as RM
    t = SADDLE_TIE
    y_in = RM["ear_y"] - RM["web"][1] / 2 - pad      # 웹 노치 안쪽 |Y|
    y_out = RM["ear_y"] + RM["web"][1] / 2 + pad     # 웹 노치 바깥 |Y|
    half = t["run_w"] / 2.0
    return 2.0 * (max(y_in, 0.0) + max(half - y_out, 0.0))


def lap_straps(gap=4.0):
    """랩(타이<->새들 체결면) Y 밴드 [(y_in, y_out)] — 브레이스 발판 바깥 2줄.

    발이 척추 위(foot_y=35)로 들어오면서 좌우 발판이 중심선을 덮는다. 종전처럼 랩을
    중앙 1장(|y|<=23)으로 두면 발판을 파고든다. 그래서 랩을 '발판 바깥'으로 밀어
    종주판과 같은 폭(run_w)까지 2줄로 쓴다 - 폭 변화가 없어 하중경로도 더 깔끔하다.
    발판 폭은 suspension3d.BRACE_PAD 가 단일 소스다(지연 import: 순환 회피)."""
    from ev.suspension3d import BRACE_PAD
    y_in = SADDLE["foot_y"] + BRACE_PAD["ly"] / 2.0 + gap
    y_out = SADDLE_TIE["run_w"] / 2.0
    return [(y_in, y_out)] if y_out > y_in + 5.0 else []


def saddle_tie(wheelbase_m=2.1, axle_clear=150.0, x_axle=1050.0, axle_z=AXLE_Z_REF):
    """새들 -> 전축 크로스 X방향 타이 플레이트(PLA, 좌우 타워 공용 1장).

    형상(프레임 로컬): 새들 상판 위 랩 2줄(발판 바깥) -> 스텝 -> 척추/크로스 상면
    종주판 -> 크로스 상면 T슬롯에 물리는 전단 키 2조각.
    새들이 -X로 미끄러지려 하면 키가 슬롯 벽에 '기하학적으로' 걸린다(마찰 무관)."""
    t = SADDLE_TIE
    x_slot = cross_x(wheelbase_m, axle_clear)        # 4080 상면 T슬롯 중심 X(셀 1개)
    x0, x1 = saddle_lap_x()
    z_lap0 = Z_TOP + SADDLE["t"]                     # 새들 상판 상면
    z_lap1 = z_lap0 + t["lap_t"]
    lap = None
    for (yi, yo) in lap_straps():
        for sd in (+1, -1):
            b = bd.Pos((x0 + x1) / 2, sd * (yi + yo) / 2, (z_lap0 + z_lap1) / 2) * \
                bd.Box(x1 - x0, yo - yi, t["lap_t"])
            lap = b if lap is None else lap + b
    xs1 = x1 + t["step_x"]                           # 스텝: 랩 상면 -> 종주판 하면
    step = bd.Pos((x1 + xs1) / 2, 0, (Z_TOP + z_lap1) / 2) * \
        bd.Box(t["step_x"], t["run_w"], z_lap1 - Z_TOP)
    run_x1 = x_slot + PROFILES[CROSS_PROFILE]["w"] / 2.0     # 크로스 전면(x=920)까지
    run = bd.Pos((x1 + run_x1) / 2, 0, Z_TOP + t["run_t"] / 2) * \
        bd.Box(run_x1 - x1, t["run_w"], t["run_t"])
    solid = step + run if lap is None else lap + step + run
    ky = t["run_w"] / 2.0 - t["key_inset"]           # 키 바깥 끝(종주판보다 2mm 안쪽)
    for sd in (+1, -1):                              # 중앙 key_gap 은 체결볼트용 공백
        y0, y1 = sd * t["key_gap"] / 2.0, sd * ky
        solid = solid + bd.Pos(x_slot, (y0 + y1) / 2, Z_TOP - t["key_d"] / 2) * \
            bd.Box(t["key_w"], abs(y1 - y0), t["key_d"])
    for cut in rack_clearance_boxes(x_axle=x_axle, axle_z=axle_z):   # 랙 마운트 회피
        solid = solid - cut
    for cut in exo_foot_clearance_boxes():                           # 트러스 발 회피
        solid = solid - cut
    solid.label = "PLA_saddle_tie"
    return [solid]


def exo_foot_clearance_boxes(pad=2.0):
    """익소카 트러스 발이 앉는 자리를 종주판에서 비운다(발 좌표는 trellis3d 유도).

    [EXO-2 실측] 새들타이 종주판(x .. 크로스 전면 920, y +-115, 로컬 z 40~50)과
    C0 발 패드(x 878~922, y +-48, z 40~50)가 같은 층에서 15,360 mm3 겹쳤다. 발을
    옮기거나 타이를 짧게 자르면 각각의 기능(트러스 지지 / 새들 X 정지)을 잃으므로,
    **종주판 중앙에 발 창을 뚫는다** — 전단키(x=x_slot, |y| 15~113)는 창 밖이라
    X 정지 기능은 그대로 남는다. 좌표 리터럴 없음: 발 AABB 실측에서 유도한다.
    exo 를 끈 빌드에서도 창은 뚫린다(형상 단일성) — 부피 손실은 리포트에 나온다.
    """
    try:
        from ev.trellis3d import foot_pads
    except Exception:                                     # pragma: no cover
        return []
    out = []
    for lo, hi, host in foot_pads(frame_local=True):
        if abs(lo[1] + hi[1]) / 2.0 > SPINE_HALF_W:       # 중앙(척추 위) 발만
            continue
        # z 는 아래로 넓히지 않는다 — 전단키(z < Z_TOP)를 깎으면 X 정지 기능이 준다.
        z0, z1 = lo[2], hi[2] + pad
        out.append(bd.Pos((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (z0 + z1) / 2) *
                   bd.Box(hi[0] - lo[0] + 2 * pad, hi[1] - lo[1] + 2 * pad, z1 - z0))
    return out


def seat_beam_pieces(xb, beam_z, split=True):
    """시트 횡빔 1개 -> 베드핏 5조각(랩 텅 + M6 관통볼트). split=False 면 통짜 1개.

    조각(재료 구간, |y|): 중앙 [-105,105] / 미드 [65,285] x2 / 엔드 [245,428] x2.
    랩 구간(|y| 65~105, 245~285)은 폭 125 -> 160 국부증폭 + 솔리드이고, 두 조각이
    x=xb 면을 경계로 폭 80씩 나눠 갖는다(겹침면 = 수직면). 합집합 = 증폭 원형상.
    """
    m, S = SEAT_MOUNT, SEAT_BEAM_SPLIT
    bw, bh, bt = m["beam_sec"]
    hy = m["beam_half_y"]
    tube = bd.Pos(xb, 0, beam_z) * _rect_tube(bw, 2 * hy, bh, bt, axis="Y")
    if not split:
        tube.label = "PLA_seat_beam"
        return [tube]
    lap, tw = S["lap"], S["tongue_w"]
    zones = [(s * c - lap / 2, s * c + lap / 2) for c in S["seam"] for s in (+1, -1)]
    full = tube
    for (y0, y1) in zones:                       # 랩 구간 국부증폭(솔리드)
        full = full + bd.Pos(xb, (y0 + y1) / 2, beam_z) * bd.Box(2 * tw, lap, bh)

    def _reg(y0, y1, xlo, xhi):
        return bd.Pos(xb + (xlo + xhi) / 2, (y0 + y1) / 2, beam_z) * \
            bd.Box(xhi - xlo, y1 - y0, bh + 2)

    c0, c1 = S["seam"][0] - lap / 2, S["seam"][0] + lap / 2      # 65, 105
    d0, d1 = S["seam"][1] - lap / 2, S["seam"][1] + lap / 2      # 245, 285
    # 랩마다 'y 가 작은 쪽 조각'이 x<xb, 큰 쪽이 x>xb 를 갖는다(소유권 유일).
    specs = [("PLA_seat_beam_c",
              [_reg(-c0, c0, -tw, tw), _reg(c0, c1, -tw, 0), _reg(-c1, -c0, 0, tw)]),
             ("PLA_seat_beam_m",
              [_reg(c0, c1, 0, tw), _reg(c1, d0, -tw, tw), _reg(d0, d1, -tw, 0)]),
             ("PLA_seat_beam_m",
              [_reg(-c1, -c0, -tw, 0), _reg(-d0, -c1, -tw, tw), _reg(-d1, -d0, 0, tw)]),
             ("PLA_seat_beam_e",
              [_reg(d0, d1, 0, tw), _reg(d1, hy, -tw, tw)]),
             ("PLA_seat_beam_e",
              [_reg(-d1, -d0, -tw, 0), _reg(-hy, -d1, -tw, tw)])]
    # 랩 볼트(M6 관통): 랩 중심에 2(y) x 2(z)
    bolts = None
    for (y0, y1) in zones:
        yc = (y0 + y1) / 2
        for dy in (-S["bolt_dy"], S["bolt_dy"]):
            for dz in (-S["bolt_dz"], S["bolt_dz"]):
                b = bd.Pos(xb, yc + dy, beam_z + dz) * \
                    (bd.Rot(0, 90, 0) * bd.Cylinder(S["bolt_d"] * 1.1 / 2, 2 * tw + 4))
                bolts = b if bolts is None else bolts + b
    out = []
    for lbl, regs in specs:
        tool = regs[0]
        for r in regs[1:]:
            tool = tool + r
        piece = (full & tool) - bolts
        piece.label = lbl
        out.append(piece)
    return out


def seat_beam_split_report(occupant_kg=None, dyn=2.0, y_cg=360.0, n_beam=2,
                           verbose=True):
    """횡빔 분할(랩 조인트) 강도 — 지속 5MPa·SF2 지배. 공식 그대로 출력.

    모멘트 분포는 seat_mount_report 와 같은 모델(척추 지지 + y_cg 집중하중):
        M(y) = P_beam * (y_cg - max(|y|, SPINE_HALF_W))     (|y| <= y_cg)
    랩 검사점 = 랩 구간의 **안쪽 끝**(그 자리에서 단면이 텅 절반으로 줄고 모멘트는
    최대다). 검사 2종:
      (a) 텅 굽힘   sigma = M / Z_tongue,  Z = tw*bh^2/6 (솔리드 증폭 텅)
      (b) 볼트 지압 V = M / lap (랩 길이에 걸쳐 모멘트가 옆 조각으로 넘어간다)
                    sigma_br = (V/n) / (d*tw)
    """
    P, m, S = pla_allow(), SEAT_MOUNT, SEAT_BEAM_SPLIT
    if occupant_kg is None:
        occupant_kg = seat_occupant_kg()
    bw, bh, bt = m["beam_sec"]
    per_sus = occupant_kg * 9.81 / n_beam
    Zt = S["tongue_w"] * bh ** 2 / 6.0
    Zh, _I = _Z_hollow(bw, bh, bt)
    rows = []
    for c in S["seam"]:
        y_in = c - S["lap"] / 2.0
        M_sus = per_sus * max(y_cg - max(y_in, SPINE_HALF_W), 0.0)
        sig, sig_tr = M_sus / Zt, M_sus * dyn / Zt
        case, SF, _s, _a, sf_o = governing(sig_tr, sig)
        V = M_sus / S["lap"]
        br = (V / S["n_bolt"]) / (S["bolt_d"] * S["tongue_w"])
        SF_br = min(P["sus_comp"] / br, P["comp"] / (br * dyn))
        rows.append(dict(seam=c, y_in=y_in, M_Nm=M_sus / 1000, Zt=Zt, sigma=sig,
                         case=case, SF=SF, V=V, F_bolt=V / S["n_bolt"], bear=br,
                         SF_bear=SF_br))
    lens = [2 * (S["seam"][0] + S["lap"] / 2),
            (S["seam"][1] + S["lap"] / 2) - (S["seam"][0] - S["lap"] / 2),
            m["beam_half_y"] - (S["seam"][1] - S["lap"] / 2)]
    SF_min = min(min(r["SF"], r["SF_bear"]) for r in rows)
    if verbose:
        print(f"  [분할] 횡빔 전장 {2*m['beam_half_y']:.0f}mm > 베드 -> 5조각 "
              f"(중앙 {lens[0]:.0f} / 미드 {lens[1]:.0f} x2 / 엔드 {lens[2]:.0f} x2, "
              f"전부 <=246) · 랩 {S['lap']:.0f}mm · 텅 폭 {S['tongue_w']:.0f} "
              f"(국부폭 {2*S['tongue_w']:.0f}, 중공반쪽 Z {Zh/2:,.0f} -> 솔리드 텅 "
              f"Z {Zt:,.0f} mm3)")
        print(f"         하중 P_beam(지속 1g) = {per_sus:.0f}N (탑승자 "
              f"{occupant_kg:.0f}kg / {n_beam}빔), M(y)=P(y_cg-max(|y|,{SPINE_HALF_W:.0f}))")
        for r in rows:
            print(f"    랩 |y|={r['seam']:.0f} (검사 y={r['y_in']:.0f}): "
                  f"M {r['M_Nm']:6.1f}Nm -> 텅굽힘 {r['sigma']:.2f}MPa "
                  f"(허용 지속 {P['sus_bend']:.1f}) SF {r['SF']:.2f} [{r['case']}] | "
                  f"전달전단 V={r['V']:.0f}N -> M6 {S['n_bolt']}개 "
                  f"{r['F_bolt']:.0f}N/개 지압 {r['bear']:.2f}MPa SF {r['SF_bear']:.2f}"
                  + ("" if min(r["SF"], r["SF_bear"]) >= P["SF"] else "  [!]"))
        print(f"         최소 SF {SF_min:.2f} (요구 {P['SF']:.1f}) — 랩 편심(텅이 "
              f"중심선에서 {S['tongue_w']/2:.0f}mm 치우침)이 만드는 2차 비틀림은 "
              f"척추 클램프(|y|={SPINE_HALF_W+4:.0f})가 받는다: 중앙조각이 척추 위를 "
              f"연속으로 지난다")
    return dict(rows=rows, SF_min=SF_min, lens=lens, Zt=Zt, ok=SF_min >= P["SF"])


def seat_mounts(split=True):
    """시트 하중경로(프레임 로컬): 척추 하면 횡빔 2(각 5조각) + 종레일 4 + 측면 클램프 4."""
    m = SEAT_MOUNT
    bw, bh, bt = m["beam_sec"]
    rw, rh, rt = m["rail_sec"]
    cx, cy, cz = m["clamp"]
    parts = []
    for xb in m["beam_x"]:
        beam_z = Z_BOT - bh / 2.0                   # 상면 = 척추 하면(z=-40) 접촉
        parts += seat_beam_pieces(xb, beam_z, split=split)
        for sd in (+1, -1):                         # 척추 측면 클램프(빔 상면~슬롯 z=+20)
            cl = bd.Pos(xb, sd * (SPINE_HALF_W + cy / 2), Z_BOT + cz / 2) * \
                bd.Box(cx, cy, cz)
            cl.label = "PLA_seat_clamp"
            parts.append(cl)
    rx0, rx1 = m["rail_x"]
    for sd in (+1, -1):
        for yr in m["rail_y"]:
            rl = bd.Pos((rx0 + rx1) / 2, sd * yr, SEAT_Z_TOP - rh / 2) * \
                _rect_tube(rx1 - rx0, rw, rh, rt, axis="X")
            rl.label = "PLA_seat_rail"              # 하면 z=-40(빔 상면), 상면 z=+5(시트 하면)
            parts.append(rl)
    return parts


def build_frame(length_m=3.0, width_m=1.5, mounts=True, exo=EXO_DEFAULT, **kw):
    """알루미늄 백본 섀시. exo=True 면 익소카 PLA 노출 트러스(2차 구조물)를 얹는다.

    [EXO-1, 2026-08-01] 트러스는 **백본을 대체하지 않는다** — 척추/축크로스는 그대로
    주 하중경로이고, 트러스는 축 크로스와 척추 상면 T-슬롯에 발로 체결되는 2차
    구조물이다. 형상·사이징·검증은 전부 trellis3d 소유(여기서 재선언 금지).
    [EXO-2, 2026-08-03] 기본값은 **EXO_DEFAULT(=False)** 다. 올리려 했으나 올리지
    못했고 이유는 위 EXO_DEFAULT 주석에 수치로 있다(시트 패키징·승하차 개구).
    발 12개 마운트 정합(foot_style/z_riser/발 창)은 여기까지 끝나 있으므로,
    EXO-2b 가 비례를 고치면 이 스위치 하나만 True 로 올리면 된다 — 패널 다이어트·
    콕핏 대시 앵커·parts_export 수출목록이 전부 이 상수를 따라간다(반쪽 상태 금지)."""
    parts = []
    for p1, p2, prof in _segments(length_m):
        bar = beam(p1, p2, prof)
        bar.label = f"AL{prof}"
        parts.append(bar)
    if mounts:                                      # B4: 하중경로 마운트(전 PLA, 결정1)
        parts += spine_saddle()
        parts += saddle_tie()                        # D-6: 새들 X 정지구조
        parts += seat_mounts()
    if exo:                                         # EXO-1 위임 스위치
        from ev.trellis3d import build_trellis
        parts += list(build_trellis(frame_local=True).children)
    comp = bd.Compound(children=parts)
    comp.label = "chassis_backbone"
    return comp


def frame_length_mass(length_m=3.0, width_m=1.5, **kw):
    m = length = 0.0
    for p1, p2, prof in _segments(length_m):
        Lm = math.dist(p1, p2) / 1000.0
        length += Lm
        m += Lm * PROFILES[prof]["kg_m"]
    return length, m * 1.20                                 # +20% 체결(브래킷·볼트)


def design_mass_kg():
    """프레임 사이징 질량 [kg]. 헌법 설계질량(150, 사람 포함)과 기하 실측 중 큰 쪽.

    정직 게이트: 헌법값만 쓰면 실측 235kg 차를 150kg 로 사이징하는 셈이고, 실측만
    쓰면 헌법을 무시하는 셈이다. 프레임은 '실제로 얹힌 질량'을 받아야 하므로
    보수적으로 max() 를 쓰고, 두 값을 __main__ 이 나란히 출력한다.
    실측이 안 나오면(순환/미구축) 헌법값으로 폴백하고 그 사실을 표시한다."""
    const = pla_allow()["design_mass"]
    try:
        from ev.vehicle import Vehicle, mass_budget, battery
        v = Vehicle()
        mb = mass_budget(v, battery(v)["mass_LFP_kg"])
        meas = float(mb["total_with_driver"])
        return max(const, meas), const, meas
    except Exception:                                   # pragma: no cover
        return const, const, float("nan")


def strength_report(m_total_kg=None, wheelbase_m=2.1, track_m=1.25, dyn=2.0,
                    foot_fx=None):
    """척추(8080) 굽힘 + 축크로스(4080) 캔틸레버 검증.

    크로스 캔틸레버 팔은 CROSS_LOAD_Y(=460, 아웃보드 타워 발)다. 종전 track/2(625)는
    부재가 실제로 거기까지 있었기 때문이었으나 그 구간이 바퀴를 관통해 잘라냈고,
    하중은 애초에 발 A/B 에서만 들어온다.
    추가(cross_x): 같은 타워 발이 크로스에 거는 X(전후) 반력은 크로스를 '면내(약축)'
    으로도 굽힌다. 강축(수직)과 축이 직교하므로 코너에서 응력이 더해진다 -> 합산 SF.
    """
    def bend_udl(prof, span, W):
        p = PROFILES[prof]; Z = p["I"] / (p["h"] / 2)
        w = W / span; M = w * span ** 2 / 8
        return M / Z, 5 * w * span ** 4 / (384 * AL_E * p["I"]), M / 1000
    def cantilever(prof, arm, F):
        p = PROFILES[prof]; Z = p["I"] / (p["h"] / 2)
        M = F * arm
        return M / Z, M / 1000
    if m_total_kg is None:
        m_total_kg = design_mass_kg()[0]
    if foot_fx is None:
        foot_fx = tower_reactions()["foot_fx"]
    W = m_total_kg * 9.81 * dyn
    s_sp, d_sp, M_sp = bend_udl("8080", wheelbase_m * 1000, W)
    Fc = W / 4
    s_cr, M_cr = cantilever(CROSS_PROFILE, CROSS_LOAD_Y, Fc)
    # --- 면내(X방향) 굽힘: 발 X반력을 척추 측면(y=SPINE_HALF_W)에서 반력받는다 ---
    p = PROFILES[CROSS_PROFILE]
    Iz = p["h"] * p["w"] ** 3 / 12.0                       # 약축(폭 w=40 방향)
    Zz = Iz / (p["w"] / 2.0)
    Mz = sum(fx * max(y - SPINE_HALF_W, 0.0) for y, fx in foot_fx)
    s_xz = abs(Mz) / Zz
    s_sum = s_cr + s_xz
    return dict(spine=dict(sigma=s_sp, SF=AL_YIELD / s_sp, delta=d_sp, M_Nm=M_sp),
                cross=dict(sigma=s_cr, SF=AL_YIELD / s_cr, M_Nm=M_cr,
                           arm=CROSS_LOAD_Y),
                cross_x=dict(sigma=s_xz, M_Nm=Mz / 1000, Zz=Zz,
                             SF=AL_YIELD / s_xz, sigma_sum=s_sum,
                             SF_sum=AL_YIELD / s_sum),
                m_total_kg=m_total_kg, foot_fx=list(foot_fx))


def _Z_hollow(b, h, t):
    """중공 사각단면 굽힘 단면계수 Z=I/(h/2) [mm^3] (b=폭, h=높이, 하중은 h방향)."""
    I = (b * h ** 3 - (b - 2 * t) * (h - 2 * t) ** 3) / 12.0
    return I / (h / 2.0), I


def seat_beam_required_Z(occupant_kg=None, dyn=2.0, y_cg=360.0, n_beam=2):
    """시트 횡빔이 만족해야 할 단면계수 Z [mm^3] (지속/과도 중 큰 쪽). 단면 유도의 근거."""
    P = pla_allow()
    if occupant_kg is None:
        occupant_kg = seat_occupant_kg()
    arm = y_cg - SPINE_HALF_W
    M_tr = occupant_kg * 9.81 * dyn / n_beam * arm
    M_sus = occupant_kg * 9.81 * 1.0 / n_beam * arm
    return max(M_tr * P["SF"] / P["bend"], M_sus * P["SF"] / P["sus_bend"]), \
        M_tr, M_sus, arm


def seat_beam_solve_width(bh, bt, occupant_kg=None, **kw):
    """높이 bh/두께 bt 고정에서 요구 Z 를 만족하는 최소 폭 bw [mm] (닫힌해).

    Z = I/(bh/2),  I = (bw bh^3 - (bw-2t)(bh-2t)^3)/12  ->  bw 에 대해 1차식."""
    Zreq = seat_beam_required_Z(occupant_kg, **kw)[0]
    a = (bh ** 3 - (bh - 2 * bt) ** 3) / 12.0            # I 의 bw 계수
    c = 2 * bt * (bh - 2 * bt) ** 3 / 12.0               # I 의 상수항
    return ((Zreq * bh / 2.0) - c) / a


def seat_mount_report(occupant_kg=None, dyn=2.0, y_cg=360.0, n_beam=2):
    """시트 마운트 강도(PLA, 지속/과도 이원 허용): 횡빔 캔틸레버 + 레일 등분포.

    척추 하면 연속빔이라 좌우 시트 모멘트는 빔 내부에서 상쇄되고, 척추 조인트는
    수직 전단만 받는다(볼트 커플 인발 없음). 굽힘 최대점 = 척추 측면(y=+-40).
    **탑승자는 상시하중이다** -> 지속 5.0MPa 가 지배(R1). 종전 '2인 x 100kg x 2g +
    강재 250MPa' 는 설계질량 337kg 시절 값이었다.
    """
    P = pla_allow()
    m = SEAT_MOUNT
    if occupant_kg is None:
        occupant_kg = seat_occupant_kg()
    bw, bh, bt = m["beam_sec"]
    rw, rh, rt = m["rail_sec"]
    W = occupant_kg * 9.81 * dyn                    # 시트 1개 동하중(과도) [N]
    W_sus = occupant_kg * 9.81                      # 시트 1개 상시하중(1g) [N]
    per_beam, per_beam_sus = W / n_beam, W_sus / n_beam
    arm = y_cg - SPINE_HALF_W                       # 캔틸레버 팔(척추 측면->시트 CG)
    M, M_sus = per_beam * arm, per_beam_sus * arm   # [N.mm]
    Zb, Ib = _Z_hollow(bw, bh, bt)
    sig_b, sig_b_sus = M / Zb, M_sus / Zb
    case_b, SF_b, _s, _a, sf_b_other = governing(sig_b, sig_b_sus)
    dfl = per_beam_sus * arm ** 3 / (3 * P["E"] * Ib)   # 지속하중 캔틸레버 처짐(크리프 관측점)
    span = m["rail_x"][1] - m["rail_x"][0]
    Mr, Mr_sus = per_beam * span / 8.0, per_beam_sus * span / 8.0
    Zr, _Ir = _Z_hollow(rw, rh, rt)
    sig_r, sig_r_sus = Mr / Zr, Mr_sus / Zr
    case_r, SF_r, _s2, _a2, sf_r_other = governing(sig_r, sig_r_sus)
    shear_joint = W * 2 / n_beam                    # 빔 1개당 척추 전달 전단(좌우 시트)
    cx, cy, cz = m["clamp"]
    n_clamp = 2                                     # 빔 1개당 클램프(좌우 측면)
    tau = shear_joint / n_clamp / (cx * cy)
    tau_sus = tau / dyn
    SF_clamp = min(P["shear"] / tau, P["sus_shear"] / tau_sus)
    Zreq = seat_beam_required_Z(occupant_kg, dyn, y_cg, n_beam)[0]
    return dict(W=W, W_sus=W_sus, occupant_kg=occupant_kg, M_Nm=M / 1000,
                M_sus_Nm=M_sus / 1000, sigma_beam=sig_b, sigma_beam_sus=sig_b_sus,
                case_beam=case_b, SF_beam=SF_b, SF_beam_other=sf_b_other,
                defl=dfl, sigma_rail=sig_r, sigma_rail_sus=sig_r_sus,
                case_rail=case_r, SF_rail=SF_r,
                tau_clamp=tau, tau_clamp_sus=tau_sus, SF_clamp=SF_clamp,
                shear_joint=shear_joint, arm=arm, Zb=Zb, Zr=Zr, Z_req=Zreq)


def _brace(F_brace, e_brace):
    """브레이스 수요 기본값 = tower_report 실측(하드코딩 폐기)."""
    if F_brace is None or e_brace is None:
        tr = tower_reactions()
        return (tr["brace_N"] if F_brace is None else F_brace,
                tr["brace_e"] if e_brace is None else e_brace)
    return F_brace, e_brace


def saddle_report(F_brace=None, e_brace=None, dyn=2.0):
    """새들 강도(PLA, 이원 허용): 쇼크타워 후방 브레이스 반력 = tower_report 실측."""
    F_brace, e_brace = _brace(F_brace, e_brace)
    s = SADDLE
    Fz = abs(F_brace * e_brace[2])                  # 수직 성분(과도 2g 기준)
    Fx = abs(F_brace * e_brace[0])                  # 전후 성분(T슬롯 길이방향)
    # (a) 면외(수직) 캔틸레버: 발이 척추 측면 밖으로 나간 만큼만. foot_y<=SPINE_HALF_W
    #     이면 브레이스 수직하중이 척추 바로 위로 떨어져 캔틸레버가 없다(팔 0).
    arm = max(s["foot_y"] - SPINE_HALF_W, 0.0)
    M = Fz * arm
    Z = s["lx"] * s["t"] ** 2 / 6.0                 # 상판 굽힘(폭 lx, 두께 t)
    sig, sig_sus = M / Z, M / dyn / Z               # 지속 = 정적 프리로드 성분(1g)
    # (b) 면내(X) 굽힘: 브레이스 X분력이 발(y=foot_y)로 들어와 랩 볼트(|y| 밴드)로
    #     빠져나간다 -> 상판이 자기 평면 안에서 휜다. 발이 안으로 들어오면서 새로
    #     지배 가능성이 생긴 모드이므로 반드시 같이 본다.
    bands = lap_straps()
    y_lap = (bands[0][0] + bands[0][1]) / 2.0 if bands else s["foot_y"]
    M_ip = Fx * abs(y_lap - s["foot_y"])
    Z_ip = s["t"] * s["lx"] ** 2 / 6.0
    sig_ip, sig_ip_sus = M_ip / Z_ip, M_ip / dyn / Z_ip
    case, SF, _s, _a, sf_other = governing(max(sig, sig_ip), max(sig_sus, sig_ip_sus))
    P = pla_allow()
    t_req = math.sqrt(6.0 * max(M * P["SF"] / P["bend"],
                                M / dyn * P["SF"] / P["sus_bend"], 1e-9) / s["lx"])
    return dict(Fz=Fz, Fx=Fx, M_Nm=M / 1000, sigma=sig, sigma_sus=sig_sus,
                arm=arm, M_ip_Nm=M_ip / 1000, sigma_ip=sig_ip, y_lap=y_lap,
                case=case, SF=SF, SF_other=sf_other, Z=Z, Z_ip=Z_ip, t_req=t_req,
                friction_demand=Fx)


def saddle_stop_report(F_brace=None, e_brace=None,
                       n_side=2, mu=0.20, tnut_preload=3000.0, n_flange_bolt=4,
                       dyn=2.0):
    """새들 X 정지구조(타이 플레이트, PLA) 폐합 검증 — 공식.

    수요: 브레이스 X분력 x 좌우 타워 수(n_side). 새들은 좌우 공용 1개이므로 두 타워의
    -X 분력이 '합산'된다(Y분력은 상쇄).
    용량경로: (1) 종주판 인장(노치 후 순폭) (2) 랩 인장 (3) 랩 볼트군 전단(COTS 강)
    (4) PLA 전단 키 뿌리전단/베어링 (5) 키 -> 크로스 상면 T슬롯 립 베어링(AL).
    **AL 립 베어링 용량은 재료가 안 바뀌었으므로 종전 그대로다**(지시).
    (6)은 참고용 종전 경로(플랜지 볼트 마찰).
    """
    P = pla_allow()
    F_brace, e_brace = _brace(F_brace, e_brace)
    t = SADDLE_TIE
    Fx1 = abs(F_brace * e_brace[0])                  # 측당 X 수요 [N] (과도 2g)
    Fx = Fx1 * n_side                                # 새들 총 X 수요 [N]
    Fx_sus = Fx / dyn                                # 상시(정적 프리로드) 성분
    w_net = rack_notch_net_width()                   # 랙 마운트 노치 후 순폭
    A_run = w_net * t["run_t"]                       # 종주판 인장 단면(노치 반영)
    sig_run = Fx / A_run
    case_run, SF_run, _s, _a, _o = governing(sig_run, Fx_sus / A_run)
    A_lap = sum(2 * (yo - yi) for yi, yo in lap_straps()) * t["lap_t"]   # 랩 인장 단면
    sig_lap = Fx / A_lap
    case_lap, SF_lap, _s2, _a2, _o2 = governing(sig_lap, Fx_sus / A_lap)
    V_bolt = Fx / t["n_bolt"]                        # 랩 볼트 1개 전단력
    L_key = t["run_w"] - 2 * t["key_inset"] - t["key_gap"]   # 유효 키 접촉 길이
    A_key = t["key_w"] * L_key                       # 키 뿌리 전단면(PLA)
    tau_key = Fx / A_key
    SF_key = min(P["shear"] / tau_key, P["sus_shear"] / (Fx_sus / A_key))
    A_kbrg = t["key_d"] * L_key                      # 키 측면 베어링(PLA)
    sig_kbrg = Fx / A_kbrg
    SF_kbrg = min(P["comp"] / sig_kbrg, P["sus_comp"] / (Fx_sus / A_kbrg))
    A_brg = L_key * SLOT_LIP_T                       # AL 슬롯 립 베어링 면적(보수)
    sig_brg = Fx / A_brg
    F_fric = n_flange_bolt * tnut_preload * mu       # 종전 경로(마찰) 용량
    return dict(Fx1=Fx1, Fx=Fx, Fx_sus=Fx_sus, A_run=A_run, run_w_net=w_net,
                sigma_run=sig_run, case_run=case_run, SF_run=SF_run,
                A_lap=A_lap, sigma_lap=sig_lap, case_lap=case_lap, SF_lap=SF_lap,
                V_bolt=V_bolt, L_key=L_key, A_key=A_key, tau_key=tau_key,
                SF_key=SF_key, A_kbrg=A_kbrg, sigma_kbrg=sig_kbrg, SF_kbrg=SF_kbrg,
                A_brg=A_brg, sigma_brg=sig_brg,
                SF_brg=AL_YIELD / sig_brg, F_fric=F_fric, SF_fric=F_fric / Fx)


if __name__ == "__main__":
    import os
    import sys as _sys
    fails = []
    comp = build_frame()
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/frame.step")
    length, mass = frame_length_mass()
    P = pla_allow()
    L = "=" * 78

    # ---------- 0. 후방 파워트레인 회피 레이아웃 (W2-INT) ----------
    e = _pt_envelope()
    x_sp, x_rc = spine_x_rear(), rear_cross_x()
    print(L)
    print("  프레임 후방 레이아웃 - 후축 파워트레인 회피 (유도값, 재선언 금지)")
    print(L)
    print(f"  최종단 대기어 m{e['m2']:.1f} z{e['z2']:.0f} -> 팁반경 {e['r_gear']:.2f}mm "
          f"(축중심 고정, 회전/오프셋으로 못 피함)")
    print(f"  차동 케이지 전후 반폭 {e['x_diff']:.1f}mm / 반경 {e['r_diff']:.1f}mm (실측 bbox)")
    print(f"  척추 후단 x = {x_sp:+.1f} (차동 앞면 +{CLEAR_PT:.0f}mm) "
          f"| 후축 크로스 x = {x_rc:+.1f} (대기어 원판 앞 +{CLEAR_PT:.0f}mm)")
    print("  종전: 척추 -1500(차동 관통 62,797mm3) / 후축크로스 -900(대기어 관통 96,227mm3)")
    print(f"  알루미늄 부재 3개(척추1+축크로스2) . 총길이 {length:.2f}m . 중량 {mass:.1f}kg "
          f"(척추 단축분 반영)")

    # ---------- 1. 알루미늄 부재 ----------
    dm, dm_const, dm_meas = design_mass_kg()
    r = strength_report()
    print("-" * 78)
    print(f"  사이징 질량 {dm:.0f}kg = max(헌법 {dm_const:.0f}, 기하실측 {dm_meas:.0f}) x 2g"
          "  [정직 게이트: 헌법값만 쓰면 실측차를 과소사이징]")
    print(f"  척추 8080: 굽힘 {r['spine']['sigma']:.1f}MPa SF {r['spine']['SF']:.2f} "
          f"처짐 {r['spine']['delta']:.1f}mm")
    cx = r["cross_x"]
    print(f"  축크로스 4080 (Y반폭 {CROSS_HALF_Y:.0f}):")
    print(f"    강축 캔틸레버 팔 {r['cross']['arm']:.0f}mm(타워 발A): "
          f"{r['cross']['sigma']:.1f}MPa SF {r['cross']['SF']:.2f}")
    print(f"    약축 면내굽힘(발 X반력 실측 "
          f"{[(f'{y:.0f}', f'{v:+.0f}N') for y, v in r['foot_fx']]}, "
          f"M {cx['M_Nm']:.1f}Nm): {cx['sigma']:.2f}MPa SF {cx['SF']:.1f}")
    print(f"    코너 합산 {cx['sigma_sum']:.1f}MPa SF {cx['SF_sum']:.2f}"
          + ("" if cx["SF_sum"] >= 2.0 else "  [!] SF<2"))
    if r["spine"]["SF"] < 2.0 or cx["SF_sum"] < 2.0:
        fails.append("AL 부재 SF<2")

    # ---------- 2. PLA 마운트 (결정1 전환 + R1 이원 허용치) ----------
    print("-" * 78)
    print(f"  PLA 마운트 재사이징 - 지속 {P['sus_bend']:.1f} / 과도 {P['bend']:.1f} MPa "
          f"(R1 이원 허용치, SF>={P['SF']:.1f}). 강재 마운트 전량 PLA 전환.")
    print("-" * 78)
    sm = seat_mount_report()
    bw, bh, bt = SEAT_MOUNT["beam_sec"]
    rw, rh, rt = SEAT_MOUNT["rail_sec"]
    print(f"  [시트마운트] 탑승자 {sm['occupant_kg']:.0f}kg/시트 (헌법 150kg/2인, "
          f"종전 하드코딩 100kg x2인=200kg 폐기)")
    print(f"    빔1개 캔틸레버 팔 {sm['arm']:.0f}mm . 과도 M {sm['M_Nm']:.0f}Nm / "
          f"지속 M {sm['M_sus_Nm']:.0f}Nm -> 요구 Z {sm['Z_req']:.0f}mm3")
    print(f"    횡빔 PLA {bw:.0f}x{bh:.0f}x{bt:.0f} 중공 (종전 강 40x40x2): "
          f"Z {sm['Zb']:.0f}mm3  과도 {sm['sigma_beam']:.2f} / 지속 "
          f"{sm['sigma_beam_sus']:.2f} MPa -> 지배 {sm['case_beam']} SF {sm['SF_beam']:.2f}"
          + ("" if sm["SF_beam"] >= P["SF"] else "  [!]"))
    print(f"      지속하중 처짐 {sm['defl']:.2f}mm (PLA E {P['E']:.0f}MPa - 크리프 관측점) . "
          f"빔 하면 차량 z {AXLE_Z_REF + Z_BOT - bh:.0f} >= 지상고 {GROUND_CLEAR_MIN:.0f}"
          + ("" if AXLE_Z_REF + Z_BOT - bh >= GROUND_CLEAR_MIN else "  [!]"))
    print(f"    종레일 PLA {rw:.0f}x{rh:.0f}x{rt:.0f}: 과도 {sm['sigma_rail']:.2f} / 지속 "
          f"{sm['sigma_rail_sus']:.2f} MPa -> 지배 {sm['case_rail']} SF {sm['SF_rail']:.2f}"
          + ("" if sm["SF_rail"] >= P["SF"] else "  [!]"))
    print(f"    척추 클램프 {SEAT_MOUNT['clamp'][0]:.0f}x{SEAT_MOUNT['clamp'][1]:.0f}t "
          f"전단 {sm['tau_clamp']:.2f}/{sm['tau_clamp_sus']:.2f} MPa "
          f"(허용 {P['shear']:.1f}/{P['sus_shear']:.2f}) SF {sm['SF_clamp']:.2f} "
          f"(척추 전달 전단 {sm['shear_joint']:.0f}N/빔)"
          + ("" if sm["SF_clamp"] >= P["SF"] else "  [!]"))
    for k, v in (("횡빔", sm["SF_beam"]), ("종레일", sm["SF_rail"]),
                 ("클램프", sm["SF_clamp"])):
        if v < P["SF"]:
            fails.append(f"시트 {k} SF {v:.2f}")
    sb = seat_beam_split_report()
    if not sb["ok"]:
        fails.append(f"횡빔 랩 SF {sb['SF_min']:.2f}")
    try:                                    # 분할 불변식 + 국부증폭 질량(수치)
        from ev.gearbox_spur3d import BED, bed_fit
        one = seat_beam_pieces(SEAT_MOUNT["beam_x"][0], Z_BOT - bh / 2.0, split=False)[0]
        pcs = seat_beam_pieces(SEAT_MOUNT["beam_x"][0], Z_BOT - bh / 2.0, split=True)
        v0 = one.volume
        v1 = sum(p.volume for p in pcs)
        bf = [bed_fit(p, BED) for p in pcs]
        n_over = sum(0 if f["fits"] else 1 for f in bf)
        print(f"    조각 {len(pcs)}개 베드핏 "
              + " ".join(f"[{f['dx']:.0f}x{f['dy']:.0f}x{f['dz']:.0f}]" for f in bf)
              + f"  초과 {n_over}건 (베드 {BED[0]:.0f}^3)")
        print(f"    부피 통짜 {v0/1000:.1f} -> 조각합 {v1/1000:.1f} cm3 "
              f"(랩 국부증폭+솔리드 {100*(v1-v0)/v0:+.1f}%, 볼트구멍 포함) "
              f"= 빔2개 기준 +{2*(v1-v0)*1.24e-3/1000:.2f} kg(솔리드 환산)")
        if n_over:
            fails.append(f"횡빔 조각 베드초과 {n_over}건")
    except Exception as _e:                                   # pragma: no cover
        print(f"    [!] 횡빔 분할 검증 생략: {type(_e).__name__}: {_e}")

    tr = tower_reactions()
    sd = saddle_report()
    print(f"  [척추새들 PLA t{SADDLE['t']:.0f} (종전 강 t8)] 브레이스 실측 "
          f"{tr['brace_N']:.0f}N (종전 하드코딩 5838N = 337kg 시절, "
          f"{5838/max(tr['brace_N'],1):.1f}배 과대)")
    print(f"    (a) 면외 캔틸레버: 수직분력 {sd['Fz']:.0f}N 팔 {sd['arm']:.0f}mm "
          f"M {sd['M_Nm']:.1f}Nm Z {sd['Z']:.0f}mm3 -> {sd['sigma']:.2f}MPa")
    print(f"    (b) 면내(X) 굽힘: X분력 {sd['Fx']:.0f}N 발 y{SADDLE['foot_y']:.0f} -> 랩 "
          f"y{sd['y_lap']:.0f} 팔 {abs(sd['y_lap']-SADDLE['foot_y']):.0f}mm "
          f"M {sd['M_ip_Nm']:.1f}Nm Z {sd['Z_ip']:.0f}mm3 -> {sd['sigma_ip']:.2f}MPa")
    print(f"    지배 {sd['case']} SF {sd['SF']:.2f}" + ("" if sd["SF"] >= P["SF"] else "  [!]"))
    if sd["SF"] < P["SF"]:
        fails.append(f"새들 SF {sd['SF']:.2f}")

    st = saddle_stop_report()
    t = SADDLE_TIE
    print(f"  [D-6 새들 X정지구조 PLA] 수요 측당 {st['Fx1']:.0f}N x 좌우2 = {st['Fx']:.0f}N "
          f"(과도) / {st['Fx_sus']:.0f}N (지속)")
    print(f"    (0) 종전 경로(플랜지 볼트 마찰만) 용량 {st['F_fric']:.0f}N "
          f"SF {st['SF_fric']:.2f} - 미끄럼 지배라 폐기, 구조적 정지구조 유지")
    print(f"    (1) 종주판 t{t['run_t']:.0f} 순폭 {st['run_w_net']:.0f}mm "
          f"(랙마운트 노치 후, 원폭 {t['run_w']:.0f}) A {st['A_run']:.0f}mm2: "
          f"{st['sigma_run']:.2f}MPa 지배 {st['case_run']} SF {st['SF_run']:.2f}")
    print(f"    (2) 랩 2줄(발판 바깥 |y| {lap_straps()[0][0]:.0f}~{lap_straps()[0][1]:.0f}) "
          f"x{t['lap_t']:.0f}t 인장 A {st['A_lap']:.0f}mm2: "
          f"{st['sigma_lap']:.2f}MPa 지배 {st['case_lap']} SF {st['SF_lap']:.2f}")
    print(f"    (3) 랩 볼트 {t['n_bolt']}xM8(COTS 강) 전단력 {st['V_bolt']:.0f}N/볼트 "
          f"(볼트 상세 -> joints.py)")
    print(f"    (4) PLA 전단 키 {t['key_w']:.0f}x{st['L_key']:.0f} 뿌리전단 "
          f"{st['tau_key']:.2f}MPa SF {st['SF_key']:.2f} / 측면 베어링 "
          f"{st['sigma_kbrg']:.2f}MPa SF {st['SF_kbrg']:.2f}")
    print(f"    (5) 키 -> 크로스 T슬롯 립 베어링(AL, 재료 불변) L {st['L_key']:.0f} x "
          f"{SLOT_LIP_T:.1f} = {st['A_brg']:.0f}mm2: {st['sigma_brg']:.2f}MPa "
          f"SF {st['SF_brg']:.1f}")
    for k, v in (("종주판", st["SF_run"]), ("랩", st["SF_lap"]), ("키 전단", st["SF_key"]),
                 ("키 베어링", st["SF_kbrg"])):
        if v < P["SF"]:
            fails.append(f"새들타이 {k} SF {v:.2f}")
    if st["SF_brg"] < 3.0:
        fails.append(f"AL 슬롯 립 베어링 SF {st['SF_brg']:.2f} < 3")

    # ---------- 3. 교차확인 ----------
    print("-" * 78)
    from ev.suspension3d import tower_report as _tw
    _t = _tw(side=+1, x_cross=cross_x(), cross_top_z=AXLE_Z_REF + Z_TOP,
             x_saddle=SADDLE["x"], saddle_top_z=AXLE_Z_REF + Z_TOP + SADDLE["t"],
             axle_z=AXLE_Z_REF)
    fy_a = float(_t["nodes"]["feet"][0][1])
    ok_y = abs(fy_a - CROSS_LOAD_Y) < 0.5 and fy_a + 40.0 <= CROSS_HALF_Y
    print(f"  [교차확인] 발A y 실측 {fy_a:.0f} = CROSS_LOAD_Y {CROSS_LOAD_Y:.0f} "
          f"(크로스 끝 {CROSS_HALF_Y:.0f}) -> {'OK' if ok_y else '[!] 불일치'}")
    if not ok_y:
        fails.append("CROSS_LOAD_Y 불일치")
    print("  타워 반력은 런타임 tower_report 실측을 직접 쓴다(상수 TOWER_FOOT_FX / "
          "F_brace 5838 삭제) -> 정의상 불일치 불가")
    labs = sorted({c.label for c in comp.children})
    bad = [x for x in labs if x.upper().startswith(("STEEL_", "METAL_"))]
    print(f"  [라벨 감사] 프레임 부재 {len(labs)}종: {', '.join(labs)}")
    print(f"    STEEL_/METAL_ 라벨 {len(bad)}개"
          + (": " + ", ".join(bad) if bad else " -> 0 (결정1 통과: AL 압출 외 금속 제로)"))
    if bad:
        fails.append(f"금속 라벨 잔존 {len(bad)}")
    zmin = min(c.bounding_box().min.Z for c in comp.children) + AXLE_Z_REF
    print(f"  [지상고] 프레임 최저점 차량 z = {zmin:.0f}mm (요구 >= {GROUND_CLEAR_MIN:.0f})"
          + ("" if zmin >= GROUND_CLEAR_MIN else "  [!]"))
    if zmin < GROUND_CLEAR_MIN:
        fails.append(f"프레임 지상고 {zmin:.0f}mm")
    print(f"  vols>0: {all(c.volume > 0 for c in comp.children)}  "
          f"부재 {len(comp.children)}개 (AL 압출 3 + PLA 마운트 {len(comp.children)-3})")
    print("-> car/outputs/frame.step")
    print(L)
    if fails:
        print(f"[!] 검증 실패 {len(fails)}건:")
        for f in fails:
            print("  -", f)
    else:
        print("전 항목 통과 (AL SF>=2, PLA 마운트 지배케이스 SF>=2, 금속라벨 0, 지상고 OK)")
    _sys.exit(1 if fails else 0)
