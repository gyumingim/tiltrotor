"""기능형 전륜 서스펜션+조향 코너 3D (build123d) -> STEP.  **전(全) PLA/TPU 판**

재료 헌법(AUTONOMOUS_QUEUE 결정 1): 알루미늄 프레임(척추 8080 + 축 크로스 4080)을
제외하면 금속 부품 제로. 구조 프린트 부품은 전부 PLA, 스프링은 TPU 엘라스토머.
금속으로 남는 것은 '구매 COTS 하드웨어'뿐이다 - 볼트/너트, 볼베어링. 이들은 3D 리프
솔리드로 모델링하지 않으므로 이 모듈이 만드는 라벨에는 STEEL_/METAL_ 이 하나도 없다
(label_audit() 가 매 실행마다 수치로 감시한다).

설계질량(결정 2): 150kg(사람 포함). 코너 동하중 F_w = 150 x 9.81 x 2.0 / 4 = 736 N.
종전 337kg(1653N) 기준으로 잡혀 있던 강재 단면을 이 하중 + PLA 허용응력으로 전부
재유도했다. 사이징 공식은 sizing_report() 가 전부 출력한다(뇌피셜 금지).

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
from ev.frame3d import PROFILES, CROSS_PROFILE, SPINE_HALF_W


# ============================ 재료 상수 (문헌 라벨값) ==========================
# 전부 문헌/벤더 라벨. 실측 시험치가 나오면 여기만 교체한다.
PLA_BEND = 17.0      # MPa 연속하중 허용 굽힘/인장 (100% 인필, 평적층). FDM PLA 파단
#                      50~60MPa 이지만 크리프가 지배 -> 연속하중 허용치는 이 값.
PLA_SHEAR = 9.4      # MPa 허용 전단 (층간 전단이 지배)
PLA_COMP = 17.0      # MPa 정적 면압/베어링 허용 (연속 허용과 동일하게 보수 적용)
PLA_BEAR_SLIDE = 10.0  # MPa 미끄럼/회전 접촉 허용 면압 (볼조인트 컵·부싱) - 크리프+마모
PLA_E = 3300.0       # MPa 인장탄성계수 (FDM PLA 3.0~3.6GPa 중앙)
TPU_SIG = 2.0        # MPa TPU 95A 압축 사용응력 (문헌 1.5~2.5 중앙)
TPU_EPS = 0.25       # 위 응력에서의 압축변형률
TPU_ESEC = TPU_SIG / TPU_EPS       # = 8.0 MPa 할선탄성계수
TPU_MU_BAND = 0.35   # 밴드 브레이크 마찰계수 (PLA 드럼 x TPU/PLA 밴드, 건조 문헌 하한)
SF_MIN = 2.0         # 요구 안전율 (연속하중 기준)

# ---- 하중 기준 (결정 2: 설계질량 150kg, 사람 포함) ----
DESIGN_MASS_KG = 150.0
DYN = 2.0            # 동하중 계수 (범프 2g)
MU_TIRE = 0.75       # 트랙션 캡 마찰계수 (결정 2와 동일 값)
LONG_G = 0.30        # 전륜 전후하중 케이스 (전륜은 비구동·비제동 -> 범프/구름 저항 대역)


def corner_load(m_total_kg=DESIGN_MASS_KG, dyn=DYN):
    """코너 동하중 [N] = m g dyn / 4. 이 모듈의 모든 사이징이 이 한 값에서 나온다."""
    return m_total_kg * 9.81 * dyn / 4.0


# ---- COTS(구매) 금속 예외 목록: 프린트 구조부품이 아니어서 결정 1의 대상이 아니다 ----
# 3D 리프 솔리드로 모델링하지 않으므로 라벨에도 나타나지 않는다(그래서 별도 선언).
COTS_METAL = (
    ("M12x1.75 볼트/너트 8.8", 4, "상/하암 인보드 피벗 축 (PLA 부싱 안을 관통)"),
    ("M8 볼트/T너트 8.8", 12, "타워 발판 U스트랩 클램프 + Y타이 랩 (프레임 T슬롯)"),
    ("6008 深溝 볼베어링 (40x68x15)", 4, "휠 허브 베어링 (코너당 2) - PLA 스핀들 시트에 압입"),
    ("M6 볼트", 6, "스트럿 아이/타워 판재 체결"),
    ("주차 브레이크 케이블 + 조정 너트", 2, "밴드 브레이크 액추에이션"),
)

# ============================ 단면/치수 상수 ==================================
# 값의 근거는 전부 sizing_report() 가 공식과 함께 출력한다.
LCA_T = 28.0                    # 하암 판 두께 [mm]  (등강도 삼각판: sigma = F/(k t^2))
UCA_T = 26.0                    # 상암 판 두께 [mm]  (스트럿 관통구 순단면이 지배)
LCA_BUSH_R, LCA_BUSH_L = 18.0, 36.0
UCA_BUSH_R, UCA_BUSH_L = 16.0, 30.0
PIVOT_BOLT_R = 6.5              # COTS M12 볼트 반경(부싱 내경)
LCA_BALL_R, UCA_BALL_R = 16.0, 13.0
SPINDLE_R = 21.0                # PLA 스핀들 반경 (Ø42) - 베어링 시트 Ø40
HUB_R, HUB_W = 40.0, 42.0

TOWER_SEC = (28.0, 28.0, 7.0)   # 쇼크타워 다리 B/C: PLA 각관 28x28x7 (w, h, t)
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
#   * 단면 : 위 여유가 다리 반폭을 14mm 로 묶는다 -> 28x28.
#   * 레그A 는 스텁 편심(e~16mm)이 있어 중실, 다만 축력이 작아(-181N) 26x26 로 충분.
LEGA_KINK_Z = 296.0             # 킥크 높이(타이로드 상단 295 바로 위). e = 15.9mm
LEGA_SEC = (26.0, 26.0, 13.0)   # 레그A 전용 PLA 중실 26x26 (t>=w/2 -> 중실)
CROSS_SEC = (PROFILES[CROSS_PROFILE]["w"], PROFILES[CROSS_PROFILE]["h"])   # 40 x 80
TOWER_PLATE = (140.0, 140.0, 24.0)   # 상단 마운트 판재 (w, d, t) PLA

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
PARK = dict(grade=0.20,         # 유지 등판 구배 20%
            drum_od=180.0, drum_t=6.0, drum_w=40.0, web_t=6.0,
            band_t=4.0, band_w=20.0, wrap_deg=270.0)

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
FOOT_STRAP = dict(fl_t=6.0,      # 전/후면 웹(플랜지) 두께 [mm]
                  pad_t=10.0,    # 상면 발판 두께 [mm] (타이로드가 위를 스침 -> 상한 존재)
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


def strap_geom(x_cross=900.0, cross_top_z=265.0, cross_w=CROSS_SEC[0],
               cross_h=CROSS_SEC[1]):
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


def _tri_wishbone(p_in1, p_in2, p_out, thick, bush_r, bush_len, ball_r,
                  label="PLA_arm", cut=None, bore_r=PIVOT_BOLT_R):
    """삼각 판재형 위시본(PLA): 두 인보드 피벗(PLA 부싱 + COTS 볼트) -> 아웃보드
    볼조인트(PLA 볼). cut: 판재에서 빼낼 솔리드(스트럿 관통 클리어런스 등)."""
    parts = []
    face = bd.Face(bd.Wire(bd.Polyline(p_in1, p_in2, p_out, close=True)))
    plate = bd.extrude(face, amount=thick / 2, both=True)
    if cut is not None:
        plate = plate - cut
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


def _strut(p_low, p_up):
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

    # PLA 외통(하단 고정) - 피스톤관을 안내한다
    tube = place((20.0 + 250.0) / 2, bd.Cylinder(s["tube_id"] / 2 + s["tube_t"], 230.0) -
                 bd.Cylinder(s["tube_id"] / 2, 232.0))
    tube.label = "PLA_strut_tube"; parts.append(tube)

    # 중심 가이드 포스트(하단 고정, 정지) - TPU 스택의 좌굴 억제
    post = place(20.0 + 270.0 / 2, bd.Cylinder(s["post_d"] / 2, 270.0))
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


def bj_points(side=1, x_axle=1050.0, track_mm=1250.0, axle_z=225.0):
    """너클 볼조인트(=킹핀축 양단) 단일 진실원천: (하부, 상부)."""
    y = side * track_mm / 2.0
    lo = np.array([x_axle, y - side * 80.0, axle_z - 78.0])
    up = np.array([x_axle, y - side * 105.0, axle_z + 92.0])
    return lo, up


def steer_hardpoints(side=1, x_axle=1050.0, track_mm=1250.0, axle_z=225.0):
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


def strut_axis(side=1, x_axle=1050.0, track_mm=1250.0, axle_z=225.0):
    """스트럿 하드포인트 단일 진실원천: (하단 아이 p_low, 상단 아이 p_up).
    front_corner(스트럿 생성)와 shock_tower(상단 마운트 구조)가 이것만 쓴다."""
    y = side * track_mm / 2.0
    yi = side * 120.0
    p_low = np.array([x_axle - 10.0, y - side * 265.0, axle_z - 60.0])
    p_up = np.array([x_axle - 25.0, yi + side * 85.0, axle_z + 250.0])
    return p_low, p_up


coilover_axis = strut_axis          # 하위호환 별칭(구 이름으로 부르는 소비자 대비)


def motion_ratio(side=1, x_axle=1050.0, track_mm=1250.0, axle_z=225.0):
    """스트럿 모션비(휠 변위 -> 스프링 축 변위). 하암 평면투영 레버비 x cos(경사)."""
    p_low, p_up = strut_axis(side, x_axle, track_mm, axle_z)
    y_piv = 120.0
    y_bj = track_mm / 2.0 - 80.0
    y_sh = track_mm / 2.0 - 265.0
    lever = (y_sh - y_piv) / (y_bj - y_piv)          # 평면 레버비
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


def _tube(p1, p2, sec=TOWER_SEC, label="PLA_tube", x_dir=None):
    """p1->p2 각관(양단 개방). sec=(w,h,t). t*2>=w 이면 중실봉.
    x_dir 미지정이면 '차량 X를 관축에 직교투영한 방향'을 로컬 x로 쓴다 - 비정사각
    단면을 쓸 때 폭 w 가 반드시 차량 X를 향하게(=간섭이 생기는 축) 고정하기 위함.
    현재 단면은 전부 정사각이라 결과는 같지만, 방향이 build123d 기본값에 좌우되지
    않게 못박아 둔다."""
    a, b = np.array(p1, float), np.array(p2, float)
    L = float(np.linalg.norm(b - a))
    w, h, t = sec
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


def tower_nodes(side=1, x_axle=1050.0, track_mm=1250.0, axle_z=225.0,
                x_cross=900.0, cross_top_z=265.0, pad_t=FOOT_STRAP["pad_t"],
                x_saddle=790.0, saddle_top_z=273.0, saddle_pad_t=8.0,
                saddle_foot_y=55.0, foot_y=(460.0, 250.0), node_off=50.0,
                plate_t=TOWER_PLATE[2], plate_w=TOWER_PLATE[0],
                hat_half=STRUT["hat_t"] / 2):
    """쇼크타워 절점 기하(단일 진실원천). 반환 dict:
      p0   : 상단 판재 하면 중심(= 스트럿 톱햇 상면 접촉점)
      feet : 3다리 발 좌표 [A(크로스 아웃보드), B(크로스 인보드), C(척추 새들)]
      tops : 각 다리의 판재측 절점(판재 하면에서 node_off 만큼 벌린 위치)
      u    : 스트럿 축 단위벡터"""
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
    tops = [p0 + node_off * e_out, p0 + node_off * e_aft, p0 - node_off * e_out]
    return dict(p0=p0, feet=feet, tops=tops, u=u, L=L, p_low=p_low, p_up=p_up,
                e1=e1, e2=e2, plate_t=plate_t, plate_w=plate_w, node_off=node_off)


def tower_report(side=1, m_total_kg=DESIGN_MASS_KG, dyn=DYN, sec=TOWER_SEC, **kw):
    """쇼크타워 3다리 트러스 강도(공식): 절점 평형 -> 다리 축력 -> 항복/좌굴 SF.

    하중: 코너 동하중 F_w = m g dyn/4 (150kg -> 736N) 를 모션비로 스프링축 하중으로
    환산(가상일: F_s = F_w / MR). 3다리를 p0 에 동심 집중으로 이상화(다리 절점
    오프셋 node_off 는 판재가 국부모멘트로 받음 -> 판재 굽힘으로 별도 확인).
    다리A 는 도글레그 전용 단면(LEGA_SEC), B/C 는 sec."""
    n = tower_nodes(side=side, **kw)
    MR, lever, cosang = motion_ratio(side=side,
                                     x_axle=kw.get("x_axle", 1050.0),
                                     track_mm=kw.get("track_mm", 1250.0),
                                     axle_z=kw.get("axle_z", 225.0))
    F_w = corner_load(m_total_kg, dyn)
    F_s = F_w / MR                                   # 스프링 축력 [N]
    F = F_s * n["u"]                                 # 상단 마운트에 가해지는 힘
    E = np.stack([(f - n["p0"]) / np.linalg.norm(f - n["p0"]) for f in n["feet"]], axis=1)
    N = np.linalg.solve(E, -F)                       # 다리 축력(+인장 / -압축)
    legs = []
    for i, (f, tp) in enumerate(zip(n["feet"], n["tops"])):
        s_i = LEGA_SEC if i == 0 else sec
        A, I, Z = _sec_props(s_i)
        Ln = float(np.linalg.norm(f - tp))
        sig = abs(N[i]) / A
        Pcr = math.pi ** 2 * PLA_E * I / Ln ** 2     # 오일러(양단 핀, 보수)
        legs.append(dict(name="ABC"[i], N=float(N[i]), L=Ln, sigma=sig, sec=s_i,
                         A=A, I=I, Z=Z, SF_yield=PLA_BEND / sig,
                         SF_buckle=(Pcr / abs(N[i]) if N[i] < 0 else float("inf"))))
    A0, I0, Z0 = _sec_props(sec)
    # 상단 판재: 다리 절점 오프셋의 국부 굽힘. 스트럿 관통구(Ø32)를 뺀 순폭이 지배.
    w_net = n["plate_w"] - 32.0
    Zp = w_net * n["plate_t"] ** 2 / 6.0
    sig_p = F_s * n["node_off"] / Zp
    return dict(F_w=F_w, F_s=F_s, MR=MR, lever=lever, cos=cosang, legs=legs,
                A=A0, I=I0, plate_sigma=sig_p, plate_SF=PLA_BEND / sig_p,
                plate_w_net=w_net, nodes=n)


def shock_tower(side=1, x_axle=1050.0, track_mm=1250.0, axle_z=225.0,
                x_cross=900.0, cross_top_z=265.0, cross_w=CROSS_SEC[0],
                cross_h=CROSS_SEC[1],
                pad_t=FOOT_STRAP["pad_t"], x_saddle=790.0, saddle_top_z=273.0,
                plate=TOWER_PLATE, sec=TOWER_SEC):
    """스트럿 상단 마운트 -> 프레임 하중경로(3다리 PLA 각관 트러스 + 상단 PLA 판재).

    A: 전축 크로스(x=900) 아웃보드 발, B: 같은 크로스 인보드 발,
    C: 척추 새들(x=790) 후방 브레이스 -> 전후 모멘트 반력.
    발판은 크로스 프로파일을 상면-전/후면-하면까지 감싸는 U스트랩(J1) + 하면 슬롯
    전단 키(X 정지), 좌우 자기평형 Y타이 + 페데스탈 + 척추 하면 슬롯 전단 키(J2)."""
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
    for i, (f, tp) in enumerate(zip(n["feet"], n["tops"])):
        if i == 0:
            kink = np.array([f[0], f[1], LEGA_KINK_Z])
            parts.append(_tube(f, kink, LEGA_SEC, label="PLA_tower_leg_A"))
            parts.append(_tube(kink, tp, LEGA_SEC, label="PLA_tower_leg_A"))
        else:
            parts.append(_tube(f, tp, sec, label=f"PLA_tower_leg_{'ABC'[i]}"))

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
    tie = bd.Pos((sg["x_t0"] + sg["x_t1"]) / 2, side * (y0 + y1) / 2,
                 sg["z_bot"] - yt["t"] / 2) * \
        bd.Box(yt["w"], y1 - y0, yt["t"])
    # 페데스탈: Y타이 상면(z_bot) -> 척추 하면(z_cross_bot) 을 solid 로 채운다.
    # (종전 강재판에선 가느다란 탭 하나로 20mm 를 세웠으나 PLA 로는 뿌리굽힘 파탄)
    tie = tie + bd.Pos((sg["x_t0"] + sg["x_t1"]) / 2,
                       side * (yt["y_in"] + yt["ped_y"] / 2),
                       (sg["z_bot"] + sg["z_cross_bot"]) / 2) * \
        bd.Box(yt["w"], yt["ped_y"], sg["ped_h"])
    tie = tie + bd.Pos((sg["x_t0"] + sg["x_t1"]) / 2, side * SPINE_SLOT_CY,
                       (sg["z_cross_bot"] + sg["z_key_top"]) / 2) * \
        bd.Box(sg["key_len"], yt["key_w"], yt["key_d"])   # 척추 하면 슬롯 전단 키(Y 정지)
    tie.label = "PLA_tower_ytie"
    parts.append(tie)

    fc = n["feet"][2]                                 # 새들 위 브레이스 발판
    padc = bd.Pos(fc[0], fc[1], saddle_top_z + 4.0) * bd.Box(60, 60, 8)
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
    P = abs(rep["legs"][0]["N"])                      # 레그A 축력(압축)
    A, I, Z = _sec_props(LEGA_SEC)
    sig = P / A + P * e / Z
    SF = PLA_BEND / sig
    w = LEGA_SEC[0]
    print(f"[레그A 수직스텁 PLA {w:.0f}x{LEGA_SEC[1]:.0f} 중실] 발 x={f[0]:.0f}(후면 웹 "
          f"중심) 킥크 z={LEGA_KINK_Z:.0f} 편심 e={e:.1f}mm P={P:.0f}N")
    print(f"  sig = P/A + P e/Z = {P:.0f}/{A:.0f} + {P:.0f}x{e:.1f}/{Z:.0f} "
          f"= {sig:.2f}MPa -> SF {SF:.2f}" + ("" if SF >= SF_MIN else "  [!] SF<2"))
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
        sf_i = PLA_BEND / s_i if s_i > 0 else float("inf")
        SF_pad = min(SF_pad, sf_i)
        print(f"  발판{nm} 캔틸레버(지지선 x={s0:.0f}, 돌출 {ov_i:.0f}mm 등분포, "
              f"P={Pi:.0f}N): M={M_i:.0f}N.mm Z={Z_pad:.0f}mm3 -> {s_i:.2f}MPa "
              f"SF {sf_i:.2f}" + ("" if sf_i >= SF_MIN else "  [!] SF<2"))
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
        if lbl in ("PLA_LCA", "PLA_UCA"):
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


def strap_closure_report(axle_z=225.0, x_axle=1050.0, track_mm=1250.0, x_cross=900.0):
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
                "STEEL_rack_mount", "METAL_rack_housing", "PLA_floorpan"):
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


def park_sizing(m_total_kg=DESIGN_MASS_KG, wheel_r_mm=225.0, n_wheel=2):
    """주차 브레이크(PLA 드럼 + PLA 밴드) 사이징. 정지 유지 전용 -> 소산에너지 0.

    요구:  T_hold = m g sin(atan(grade)) x r_wheel / n_wheel
    밴드:  캡스턴식  T1/T2 = exp(mu theta),  F_fric = T1 (1 - 1/exp(mu theta))
           T_hold = F_fric x r_drum   ->  T1 = T_hold / (r_drum (1-e^-mu.theta))
    """
    P = PARK
    ang = math.atan(P["grade"])
    F_slope = m_total_kg * 9.81 * math.sin(ang)
    T_hold = F_slope * (wheel_r_mm / 1000.0) / n_wheel        # N.m per wheel
    th = math.radians(P["wrap_deg"])
    ratio = math.exp(TPU_MU_BAND * th)
    r_d = P["drum_od"] / 2000.0                               # m
    T1 = T_hold / (r_d * (1.0 - 1.0 / ratio))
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
    return dict(ang_deg=math.degrees(ang), F_slope=F_slope, T_hold=T_hold,
                ratio=ratio, T1=T1, sig_band=sig_band, SF_band=PLA_BEND / sig_band,
                tau_drum=tau_drum, SF_drum=PLA_SHEAR / tau_drum,
                tau_web=tau_web, SF_web=PLA_SHEAR / tau_web,
                p_lining=F_fric / A_lin, F_fric=F_fric)


def _park_brake(x, y_c, z, side):
    """PLA 주차 드럼 + PLA 밴드 + 앵커. 축 = 휠 축(Y)."""
    P = PARK
    ro, ri = P["drum_od"] / 2.0, P["drum_od"] / 2.0 - P["drum_t"]
    shell = bd.Cylinder(ro, P["drum_w"]) - bd.Cylinder(ri, P["drum_w"] + 2)
    web = bd.Pos(0, 0, -P["drum_w"] / 2 + P["web_t"] / 2) * \
        (bd.Cylinder(ri, P["web_t"]) - bd.Cylinder(HUB_R - 6, P["web_t"] + 2))
    drum = bd.Pos(x, y_c, z) * (bd.Rot(90, 0, 0) * (shell + web))
    drum.label = "PLA_park_drum"

    bi = ro + 0.5
    bo = bi + P["band_t"]
    ring = bd.Cylinder(bo, P["band_w"]) - bd.Cylinder(bi, P["band_w"] + 2)
    ring = ring - bd.Pos(bo / 2, bo / 2, 0) * bd.Box(bo, bo, P["band_w"] + 2)
    band = bd.Pos(x, y_c, z) * (bd.Rot(90, 0, 0) * ring)
    band.label = "PLA_park_band"

    anc = bd.Pos(x - 18, y_c, z + bo + 12) * bd.Box(40, P["band_w"] + 12, 24)
    anc.label = "PLA_park_anchor"
    return [drum, band, anc]


def front_corner(side=1, x_axle=1050.0, track_mm=1250.0, axle_z=225.0, rotor_dia=None,
                 tower=True, x_cross=900.0, cross_top_z=265.0, x_saddle=790.0,
                 saddle_top_z=273.0):
    """전륜 코너 1개(전 PLA/TPU). rotor_dia 인자는 마찰브레이크 삭제로 무시된다
    (구 호출부 하위호환용으로만 남긴다)."""
    y = side * track_mm / 2                            # 바퀴중심 Y
    yi = side * 120.0                                  # 인보드(섀시측) Y
    parts = []
    p_low, p_up = strut_axis(side, x_axle, track_mm, axle_z)       # 단일 진실원천

    # --- 볼조인트 위치(암<->너클) = 킹핀축 양단 (단일 진실원천) ---
    _lo, _up = bj_points(side, x_axle, track_mm, axle_z)
    lo_bj = tuple(_lo)                                 # 하부(바깥·아래)
    up_bj = tuple(_up)                                 # 상부(안쪽·위)

    # --- 하부 A암(PLA 판재): 전후 피벗 -> 하부 볼조인트 ---
    # 등강도 삼각판: 팁하중에서 sigma = F_w/(k t^2), k = base/(6 x height) -> 두께 지배
    parts += _tri_wishbone((x_axle + 155, yi, axle_z - 52),
                           (x_axle - 155, yi, axle_z - 52),
                           lo_bj, thick=LCA_T, bush_r=LCA_BUSH_R,
                           bush_len=LCA_BUSH_L, ball_r=LCA_BALL_R,
                           label="PLA_LCA")
    # --- 상부 A암(PLA 판재) ---
    # 스트럿이 상암 평면을 통과한다 -> 판재에 관통 클리어런스(외통 OD + 4mm/측)
    r_hole = STRUT["tube_id"] / 2 + STRUT["tube_t"] + 4.0
    co_hole = _orient_z_to(p_low, p_up - p_low) * bd.Pos(0, 0, 0) * \
        bd.Cylinder(r_hole, 900)
    parts += _tri_wishbone((x_axle + 118, yi - side * 22, axle_z + 90),
                           (x_axle - 118, yi - side * 22, axle_z + 90),
                           up_bj, thick=UCA_T, bush_r=UCA_BUSH_R,
                           bush_len=UCA_BUSH_L, ball_r=UCA_BALL_R,
                           label="PLA_UCA", cut=co_hole)

    # --- 너클/업라이트 (하<->상 볼조인트를 잇는 PLA 가공체) ---
    parts.append(_upright(x_axle, y - side * 92, axle_z - 92, axle_z + 100, side))

    # --- TPU 블록 스프링 스트럿: 하암 판재 위 지점 -> 상부 프레임 마운트 ---
    parts += _strut(tuple(p_low), tuple(p_up))

    # --- 스핀들(PLA, 허브축 Y) + 허브 (COTS 6008 볼베어링 2개가 이 시트에 앉는다) ---
    parts += _rod((x_axle, y - side * 45, axle_z), (x_axle, y + side * 55, axle_z),
                  SPINDLE_R, "PLA_spindle")
    hub = bd.Pos(x_axle, y, axle_z) * (bd.Rot(90, 0, 0) *
          (bd.Cylinder(HUB_R, HUB_W) - bd.Cylinder(SPINDLE_R, HUB_W + 4)))
    hub.label = "PLA_knuckle_hub"; parts.append(hub)

    # --- 주차 브레이크(PLA 드럼 + 밴드). 마찰 로터/캘리퍼/브래킷은 삭제됐다 ---
    parts += _park_brake(x_axle, y - side * 30, axle_z, side)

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
                                 saddle_top_z=saddle_top_z))

    g = bd.Compound(children=[p for p in parts if p is not None])
    g.label = f"front_corner_{'R' if side > 0 else 'L'}"
    return g


# ===================== 사이징 리포트 (공식 -> 수치 -> SF) =======================
def corner_sizing(side=1, x_axle=1050.0, track_mm=1250.0, axle_z=225.0):
    """코너 부재별 PLA 사이징: (부재, 하중케이스, 공식, sigma, allow, SF) 목록."""
    F_w = corner_load()
    F_y = MU_TIRE * F_w                       # 횡(코너링) - 트랙션 캡 mu 0.75
    F_x = LONG_G * F_w                        # 전후(전륜 비구동·비제동 -> 범프/구름)
    F_res = math.hypot(F_w, F_y)              # 볼조인트 합력
    rows = []

    # ---- 하암 LCA : 등강도 삼각판 (팁 F_w) ----
    base, height = 310.0, 425.0               # 피벗간 X스팬 / 피벗선->볼조인트 Y거리
    k = base / (6.0 * height)                 # Z(s) = k s t^2  (s = 팁으로부터 거리)
    sig = F_w / (k * LCA_T ** 2)
    rows.append(("하암 LCA 판 t%.0f" % LCA_T, "수직 F_w=%.0fN 팁하중" % F_w,
                 "sig=F/(k t^2), k=base/(6H)=%.4f" % k, sig, PLA_BEND))
    # 인플레인(횡/전후)은 판 폭이 워낙 커서 무해 - 수치로 남긴다
    Z_in = LCA_T * base ** 2 / 6.0
    rows.append(("하암 LCA 인플레인", "전후 F_x=%.0fN @ %.0fmm" % (F_x, height),
                 "sig=F_x H/(t b^2/6)", F_x * height / Z_in, PLA_BEND))
    # 볼조인트 컵 면압(미끄럼 접촉)
    rows.append(("하암 볼조인트 R%.0f" % LCA_BALL_R, "합력 %.0fN" % F_res,
                 "p=F/(pi r^2) 투영면적", F_res / (math.pi * LCA_BALL_R ** 2),
                 PLA_BEAR_SLIDE))
    # 부싱 면압 (피벗반력: 수직평형 + 전후 커플의 큰 쪽)
    F_sv = F_w * height / (height - 185.0)    # 스프링 픽업(y=360)에서의 수직반력
    F_piv = abs(F_sv - F_w) / 2.0
    F_cpl = F_x * height / base
    F_bush = math.hypot(F_piv, F_cpl)
    rows.append(("하암 부싱 Ø%.0fxL%.0f" % (2 * PIVOT_BOLT_R, LCA_BUSH_L),
                 "피벗반력 %.0fN" % F_bush, "p=F/(d L) 투영면적",
                 F_bush / (2 * PIVOT_BOLT_R * LCA_BUSH_L), PLA_BEAR_SLIDE))

    # ---- 상암 UCA : 스트럿 관통구 순단면이 지배 ----
    d_bj = 170.0                              # 상/하 볼조인트 Z 간격
    h_lo = 147.0                              # 접지면 -> 하부 볼조인트 Z
    F_uca = F_y * h_lo / d_bj                 # 캠버커플 -> 상암 인플레인 축력
    V_uca = 0.25 * F_w                        # 가정: 킹핀오프셋/범프 비대칭 유입분
    b_u, h_u = 236.0, 342.0
    r_hole = STRUT["tube_id"] / 2 + STRUT["tube_t"] + 4.0
    s_hole = 156.0                            # 볼조인트 -> 관통구 중심 거리
    b_at = b_u * s_hole / h_u                 # 그 위치의 판 폭
    b_net = b_at - 2 * r_hole
    Z_net = b_net * UCA_T ** 2 / 6.0
    rows.append(("상암 UCA 판 t%.0f" % UCA_T,
                 "수직 %.0fN(가정 0.25F_w) @ 관통구" % V_uca,
                 "sig=V s/(b_net t^2/6), b_net=%.1fmm" % b_net,
                 V_uca * s_hole / Z_net, PLA_BEND))
    rows.append(("상암 UCA 순단면 축력", "인플레인 %.0fN(캠버커플)" % F_uca,
                 "sig=F/(b_net t)", F_uca / (b_net * UCA_T), PLA_BEND))
    rows.append(("상암 볼조인트 R%.0f" % UCA_BALL_R, "%.0fN" % F_uca,
                 "p=F/(pi r^2)", F_uca / (math.pi * UCA_BALL_R ** 2), PLA_BEAR_SLIDE))

    # ---- 스핀들 (PLA 중실 원봉) ----
    a_sp = 55.0
    M_sp = F_res * a_sp
    d_sp = 2 * SPINDLE_R
    rows.append(("스핀들 Ø%.0f" % d_sp, "합력 %.0fN x %.0fmm" % (F_res, a_sp),
                 "sig=32M/(pi d^3)", 32 * M_sp / (math.pi * d_sp ** 3), PLA_BEND))
    rows.append(("스핀들 전단", "%.0fN" % F_res, "tau=4V/(3A) 원단면",
                 4 * F_res / (3 * math.pi * SPINDLE_R ** 2), PLA_SHEAR))
    rows.append(("베어링 시트(6008 Ø40x15)", "%.0fN" % F_res, "p=F/(d B) COTS 강 베어링",
                 F_res / (40.0 * 15.0), PLA_BEAR_SLIDE))

    # ---- 업라이트 ----
    Z_up = 64.0 * 58.0 ** 2 / 6.0
    rows.append(("업라이트 64x58", "합력 %.0fN x 50mm" % F_res, "sig=M/(w h^2/6)",
                 F_res * 50.0 / Z_up, PLA_BEND))

    # ---- 조향 (타이로드 좌굴 / 조향암 굽힘) ----
    from ev.subsystems3d import rack_mount_report
    F_tie = rack_mount_report()["F_tie"]
    hp = steer_hardpoints(side, x_axle, track_mm, axle_z)
    L_tie = hp["tie_len"]
    r_t = STEER_GEOM["rod_r"]
    I_t = math.pi * r_t ** 4 / 4.0
    Pcr = math.pi ** 2 * PLA_E * I_t / L_tie ** 2
    # 좌굴은 응력이 아니라 하중 비교다 -> sigma/allow 칸에 '하중'을 넣고 단위를 명시한다
    # (의미 없는 응력값을 sigma 칸에 넣지 않는다).
    rows.append(("타이로드 Ø%.0f 좌굴[N]" % (2 * r_t),
                 "축력 %.0fN L%.0fmm I=%.0fmm4" % (F_tie, L_tie, I_t),
                 "Pcr=pi^2 E I/L^2, SF=Pcr/F", F_tie, Pcr))
    rows.append(("타이로드 축응력", "%.0fN" % F_tie, "sig=F/(pi r^2)",
                 F_tie / (math.pi * r_t ** 2), PLA_BEND))
    Z_arm = STEER_GEOM["arm_t"] * STEER_GEOM["arm_h"] ** 2 / 6.0
    rows.append(("조향암 %.0fx%.0f" % (STEER_GEOM["arm_h"], STEER_GEOM["arm_t"]),
                 "%.0fN x 팔 %.0fmm" % (F_tie, STEER_GEOM["arm_len"]),
                 "sig=M/(t h^2/6)", F_tie * STEER_GEOM["arm_len"] / Z_arm, PLA_BEND))
    rows.append(("조향 볼조인트 R%.0f" % STEER_GEOM["ball_r"], "%.0fN" % F_tie,
                 "p=F/(pi r^2)", F_tie / (math.pi * STEER_GEOM["ball_r"] ** 2),
                 PLA_BEAR_SLIDE))
    return rows, dict(F_w=F_w, F_y=F_y, F_x=F_x, F_res=F_res, F_tie=F_tie)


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


def sizing_report():
    """전 PLA/TPU 재사이징의 공식-수치-SF 를 한 번에 출력. 반환: 실패 목록."""
    fails = []
    line = "=" * 78
    print(line)
    print("  전륜 코너 전(全) PLA/TPU 재사이징 - 공식 / 수치 / SF   (결정 1 + 결정 2)")
    print(line)
    print("  설계질량 %.0fkg x %.1fg / 4 = 코너 동하중 %.0f N   (종전 337kg -> 1653N)"
          % (DESIGN_MASS_KG, DYN, corner_load()))
    print("  PLA 허용: 굽힘/인장 %.1f  전단 %.1f  면압(정적) %.1f  면압(미끄럼) %.1f MPa"
          % (PLA_BEND, PLA_SHEAR, PLA_COMP, PLA_BEAR_SLIDE))
    print("  PLA E = %.0f MPa (좌굴 지배 부재의 근거) / TPU 95A sig %.1fMPa @ eps %.2f"
          % (PLA_E, TPU_SIG, TPU_EPS))
    print("  * 17.0MPa 는 '연속하중(크리프) 허용'이다. 2g 동하중에 그대로 걸었으므로")
    print("    아래 SF 는 이중으로 보수적이다(정직한 천장: 실물 크리프 시험 없음).")

    rows, L = corner_sizing()
    print("-" * 78)
    print("  %-26s%-26s%9s%9s%7s"
          % ("부재", "공식", "수요", "허용", "SF"))
    print("  %s" % ("(단위: 라벨에 [N] 표시가 없으면 MPa)"))
    print("-" * 78)
    for name, case, formula, sig, allow in rows:
        sf = allow / sig if sig > 0 else float("inf")
        flag = "" if sf >= SF_MIN else "  [!]"
        print("  %-26s%-26s%9.2f%9.1f%7.2f%s" % (name[:25], formula[:25], sig, allow,
                                                 sf, flag))
        print("      %s" % case)
        if sf < SF_MIN:
            fails.append("%s SF %.2f" % (name, sf))
    print("  하중 케이스: 수직 %.0fN / 횡 %.0fN(mu %.2f) / 전후 %.0fN(%.2fg) / "
          "볼조인트 합력 %.0fN" % (L["F_w"], L["F_y"], MU_TIRE, L["F_x"], LONG_G,
                              L["F_res"]))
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
    for nm, sig, allow, sf in (("밴드 인장", pb["sig_band"], PLA_BEND, pb["SF_band"]),
                               ("드럼 원통 전단", pb["tau_drum"], PLA_SHEAR, pb["SF_drum"]),
                               ("드럼 웹 전단", pb["tau_web"], PLA_SHEAR, pb["SF_web"])):
        print("    %-16s %6.2f MPa / 허용 %.1f -> SF %6.2f%s"
              % (nm, sig, allow, sf, "" if sf >= SF_MIN else "  [!]"))
        if sf < SF_MIN:
            fails.append("주차브레이크 %s SF %.2f" % (nm, sf))
    print("    라이닝 평균 면압 %.3f MPa (정지 유지 전용 -> 소산에너지 0, Tg 무관)"
          % pb["p_lining"])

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
    print(f"[다리 단면] PLA 항복 {PLA_BEND:.1f}MPa  E {PLA_E:.0f}MPa")
    for lg in r["legs"]:
        kind = "인장" if lg["N"] > 0 else "압축"
        sb = "-" if lg["SF_buckle"] == float("inf") else f"{lg['SF_buckle']:.0f}"
        w, h, t = lg["sec"]
        print(f"  다리{lg['name']}: {w:.0f}x{h:.0f}x{t:.0f} A={lg['A']:.0f}mm2 "
              f"축력 {lg['N']:+7.0f}N({kind}) L {lg['L']:5.1f}mm "
              f"응력 {lg['sigma']:5.2f}MPa SF {lg['SF_yield']:5.2f} 좌굴SF {sb}")
        if lg["SF_yield"] < SF_MIN:
            fails.append(f"타워 다리{lg['name']} SF {lg['SF_yield']:.2f}")
    print(f"  상단판재 {n['plate_w']:.0f}x{n['plate_t']:.0f}t (관통구 Ø32 제외 순폭 "
          f"{r['plate_w_net']:.0f}): 절점오프셋 {n['node_off']:.0f}mm "
          f"국부굽힘 {r['plate_sigma']:.2f}MPa SF {r['plate_SF']:.2f}")
    if r["plate_SF"] < SF_MIN:
        fails.append(f"타워 판재 SF {r['plate_SF']:.2f}")
    sg = strap_geom()
    print(f"  조인트 수요(joints.py J1/J2가 상세): 다리B 인장 "
          f"{max(l['N'] for l in r['legs']):.0f}N -> U스트랩 하면 면베어링 "
          f"{sg['brg_w']:.0f}x{sg['strap_w']:.0f}mm2 + 하면슬롯 전단 키(X), "
          f"Y분력은 Y타이 -> 페데스탈 -> 척추 하면슬롯 전단 키")

    # --- 조향 링크 폐합(이중모델링 제거 검증) ---
    from ev.subsystems3d import steering_rack, rack_layout
    h = steer_hardpoints(+1)
    print("-" * 78)
    print(f"[조향 하드포인트 단일화] 조향축@z{h['z_arm']:.0f} {fmt(h['kp'])} "
          f"-> 너클볼 {fmt(h['ball'])} -> 랙 로드엔드 {fmt(h['rod_end'])}")
    print(f"  조향암 {STEER_GEOM['arm_len']:.0f}mm, 인보드각 {h['arm_deg']:.2f}deg "
          f"(100%애커만 기하각 {h['ack_deg']:.2f} {STEER_GEOM['arm_detune_deg']:+.1f} 디튠), "
          f"타이로드 {h['tie_len']:.1f}mm")
    off = bd.Pos(1050.0 + STEER_GEOM["rack_dx"], 0, 225.0 + STEER_GEOM["rack_dz"])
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

    # --- 질량 ---
    tot, agg = corner_mass(+1)
    print("-" * 78)
    print("  코너 1개 실물질량 %.2f kg (전축 2코너 %.2f kg)  ["
          % (tot, 2 * tot) + " ".join("%s %.2f" % (k, v) for k, v in sorted(agg.items()))
          + " ]")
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
