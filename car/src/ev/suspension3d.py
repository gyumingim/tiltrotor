"""기능형 전륜 서스펜션+조향 코너 3D (build123d) -> STEP.

더블위시본을 '진짜 단조/판재 코너'처럼: 상/하 A암은 삼각 판재(부싱+볼조인트),
너클/업라이트는 챔퍼 가공체, 코일오버는 실제 나선 스프링+댐퍼(퍼치·아이렛),
스핀들/허브 + 브레이크 로터·캘리퍼 + 조향암/타이로드(양단 볼조인트). 지오메트리 실제 정렬.
정직: 하중·안전부(암/스핀들/타이로드/스프링/로터/캘리퍼)는 금속. 벌키 업라이트만 PLA.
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


STEEL_YIELD = 250.0        # MPa 구조용강 S275/SS400 항복 하한(문헌라벨)
STEEL_E = 210000.0         # MPa
TOWER_SEC = (30.0, 30.0, 2.0)   # 쇼크타워 다리: 각강관 30x30x2 (w, h, t)
# 레그A 도글레그(타이로드 간섭수정): 뿌리 -X 오프셋 수직스텁 + 킥크 -> 편심굽힘을 40x40x3 이 받음
LEGA_DX = 30.0                  # 뿌리/킥크 x = x_cross - 30 (스윕 최악 로드 x=906.8 서 축간 36.8mm)
LEGA_KINK_Z = 335.0             # 킥크 높이(로드 평면 z~285 이탈 가속)
LEGA_SEC = (40.0, 40.0, 3.0)    # 레그A 전용 각강관(편심 M=P*e 대응)
CROSS_SEC = (PROFILES[CROSS_PROFILE]["w"], PROFILES[CROSS_PROFILE]["h"])   # 40 x 80

# ---- T슬롯 홈 치수 (frame3d.profile_face 의 Rectangle(8,12) 슬롯홈) -----------
# frame3d 는 이 값을 상수로 노출하지 않고 함수 안 리터럴로 갖고 있다(그 파일은 본
# 세션 소유가 아니라 상수화하지 않았다). 여기 재선언한 값이 실제 홈과 일치하는지는
# strap_closure_report() 의 솔리드 실측(스트랩 키 vs AL 간섭 0 + 접촉거리 0)이
# 감시한다 - 값이 틀리면 키가 AL 솔리드를 파고들어 간섭>0 으로 즉시 드러난다.
SLOT_W, SLOT_D = 8.0, 6.0        # 홈 폭 / 부재 안쪽 유효 깊이
# 척추 8080 하면 홈 중심 |Y|: frame3d 는 cy = -w/2 + 20 + i*40 (nx=2 -> -20, +20)
SPINE_SLOT_CY = SPINE_HALF_W - 20.0

# ---- J1/J2 조인트 폐합 지오메트리 (2026-07-30, joints.py handoff) -------------
# J1 (SF 0.69): 발판 C클램프가 다리B 인장 10.4kN(수직 8.7kN)을 '전/후면 T슬롯
#   볼트의 전단 = 립 베어링'으로 받고 있었다. 립 베어링 4xM8 = 7040N 이라 볼트를
#   어떻게 조합해도 SF2 가 안 나온다(joints.py 진단).
#   -> C클램프를 크로스 '하면'까지 감싸는 U스트랩으로 바꾼다. 수직 인상은 하면
#      면베어링(= 프로파일 측벽 압축)이 받고, 볼트는 클램프(위치유지)로 격하된다.
#      추가로 하판 상면에 크로스 하면 T슬롯(축 Y)에 물리는 전단 키를 세워 X분력
#      5.4kN 도 마찰/볼트가 아닌 립 베어링(구조적 정지)으로 받는다.
# J2 (SF 0.78): 발A 의 Y분력 3.1kN 은 크로스 T슬롯(축 Y)과 '평행' -> 마찰뿐.
#   -> 좌우 타워의 Y하중은 미러 대칭이라 합이 0(자기평형)이다. 같은 측 발 A/B 를
#      Y타이 바로 묶으면 측당 순분력 1.1kN 만 남고, 그것을 '척추 하면 T슬롯
#      (축 X = Y하중과 직교)'의 전단 키로 넘긴다. 새들 타이(J3, SF 3.17)와 동일 처방.
# 배치 제약(전부 솔리드 실측으로 확인 - strap_closure_report):
#   * 하암(LCA) 인보드 부싱이 x 877~913, y +-(105~135), z 158~188 을 점유한다
#     -> Y타이 바는 x 844~872 (크로스 후면 밖)으로 물러선다. 실측 최소거리 3.32mm.
#   * 하암 판재 앞날은 y=215 에서 x=930 -> U스트랩 전면 웹(x 920~926)과 3.6mm 이격.
#   * 랙 마운트 웹이 x 872~880, z>=186 -> Y타이 상면 z=177 로 그 아래를 지난다.
#   * 타이로드가 발A 발판 위 2.28mm 를 지난다(종전과 동일 - 발판 상단은 안 건드렸다).
# 조립순서(형상이 실제로 조립 가능한가): U스트랩은 모든 단면이 Y프리즘이므로
#   크로스 단부(y=+-500)에서 Y로 끼운다(하면 키도 축 Y 홈이라 같이 미끄러진다).
#   Y타이는 그 뒤 스트랩 하면에 볼트(2xM8/발)로 랩 체결하고, 척추 키는 축 X 홈이라
#   후방에서 X로 밀어넣는다.
FOOT_STRAP = dict(fl_t=6.0,      # 전/후면 웹(플랜지) 두께 [mm]
                  bot_t=8.0,     # 하면 스트랩 판 두께 (강성 = 압력 재분배 전제)
                  pad_w=70.0,    # 발판/스트랩 Y폭
                  aft=30.0,      # 하판이 크로스 후면 밖으로 뻗는 길이(Y타이 랩면)
                  key_w=7.0,     # 하면 슬롯 전단 키 폭(홈 8 - 사방 0.5 간극)
                  key_d=5.0)     # 키 물림 깊이(홈 유효깊이 6 중 5)
YTIE = dict(t=8.0,               # Y타이 바 두께 [mm]
            w=28.0,             # Y타이 바 X폭 (x 844~872, LCA 부싱 x877 회피)
            key_w=7.0, key_d=5.0,   # 척추 하면 슬롯 전단 키
            key_inset=1.0,       # 키 X 양끝 인셋
            y_in=14.0,           # 바 인보드 끝 |Y| (좌우 바 28mm 이격)
            n_bolt_foot=2)       # 발판 랩 볼트 수(측당 발마다)


FILLET_R = 3.0                   # 프로파일 외곽 라운드 (frame3d.profile_face: fillet r=3)


def strap_geom(x_cross=900.0, cross_top_z=265.0, cross_w=CROSS_SEC[0],
               cross_h=CROSS_SEC[1]):
    """U스트랩/Y타이 파생좌표 + 유효 베어링 치수 단일 진실원천.

    소비자: shock_tower(형상), strap_closure_report(실측검증), joints.py(J1/J2 용량).
    어떤 수치도 두 파일에서 계산하지 않는다(E 지침)."""
    sw, yt = FOOT_STRAP, YTIE
    z_cross_bot = cross_top_z - cross_h              # 크로스 하면 = 척추 하면 (185)
    z_bot = z_cross_bot - sw["bot_t"]                # 스트랩 하판 하면 (177) = Y타이 상면
    x_r, x_f = x_cross - cross_w / 2.0, x_cross + cross_w / 2.0      # 후면 880 / 전면 920
    x_b1 = x_f + sw["fl_t"]                          # 하판 전단 (926)
    x_b0 = x_r - sw["fl_t"] - sw["aft"]              # 하판 후단 (844) = Y타이 후단
    return dict(z_cross_bot=z_cross_bot, z_bot=z_bot, x_r=x_r, x_f=x_f,
                x_b0=x_b0, x_b1=x_b1, x_t0=x_b0, x_t1=x_b0 + yt["w"],
                z_key_top=z_cross_bot + yt["key_d"],
                # 하면 순접촉 폭: 외곽 라운드 2개 + 하면 슬롯홈을 뺀 실접촉
                brg_w=cross_w - 2 * FILLET_R - SLOT_W,
                # 전/후면 순접촉 높이: 라운드 2개 + 그 면의 슬롯홈 2줄(각 SLOT_W 높이)
                face_h=cross_h - 2 * FILLET_R - 2 * SLOT_W,
                key_len=yt["w"] - 2 * yt["key_inset"],
                strap_w=sw["pad_w"])


def _orient_z_to(a, d, x_dir=None):
    """원점에서 +Z로 만든 물체를, 점 a에서 방향 d를 향하도록 놓는 Location.

    [2026-07-30 결함수정] 종전 구현 `Pos(a)*Rot(0, 90-pitch, yaw)` 는 틀렸다.
    build123d의 Rot(X,Y,Z)는 Z회전을 먼저 적용(Rx.Ry.Rz)하므로 yaw가 pitch보다
    먼저 먹어 결과 방향이 d가 아니라 'XZ평면으로 기울어진' 벡터가 된다(실측:
    d=(-0.043,-0.447,0.894) 요구 -> 실제 (0.449,0,0.894), Y성분 소실).
    이 때문에 코일오버 상단 마운트가 설계 하드포인트(1025,205,475)가 아니라
    (1194,360,472) 허공에 놓여 있었고, 모든 _rod(피치0)는 Y/사선 대신 +X를
    향하고 있었다. 오일러 순서 의존을 없애려 Plane(z_dir=)로 직접 지정한다."""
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


def _tri_wishbone(p_in1, p_in2, p_out, thick, bush_r, bush_len, ball_r,
                  label="STEEL_arm", cut=None):
    """삼각 판재형 위시본: 두 인보드 피벗(부싱) -> 아웃보드 볼조인트(구).
    cut: 판재에서 빼낼 솔리드(코일오버 관통 클리어런스 등)."""
    parts = []
    face = bd.Face(bd.Wire(bd.Polyline(p_in1, p_in2, p_out, close=True)))
    plate = bd.extrude(face, amount=thick / 2, both=True)
    if cut is not None:
        plate = plate - cut
    plate.label = label
    parts.append(plate)
    # 인보드 부싱 (전후 X축)
    for p in (p_in1, p_in2):
        b = bd.Pos(*p) * (bd.Rot(0, 90, 0) *
                          (bd.Cylinder(bush_r, bush_len) -
                           bd.Cylinder(bush_r * 0.45, bush_len + 2)))
        b.label = label
        parts.append(b)
    # 아웃보드 볼조인트
    bj = bd.Pos(*p_out) * bd.Sphere(ball_r)
    bj.label = label
    parts.append(bj)
    return parts


def _coilover(p_low, p_up, label="STEEL_coilover"):
    """실제 나선 스프링 + 이단 댐퍼(바디/로드) + 상하 퍼치 + 마운트."""
    parts = []
    a, b = np.array(p_low, float), np.array(p_up, float)
    L = float(np.linalg.norm(b - a))
    u = (b - a) / L
    loc = _orient_z_to(p_low, u)                      # 로컬 +Z = 스프링 축

    def place(zc, obj):
        return loc * bd.Pos(0, 0, zc) * obj

    # 댐퍼: 하부 바디(굵음) + 상부 로드(가늘음, 상단 마운트까지 관통)
    body = place(0.28 * L, bd.Cylinder(15, 0.52 * L))
    body.label = "STEEL_damper"; parts.append(body)
    rod = place(0.75 * L, bd.Cylinder(10, 0.58 * L))
    rod.label = "STEEL_damper_rod"; parts.append(rod)

    # 나선 스프링 (원 스윕) - 퍼치 사이에 밀착
    h = 0.72 * L
    path = bd.Helix(pitch=h / 9.5, height=h, radius=24)
    prof = bd.Plane(origin=path @ 0, z_dir=path % 0) * bd.Circle(4.6)
    coil = bd.sweep(prof, path=path)
    coil = loc * bd.Pos(0, 0, 0.13 * L) * coil
    coil.label = "STEEL_spring"; parts.append(coil)

    # 스프링 퍼치 (상/하 원판)
    for zc in (0.11 * L, 0.87 * L):
        perch = place(zc, bd.Cylinder(30, 6))
        perch.label = "STEEL_perch"; parts.append(perch)

    # 하단 클레비스 아이렛(하암에 볼트) - 볼트축 X
    lo_eye = bd.Pos(*a) * (bd.Rot(0, 90, 0) *
                           (bd.Cylinder(14, 22) - bd.Cylinder(6, 24)))
    lo_eye.label = "STEEL_mount"; parts.append(lo_eye)
    # 상단 톱햇 마운트(프레임) - 로드가 꽂히는 캡
    top = place(0.99 * L, bd.Cylinder(30, 12))
    top.label = "STEEL_mount"; parts.append(top)
    return parts


# ===================== 조향 하드포인트 단일 진실원천 (B4 후속) =====================
# 종전에는 같은 조향 링크가 3곳에 다른 좌표로 선언돼 있었다(이중모델링):
#   suspension3d.front_corner : 조향암 + 타이로드 + '랙 스터브'(중복 부재), 인보드
#                               볼을 (940, ±60, 205)로 찍었다.
#   subsystems3d.steering_rack: 실제 랙의 로드엔드 (855, ±499, 287).
#   steering_kin              : 솔버가 KP/암/랙점을 또 하드코딩.
# 실측 결과 서스펜션의 타이로드 인보드 볼과 실제 랙 로드엔드가 123mm 떨어져 있었다
# (즉 3D상 링크가 닫히지 않았다). 아래 STEER_GEOM + steer_hardpoints()가 유일한
# 선언이고, 세 소비자가 전부 이것만 읽는다.
#
# 값 선정 근거(수치는 steering_kin.report()가 재생성):
#  - rack_dx/dz : B4에서 크로스멤버(x880~920, z185~265)와 하암을 피해 확정된 랙 축.
#  - arm_dz=+60 : 조향암 볼 z=285 = 랙 z=287. 타이로드가 상/하암의 순간중심(IC,
#                 정적 (y,z)=(-2036,305))을 겨냥하게 하는 높이 -> 범프스티어 1차항 0.
#                 z를 20씩 낮추면 ±50mm 범프에서 토각이 ~1.5deg씩 커진다(실측).
#  - rod_end_y=220 : 타이로드를 최대한 '횡방향'으로(길이 302mm). 랙을 넓히면(로드엔드
#                 바깥) 타이로드가 전후방향이 되어 랙 병진 전달률과 범프스티어가 동시에
#                 악화된다(y=380에서 토각 5deg 이상). 반대로 좁히면 마운트 이어/피니언
#                 하우징이 하우징 위에 못 앉는다 -> 패키징 한계값.
#  - arm_len=120 : 종전 96mm는 조향게인 과도(inner 40deg에 랙 43mm) 소견이 있었다.
#                 120mm로 40deg에 62mm -> 게인 완화 + 범프스티어 감도(ΔL/(La·sin))도 감소.
#  - arm_detune_deg=-8 : 킹핀->후축중심 지향각(=100% 애커만 기하각, 실측 14.03deg)에서
#                 8deg 되돌림. 이 랙 위치에서 기하각 그대로면 115% 과애커만이 된다.
#                 -8deg 에서 실사용역 평균 77.6%, 록에서 정확히 100% (30~100% 밴드).
STEER_GEOM = dict(
    rack_dx=-195.0,        # 랙 축 X = x_axle + rack_dx  (=855)  -> assembly.STEER_DX
    rack_dz=+62.0,         # 랙 축 Z = axle_z + rack_dz  (=287)  -> assembly.STEER_DZ
    rod_end_y=220.0,       # 랙 로드엔드(=타이로드 인보드 볼) 중심 |Y|, 중립
    rack_travel=65.0,      # 편측 랙 병진 한계(스토퍼). inner 40deg = 62mm
    arm_len=120.0,         # 조향축 -> 조향암 볼 (조향암 평면 투영 길이)
    arm_dz=+60.0,          # 조향암 평면 Z = axle_z + arm_dz (=285)
    arm_detune_deg=-8.0,   # 100% 애커만 기하각에서의 디튠(+ = 더 인보드)
    ball_r=11.0,           # 볼조인트(로드엔드) 반경
    rod_r=8.0,             # 타이로드 봉 반경
    arm_r=10.0,            # 조향암 봉 반경
)


def bj_points(side=1, x_axle=1050.0, track_mm=1250.0, axle_z=225.0):
    """너클 볼조인트(=킹핀축 양단) 단일 진실원천: (하부, 상부). front_corner와
    steer_hardpoints가 이것만 쓴다. suspension_kin.hardpoints()의 (Y,Z)와 동일값
    (steering_kin.report()가 두 선언의 일치를 수치로 감시한다)."""
    y = side * track_mm / 2.0
    lo = np.array([x_axle, y - side * 80.0, axle_z - 78.0])
    up = np.array([x_axle, y - side * 105.0, axle_z + 92.0])
    return lo, up


def steer_hardpoints(side=1, x_axle=1050.0, track_mm=1250.0, axle_z=225.0):
    """조향 링크 하드포인트(차량좌표 3D). 소비자: front_corner(조향암·타이로드),
    subsystems3d.steering_rack(로드엔드/랙 길이), steering_kin(애커만 솔버).

    kp      : 조향축(킹핀축) 위, 조향암 평면 높이의 점 = 조향암 뿌리
    ball    : 너클측 타이로드 볼 (조향암 끝)
    rod_end : 랙측 타이로드 볼 = 랙 로드엔드 중심 (중립)
    ack_deg : 킹핀->후축중심 지향각(100% 애커만 기하각). 차량좌표에서 후축중심은
              (-x_axle, 0) 이므로 종거리는 2*x_axle.
    """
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


def coilover_axis(side=1, x_axle=1050.0, track_mm=1250.0, axle_z=225.0):
    """코일오버 하드포인트 단일 진실원천: (하단 아이 p_low, 상단 아이 p_up).
    front_corner(코일오버 생성)와 shock_tower(상단 마운트 구조)가 이것만 쓴다."""
    y = side * track_mm / 2.0
    yi = side * 120.0
    p_low = np.array([x_axle - 10.0, y - side * 265.0, axle_z - 60.0])
    p_up = np.array([x_axle - 25.0, yi + side * 85.0, axle_z + 250.0])
    return p_low, p_up


def motion_ratio(side=1, x_axle=1050.0, track_mm=1250.0, axle_z=225.0):
    """코일오버 모션비(휠 변위 -> 스프링 축 변위). 하암 평면투영 레버비 x cos(경사).
    LCA: 인보드 피벗 y=+-120, 볼조인트 y=+-(track/2-80), 코일오버 하단 y=+-(track/2-265)."""
    p_low, p_up = coilover_axis(side, x_axle, track_mm, axle_z)
    y_piv = 120.0
    y_bj = track_mm / 2.0 - 80.0
    y_sh = track_mm / 2.0 - 265.0
    lever = (y_sh - y_piv) / (y_bj - y_piv)          # 평면 레버비
    u = (p_up - p_low) / np.linalg.norm(p_up - p_low)
    return lever * abs(u[2]), lever, float(u[2])     # MR, 레버비, cos(경사)


def _tube(p1, p2, sec=TOWER_SEC, label="STEEL_tube", x_dir=None):
    """p1->p2 중공 각강관(양단 개방). sec=(w,h,t)."""
    a, b = np.array(p1, float), np.array(p2, float)
    L = float(np.linalg.norm(b - a))
    w, h, t = sec
    box = bd.Box(w, h, L) - bd.Box(w - 2 * t, h - 2 * t, L + 2)
    obj = _orient_z_to(a, b - a, x_dir) * bd.Pos(0, 0, L / 2) * box
    obj.label = label
    return obj


def _plate_frame(origin, u):
    """상단 마운트 판재 로컬 프레임: 로컬 z=u(코일오버 축), x=e1(대략 -X), y=e2."""
    u = np.array(u, float); u = u / np.linalg.norm(u)
    e1 = np.cross(u, np.array([0.0, 0.0, 1.0]))
    e1 = e1 / np.linalg.norm(e1)
    if e1[0] > 0:                                    # e1은 항상 차량 -X 쪽을 보게 고정
        e1 = -e1
    e2 = np.cross(u, e1)
    return e1, e2


def tower_nodes(side=1, x_axle=1050.0, track_mm=1250.0, axle_z=225.0,
                x_cross=900.0, cross_top_z=265.0, pad_t=10.0,
                x_saddle=790.0, saddle_top_z=273.0, saddle_pad_t=8.0,
                saddle_foot_y=55.0, foot_y=(460.0, 250.0), node_off=50.0,
                plate_t=12.0, plate_w=130.0, hat_half=6.0):
    """쇼크타워 절점 기하(단일 진실원천). 반환 dict:
      p0   : 상단 판재 하면 중심(= 코일오버 톱햇 상면 접촉점)
      feet : 3다리 발 좌표 [A(크로스 아웃보드), B(크로스 인보드), C(척추 새들)]
      tops : 각 다리의 판재측 절점(판재 하면에서 node_off 만큼 벌린 위치)
      u    : 코일오버 축 단위벡터"""
    p_low, p_up = coilover_axis(side, x_axle, track_mm, axle_z)
    d = p_up - p_low
    L = float(np.linalg.norm(d))
    u = d / L
    # 톱햇(=상단 아이) 마운트는 축 0.99L 위치의 두께 12 원판 -> 그 상면에 판재가 앉는다
    p0 = p_low + (0.99 * L + hat_half) * u
    e1, e2 = _plate_frame(p0, u)
    e_out = e2 if np.dot(e2, [0.0, side, 0.0]) > 0 else -e2      # 판면 내 아웃보드 방향
    e_aft = e1                                                   # 판면 내 후방(-X) 방향
    feet = [np.array([x_cross, side * foot_y[0], cross_top_z + pad_t]),
            np.array([x_cross, side * foot_y[1], cross_top_z + pad_t]),
            np.array([x_saddle, side * saddle_foot_y, saddle_top_z + saddle_pad_t])]
    tops = [p0 + node_off * e_out, p0 - node_off * e_out, p0 + node_off * e_aft]
    return dict(p0=p0, feet=feet, tops=tops, u=u, L=L, p_low=p_low, p_up=p_up,
                e1=e1, e2=e2, plate_t=plate_t, plate_w=plate_w, node_off=node_off)


def tower_report(side=1, m_total_kg=337.0, dyn=2.0, sec=TOWER_SEC, **kw):
    """쇼크타워 3다리 트러스 강도(공식): 절점 평형 -> 다리 축력 -> 항복/좌굴 SF.

    하중: 코너 동하중 F_w = m g dyn/4 를 모션비로 스프링축 하중으로 환산
    (가상일: F_s = F_w / MR). 3다리를 p0에 동심 집중으로 이상화(다리 절점 오프셋
    node_off 는 판재가 국부모멘트로 받음 -> 판재 굽힘으로 별도 확인)."""
    n = tower_nodes(side=side, **kw)
    MR, lever, cosang = motion_ratio(side=side,
                                     x_axle=kw.get("x_axle", 1050.0),
                                     track_mm=kw.get("track_mm", 1250.0),
                                     axle_z=kw.get("axle_z", 225.0))
    F_w = m_total_kg * 9.81 * dyn / 4.0
    F_s = F_w / MR                                   # 스프링 축력 [N]
    F = F_s * n["u"]                                 # 상단 마운트에 가해지는 힘
    E = np.stack([(f - n["p0"]) / np.linalg.norm(f - n["p0"]) for f in n["feet"]], axis=1)
    N = np.linalg.solve(E, -F)                       # 다리 축력(+인장 / -압축)
    w, h, t = sec
    A = w * h - (w - 2 * t) * (h - 2 * t)
    I = (w * h ** 3 - (w - 2 * t) * (h - 2 * t) ** 3) / 12.0
    legs = []
    for i, (f, tp) in enumerate(zip(n["feet"], n["tops"])):
        Ln = float(np.linalg.norm(f - tp))
        sig = abs(N[i]) / A
        Pcr = math.pi ** 2 * STEEL_E * I / Ln ** 2   # 오일러(양단 핀, 보수)
        legs.append(dict(name="ABC"[i], N=float(N[i]), L=Ln, sigma=sig,
                         SF_yield=STEEL_YIELD / sig,
                         SF_buckle=(Pcr / abs(N[i]) if N[i] < 0 else float("inf"))))
    Zp = n["plate_w"] * n["plate_t"] ** 2 / 6.0      # 상단 판재 굽힘(폭 x 두께^2/6)
    sig_p = F_s * n["node_off"] / Zp
    return dict(F_w=F_w, F_s=F_s, MR=MR, lever=lever, cos=cosang, legs=legs,
                A=A, I=I, plate_sigma=sig_p, plate_SF=STEEL_YIELD / sig_p,
                nodes=n)


def shock_tower(side=1, x_axle=1050.0, track_mm=1250.0, axle_z=225.0,
                x_cross=900.0, cross_top_z=265.0, cross_w=CROSS_SEC[0],
                cross_h=CROSS_SEC[1],
                pad_t=10.0, x_saddle=790.0, saddle_top_z=273.0,
                plate=(130.0, 130.0, 12.0), sec=TOWER_SEC):
    """코일오버 상단 마운트 -> 프레임 하중경로(3다리 강관 트러스 + 상단 판재).

    A: 전축 크로스(x=900) 아웃보드 발, B: 같은 크로스 인보드 발,
    C: 척추 새들(x=790) 후방 브레이스 -> 전후 모멘트(355Nm) 반력.
    발판은 크로스 프로파일을 상면-전/후면-하면까지 감싸는 U스트랩(J1) + 하면 슬롯
    전단 키(X 정지), 좌우 자기평형 Y타이 + 척추 하면 슬롯 전단 키(J2)."""
    n = tower_nodes(side=side, x_axle=x_axle, track_mm=track_mm, axle_z=axle_z,
                    x_cross=x_cross, cross_top_z=cross_top_z, pad_t=pad_t,
                    x_saddle=x_saddle, saddle_top_z=saddle_top_z,
                    plate_t=plate[2], plate_w=plate[0])
    parts = []
    u, p0, e1, e2 = n["u"], n["p0"], n["e1"], n["e2"]

    # --- 상단 마운트 판재(코일오버 축에 수직, 댐퍼로드 관통구 Ø32) ---
    slab = bd.Box(plate[0], plate[1], plate[2]) - bd.Cylinder(16.0, plate[2] + 40)
    top = _orient_z_to(p0, u, x_dir=e1) * bd.Pos(0, 0, plate[2] / 2) * slab
    top.label = "STEEL_tower_plate"
    parts.append(top)

    # --- 다리 3개 + 발판 ---
    # 레그A 도글레그(간섭수정): 타이로드가 발판 위 z~285 를 x~917 로 스치므로(직선 레그와
    # 축간 6.5mm 간섭) 뿌리를 -X 14mm 수직 스텁(z275~310)으로 세우고 킥크에서 상판으로.
    # 편심(직선 하중선 이탈 ~47mm) 굽힘 M=P*e 를 받도록 레그A만 40x40x3 (아래 combined
    # stress 출력은 strap_closure_report 에서).
    for i, (f, tp) in enumerate(zip(n["feet"], n["tops"])):
        if i == 0:
            kink = np.array([x_cross - LEGA_DX, f[1], LEGA_KINK_Z])
            root = np.array([x_cross - LEGA_DX, f[1], f[2]])
            parts.append(_tube(root, kink, LEGA_SEC, label="STEEL_tower_leg_A"))
            parts.append(_tube(kink, tp, LEGA_SEC, label="STEEL_tower_leg_A"))
        else:
            parts.append(_tube(f, tp, sec, label=f"STEEL_tower_leg_{'ABC'[i]}"))
    # --- J1: 크로스멤버 U스트랩 발판 (상면 발판 + 전/후면 웹 + 하면 스트랩 + 전단 키) ---
    sg = strap_geom(x_cross=x_cross, cross_top_z=cross_top_z, cross_w=cross_w,
                    cross_h=cross_h)
    sw = FOOT_STRAP
    for i in (0, 1):
        fy = n["feet"][i][1]
        # 발A(i==0)는 도글레그 스텁(x_cross-LEGA_DX)까지 -X로 확장(전면 웹 위에 얹힘)
        pw_x = cross_w + (LEGA_DX if i == 0 else 0.0)
        pad = bd.Pos(x_cross - (LEGA_DX / 2 if i == 0 else 0.0), fy,
                     cross_top_z + pad_t / 2) * \
            bd.Box(pw_x, sw["pad_w"], pad_t)                     # 상면 발판(하중 유입)
        for sx in (+1, -1):                           # 전/후면 감싸는 웹(X 면베어링)
            pad = pad + bd.Pos(x_cross + sx * (cross_w + sw["fl_t"]) / 2, fy,
                               (sg["z_bot"] + cross_top_z) / 2) * \
                bd.Box(sw["fl_t"], sw["pad_w"], cross_top_z - sg["z_bot"])
        pad = pad + bd.Pos((sg["x_b0"] + sg["x_b1"]) / 2, fy,
                           sg["z_cross_bot"] - sw["bot_t"] / 2) * \
            bd.Box(sg["x_b1"] - sg["x_b0"], sw["pad_w"], sw["bot_t"])  # 하면 스트랩 판
        pad = pad + bd.Pos(x_cross, fy, sg["z_cross_bot"] + sw["key_d"] / 2) * \
            bd.Box(sw["key_w"], sw["pad_w"], sw["key_d"])        # 하면 슬롯 전단 키(X 정지)
        pad.label = "STEEL_tower_foot"
        parts.append(pad)

    # --- J2: Y타이 (발A/발B 를 묶고 순 Y분력을 척추 하면 슬롯 전단 키로 넘긴다) ---
    yt = YTIE
    y0, y1 = yt["y_in"], abs(n["feet"][0][1]) + sw["pad_w"] / 2.0     # 14 ~ 495
    tie = bd.Pos((sg["x_t0"] + sg["x_t1"]) / 2, side * (y0 + y1) / 2,
                 sg["z_bot"] - yt["t"] / 2) * \
        bd.Box(yt["w"], y1 - y0, yt["t"])
    tie = tie + bd.Pos((sg["x_t0"] + sg["x_t1"]) / 2, side * SPINE_SLOT_CY,
                       (sg["z_bot"] + sg["z_key_top"]) / 2) * \
        bd.Box(sg["key_len"], yt["key_w"],
               sg["z_key_top"] - sg["z_bot"])         # 척추 하면 슬롯 전단 키(Y 정지)
    tie.label = "STEEL_tower_ytie"
    parts.append(tie)

    fc = n["feet"][2]                                 # 새들 위 브레이스 발판
    padc = bd.Pos(fc[0], fc[1], saddle_top_z + 4.0) * bd.Box(60, 60, 8)
    padc.label = "STEEL_brace_foot"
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

NEW_STRAP = ("STEEL_tower_foot", "STEEL_tower_ytie")
# 타워 자신의 용접 부재(다리/판재/브레이스 발판)는 발판과 '겹쳐서 용접'되는 것이
# 정상이므로 간섭검사 상대에서 제외한다(assembly.NEW_LABELS 와 같은 취급).
TOWER_OWN = ("STEEL_tower_", "STEEL_brace_foot")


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
    """도글레그 레그A: (1) 편심 결합응력 SF (2) 조향 스윕 전체의 타이로드 클리어런스.
    간섭수정(레그A x 타이로드 2663mm3)의 수치 게이트. 사진 아님, 숫자."""
    n = tower_nodes(side=side)
    f, tp = np.array(n["feet"][0]), np.array(n["tops"][0])
    root = np.array([900.0 - LEGA_DX, f[1], f[2]])
    kink = np.array([900.0 - LEGA_DX, f[1], LEGA_KINK_Z])
    # (1) 편심: 킥크가 직선 하중선(foot->top)에서 벗어난 수직거리 e -> M = P*e
    d = tp - f
    e = float(np.linalg.norm(np.cross(kink - f, d)) / np.linalg.norm(d))
    rep = tower_report(side=side)
    P = abs(rep["legs"][0]["N"])                      # 레그A 축력(압축)
    w, h, t = LEGA_SEC
    A = w * h - (w - 2 * t) * (h - 2 * t)
    Z = (w * h ** 3 - (w - 2 * t) * (h - 2 * t) ** 3) / (12.0 * h / 2.0)
    sig = P / A + P * e / Z
    SF = STEEL_YIELD / sig
    print(f"[레그A 도글레그] 스텁 x={root[0]:.0f} 킥크 z={LEGA_KINK_Z:.0f} "
          f"편심 e={e:.0f}mm P={P:.0f}N -> 결합응력 {sig:.1f}MPa SF {SF:.2f}"
          + ("" if SF >= 2.0 else "  [!] SF<2"))
    # (2) 타이로드 스윕: 랙 +-70mm 전 구간에서 로드축-레그축 거리 - (로드r8+관반폭)
    from ev import steering_kin as SKN                # 지연 import(순환 회피)
    g = SKN.geom(side)
    h3 = steer_hardpoints(side)
    zb, ze = float(h3["ball"][2]), float(h3["rod_end"][2])
    worst = 1e9
    for disp in range(-70, 71, 5):
        r = SKN.solve_wheel(g, float(disp))
        if r is None:
            continue
        _, ball_xy = r
        ball = np.array([ball_xy[0], ball_xy[1], zb])
        rod_end = np.array([g["rack0"][0], g["rack0"][1] + disp, ze])
        for s0, s1, half in ((root, kink, w / 2.0), (kink, tp, w / 2.0)):
            clr = _seg_dist(s0, s1, ball, rod_end) - 8.0 - half
            worst = min(worst, clr)
    print(f"  타이로드 스윕(랙 +-70, 5mm 스텝) 최소 클리어런스 {worst:.1f}mm"
          + ("" if worst >= 5.0 else "  [!] <5mm"))
    return dict(SF=SF, clearance=worst)


def strap_closure_report(axle_z=225.0, x_axle=1050.0, track_mm=1250.0):
    """J1/J2 신설 스트랩의 하중경로 폐합 + 비간섭을 솔리드 실측으로 확인.

    프레임/랙/바퀴를 assembly.py 와 같은 변환으로 세우고
      (a) U스트랩 하판이 크로스 '하면'에 접촉(거리 0.000) + 간섭 0  <- J1 면베어링 성립
      (b) 하면 전단 키(축Y홈) / 척추 하면 전단 키(축X홈)가 홈 안에 물림
          (간섭 0 = 홈 안에 있다는 증거, 거리 = 실측 측벽 간극, 물림깊이 key_d)
      (c) 신설부재 vs 바퀴·암·랙·차체·프레임 boolean = 0 mm3
    를 수치로 낸다. 반환: 실패 목록."""
    from ev.frame3d import build_frame
    from ev.subsystems3d import steering_rack
    from ev.powertrain3d import wheel
    from ev.bodyshell3d import build_body

    sg = strap_geom(cross_top_z=axle_z + 40.0)
    nd = tower_nodes(side=+1, x_axle=x_axle, track_mm=track_mm, axle_z=axle_z)
    x_cross, y_fB = float(nd["feet"][1][0]), float(nd["feet"][1][1])   # 발B 실제 절점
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
                (sg["z_bot"] + sg["z_key_top"]) / 2) *
         bd.Box(sg["key_len"], YTIE["key_w"], sg["z_key_top"] - sg["z_bot"]),
         al8080, (SLOT_W - YTIE["key_w"]) / 2),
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
          "키 물림 %0.0f mm(홈 %0.0f)"
          % (sg["brg_w"], sg["strap_w"], sg["brg_w"] * sg["strap_w"], sg["face_h"],
             FOOT_STRAP["key_d"], SLOT_D))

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
    for key in ("STEEL_LCA", "STEEL_UCA", "STEEL_tie_rod", "TIRE", "RIM",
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


def front_corner(side=1, x_axle=1050.0, track_mm=1250.0, axle_z=225.0, rotor_dia=220.0,
                 tower=True, x_cross=900.0, cross_top_z=265.0, x_saddle=790.0,
                 saddle_top_z=273.0):
    y = side * track_mm / 2                            # 바퀴중심 Y
    yi = side * 120.0                                  # 인보드(섀시측) Y
    parts = []
    p_low, p_up = coilover_axis(side, x_axle, track_mm, axle_z)   # 단일 진실원천

    # --- 볼조인트 위치(암<->너클) = 킹핀축 양단 (단일 진실원천) ---
    _lo, _up = bj_points(side, x_axle, track_mm, axle_z)
    lo_bj = tuple(_lo)                                 # 하부(바깥·아래)
    up_bj = tuple(_up)                                 # 상부(안쪽·위)

    # --- 하부 A암(큼): 전후 피벗 -> 하부 볼조인트 (P7 최적화: 피벗Z -72->-52) ---
    parts += _tri_wishbone((x_axle + 155, yi, axle_z - 52),
                           (x_axle - 155, yi, axle_z - 52),
                           lo_bj, thick=18, bush_r=15, bush_len=36, ball_r=16,
                           label="STEEL_LCA")
    # --- 상부 A암(작음) (P7 최적화: 피벗 Y +18->-22, Z +100->+90 -> 캠버게인 -0.022, RC 72mm) ---
    # 코일오버가 상암 평면을 통과한다 -> 판재에 관통 클리어런스(Ø68, 스프링 외경 57.2+11)
    co_hole = _orient_z_to(p_low, p_up - p_low) * bd.Pos(0, 0, 0) * bd.Cylinder(34, 900)
    parts += _tri_wishbone((x_axle + 118, yi - side * 22, axle_z + 90),
                           (x_axle - 118, yi - side * 22, axle_z + 90),
                           up_bj, thick=14, bush_r=12, bush_len=30, ball_r=13,
                           label="STEEL_UCA", cut=co_hole)

    # --- 너클/업라이트 (하<->상 볼조인트를 잇는 가공체) ---
    parts.append(_upright(x_axle, y - side * 92, axle_z - 92, axle_z + 100, side))

    # --- 코일오버: 하암 판재 위 지점 -> 상부 프레임 마운트 ---
    parts += _coilover(tuple(p_low), tuple(p_up))

    # --- 스핀들(허브축 Y) + 허브 ---
    parts += _rod((x_axle, y - side * 45, axle_z), (x_axle, y + side * 55, axle_z),
                  17, "STEEL_spindle")
    hub = bd.Pos(x_axle, y, axle_z) * (bd.Rot(90, 0, 0) *
          (bd.Cylinder(40, 42) - bd.Cylinder(17, 46)))
    hub.label = "STEEL_hub"; parts.append(hub)

    # --- 브레이크 로터 + 캘리퍼 ---
    rotor = bd.Pos(x_axle, y - side * 30, axle_z) * (bd.Rot(90, 0, 0) *
             (bd.Cylinder(rotor_dia / 2, 7) - bd.Cylinder(42, 9)))
    rotor.label = "STEEL_rotor"; parts.append(rotor)
    cal = bd.Pos(x_axle - rotor_dia / 2 + 14, y - side * 30, axle_z + rotor_dia / 2 - 16) * \
        bd.Box(48, 40, 62)
    cal.label = "METAL_caliper"; parts.append(cal)
    # X9 결함 구현: 캘리퍼-업라이트 사이 금속 브래킷(PLA 직결 금지 - 로터 열소킹 Tg57C 초과).
    brk = bd.Pos(x_axle - rotor_dia / 2 + 30, y - side * 66, axle_z + rotor_dia / 2 - 16) * \
        bd.Box(60, 22, 46)
    brk.label = "STEEL_caliper_bracket"; parts.append(brk)

    # --- 조향암 + 타이로드 (하드포인트는 STEER_GEOM/steer_hardpoints가 유일 선언) ---
    # 종전엔 여기서 조향암·타이로드에 더해 '랙 스터브'까지 만들어(=랙 이중모델링)
    # 실제 랙(subsystems3d)의 로드엔드와 123mm 어긋난 지점을 겨냥했다. 스터브 삭제,
    # 타이로드 인보드 끝을 실제 로드엔드 좌표에 물린다(폐합거리 0).
    # 인보드 볼(구)은 랙이 METAL_rod_end 로 이미 갖고 있으므로 여기선 만들지 않는다.
    h = steer_hardpoints(side, x_axle, track_mm, axle_z)
    parts += _rod(tuple(h["kp"]), tuple(h["ball"]), STEER_GEOM["arm_r"], "STEEL_steer_arm")
    parts += _rod(tuple(h["ball"]), tuple(h["rod_end"]), STEER_GEOM["rod_r"],
                  "STEEL_tie_rod", cap=STEER_GEOM["ball_r"], caps=(True, False))

    # --- B4: 코일오버 상단 마운트 -> 프레임 하중경로(쇼크타워) ---
    if tower:
        parts.append(shock_tower(side, x_axle, track_mm, axle_z, x_cross=x_cross,
                                 cross_top_z=cross_top_z, x_saddle=x_saddle,
                                 saddle_top_z=saddle_top_z))

    g = bd.Compound(children=[p for p in parts if p is not None])
    g.label = f"front_corner_{'R' if side > 0 else 'L'}"
    return g


if __name__ == "__main__":
    import os, sys
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from ev.render import render
    comp = bd.Compound(children=[front_corner(+1), front_corner(-1)])
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/front_suspension.step")

    # --- B4 쇼크타워: 하드포인트 + 3다리 트러스 강도(공식) ---
    r = tower_report(side=+1)
    n = r["nodes"]
    fmt = lambda p: "(" + ", ".join(f"{float(v):.1f}" for v in p) + ")"
    print(f"[코일오버 축] 하단 {fmt(n['p_low'])} -> 상단 {fmt(n['p_up'])} "
          f"길이 {n['L']:.1f}mm")
    print(f"  판재 하면 중심 p0 = {fmt(n['p0'])} (톱햇 상면 접촉)")
    for i, (f, t) in enumerate(zip(n["feet"], n["tops"])):
        print(f"  다리{'ABC'[i]}: 발 {fmt(f)} -> 판재절점 {fmt(t)}")
    print(f"[하중] 코너 동하중 {r['F_w']:.0f}N (337kg x2g /4) . 모션비 MR={r['MR']:.3f} "
          f"(레버 {r['lever']:.3f} x cos {r['cos']:.3f}) -> 스프링축 {r['F_s']:.0f}N")
    w, h, t = TOWER_SEC
    print(f"[다리 {w:.0f}x{h:.0f}x{t:.0f} 각강관 A={r['A']:.0f}mm2] 항복 {STEEL_YIELD:.0f}MPa")
    for lg in r["legs"]:
        kind = "인장" if lg["N"] > 0 else "압축"
        sb = "-" if lg["SF_buckle"] == float("inf") else f"{lg['SF_buckle']:.0f}"
        print(f"  다리{lg['name']}: 축력 {lg['N']:+8.0f}N({kind}) L {lg['L']:5.1f}mm "
              f"응력 {lg['sigma']:5.1f}MPa SF {lg['SF_yield']:5.2f} 좌굴SF {sb}")
    print(f"  상단판재 {n['plate_w']:.0f}x{n['plate_t']:.0f}t: 절점오프셋 "
          f"{n['node_off']:.0f}mm 국부굽힘 {r['plate_sigma']:.1f}MPa SF {r['plate_SF']:.2f}")
    sg = strap_geom()
    print(f"  조인트 수요(joints.py J1/J2가 상세): 다리B 인장 "
          f"{max(l['N'] for l in r['legs']):.0f}N -> U스트랩 하면 면베어링 "
          f"{sg['brg_w']:.0f}x{sg['strap_w']:.0f}mm2 + 하면슬롯 전단 키(X), "
          f"Y분력은 Y타이 -> 척추 하면슬롯 전단 키")

    # --- 조향 링크 폐합(이중모델링 제거 검증): 서스펜션이 찍은 타이로드 인보드 볼이
    #     실제 랙(subsystems3d)의 로드엔드 구 중심과 일치하는가. 솔리드 실측 비교. ---
    from ev.subsystems3d import steering_rack, rack_layout
    h = steer_hardpoints(+1)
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
    L = rack_layout()
    print(f"  랙 로드엔드 실측(솔리드 bbox중심) {fmt(ctr)} -> 폐합거리 {dcl:.3f} mm "
          f"({'OK <1mm' if dcl < 1.0 else '[!] 1mm 초과'})")
    print(f"  랙 하드웨어 유도: 바 {L['bar_len']:.0f}mm / 하우징 {L['housing_len']:.0f}mm "
          f"/ 이어 y±{L['ear_y']:.0f} / 피니언 y{L['pinion_y']:.0f} "
          f"(로드엔드 y±{STEER_GEOM['rod_end_y']:.0f}, 스토퍼 ±{STEER_GEOM['rack_travel']:.0f})")
    sol = comp.solids()
    print("solids:", len(sol), "vols>0:", all(s.volume > 0 for s in sol))

    # --- 레그A 도글레그: 편심 결합응력 + 타이로드 스윕 클리어런스 (간섭수정 게이트) ---
    lega_dogleg_report()

    # --- J1/J2 조인트 폐합: 신설 U스트랩/Y타이 실측 검증 (프레임·랙·바퀴와 함께) ---
    fails = strap_closure_report()
    render(front_corner(+1), "car/outputs/suspension_render.png", az=52, el=18,
           title="Front corner + shock tower (load path to frame)")
    print("-> car/outputs/front_suspension.step, suspension_render.png")
    if fails:
        print("[!] 스트랩 검증 실패 %d건:" % len(fails))
        for f in fails:
            print("  -", f)
    sys.exit(1 if fails else 0)
