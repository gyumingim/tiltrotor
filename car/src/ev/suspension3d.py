"""기능형 전륜 서스펜션+조향 코너 3D (build123d) -> STEP.

더블위시본을 '진짜 단조/판재 코너'처럼: 상/하 A암은 삼각 판재(부싱+볼조인트),
너클/업라이트는 챔퍼 가공체, 코일오버는 실제 나선 스프링+댐퍼(퍼치·아이렛),
스핀들/허브 + 브레이크 로터·캘리퍼 + 조향암/타이로드(양단 볼조인트). 지오메트리 실제 정렬.
정직: 하중·안전부(암/스핀들/타이로드/스프링/로터/캘리퍼)는 금속. 벌키 업라이트만 PLA.
좌표: 전축 x, 트랙 ±half, 바퀴중심 z=axle_z. side=+1(우)/-1(좌).
"""
from __future__ import annotations
import math
import numpy as np
import build123d as bd


STEEL_YIELD = 250.0        # MPa 구조용강 S275/SS400 항복 하한(문헌라벨)
STEEL_E = 210000.0         # MPa
TOWER_SEC = (30.0, 30.0, 2.0)   # 쇼크타워 다리: 각강관 30x30x2 (w, h, t)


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
    caps=(True,False): p1측만 구를 만든다(상대 부재가 이미 볼을 갖고 있을 때 —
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

    # 나선 스프링 (원 스윕) — 퍼치 사이에 밀착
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

    # 하단 클레비스 아이렛(하암에 볼트) — 볼트축 X
    lo_eye = bd.Pos(*a) * (bd.Rot(0, 90, 0) *
                           (bd.Cylinder(14, 22) - bd.Cylinder(6, 24)))
    lo_eye.label = "STEEL_mount"; parts.append(lo_eye)
    # 상단 톱햇 마운트(프레임) — 로드가 꽂히는 캡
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
                x_cross=900.0, cross_top_z=265.0, cross_w=40.0, cross_h=80.0,
                pad_t=10.0, x_saddle=790.0, saddle_top_z=273.0,
                plate=(130.0, 130.0, 12.0), sec=TOWER_SEC):
    """코일오버 상단 마운트 -> 프레임 하중경로(3다리 강관 트러스 + 상단 판재).

    A: 전축 크로스(x=900) 아웃보드 발, B: 같은 크로스 인보드 발,
    C: 척추 새들(x=790) 후방 브레이스 -> 전후 모멘트(355Nm) 반력.
    발판은 크로스 프로파일 전/후면을 감싸는 C형 클램프(전단 볼트 -> T너트 인발 회피)."""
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
    for i, (f, tp) in enumerate(zip(n["feet"], n["tops"])):
        parts.append(_tube(f, tp, sec, label=f"STEEL_tower_leg_{'ABC'[i]}"))
    for i in (0, 1):                                  # 크로스멤버 C형 클램프 발판
        fy = n["feet"][i][1]
        pad = bd.Pos(x_cross, fy, cross_top_z + pad_t / 2) * bd.Box(cross_w, 70, pad_t)
        for sx in (+1, -1):                           # 전/후면 감싸는 전단 플랜지
            fl = bd.Pos(x_cross + sx * (cross_w / 2 + 3), fy,
                        cross_top_z - cross_h * 0.375) * bd.Box(6, 70, cross_h * 0.75)
            pad = pad + fl
        pad.label = "STEEL_tower_foot"
        parts.append(pad)
    fc = n["feet"][2]                                 # 새들 위 브레이스 발판
    padc = bd.Pos(fc[0], fc[1], saddle_top_z + 4.0) * bd.Box(60, 60, 8)
    padc.label = "STEEL_brace_foot"
    parts.append(padc)

    g = bd.Compound(children=parts)
    g.label = f"shock_tower_{'R' if side > 0 else 'L'}"
    return g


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
    print(f"  조인트 요구하중(항목6 정밀해석 대상): 다리B 인장 "
          f"{max(l['N'] for l in r['legs']):.0f}N -> 발판 C클램프 전단볼트 4개 "
          f"{max(l['N'] for l in r['legs'])/4:.0f}N/볼트")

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
    render(front_corner(+1), "car/outputs/suspension_render.png", az=52, el=18,
           title="Front corner + shock tower (load path to frame)")
    print("-> car/outputs/front_suspension.step, suspension_render.png")
