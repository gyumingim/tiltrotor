"""[MECH-3] 콕핏 3D: 조향 칼럼 + 스티어링 휠 + 페달 어셈블리 + 시트벨트 앵커.

이 파일이 답하는 질문은 하나다 - **사람이 이 차를 물리적으로 운전할 수 있는가.**
그래서 형상보다 먼저 인체 정합을 수치로 푼다:
  (a) 힙 포인트(H점)는 시트 솔리드 **실측**에서 나온다(좌표 리터럴 금지).
  (b) 다리 2링크(대퇴 450 / 무릎~발볼 545, 합 995 ~ '발-힙 1000mm')로 페달 도달을
      풀고 무릎각이 안락대역(95~145deg)에 드는지 판정한다.
  (c) 스티어링 휠은 그 다리 포락선에서 **실측 거리**로 간섭을 확인한다(사진 금지).
  (d) 어깨-림 도달거리가 편안대역인지 확인한다.

하중 체인도 재유도하지 않는다:
  * 주차/백업 브레이크 케이블 장력 F_lever 는 suspension3d.park_mech() 가 유일 소유.
    여기서는 그 값을 받아 **페달비만** 푼다.
  * 조향 하드포인트/랙 배치는 suspension3d.STEER_GEOM 이 유일 소유.
  * 프린터 베드/여유는 gearbox_spur3d / powertrain3d 가 유일 소유.

[느슨 결합 - MECH-2 동시 재작성 대응]
랙 피니언 입력부(위치/축/D컷)는 subsystems3d 가 소유하고 지금 재작성 중이다.
pinion_input() 이 아래 순서로 찾고, 없으면 **PENDING 으로 표시**한 채 구버전
스터브 기하로 진행한다(칼럼이 통째로 죽지 않게):
    1) subsystems3d.PINION_INPUT  (권장 계약, 아래 PINION_CONTRACT 참조)
    2) subsystems3d.rack_layout() + RACK_MOUNT  (구버전 스터브에서 역산)
    3) 하드 폴백 + pending=True

Gate: PYTHONIOENCODING=utf-8 .venv/Scripts/python.exe car/src/ev/cockpit3d.py
"""
from __future__ import annotations
import math
import os
import sys

import build123d as bd

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from ev.suspension3d import (STEER_GEOM, park_mech, PLA_BEND, PLA_SHEAR, PLA_COMP,
                             PLA_SUS_BEND, PLA_SUS_COMP, PLA_E, SF_MIN,
                             TPU_ESEC, PIN_STEEL_TAU, X_AXLE_REF, AXLE_Z_REF,
                             strap_geom, FOOT_STRAP, tower_nodes, shock_tower,
                             X_CROSS_REF, CROSS_TOP_Z_REF)
from ev.gearbox_spur3d import BED, bed_fit
from ev.powertrain3d import BED_MARGIN, _hex_prism, HEX_FIT, _ceil_q

try:
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    _HAVE_DIST = True
except Exception:                                   # pragma: no cover
    _HAVE_DIST = False


# ============================ 인체 치수 (문헌 라벨) ==============================
# 한국 성인 남성 95퍼센타일 근사(Size Korea 계열 문헌값). 실측이 아니라 '라벨'이다.
ANTH = dict(
    thigh=450.0,        # 힙관절 -> 무릎관절
    shank_foot=545.0,   # 무릎관절 -> 발볼(신발 포함, 발목~발볼 in-line 근사)
    foot_len=190.0,     # 발꿈치 -> 발볼
    foot_ang=25.0,      # 페달 위 발 각도(수평 대비) [deg]
    torso=560.0,        # H점 -> 어깨관절 (등받이 리클라인 방향)
    recline=13.0,       # 등받이 리클라인 [deg] (bodyshell3d._seat 와 같은 값)
    arm_ok=(380.0, 650.0),      # 어깨 -> 그립 편안 도달 대역 [mm]
    knee_ok=(95.0, 145.0),      # 무릎각 안락 대역 [deg]
    hip_fwd=120.0,      # 시트 등받이 앞면 -> H점 전방 오프셋
    hip_up=65.0,        # 쿠션 상면 -> H점 상방 오프셋 (착좌 함몰 포함)
    thigh_r=75.0,       # 대퇴 포락 반경(간섭검사용)
    shank_r=60.0,       # 하퇴 포락 반경
)
LEG_FULL = ANTH["thigh"] + ANTH["shank_foot"]        # = 995 mm ("발~힙 ~1000")
LEG_TOL = 60.0          # 수용 다리길이 변동폭 +-(체격 분포) [mm]
CLEAR_LEG = 25.0        # 다리 포락 <-> 조향계 요구 최소 이격 [mm]

# ============================ 조종 하중 (문헌 라벨) ==============================
HAND_F = 250.0          # 한 손 최대 림 접선력 [N] (좌석 고정 상태 문헌 상한 근방)
N_HAND = 2
PEDAL_F_OK = 250.0      # 설계 페달력(편안하게 지속 가능한 한 다리) [N]
PEDAL_F_MAX = 800.0     # 구조 사이징용 남용 페달력 [N]
THROTTLE_F = 100.0      # 스로틀 페달 남용력 [N]
BELT_REQ_N = 13345.0    # FMVSS 210 앵커리지 요구하중 [N] (3000 lbf) - 문헌 라벨
CABLE_SLACK_K = 3.0     # 케이블 신장/라이닝 마모/조립 슬랙 배수 (행정 설계 여유)

# ============================ 스티어링 휠 / 칼럼 ================================
SW = dict(rim_od=300.0, rim_t=15.0, rim_w=26.0, n_spoke=3, hub_r=35.0, hub_w=40.0,
          spoke_t=14.0, n_rim=4, lap_deg=12.0)
COL = dict(wall=6.0, inter_len=220.0, mount_y=170.0, mount_sec=(80.0, 80.0, 8.0),
           mount_t=14.0, tilt_max=30.0, joint_diff_max=3.0, bearing_w=18.0,
           # [EXO-2] 마운트 스테이가 트러스 후프 튜브 **표면**에서 멈추는 간극 [mm].
           # 축까지 밀어넣으면 관통이고, 이 간극은 새들 클램프 살 두께가 메운다.
           anchor_gap=0.2)
# 중간축(하단 U조인트 <-> 상단 U조인트)은 **COTS 강 중실축**이다. 왜 PLA 가 아닌가는
# column_sizing() 이 수치로 푼다: 같은 남용토크를 받는데 PLA 로 SF2 를 채우려면 메인
# 칼럼과 같은 Ø50 이 필요하고, 그 자리는 쇼크타워 다리C 가 지나가는 좁은 회랑이라
# 들어가지 않는다(회랑 폭은 column_clearance_report 가 매 실행 실측 출력).
INTER_D_LADDER = (10.0, 12.0, 14.0, 16.0, 19.0, 20.0, 22.0, 25.0)   # COTS 환봉 계단
CLEAR_HARD = 5.0        # 칼럼 <-> 주변 하드 구조 요구 최소 이격 [mm]
# 스티어링 휠 허브 중심(차량 좌표). x/z 는 아래 두 요구가 정한 값이고 report 가
# 매 실행 **실측 거리**로 감시한다: (1) 다리 포락과 CLEAR_LEG 이상, (2) 어깨 도달
# 거리가 ANTH["arm_ok"] 안. y 는 운전석 중심선(시트 실측)에서 온다.
SW_X, SW_Z = 330.0, 940.0

# ============================ 페달 어셈블리 ====================================
# 페달 박스는 **전축 크로스멤버(AL4080, x 880~920, z 185~265) 후면**에 T슬롯으로
# 물린다. 플로어팬(x<=750, z=215)은 비구조라 하중을 받지 않는다.
# z<=260 을 지키면 타이로드 스윕(z 277~295)과 랙 하우징(z 271~303) 아래를 지난다.
PED = dict(piv_x=815.0, piv_z=226.0, arm=90.0, tilt=10.0,
           pad=(18.0, 90.0, 75.0),          # (x두께, y폭, z높이)
           y_brake=375.0, y_thr=245.0, y_margin=50.0,
           box_x=(790.0, 880.0), box_z=(200.0, 260.0), box_t=14.0,
           cross_x_back=880.0, bolt_d=8.0, n_bolt=4,
           thr_arm=80.0, thr_ret_F=35.0, thr_ret_h=34.0, thr_ret_eps=0.12,
           sensor=(38.0, 30.0, 30.0))       # COTS 홀센서/포텐셔미터 자리

# ============================ 시트벨트 앵커 ====================================
# 4점 하네스. **프린트 앵커 금지**(아래 belt_report 가 수치로 이유를 출력).
BELT = dict(bolt="M12x1.75 8.8", plate=(60.0, 40.0, 8.0),
            lap_dx=-265.0, lap_dz=0.0, lap_out_dy=285.0,
            sho_dx=-300.0, sho_dy=180.0, sho_z=760.0)

def column_mount_ref(side=1):
    """조향 칼럼 마운트의 **지지 앵커** 단일 진실원천. 반환 (x_dash, 앵커점, r, 출처).

    [EXO-2 2026-08-03] 종전 앵커는 대시 격벽 패널(PLA_dash) 상면이었다. 익소카 패널
    다이어트로 그 패널이 차에서 빠지면서 포스트가 허공에 서 있게 됐다(선언-구현 간극).
    이제 **익소카 전방 후프**(trellis3d.dash_bar_anchor = hardpoints 의 dash_cluster 와
    같은 부재)를 앵커로 쓴다. x_dash 는 여전히 '클램프를 칼럼 어디에 물릴까'만 정하는
    값이고, 대시 패널이 없어졌으므로 **후프 X 스테이션**이 그 자리를 대신한다.
    트러스가 없는 변형(exo=False)에서는 옛 대시 상면 좌표로 폴백하고 출처에 밝힌다.
    """
    ym = COL["mount_y"] * (1 if side >= 0 else -1)
    try:
        from ev.frame3d import EXO_DEFAULT
        if not EXO_DEFAULT:
            raise RuntimeError("exo off")
        from ev.trellis3d import dash_bar_anchor
        p, r = dash_bar_anchor(ym)
        return DASH_X_FALLBACK, p, r, "trellis3d.dash_bar_anchor(전방 후프)"
    except Exception:                                   # pragma: no cover
        return DASH_X_FALLBACK, (DASH_X_FALLBACK, ym, 485.0), 0.0, \
            "폴백: 구 대시 격벽 상면(트러스 없는 변형)"


# 칼럼 클램프를 칼럼축 위 어디에 물릴지를 정하는 X (구 대시 패널 중심 355 를 승계).
# 인체·칼럼 기하가 이 X 에 맞춰 검증돼 있어 앵커가 바뀌어도 유지한다.
DASH_X_FALLBACK = 355.0

_BODY_REF = {}


def body_ref():
    """차체 기준면 실측(대시 X/상면, 플로어 터널 상면). 한 번만 만들고 캐시한다."""
    if _BODY_REF:
        return _BODY_REF
    from ev.bodyshell3d import build_body
    dash = None
    z_floor = 0.0
    for ch in build_body().children:
        lbl = ch.label or ""
        if not getattr(ch, "children", None):
            b = ch.bounding_box()
            if lbl.startswith("PLA_dash"):
                dash = (b.min.X, b.max.X, b.max.Z) if dash is None else                     (min(dash[0], b.min.X), max(dash[1], b.max.X), max(dash[2], b.max.Z))
            if lbl.startswith("PLA_floorpan"):
                z_floor = max(z_floor, b.max.Z)
    if dash is None:                       # 대시 없는 변형에도 죽지 않는다
        dash = (333.0, 377.0, 485.0)
    _BODY_REF.update(dash_x0=dash[0], dash_x1=dash[1], dash_top=dash[2],
                     floor_top=z_floor or 295.0)
    return _BODY_REF


PINION_CONTRACT = (
    "subsystems3d.PINION_INPUT = dict(pos=(x,y,z) 랙 로컬, tilt_deg=<+X 앞으로 기운 "
    "각, 뒤로 기울면 음수>, d=<입력축 Ø>, flat=<D컷 깊이>, engage=<물림길이>, "
    "stub_len=<스터브 길이>)  - 이 키만 있으면 cockpit3d 는 PENDING 을 푼다.")


# ---------------------------------------------------------------- 유틸
def _n(v):
    m = math.sqrt(sum(c * c for c in v))
    return tuple(c / m for c in v)


def _sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def _add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def _mul(a, k):
    return tuple(x * k for x in a)


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def _norm(v):
    return math.sqrt(_dot(v, v))


def _ang(a, b):
    return math.degrees(math.acos(max(-1.0, min(1.0, _dot(_n(a), _n(b))))))


def _dist(a, b):
    if not _HAVE_DIST:
        return float("nan")
    d = BRepExtrema_DistShapeShape(a.wrapped, b.wrapped)
    return d.Value() if d.IsDone() else float("nan")


def _rod(p1, p2, r, label=None):
    """두 점을 잇는 원봉(캡 없음)."""
    d = _sub(p2, p1)
    L = _norm(d)
    u = _n(d)
    # +Z 를 u 로 돌리는 회전
    ax = (-u[1], u[0], 0.0)
    if _norm(ax) < 1e-9:
        rot = bd.Rot(0, 0, 0) if u[2] > 0 else bd.Rot(180, 0, 0)
    else:
        a = math.degrees(math.acos(max(-1.0, min(1.0, u[2]))))
        rot = bd.Location((0, 0, 0), _n(ax), a)
    g = bd.Pos(*p1) * rot * bd.Pos(0, 0, L / 2) * bd.Cylinder(r, L)
    if label:
        g.label = label
    return g


def _tube(p1, p2, ro, ri, label=None):
    g = _rod(p1, p2, ro) - _rod(p1, p2, ri if ri > 0 else 0.001)
    if label:
        g.label = label
    return g


# ---------------------------------------------------------------- 운전자 기준
def driver_ref(side=1):
    """운전자 기준점을 **시트 솔리드 실측**에서 유도한다(좌표 재선언 금지).

    운전석은 y=+side*... 쪽. 차량 +X 전방 / +Z 상방 우수좌표계에서 운전자의
    오른쪽은 -Y 이므로 y>0 좌석 = **좌핸들(LHD)** 이다.
    """
    from ev.bodyshell3d import _seat
    seat = _seat(side)
    k = {}
    for c in seat.children:
        k.setdefault(c.label, c)
    b = k["SEAT_base_COTS"].bounding_box()
    bk = k["SEAT_back_COTS"].bounding_box()
    y_c = (b.min.Y + b.max.Y) / 2.0
    # H점 X 는 **쿠션 뒤끝**에서 전방으로 잰다(등받이 bbox 최대X 는 리클라인 때문에
    # 쿠션 위가 아니라 아래 앞모서리라서 기준으로 쓸 수 없다).
    hip = (b.min.X + ANTH["hip_fwd"], y_c, b.max.Z + ANTH["hip_up"])
    a = math.radians(ANTH["recline"])
    sho = (hip[0] - ANTH["torso"] * math.sin(a), y_c,
           hip[2] + ANTH["torso"] * math.cos(a))
    return dict(side=side, y=y_c, hip=hip, shoulder=sho, cushion_back=b.min.X,
                cushion_top=b.max.Z, back_face=bk.max.X, seat_back_top=bk.max.Z)


def leg_solve(hip, pad, thigh=None, shank=None):
    """H점 -> 페달 패드(발볼) 2링크 역기구학. (x,z) 평면에서 푼다(무릎은 위로)."""
    thigh = ANTH["thigh"] if thigh is None else thigh
    shank = ANTH["shank_foot"] if shank is None else shank
    dx, dz = pad[0] - hip[0], pad[2] - hip[2]
    d = math.hypot(dx, dz)
    reach = thigh + shank
    if d >= reach:
        return dict(d=d, reach=reach, knee=None, knee_deg=0.0, ok=False,
                    frac=d / reach)
    c = (thigh ** 2 + shank ** 2 - d ** 2) / (2.0 * thigh * shank)
    knee_deg = math.degrees(math.acos(max(-1.0, min(1.0, c))))
    a = (thigh ** 2 - shank ** 2 + d ** 2) / (2.0 * d)
    h = math.sqrt(max(thigh ** 2 - a ** 2, 0.0))
    ux, uz = dx / d, dz / d
    knee = (hip[0] + a * ux - h * uz, hip[1], hip[2] + a * uz + h * ux)
    lo, hi = ANTH["knee_ok"]
    fa = math.radians(ANTH["foot_ang"])
    heel = (pad[0] - ANTH["foot_len"] * math.cos(fa), pad[1],
            pad[2] - ANTH["foot_len"] * math.sin(fa))
    return dict(d=d, reach=reach, frac=d / reach, knee=knee, knee_deg=knee_deg,
                ok=(lo <= knee_deg <= hi), heel=heel)


def leg_envelope(hip, pad):
    """다리 포락 솔리드(대퇴/하퇴 원봉). 조향계와의 간섭을 '거리'로 재기 위한 것."""
    s = leg_solve(hip, pad)
    if s["knee"] is None:
        return None, s
    g = _rod(hip, s["knee"], ANTH["thigh_r"]) + _rod(s["knee"], pad, ANTH["shank_r"])
    g.label = "REF_leg_envelope"
    return g, s


# ---------------------------------------------------------------- 랙 피니언 입력
def pinion_input(x_axle=X_AXLE_REF, axle_z=AXLE_Z_REF):
    """랙 피니언 입력부(칼럼 하단이 물릴 곳)를 **느슨 결합**으로 가져온다.

    반환: dict(pos=차량좌표 조인트 중심, axis=축 단위벡터(위로), d, flat, engage,
               source, pending)
    """
    rack0 = (x_axle + STEER_GEOM["rack_dx"], 0.0, axle_z + STEER_GEOM["rack_dz"])
    src, pending = "fallback", True
    spec = dict(pos=(-20.0, 117.0, 20.0), tilt_deg=-25.0, d=18.0, flat=2.0,
                engage=26.0, stub_len=100.0)
    try:
        from ev import subsystems3d as SS
        if hasattr(SS, "PINION_INPUT"):                     # 1) 권장 계약
            spec = dict(spec, **dict(SS.PINION_INPUT))
            src, pending = "subsystems3d.PINION_INPUT", False
        else:                                               # 2) 구버전 스터브 역산
            m = getattr(SS, "RACK_MOUNT", None)
            if m is not None:
                spec["pos"] = (-20.0, float(m["pinion_y"]), 20.0)
                src = "subsystems3d.RACK_MOUNT(legacy stub)"
    except Exception:                                       # 3) 하드 폴백
        pass
    t = math.radians(spec["tilt_deg"])
    axis = (math.sin(t), 0.0, math.cos(t))                  # Rot(0,tilt,0) x +Z
    p = spec["pos"]
    base = (rack0[0] + p[0], rack0[1] + p[1], rack0[2] + p[2])
    pos = _add(base, _mul(axis, spec["stub_len"]))
    return dict(pos=pos, axis=axis, base=base, d=spec["d"], flat=spec["flat"],
                engage=spec["engage"], source=src, pending=pending, spec=spec)


# ---------------------------------------------------------------- 칼럼 기하
def column_geom(x_axle=X_AXLE_REF, axle_z=AXLE_Z_REF, side=1,
                sw_x=SW_X, sw_z=SW_Z):
    """칼럼 2조인트 배치를 **푼다**: 중간축 방향이 두 축의 이등분선이 되게 반복.

    단일 카르단은 각도 beta 에서 출력각속도가 cos.beta ~ 1/cos.beta 로 흔들린다
    (beta=30deg 에서 +-15%). 그래서 중간축 + 조인트 2개로 나누고 **두 조인트 각을
    같게** 만든다(요크 위상 90deg 이면 비균일이 상쇄된다 - 더블 카르단 조건).
    """
    pi = pinion_input(x_axle, axle_z)
    P0, a0 = pi["pos"], pi["axis"]
    d = driver_ref(side)
    P2 = (sw_x, d["y"], sw_z)
    L1 = COL["inter_len"]
    a2 = _n(_sub(P2, P0))
    P1 = P0
    for _ in range(40):
        u1 = _n(_add(a0, a2))
        P1 = _add(P0, _mul(u1, L1))
        a2n = _n(_sub(P2, P1))
        if _norm(_sub(a2n, a2)) < 1e-12:
            a2 = a2n
            break
        a2 = a2n
    u1 = _n(_add(a0, a2))
    b1, b2 = _ang(a0, u1), _ang(u1, a2)
    return dict(pin=pi, P0=P0, P1=P1, P2=P2, a0=a0, u1=u1, a2=a2,
                beta1=b1, beta2=b2, beta_total=_ang(a0, a2),
                L_inter=L1, L_col=_norm(_sub(P2, P1)),
                cardan_err=100.0 * (1.0 / math.cos(math.radians(b1)) - 1.0),
                driver=d)


def column_sizing():
    """칼럼 비틀림/스티어링 휠 스포크/D컷을 푼다. 조향 남용토크가 지배."""
    T = N_HAND * HAND_F * (SW["rim_od"] / 2.0) / 1000.0        # N.m
    Tm = T * 1000.0
    tau_a = PLA_SHEAR / SF_MIN
    # 칼럼 튜브: 벽 고정, 외경을 푼다  Wt = pi(D^4-d^4)/(16 D)
    t = COL["wall"]
    od = 20.0
    while od < 120.0:
        idd = od - 2 * t
        if math.pi * (od ** 4 - idd ** 4) / (16.0 * od) >= Tm / tau_a:
            break
        od += 1.0
    idd = od - 2 * t
    Wt = math.pi * (od ** 4 - idd ** 4) / (16.0 * od)
    # 휠 <-> 칼럼: 프로젝트 관례대로 육각(平 D컷은 PLA 지압으로 못 버틴다 - 아래 참조)
    af = 10.0
    while af < od:
        if math.pi * af ** 3 / 16.0 >= Tm / tau_a:
            break
        af += 1.0
    # 스포크 면내 굽힘: 한 손 힘을 스포크 1개가 전담(보수)
    arm = SW["rim_od"] / 2.0 - SW["rim_t"] / 2.0 - SW["hub_r"]
    M = HAND_F * arm
    h = SW["spoke_t"]
    b = _ceil_q(math.sqrt(6.0 * SF_MIN * M / (h * PLA_BEND)), 1.0)
    sig_sp = 6.0 * M / (h * b ** 2)
    # 랙 피니언 입력 D컷을 PLA 소켓으로 받으면? (왜 COTS 강 U조인트인가의 근거)
    pi = pinion_input()
    dd, fl = pi["d"], pi["flat"]
    chord = 2.0 * math.sqrt(max((dd / 2) ** 2 - (dd / 2 - fl) ** 2, 1e-9))
    r_eff = (dd / 2 + (dd / 2 - fl)) / 2.0
    L_pla = Tm / (chord * r_eff * (PLA_COMP / SF_MIN))
    # ---- 중간축(하단 U조인트 <-> 상단 U조인트) ----------------------------------
    # 이 축은 메인 칼럼과 **직렬**이라 같은 남용토크 T 를 받는다. 종전 코드는 굵기를
    # od/2-8 (= Ø34/22) 로 '적당히' 정하고 아무도 검산하지 않았다 - 실제로는
    #   Wt = pi(34^4-22^4)/(16x34) = 6364 mm3 -> tau 11.78 MPa > PLA_SHEAR 9.4
    #   => SF 0.80 (미달). PLA 로 SF2 를 채우려면 메인과 같은 Ø50 이 필요하다.
    # 그런데 그 자리는 쇼크타워 다리C 회랑이라 Ø50 이 물리적으로 안 들어간다.
    # -> COTS 강 중실축으로 간다(하단 U조인트가 이미 COTS 강인 것과 같은 예외).
    #    tau = 16T/(pi d^3) <= PIN_STEEL_TAU/SF_MIN  ->  d >= (16 T SF/(pi tau_a))^(1/3)
    d_req = (16.0 * Tm * SF_MIN / (math.pi * PIN_STEEL_TAU)) ** (1.0 / 3.0)
    d_int = next((d for d in INTER_D_LADDER if d >= d_req), INTER_D_LADDER[-1])
    tau_int = 16.0 * Tm / (math.pi * d_int ** 3)
    od_pla = od                                   # PLA 로 갔다면 필요한 외경(= 메인)
    Wt_34 = math.pi * (34.0 ** 4 - 22.0 ** 4) / (16.0 * 34.0)   # 종전 형상
    return dict(T_col=T, od=od, id=idd, wall=t, Wt=Wt, tau=Tm / Wt,
                d_int=d_int, d_int_req=d_req, tau_int=tau_int,
                SF_int=PIN_STEEL_TAU / tau_int,
                SF_int_pla_old=PLA_SHEAR / (Tm / Wt_34), od_int_pla=od_pla,
                SF_col=PLA_SHEAR / (Tm / Wt), af=af,
                tau_hex=Tm / (math.pi * af ** 3 / 16.0),
                SF_hex=PLA_SHEAR / (Tm / (math.pi * af ** 3 / 16.0)),
                spoke_b=b, spoke_h=h, spoke_arm=arm, sig_spoke=sig_sp,
                SF_spoke=PLA_BEND / sig_sp,
                dcut_chord=chord, dcut_reff=r_eff, dcut_L_pla=L_pla,
                dcut_engage=pi["engage"])


# ---------------------------------------------------------------- 페달 기하
def pedal_geom(y=None, arm=None):
    """페달 하드포인트. 바닥힌지(오르간형): 피벗이 아래, 패드가 위, 발이 앞으로 민다.
    y 기본값은 **브레이크 페달 중심**이다 - 다리 포락을 세울 때 이 y 가 쓰인다
    (y=0 을 쓰면 정강이가 차량 중심선까지 비스듬히 뻗는 가짜 포락이 만들어진다)."""
    a = math.radians(PED["tilt"])
    yy = PED["y_brake"] if y is None else y
    L = PED["arm"] if arm is None else arm
    piv = (PED["piv_x"], yy, PED["piv_z"])
    pad = (piv[0] - L * math.sin(a), yy, piv[2] + L * math.cos(a))
    return dict(piv=piv, pad=pad, arm=L)


STRAP_FIT = 0.4         # 스트랩 리세스 사방 간극 [mm] (FDM 조립 여유)


def strap_recess(x_axle=X_AXLE_REF, axle_z=AXLE_Z_REF):
    """페달박스 전면 웹에 파는 **쇼크타워 발 U스트랩 자리** [(x0,x1,y0,y1), ...].

    왜 필요한가(실측 30,076mm3 관통의 물리): 전축 크로스멤버 **후면(x=880)** 은 두
    부품이 동시에 노리는 면이다 - 페달박스 전면 웹(T슬롯 체결)과 쇼크타워 발
    U스트랩의 후면 웹(크로스를 감싸 하중을 하판까지 내리는 지지선). 둘 다 그 면에
    닿아야 하므로 '누가 양보하느냐'가 아니라 **적층 순서**의 문제다:
        크로스 후면 | 타워 스트랩 웹(fl_t) | 페달박스 전면 웹
    스트랩이 지나가는 Y 밴드에서만 박스를 스트랩 두께만큼 파주면 박스는 스트랩 위에
    앉고, 그 밖의 밴드에서는 크로스에 직접 앉는다. 볼트는 셋을 한 번에 관통한다.
    좌표는 전부 suspension3d 실측에서 온다(리터럴 금지) - 스트랩이 움직이면 자리도
    따라 움직인다. 밴드는 좌우 타워 모두를 낸다(운전석 반대편 변형 대비).
    """
    sg = strap_geom(x_cross=X_CROSS_REF + (x_axle - X_AXLE_REF),
                    cross_top_z=CROSS_TOP_Z_REF + (axle_z - AXLE_Z_REF))
    x0 = sg["x_web_r"] - FOOT_STRAP["fl_t"] / 2.0 - STRAP_FIT     # 스트랩 웹 후면
    x1 = PED["box_x"][1] + 1.0                                    # 박스 전면 밖까지
    hw = sg["strap_w"] / 2.0 + STRAP_FIT
    out = []
    for s in (+1, -1):
        n = tower_nodes(side=s, x_axle=x_axle, axle_z=axle_z)
        for f in n["feet"][:2]:                  # 발A/발B 만 크로스에 물린다
            yc = float(f[1])
            out.append((x0, x1, yc - hw, yc + hw))
    return out


def pedal_sizing():
    """페달비를 **푼다**: 코너 밴드 기구가 요구한 F_lever 를 편안한 페달력으로.

      F_pedal x L_arm = F_lever x r_cam   ->  r_cam = F_pedal x L_arm / F_lever
    행정은 반대로 곱해진다: s_pedal = s_cable x (L_arm/r_cam) x 슬랙배수.
    구조는 남용 페달력(PEDAL_F_MAX)으로 사이징한다(과도하중 -> 17MPa).
    """
    M = park_mech()
    L = PED["arm"]
    # r_cam 은 **내림**한다: 올림하면 페달비가 낮아져 페달력이 설계 상한을 넘는다.
    r_cam = max(math.floor(PEDAL_F_OK * L / M["F_lever"]), 10.0)
    ratio = L / r_cam
    F_ped = M["F_lever"] * r_cam / L
    s_ped = M["s_cable"] * ratio * CABLE_SLACK_K
    # 페달 암 뿌리 굽힘 (남용) : Z = t w^2/6
    Mb = PEDAL_F_MAX * L
    t = 30.0
    w = _ceil_q(math.sqrt(6.0 * SF_MIN * Mb / (t * PLA_BEND)), 1.0)
    sig = 6.0 * Mb / (t * w ** 2)
    # 피벗 축(COTS M10 강봉) 이중전단 + PLA 보어 지압
    R = PEDAL_F_MAX * (1.0 + 1.0 / ratio)
    d_piv = 10.0
    tau_piv = R / (2.0 * math.pi * d_piv ** 2 / 4.0)
    p_bore = R / (d_piv * t)
    d_bush = max(_ceil_q(SF_MIN * R / (t * PLA_COMP), 2.0), d_piv + 4.0)
    p_bush = R / (d_bush * t)
    # 페달박스 -> 크로스멤버 T슬롯 볼트군: 모멘트 = F x (패드높이 - 볼트열 중심)
    zc = (PED["box_z"][0] + PED["box_z"][1]) / 2.0
    arm_b = pedal_geom()["pad"][2] - zc
    Mz = PEDAL_F_MAX * (PED["cross_x_back"] - pedal_geom()["pad"][0])
    span = PED["box_z"][1] - PED["box_z"][0] - 20.0
    F_bolt = Mz / span / max(PED["n_bolt"] / 2.0, 1.0) + PEDAL_F_MAX / PED["n_bolt"]
    # 전면 웹 두께는 **T슬롯 볼트 보어 지압이 푼다**(종전 box_t 14 고정은 무검증이었고
    # 실제로 SF 1.89 로 이미 미달이었다). 게다가 타워 스트랩 밴드에서는 fl_t 만큼
    # 파이므로(strap_recess) 남는 살로 SF_MIN 을 채워야 한다:
    #     t_net >= SF_MIN F_bolt/(d_bolt sigma_c),  t_web = t_net + fl_t + 간극
    t_net_req = SF_MIN * F_bolt / (PED["bolt_d"] * PLA_COMP)
    t_web = max(PED["box_t"],
                _ceil_q(t_net_req + FOOT_STRAP["fl_t"] + STRAP_FIT, 1.0))
    t_web_rec = t_web - FOOT_STRAP["fl_t"] - STRAP_FIT
    p_web = F_bolt / (PED["bolt_d"] * t_web)
    p_web_rec = F_bolt / (PED["bolt_d"] * t_web_rec)
    # 스로틀: 리턴 스프링(TPU) + COTS 센서
    F_ret = PED["thr_ret_F"]
    A_r = F_ret / (TPU_ESEC * PED["thr_ret_eps"])
    thr_ret_od = _ceil_q(math.sqrt(4.0 * A_r / math.pi), 1.0)
    Mt = THROTTLE_F * PED["thr_arm"]
    t_t = 16.0
    w_t = _ceil_q(math.sqrt(6.0 * SF_MIN * Mt / (t_t * PLA_BEND)), 1.0)
    return dict(mech=M, L_arm=L, r_cam=r_cam, ratio=ratio, F_pedal=F_ped,
                s_cable=M["s_cable"], s_pedal=s_ped, slack_k=CABLE_SLACK_K,
                M_bend=Mb, t_arm=t, w_arm=w, sig_arm=sig,
                SF_arm=PLA_BEND / sig, R_piv=R, d_piv=d_piv, tau_piv=tau_piv,
                SF_piv_pin=PIN_STEEL_TAU / tau_piv, d_bush=d_bush, p_bush=p_bush,
                SF_piv_bore=PLA_COMP / p_bush, p_bore_raw=p_bore,
                M_box=Mz, F_bolt=F_bolt, bolt_span=span, arm_b=arm_b,
                t_web=t_web, t_web_rec=t_web_rec, p_web=p_web, p_web_rec=p_web_rec,
                SF_web=PLA_COMP / p_web, SF_web_rec=PLA_COMP / p_web_rec,
                thr_F_ret=F_ret, thr_ret_od=thr_ret_od, thr_t=t_t, thr_w=w_t,
                thr_sig=6.0 * Mt / (t_t * w_t ** 2),
                thr_SF=PLA_BEND / (6.0 * Mt / (t_t * w_t ** 2)))


# ---------------------------------------------------------------- 형상 빌더
def steering_wheel(cs=None):
    """Ø300 3스포크 프린트 스티어링 휠 -> **부품 리스트**. 로컬 +Z = 운전자 쪽.

    Ø300 은 베드(256)를 넘는다 -> 림을 n_rim(4) 원호로 나눈다. 절단각은
    스포크 '사이'(45+90k deg, 스포크는 90/210/330deg)라 스포크 뿌리를 자르지 않는다.
    이음은 축방향 반두께 랩 + M5 2개. 스포크/허브는 따로 프린트해 볼트로 조립한다.
    """
    from ev.gearbox_spur3d import _wedge, DOWEL_D
    cs = column_sizing() if cs is None else cs
    R = SW["rim_od"] / 2.0
    ri = R - SW["rim_t"]
    w = SW["rim_w"]
    n_rim = SW["n_rim"]
    parts = []
    rim = bd.Cylinder(R, w) - bd.Cylinder(ri, w + 2)
    step = 360.0 / n_rim
    cuts = [180.0 / SW["n_spoke"] + i * step for i in range(n_rim)]
    rf = (R + ri) / 2.0
    lap = SW["lap_deg"]
    for c in cuts:                                       # 랩 안 M5 2 + 도웰 1
        for off, dia in ((-lap * 0.3, 5.4), (0.0, DOWEL_D), (+lap * 0.3, 5.4)):
            a = math.radians(c + off)
            rim -= bd.Pos(rf * math.cos(a), rf * math.sin(a), 0) * \
                bd.Cylinder(dia / 2, w + 2)
    hi = bd.Pos(0, 0, w / 2) * bd.Cylinder(R * 2, w)
    lo = bd.Pos(0, 0, -w / 2) * bd.Cylinder(R * 2, w)
    for i in range(n_rim):
        c0, c1 = cuts[i], cuts[i] + step
        seg = (rim & _wedge(c0 + lap / 2, c1 - lap / 2, R * 1.05, w * 1.2)) \
            + (rim & _wedge(c0 - lap / 2, c0 + lap / 2, R * 1.05, w * 1.2) & hi) \
            + (rim & _wedge(c1 - lap / 2, c1 + lap / 2, R * 1.05, w * 1.2) & lo)
        seg.label = "PLA_sw_rim_seg"
        parts.append(seg)
    # 허브: 육각 소켓 + 클램프 볼트 + 스포크 체결 보스
    hub = bd.Cylinder(SW["hub_r"], SW["hub_w"])
    hub -= _hex_prism(cs["af"] + HEX_FIT, SW["hub_w"] * 0.8,
                      -SW["hub_w"] / 2 + SW["hub_w"] * 0.4)
    for i in range(2):
        hub -= bd.Pos(0, 0, SW["hub_w"] / 2 - 8 - i * 14) * \
            (bd.Rot(90, 0, 0) * bd.Cylinder(3.2, SW["hub_r"] * 3))
    hub.label = "PLA_sw_hub"
    parts.append(hub)
    for i in range(SW["n_spoke"]):
        a = 2 * math.pi * i / SW["n_spoke"] + math.pi / 2
        r0, r1 = SW["hub_r"] - 6.0, ri + 4.0
        rm = (r0 + r1) / 2.0
        sp = bd.Pos(rm * math.cos(a), rm * math.sin(a), 0) * \
            (bd.Rot(0, 0, math.degrees(a)) *
             bd.Box(r1 - r0, cs["spoke_b"], cs["spoke_h"]))
        for rr in (r0 + 12.0, r1 - 12.0):                # 양끝 M5 체결공
            sp -= bd.Pos(rr * math.cos(a), rr * math.sin(a), 0) * \
                bd.Cylinder(2.7, cs["spoke_h"] * 2)
        sp.label = "PLA_sw_spoke"
        parts.append(sp)
    return parts


def _place_axis(p, u, extra_rot_deg=0.0):
    """점 p 에서 +Z 가 u 를 향하는 Location."""
    ax = (-u[1], u[0], 0.0)
    if _norm(ax) < 1e-9:
        loc = bd.Pos(*p) if u[2] > 0 else bd.Pos(*p) * bd.Rot(180, 0, 0)
    else:
        a = math.degrees(math.acos(max(-1.0, min(1.0, u[2]))))
        loc = bd.Pos(*p) * bd.Location((0, 0, 0), _n(ax), a)
    return loc * bd.Rot(0, 0, extra_rot_deg)


def column_split(L, bed=None, margin=BED_MARGIN):
    """칼럼 튜브 베드 분할수 + 세그먼트 길이(대각 방향 인쇄 가정 안 함 - Z 기준)."""
    bz = (BED if bed is None else bed)[2] - margin
    n = max(1, math.ceil(L / bz))
    return n, L / n


def build_cockpit(x_axle=X_AXLE_REF, axle_z=AXLE_Z_REF, side=1):
    """콕핏 서브어셈블리(차량 좌표). 칼럼 + 휠 + 페달 + 벨트 앵커."""
    G = column_geom(x_axle, axle_z, side)
    cs = column_sizing()
    ps = pedal_sizing()
    pg = pedal_geom()
    d = G["driver"]
    parts = []

    # ---- 하단 조인트: subsystems3d 가 이미 METAL_u_joint 로 소유한다.
    #      같은 물리 부품을 두 파일이 만들지 않는다(이중모델링 금지) - 여기선
    #      그 조인트 중심 P0 에서 중간축만 시작한다. 재질/규격 판정(강 DD U조인트)은
    #      column_report 가 수치로 출력한다.
    # ---- 중간축(COTS 강 중실축) ----
    # 굵기는 column_sizing 이 강 전단으로 푼다. PLA 튜브가 아닌 이유 2가지를 리포트가
    # 수치로 출력한다: (1) 종전 Ø34/22 PLA 는 SF 0.80 미달, (2) SF2 를 채우는 PLA Ø50
    # 은 쇼크타워 다리C 회랑에 안 들어간다(column_clearance_report 실측).
    p_int0 = _add(G["P0"], _mul(G["u1"], 30.0))
    p_int1 = _sub(G["P1"], _mul(G["u1"], 30.0))
    parts.append(_rod(p_int0, p_int1, cs["d_int"] / 2.0,
                      "STEEL_column_intermediate_COTS"))

    # ---- 상단 조인트 ----
    uj2 = _place_axis(G["P1"], G["a2"]) * bd.Box(34, 34, 46)
    uj2.label = "STEEL_uj_upper_COTS"
    parts.append(uj2)

    # ---- 메인 칼럼 튜브(베드 분할) ----
    n_seg, seg = column_split(G["L_col"] - 60.0)
    p0 = _add(G["P1"], _mul(G["a2"], 30.0))
    for i in range(n_seg):
        a = _add(p0, _mul(G["a2"], i * seg))
        b = _add(p0, _mul(G["a2"], (i + 1) * seg - (2.0 if n_seg > 1 else 0.0)))
        parts.append(_tube(a, b, cs["od"] / 2, cs["id"] / 2, "PLA_column_tube"))
    # 세그먼트 이음 슬리브(육각 아님 - 튜브 랩 슬리브 + 십자 M6)
    for i in range(1, n_seg):
        c = _add(p0, _mul(G["a2"], i * seg))
        parts.append(_tube(_sub(c, _mul(G["a2"], 26.0)), _add(c, _mul(G["a2"], 26.0)),
                           cs["od"] / 2 + 7.0, cs["od"] / 2 + 0.3,
                           "PLA_column_sleeve"))

    # ---- 칼럼 마운트 브래킷(칼럼 클램프 <-> 지지 구조) ----
    # [EXO-2 2026-08-03] 지지 구조가 바뀌었다: 대시 격벽 패널이 익소카 다이어트로
    # 삭제됐다 -> 포스트가 서 있을 상면이 없다. 익소카는 **전방 후프에 매단다**.
    # column_mount_ref() 가 (x_dash, 앵커점, 튜브반경, 소스) 를 유일하게 정한다.
    x_dash, anchor, anchor_r, anchor_src = column_mount_ref(side)
    # 클램프는 칼럼축 위, 대시 X 위치에 놓는다. 지지 포스트는 **운전자 다리 밖**
    # (y = COL["mount_y"], 다리 포락 y 285~435 보다 인보드)으로 물러선 뒤 대시
    # 상면까지 내려간다 - 그래서 클램프->포스트 사이에 Y 방향 암이 하나 있다.
    tpar = (x_dash - G["P1"][0]) / G["a2"][0] if abs(G["a2"][0]) > 1e-9 else 0.0
    tpar = max(0.0, min(tpar, G["L_col"] - 60.0))
    pc = _add(G["P1"], _mul(G["a2"], tpar))
    ym = COL["mount_y"] * (1 if d["y"] >= 0 else -1)
    mw, mh, mt = COL["mount_sec"]
    clamp = _place_axis(pc, G["a2"]) * \
        (bd.Cylinder(cs["od"] / 2 + 12, COL["mount_t"] * 2) -
         bd.Cylinder(cs["od"] / 2 + 0.3, COL["mount_t"] * 3))
    clamp.label = "PLA_column_clamp"
    parts.append(clamp)
    arm = bd.Pos(x_dash, (pc[1] + ym) / 2.0, pc[2] - mh / 2 - 6.0) * \
        bd.Box(mw * 0.6, abs(pc[1] - ym) + mw * 0.6, mh * 0.5)
    arm.label = "PLA_column_arm"
    parts.append(arm)
    # 스테이: 암 끝 -> 지지 앵커. 앵커가 트러스 후프 튜브면 **튜브 표면에서 멈춘다**
    # (축까지 밀어넣으면 튜브를 관통한다 - 클램프 새들이 그 0.2mm 를 메운다).
    z1 = pc[2] - mh / 2 - 6.0
    p_arm = (x_dash, ym, z1)
    v = _sub(anchor, p_arm)
    Lv = math.sqrt(sum(c * c for c in v))
    gap = COL["anchor_gap"] if anchor_r > 0 else 0.0     # 판재 앵커는 면접촉(간극 0)
    p_end = _add(p_arm, _mul(_n(v), max(Lv - anchor_r - gap, 20.0)))
    u = _n(v)
    n_p, seg_p = column_split(math.dist(p_arm, p_end))
    for i in range(n_p):
        a = _add(p_arm, _mul(u, i * seg_p))
        b = _add(p_arm, _mul(u, (i + 1) * seg_p - (2.0 if n_p > 1 else 0.0)))
        Ls = math.dist(a, b)
        st = _place_axis(_mul(_add(a, b), 0.5), u) * \
            (bd.Box(mw, mh, Ls) - bd.Box(mw - 2 * mt, mh - 2 * mt, Ls + 2))
        st.label = "PLA_column_post"          # 라벨 유지(다리 이격 리포트/BOM 호환)
        parts.append(st)

    # ---- 스티어링 휠 ----
    loc_sw = _place_axis(G["P2"], _mul(G["a2"], -1.0))
    for pc_ in steering_wheel(cs):
        lbl = pc_.label
        q = loc_sw * pc_
        q.label = lbl
        parts.append(q)

    # ---- 페달 박스(크로스멤버 후면 T슬롯) ----
    bx0, bx1 = PED["box_x"]
    bz0, bz1 = PED["box_z"]
    ys = sorted((PED["y_thr"], PED["y_brake"]))
    y0, y1 = ys[0] - PED["y_margin"], ys[1] + PED["y_margin"]
    box = bd.Pos((bx0 + bx1) / 2, (y0 + y1) / 2, bz0 + PED["box_t"] / 2) * \
        bd.Box(bx1 - bx0, y1 - y0, PED["box_t"])                 # 하판
    box += bd.Pos(bx1 - ps["t_web"] / 2, (y0 + y1) / 2, (bz0 + bz1) / 2) * \
        bd.Box(ps["t_web"], y1 - y0, bz1 - bz0)                  # 전면 웹(크로스 체결)
    for s in (0, 1):                                             # 측판 2
        yy = y0 + s * (y1 - y0)
        box += bd.Pos((bx0 + bx1) / 2, yy, (bz0 + bz1) / 2 - 6) * \
            bd.Box(bx1 - bx0, PED["box_t"], bz1 - bz0 - 12)
    zc = (bz0 + bz1) / 2.0
    for i in range(PED["n_bolt"]):                               # T슬롯 볼트 통과공
        yy = y0 + (y1 - y0) * (i + 0.5) / PED["n_bolt"]
        for zz in (zc - ps["bolt_span"] / 2, zc + ps["bolt_span"] / 2):
            box -= bd.Pos(bx1, yy, zz) * \
                (bd.Rot(0, 90, 0) * bd.Cylinder(PED["bolt_d"] / 2 + 0.4, 60))
    for r0, r1, ry0, ry1 in strap_recess(x_axle, axle_z):        # 타워 발 스트랩 자리
        box -= bd.Pos((r0 + r1) / 2, (ry0 + ry1) / 2, (bz0 + bz1) / 2) * \
            bd.Box(r1 - r0, ry1 - ry0, bz1 - bz0 + 4.0)
    box.label = "PLA_pedal_box"
    parts.append(box)

    # ---- 페달 2 (브레이크 / 스로틀) ----
    for tag, yy, w, t, arm in (("brake", PED["y_brake"], ps["w_arm"], ps["t_arm"],
                                PED["arm"]),
                               ("throttle", PED["y_thr"], ps["thr_w"], ps["thr_t"],
                                PED["thr_arm"])):
        a = math.radians(PED["tilt"])
        piv = (pg["piv"][0], yy, pg["piv"][2])
        pad = (piv[0] - arm * math.sin(a), yy, piv[2] + arm * math.cos(a))
        bar = _rod(piv, pad, 1.0)                       # 방향만 쓰고 실제는 각봉
        u = _n(_sub(pad, piv))
        arm_s = _place_axis(piv, u) * bd.Pos(0, 0, arm / 2) * bd.Box(t, w, arm)
        pw, ph, pv = PED["pad"]
        padS = bd.Pos(pad[0] - pw / 2, yy, pad[2]) * \
            (bd.Rot(0, PED["tilt"], 0) * bd.Box(pw, ph, pv))
        g = arm_s + padS
        g -= _rod(_add(piv, (0, -60, 0)), _add(piv, (0, 60, 0)),
                  ps["d_piv"] / 2 + 0.3)                # 피벗 보어
        g.label = "PLA_pedal_" + tag
        parts.append(g)
        # 피벗 축 + 보스
        ax = _rod(_add(piv, (0, -34, 0)), _add(piv, (0, 34, 0)), ps["d_piv"] / 2)
        ax.label = "STEEL_pedal_shaft_COTS"
        parts.append(ax)
        if tag == "brake":                              # 케이블 클레비스(앵커)
            cl = bd.Pos(piv[0] + ps["r_cam"], yy, piv[2] + 6.0) * \
                (bd.Box(26, w * 0.7, 22) -
                 (bd.Rot(0, 90, 0) * bd.Cylinder(3.2, 40)))
            cl.label = "PLA_pedal_cable_clevis"
            parts.append(cl)
        else:                                           # TPU 리턴 + COTS 센서
            ret = bd.Pos(piv[0] + 34, yy, piv[2] + 10) * \
                (bd.Rot(0, 90, 0) * bd.Cylinder(ps["thr_ret_od"] / 2,
                                                PED["thr_ret_h"]))
            ret.label = "TPU_throttle_return"
            parts.append(ret)
            sx, sy, sz = PED["sensor"]
            sen = bd.Pos(piv[0], yy - 52, piv[2]) * bd.Box(sx, sy, sz)
            sen.label = "COTS_throttle_sensor"
            parts.append(sen)

    # ---- 시트벨트 앵커 (위치만. 프린트 앵커 금지 - belt_report 가 근거 출력) ----
    for lbl, p in belt_points(side).items():
        pl = bd.Pos(*p) * bd.Box(*BELT["plate"])
        pl.label = "STEEL_belt_anchor_COTS"
        parts.append(pl)

    g = bd.Compound(children=parts)
    g.label = "cockpit"
    return g


def belt_points(side=1):
    """4점 하네스 앵커 위치. 랩 인보드만 실구조(AL8080 척추 T슬롯)에 닿는다."""
    from ev.frame3d import SPINE_HALF_W
    d = driver_ref(side)
    hip = d["hip"]
    br = body_ref()
    # 랩 인보드 앵커는 척추(AL8080) T슬롯에 물리지만, 플로어 터널 커버가 그 위를
    # 덮고 있다 -> 판재는 **터널 상면(실측)** 에 앉고 볼트만 스페이서로 척추까지
    # 내려간다(터널은 비구조 커버라 하중은 볼트가 척추로 직행한다).
    # X 는 척추 상면을 점유한 **배터리 크래들 트레이(x -230~230)** 와 시트 클램프/
    # 횡빔(frame3d 소유)을 전부 피해 뒤로 물러선 값이다. H점 기준 265mm 후방은
    # 하네스 랩벨트 허용 대역의 상한 근방이고, 그 사실을 belt_report 가 출력한다.
    return {
        "lap_in": (hip[0] + BELT["lap_dx"], side * SPINE_HALF_W / 2.0,
                   br["floor_top"] + BELT["plate"][2] / 2.0),
        "lap_out": (hip[0] + BELT["lap_dx"], d["y"] + side * BELT["lap_out_dy"],
                    AXLE_Z_REF + 10.0),
        "sho_in": (hip[0] + BELT["sho_dx"], d["y"] - side * BELT["sho_dy"],
                   BELT["sho_z"]),
        "sho_out": (hip[0] + BELT["sho_dx"], d["y"] + side * BELT["sho_dy"],
                    BELT["sho_z"]),
    }


# ---------------------------------------------------------------- 리포트 / 게이트
def ergo_report(comp=None, side=1):
    """인체 정합: 페달 도달 / 무릎각 / 조향 도달 / 다리-조향계 실측 이격."""
    fails = []
    G = column_geom(side=side)
    d = G["driver"]
    pg = pedal_geom()
    print("-" * 78)
    print("  [MECH-3] 인체 정합 (H점은 시트 솔리드 실측 유도, 좌표 리터럴 없음)")
    print("-" * 78)
    print("  운전석 y = %+.0f (우수좌표계에서 운전자 오른쪽 = -Y -> **좌핸들**)" % d["y"])
    print("  H점 = 쿠션 뒤끝 %.0f + %.0f, 쿠션 상면 %.0f + %.0f -> (%.0f, %.0f, %.0f)"
          % (d["cushion_back"], ANTH["hip_fwd"], d["cushion_top"], ANTH["hip_up"],
             d["hip"][0], d["hip"][1], d["hip"][2]))
    print("  다리 링크(문헌): 대퇴 %.0f + 무릎~발볼 %.0f = **%.0f mm** (요구 '발-힙 ~1000')"
          % (ANTH["thigh"], ANTH["shank_foot"], LEG_FULL))
    for tag, yy, arm in (("브레이크", PED["y_brake"], PED["arm"]),
                         ("스로틀", PED["y_thr"], PED["thr_arm"])):
        a = math.radians(PED["tilt"])
        piv = (PED["piv_x"], yy, PED["piv_z"])
        pad = (piv[0] - arm * math.sin(a), yy, piv[2] + arm * math.cos(a))
        s = leg_solve(d["hip"], pad)
        ok = s["ok"]
        print("  %-6s 패드 (%.0f, %.0f, %.0f) : H점 거리 %.0f mm = 다리 %.0f%% "
              "-> 무릎각 %.1fdeg %s"
              % (tag, pad[0], pad[1], pad[2], s["d"], 100 * s["frac"],
                 s["knee_deg"], "OK" if ok else "[!] 안락대역 벗어남"))
        print("         무릎 (%.0f, %.0f) / 발꿈치 (%.0f, %.0f) [발각 %.0fdeg]"
              % (s["knee"][0], s["knee"][2], s["heel"][0], s["heel"][2],
                 ANTH["foot_ang"]))
        if not ok:
            fails.append("%s 페달 무릎각 %.1fdeg" % (tag, s["knee_deg"]))
    # 체격 분포 수용범위
    lo = leg_solve(d["hip"], pg["pad"], ANTH["thigh"] - LEG_TOL * 0.45,
                   ANTH["shank_foot"] - LEG_TOL * 0.55)
    hi = leg_solve(d["hip"], pg["pad"], ANTH["thigh"] + LEG_TOL * 0.45,
                   ANTH["shank_foot"] + LEG_TOL * 0.55)
    print("  수용 체격: 다리 %.0f~%.0f mm -> 무릎각 %.1f ~ %.1f deg (안락 %.0f~%.0f)"
          % (LEG_FULL - LEG_TOL, LEG_FULL + LEG_TOL, lo["knee_deg"], hi["knee_deg"],
             ANTH["knee_ok"][0], ANTH["knee_ok"][1]))
    if not (lo["ok"] and hi["ok"]):
        fails.append("체격 분포 수용 실패 (%.0f~%.0fdeg)" % (lo["knee_deg"],
                                                       hi["knee_deg"]))
    # 조향 도달
    grip = _add(G["P2"], (0.0, 0.0, 0.0))
    r_grip = SW["rim_od"] / 2.0 - SW["rim_t"] / 2.0
    reach_c = _norm(_sub(grip, d["shoulder"]))
    reach_g = math.sqrt(reach_c ** 2 + r_grip ** 2)
    a_lo, a_hi = ANTH["arm_ok"]
    ok = a_lo <= reach_g <= a_hi
    print("  어깨 (%.0f, %.0f, %.0f) -> 휠중심 %.0f / 3-9시 그립 %.0f mm "
          "(편안 %.0f~%.0f) %s"
          % (d["shoulder"][0], d["shoulder"][1], d["shoulder"][2], reach_c, reach_g,
             a_lo, a_hi, "OK" if ok else "[!]"))
    if not ok:
        fails.append("조향 도달거리 %.0f mm" % reach_g)
    print("  [정직] 등받이 상단 z=%.0f 는 어깨 z=%.0f 보다 %.0fmm 낮다 - bodyshell3d 의"
          % (d["seat_back_top"], d["shoulder"][2],
             d["shoulder"][2] - d["seat_back_top"]))
    print("         COTS 시트 목업이 실제 시트보다 등받이가 짧다는 뜻이다(형상 소유가")
    print("         bodyshell3d 라 여기서 고치지 않고 수치로 남긴다).")

    # 다리 포락 <-> 조향계 실측 이격
    if comp is None:
        comp = build_cockpit(side=side)
    env, _s = leg_envelope(d["hip"], pg["pad"])
    kids = {}
    for c in comp.children:
        kids.setdefault(c.label, []).append(c)
    print("  다리 포락(대퇴 R%.0f / 하퇴 R%.0f) <-> 조향계 실측 최소거리 (요구 >= %.0f)"
          % (ANTH["thigh_r"], ANTH["shank_r"], CLEAR_LEG))
    for lbl in ("PLA_sw_rim_seg", "PLA_sw_spoke", "PLA_sw_hub", "PLA_column_tube",
                "PLA_column_clamp", "PLA_column_arm", "PLA_column_post",
                "PLA_column_sleeve", "STEEL_column_intermediate_COTS",
                "STEEL_uj_upper_COTS"):
        if lbl not in kids:
            continue
        dm = min(_dist(env, c) for c in kids[lbl])
        ok = dm >= CLEAR_LEG
        print("    %-24s %7.1f mm %s" % (lbl, dm, "OK" if ok else "[!] 간섭/근접"))
        if not ok:
            fails.append("%s 다리 이격 %.1f mm" % (lbl, dm))
    return fails


def column_clearance_report(comp=None, x_axle=X_AXLE_REF, axle_z=AXLE_Z_REF,
                            side=1, margin=CLEAR_HARD):
    """칼럼(회전 부재) <-> 쇼크타워 하드 구조 **실측 이격**. 이 검사가 없어서 다리C 가
    칼럼 중간축을 1,462mm3 관통한 채 통과했다(차량 레벨 스위트가 완주하고서야 드러남).

    다리C 는 랙 피니언 축을 10.3mm 옆으로 스치며 지나간다 - 즉 칼럼이 어느 방향으로
    꺾어도(등속 조건 하 beta<=30deg) 못 피한다. 회랑을 연 것은 suspension3d.LEGC_NODE
    (다리C 절점 인보드+전방) + 새들 발 Y 이고, 그 결과를 여기서 매 실행 수치로 지킨다.
    """
    fails = []
    comp = build_cockpit(x_axle, axle_z, side) if comp is None else comp
    tw = []
    for s in (+1, -1):
        for lbl, sh in _leaves(shock_tower(side=s, x_axle=x_axle, axle_z=axle_z)):
            tw.append((("R" if s > 0 else "L") + " " + lbl, sh))
    cols = [(c.label, c) for c in comp.children
            if (c.label or "").startswith(("PLA_column", "STEEL_column",
                                           "STEEL_uj_upper"))]
    print("-" * 78)
    print("  [MECH-3b] 칼럼 <-> 쇼크타워 실측 이격 (요구 >= %.0f mm)" % margin)
    print("-" * 78)
    worst = {}
    for cl, cs_ in cols:
        for tl, ts in tw:
            if not _bbox_near(cs_, ts, margin + 2.0):
                continue
            d = _dist(cs_, ts)
            if cl not in worst or d < worst[cl][0]:
                worst[cl] = (d, tl)
    if not worst:
        print("    (bbox 근접 쌍 없음 - 전 부재가 %.0fmm 밖)" % (margin + 2.0))
    for cl in sorted(worst, key=lambda k: worst[k][0]):
        d, tl = worst[cl]
        ok = d >= margin
        print("    %-32s %7.2f mm  (최근접 %s) %s"
              % (cl, d, tl, "OK" if ok else "[!] 이격 부족/간섭"))
        if not ok:
            fails.append("%s <-> %s 이격 %.2f mm" % (cl, tl, d))
    return fails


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


def _bbox_near(a, b, pad):
    ba, bb = a.bounding_box(), b.bounding_box()
    for lo, hi, lo2, hi2 in ((ba.min.X, ba.max.X, bb.min.X, bb.max.X),
                             (ba.min.Y, ba.max.Y, bb.min.Y, bb.max.Y),
                             (ba.min.Z, ba.max.Z, bb.min.Z, bb.max.Z)):
        if lo - pad > hi2 or lo2 - pad > hi:
            return False
    return True


def column_report():
    """조향 칼럼: 조인트각/카르단 오차/비틀림/D컷 정직성. 반환 실패목록."""
    fails = []
    G = column_geom()
    cs = column_sizing()
    pin = G["pin"]
    print("-" * 78)
    print("  [MECH-3] 조향 칼럼 (랙 피니언 입력 <-> 스티어링 휠)")
    print("-" * 78)
    tag = "PENDING" if pin["pending"] else "확정"
    print("  피니언 입력 소스: %s  [%s]" % (pin["source"], tag))
    if pin["pending"]:
        print("  [PENDING] MECH-2 가 랙/피니언을 재작성 중이다. 아래 계약 키가 생기면")
        print("            이 PENDING 은 자동으로 풀린다(코드 수정 불필요):")
        print("            " + PINION_CONTRACT)
    print("  조인트 중심 P0 (%.0f, %.0f, %.0f), 입력축 (%.3f, %.3f, %.3f)"
          % (G["P0"][0], G["P0"][1], G["P0"][2], *G["a0"]))
    print("  휠 허브 P2 (%.0f, %.0f, %.0f) -> 총 꺾임 %.1f deg"
          % (G["P2"][0], G["P2"][1], G["P2"][2], G["beta_total"]))
    print("  중간축 %.0f mm 를 이등분선에 놓아 조인트각을 균등화: beta1 %.2f / beta2 %.2f"
          % (G["L_inter"], G["beta1"], G["beta2"]))
    ok = (max(G["beta1"], G["beta2"]) <= COL["tilt_max"]
          and abs(G["beta1"] - G["beta2"]) <= COL["joint_diff_max"])
    print("    요구: 각 <= %.0fdeg, 두 각 차 <= %.0fdeg -> %s"
          % (COL["tilt_max"], COL["joint_diff_max"], "OK" if ok else "[!]"))
    if not ok:
        fails.append("칼럼 조인트각 %.1f/%.1f deg" % (G["beta1"], G["beta2"]))
    print("    단일 카르단이면 각속도비가 +-%.1f%% 흔들린다. 조인트 2개를 같은 각으로"
          % G["cardan_err"])
    print("    두고 요크 위상을 90deg 어긋나게 조립하면 이 비균일이 상쇄된다")
    print("    (조립 순서서에 '요크 위상 90deg' 를 명기해야 성립하는 조건).")
    n, seg = column_split(G["L_col"] - 60.0)
    print("  메인 칼럼 길이 %.0f mm -> 베드 %.0f 기준 %d분할 (세그 %.0f) + 랩 슬리브 %d"
          % (G["L_col"], BED[2], n, seg, max(n - 1, 0)))
    print("  조향 남용토크 T = %d손 x %.0fN x r%.0f = %.1f N.m (과도하중)"
          % (N_HAND, HAND_F, SW["rim_od"] / 2, cs["T_col"]))
    rows = (("칼럼 튜브 비틀림 Ø%.0f/%.0f (벽 %.0f)" % (cs["od"], cs["id"], cs["wall"]),
             cs["tau"], PLA_SHEAR, cs["SF_col"]),
            ("휠-칼럼 육각 af %.0f 비틀림" % cs["af"], cs["tau_hex"], PLA_SHEAR,
             cs["SF_hex"]),
            ("휠 스포크 면내굽힘 %.0fx%.0f x%d" % (cs["spoke_b"], cs["spoke_h"],
                                             SW["n_spoke"]),
             cs["sig_spoke"], PLA_BEND, cs["SF_spoke"]))
    print("    %-34s%9s%9s%8s" % ("항목", "수요MPa", "허용MPa", "SF"))
    for nm, dem, allw, sf in rows:
        print("    %-34s%9.2f%9.2f%8.2f%s"
              % (nm, dem, allw, sf, "" if sf >= SF_MIN else "  [!]"))
        if sf < SF_MIN:
            fails.append("칼럼 %s SF %.2f" % (nm, sf))
    print("  중간축: **COTS 강 중실 Ø%.0f** (강도식 최소 Ø%.1f -> 환봉 계단 올림), "
          "전단 %.1f MPa / 허용 %.0f -> SF %.2f"
          % (cs["d_int"], cs["d_int_req"], cs["tau_int"], PIN_STEEL_TAU,
             cs["SF_int"]))
    print("    왜 PLA 가 아닌가(둘 다 수치): (1) 종전 PLA Ø34/22 는 같은 T 에서 "
          "SF %.2f 로 **미달**이었고(무검증 통과)," % cs["SF_int_pla_old"])
    print("        (2) PLA 로 SF%.0f 를 채우려면 메인과 같은 Ø%.0f 가 필요한데 그 자리는"
          % (SF_MIN, cs["od_int_pla"]))
    print("        쇼크타워 다리C 회랑이라 안 들어간다(column_clearance_report 실측).")
    if cs["SF_int"] < SF_MIN:
        fails.append("중간축 SF %.2f" % cs["SF_int"])
    print("  [정직] 하단 'D컷'은 **강재 COTS U조인트**가 받는다. PLA 소켓으로 받으면:")
    print("    Ø%.0f 축 D컷(깊이 %.1f) 현 %.1f mm, 유효반경 %.1f mm ->"
          % (pin["d"], pin["flat"], cs["dcut_chord"], cs["dcut_reff"]))
    print("    필요 물림길이 L = T/(현 x r x (17/2)) = **%.0f mm** (실제 %.0f mm)"
          % (cs["dcut_L_pla"], cs["dcut_engage"]))
    print("    -> %0.1f배 부족. 그래서 칼럼 하단은 COTS 강 DD U조인트 + 강 중간축이고,"
          % (cs["dcut_L_pla"] / max(cs["dcut_engage"], 1e-9)))
    print("       PLA 는 상단 조인트 위(메인 칼럼 튜브)부터만 쓴다 - 상단 요크와는")
    print("       **육각**(면 6개 분담)으로 물린다.")
    return fails


def pedal_report():
    """페달 배치/비/강도. 케이블 체인은 suspension3d.park_mech 가 준 값만 쓴다."""
    fails = []
    ps = pedal_sizing()
    M = ps["mech"]
    pg = pedal_geom()
    print("-" * 78)
    print("  [MECH-3] 페달 어셈블리 (바닥힌지 오르간형, 크로스멤버 후면 T슬롯)")
    print("-" * 78)
    print("  피벗 (x %.0f, z %.0f) + 암 %.0f @ %.0fdeg -> 패드 중심 (x %.0f, z %.0f)"
          % (pg["piv"][0], pg["piv"][2], PED["arm"], PED["tilt"], pg["pad"][0],
             pg["pad"][2]))
    print("  패키징: 박스 x %.0f~%.0f, z %.0f~%.0f -> 타이로드 스윕(z 277~295)과 랙"
          % (PED["box_x"][0], PED["box_x"][1], PED["box_z"][0], PED["box_z"][1]))
    print("          하우징(z 271~303) **아래**를 지난다. 플로어팬(x<=750)엔 닿지 않는다.")
    print("  브레이크 페달비 = L_arm/r_cam = %.0f/%.0f = **%.2f**"
          % (ps["L_arm"], ps["r_cam"], ps["ratio"]))
    print("    입력: suspension3d.park_mech F_lever = %.0f N (좌우 %d코너 이퀄라이저)"
          % (M["F_lever"], M["n_corner"]))
    print("    -> 페달력 %.0f N (설계 상한 %.0f N) %s"
          % (ps["F_pedal"], PEDAL_F_OK, "OK" if ps["F_pedal"] <= PEDAL_F_OK * 1.05
             else "[!]"))
    if ps["F_pedal"] > PEDAL_F_OK * 1.05:
        fails.append("페달력 %.0f N" % ps["F_pedal"])
    print("    행정: 케이블 %.2f mm x 페달비 %.2f x 슬랙배수 %.1f = **%.0f mm**"
          % (ps["s_cable"], ps["ratio"], ps["slack_k"], ps["s_pedal"]))
    print("    (슬랙배수는 케이블 신장 + 라이닝 마모 + 조립 유격을 덮는 설계 여유다)")
    print("  구조(남용 %.0fN, 과도허용):" % PEDAL_F_MAX)
    rows = (("브레이크 암 뿌리굽힘 %.0fx%.0f" % (ps["w_arm"], ps["t_arm"]),
             ps["sig_arm"], PLA_BEND, ps["SF_arm"]),
            ("피벗 보어 지압(강부싱 Ø%.0f)" % ps["d_bush"], ps["p_bush"], PLA_COMP,
             ps["SF_piv_bore"]),
            ("피벗 축 이중전단 (강 Ø%.0f)" % ps["d_piv"], ps["tau_piv"],
             PIN_STEEL_TAU, ps["SF_piv_pin"]),
            ("스로틀 암 %.0fx%.0f (남용 %.0fN)" % (ps["thr_w"], ps["thr_t"],
                                              THROTTLE_F),
             ps["thr_sig"], PLA_BEND, ps["thr_SF"]))
    print("    %-34s%9s%9s%8s" % ("항목", "수요MPa", "허용MPa", "SF"))
    for nm, dem, allw, sf in rows:
        print("    %-34s%9.2f%9.2f%8.2f%s"
              % (nm, dem, allw, sf, "" if sf >= SF_MIN else "  [!]"))
        if sf < SF_MIN:
            fails.append("페달 %s SF %.2f" % (nm, sf))
    print("    박스 -> 크로스 T슬롯: M %.1f N.m, 볼트열 간격 %.0f -> 볼트 1개 %.0f N "
          "(M%.0f x%d, 8.8 전단 %.0f N -> SF %.1f)"
          % (ps["M_box"] / 1000, ps["bolt_span"], ps["F_bolt"], PED["bolt_d"],
             PED["n_bolt"], PIN_STEEL_TAU * math.pi * PED["bolt_d"] ** 2 / 4,
             PIN_STEEL_TAU * math.pi * PED["bolt_d"] ** 2 / 4 / ps["F_bolt"]))
    rec = strap_recess()
    print("    크로스 후면(x=%.0f) 공유: 타워 발 U스트랩 웹이 먼저 앉는다 -> 박스 전면"
          % PED["cross_x_back"])
    print("      웹에 %.1fmm 리세스 %d밴드 (Y %s) -> 적층 '크로스|스트랩|박스', 간섭 0."
          % (FOOT_STRAP["fl_t"], len(rec),
             " ".join("%.0f~%.0f" % (r[2], r[3]) for r in rec if r[3] > 0)))
    print("      볼트 보어 지압: 온전 웹 %.0fmm %.1f MPa (SF %.2f) / 리세스 웹 %.0fmm "
          "%.1f MPa (SF %.2f, 허용 %.0f)"
          % (ps["t_web"], ps["p_web"], ps["SF_web"], ps["t_web_rec"],
             ps["p_web_rec"], ps["SF_web_rec"], PLA_COMP))
    if ps["SF_web_rec"] < SF_MIN:
        fails.append("페달박스 리세스 웹 볼트 지압 SF %.2f" % ps["SF_web_rec"])
    print("  스로틀: COTS 홀센서/포텐셔미터 %0.0fx%0.0fx%0.0f 자리 + TPU 리턴 Ø%.0f "
          "(복원력 %.0f N)" % (*PED["sensor"], ps["thr_ret_od"], ps["thr_F_ret"]))
    print("  브레이크 페달 -> 케이블 클레비스 r%.0f -> 이퀄라이저 -> 좌우 코너 캠."
          % ps["r_cam"])
    print("  [정직] 유지(주차) 래칫은 **콕핏 레버**가 갖는다 - 코너 캠 행정이 %.1fdeg"
          % M["rot_deg"])
    print("         뿐이라 코너에 래칫을 두면 톱니 1개가 전 행정보다 크다.")
    return fails


def belt_report():
    """시트벨트 앵커: 위치 + '프린트 앵커 금지' 근거를 수치로."""
    fails = []
    pts = belt_points()
    print("-" * 78)
    print("  [MECH-3] 시트벨트 앵커 (4점 하네스) - **위치만**, 프린트 앵커 금지")
    print("-" * 78)
    print("  요구하중 %.0f N/앵커 (FMVSS 210 = 3000 lbf, 문헌 라벨)" % BELT_REQ_N)
    a_pl = BELT["plate"][0] * BELT["plate"][2]
    print("  PLA 로 만들면: 판재 %.0fx%.0f 단면 %.0f mm2 -> %.0f MPa "
          "= PLA 과도허용 %.0f MPa 의 **%.0f배**"
          % (BELT["plate"][0], BELT["plate"][2], a_pl, BELT_REQ_N / a_pl, PLA_BEND,
             (BELT_REQ_N / a_pl) / PLA_BEND))
    print("  -> 프린트 앵커는 안전 부적합이다. 앵커 판/볼트는 전량 COTS 강재")
    print("     (%s + 강판 %0.0fx%0.0fx%0.0f)로만 쓴다."
          % (BELT["bolt"], *BELT["plate"]))
    st = {"lap_in": ("AL8080 척추 T슬롯(터널 상면 착좌 + 스페이서 볼트)", True),
          "lap_out": ("아웃보드 구조 없음 (실/사이드는 비구조 PLA)", False),
          "sho_in": ("하네스 바 없음 (등받이 뒤 상부 구조 부재)", False),
          "sho_out": ("하네스 바 없음", False)}
    for k, p in pts.items():
        nm, ok = st[k]
        print("    %-8s (%7.0f, %7.0f, %7.0f)  체결 대상: %-42s %s"
              % (k, p[0], p[1], p[2], nm, "OK" if ok else "[PENDING 구조]"))
    print("  [정직] 랩 인보드 앵커는 H점 뒤 %.0fmm 다 - 배터리 크래들이 척추 상면을"
          % abs(BELT["lap_dx"]))
    print("         점유해 그 앞에는 앉을 자리가 없다(하네스 랩벨트 허용 대역 상한).")
    print("  [정직] 4점 중 1점만 실제 금속 구조(척추)에 닿는다. 나머지 3점은 EXO")
    print("         트러스/하네스 바가 들어와야 성립한다 - REQ 미결로 등재할 항목이고")
    print("         현 상태로 '벨트 장착 가능'이라고 주장하지 않는다.")
    print("  [정직] AL8080 T슬롯 너트 인발 강도(문헌 수 kN)가 %.0fN 요구에 못 미친다."
          % BELT_REQ_N)
    print("         -> 척추 관통 볼트 + 반대면 백킹 플레이트로만 성립(조립서 명기).")
    return fails


def bedfit_report(comp=None):
    fails = []
    comp = build_cockpit() if comp is None else comp
    print("-" * 78)
    print("  [MECH-3] 콕핏 프린트 부품 베드핏 (%.0f^3)" % BED[0])
    print("-" * 78)
    seen = set()
    for c in comp.children:
        lbl = c.label or "?"
        if lbl in seen or not (lbl.startswith("PLA_") or lbl.startswith("TPU_")):
            continue
        seen.add(lbl)
        f = bed_fit(c)
        n = sum(1 for x in comp.children if x.label == lbl)
        print("    %s %-28s %6.0f x %6.0f x %6.0f  (x%d)"
              % ("OK " if f["fits"] else "[!]", lbl, f["dx"], f["dy"], f["dz"], n))
        if not f["fits"]:
            fails.append("베드 초과 %s" % lbl)
    cots = sorted({c.label for c in comp.children
                   if (c.label or "").startswith(("STEEL_", "COTS_"))})
    print("    COTS(구매): " + ", ".join(cots))
    return fails


def report():
    fails = []
    comp = build_cockpit()
    print("=" * 78)
    print("  [MECH-3] 콕핏 - 운전을 물리적으로 가능하게 (공식 / 수치 / SF)")
    print("=" * 78)
    fails += column_report()
    fails += column_clearance_report(comp)
    fails += pedal_report()
    fails += ergo_report(comp)
    fails += belt_report()
    fails += bedfit_report(comp)
    print("=" * 78)
    if fails:
        print("실패 %d건:" % len(fails))
        for f in fails:
            print("  -", f)
    else:
        print("콕핏 전 항목 통과 (SF >= %.1f, 인체정합 OK, 베드핏 초과 0)" % SF_MIN)
    return fails, comp


if __name__ == "__main__":
    f, comp = report()
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/cockpit.step")
    print("-> car/outputs/cockpit.step  (솔리드 %d, 부피>0 %s)"
          % (len(comp.solids()), all(s.volume > 0 for s in comp.solids())))
    sys.exit(1 if f else 0)
