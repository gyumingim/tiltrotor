"""알루미늄 T-슬롯 백본 섀시 3D 생성기 (build123d) -> STEP.

원가·하중 최소화 결정(사용자):
  알루미늄은 '하중 경로'에만. = 중앙 척추 8080 1개 + 전/후 축 크로스멤버 2개. 그 외 전부 PLA/TPU.
  - 척추 굽힘(동하중 2x, 단순지지 등분포): M=wL^2/8, sigma=M/Z, 처짐 5wL^4/384EI -> SF 3.2, 7.5mm.
  - 바퀴 하중 척추서 ±625mm 캔틸레버: 4040=SF0.8(터짐) -> **4080 채택(SF4.4)**.
프로파일 단면은 실제 T-슬롯(외곽 라운드 + 셀 중앙보어 + 면당 슬롯홈)으로 모델링(현실감).
"""
from __future__ import annotations
import math
import numpy as np
import build123d as bd

# 프로파일: (폭,높이, kg/m, 강축 I[mm^4], 셀 nx x ny). I=Bosch/Misumi 공개 라벨.
PROFILES = {
    "8080": dict(w=80, h=80, kg_m=5.5, I=1.539e6, nx=2, ny=2),
    "4080": dict(w=40, h=80, kg_m=4.14, I=1.00e6, nx=1, ny=2),
    "4040": dict(w=40, h=40, kg_m=2.36, I=0.09e6, nx=1, ny=1),
}
AL_YIELD = 110.0     # MPa 6063-T5 스펙 최소 항복(ASTM B221). 典型치 145는 낙관적이라 최소치 채택(보수)
AL_E = 69000.0       # MPa
STEEL_YIELD = 250.0  # MPa 구조용강 S275/SS400 항복 하한(문헌라벨)
STEEL_E = 210000.0   # MPa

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
# 타워 발이 크로스멤버에 거는 X(전후) 반력 [(y, Fx N)] — suspension3d.tower_report
# 측당 다리 축력의 X성분(발A 압축/발B 인장). 크로스멤버 '면내(약축) 굽힘'을 만든다.
# __main__ 에서 tower_report 실측과 교차확인한다(선언-구현 간극 금지).
TOWER_FOOT_FX = ((460.0, -1500.0), (250.0, 5385.0))

# T슬롯 립(체결면 벽) 두께 [mm]. 40/80계열 벤더 단면도 전형값(문헌라벨).
# 본 3D 프로파일 단면은 '솔리드 근사'라 모델에서 실측할 수 없다 -> 슬롯 벽
# 베어링 계산은 이 보수값을 쓴다(joints.py 도 같은 상수를 import).
SLOT_LIP_T = 2.0

# 시트 마운트: 척추 '하면'에 걸리는 횡빔 2개 + 그 위 종레일 4개 + 척추 측면 클램프.
# 하면 걸침 이유: 척추(y+-40)를 관통할 수 없고, 측면 슬롯 볼트군에 314Nm 커플을
# 걸면 T너트 인발이 지배한다. 하면 통과 연속빔이면 좌우 시트 하중의 모멘트가
# 빔 내부에서 상쇄되고 조인트는 전단(2kN급)만 받는다.
SEAT_MOUNT = dict(
    beam_x=(-60.0, 200.0),              # 횡빔 X 위치(시트 쿠션 x -150~290 아래)
    beam_sec=(40.0, 40.0, 2.0),         # 각강관 40x40x2 (X폭, Z높이, 두께)
    beam_half_y=428.0,                  # 사이드실(y=432) 4mm 클리어
    rail_x=(-80.0, 220.0),              # 종레일 X 범위(두 횡빔을 모두 덮음)
    rail_y=(250.0, 405.0),              # 종레일 Y(시트 베이스 y 125~595 안, 실 회피)
    rail_sec=(40.0, 45.0, 2.0),         # 각강관 40(Y)x45(Z)x2 — 상면=시트 하면 z230
    clamp=(60.0, 8.0, 65.0),            # 척추 측면 클램프 판(X, Y두께, Z)
)
SEAT_Z_TOP = 5.0                        # 레일 상면 로컬 z (= 차량 230 = 시트 하면)

# 쇼크타워 후방 브레이스가 물리는 척추 상면 새들(좌우 타워 공용, 1개)
SADDLE = dict(x=790.0, lx=70.0, ly=190.0, t=8.0, flange_t=8.0, flange_h=40.0,
              foot_y=55.0)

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
SADDLE_TIE = dict(lap_x=(757.0, 825.0), lap_w=46.0, lap_t=6.0, n_bolt=4,
                  step_x=8.0, run_w=230.0, run_t=4.0,
                  key_w=7.0, key_d=5.0, key_gap=88.0, key_inset=2.0)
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


def cross_x(wheelbase_m=2.1, axle_clear=150.0, front=True):
    """축 크로스멤버 중심 X (단일 진실원천: _segments / saddle_tie / assembly 정합).
    축선과 겹치는 구동 반축을 피해 axle_clear 만큼 안쪽으로 오프셋(D7 해소)."""
    x = wheelbase_m * 1000.0 / 2.0 - axle_clear
    return x if front else -x


def _segments(length_m=3.0, wheelbase_m=2.1, cross_half_y=CROSS_HALF_Y,
              axle_clear=150.0):
    """최소 알루미늄 부재: 척추 8080 + 전/후 축 크로스 4080. (그 외 전부 PLA/TPU)

    크로스 Y 반폭은 트랙 반폭이 아니라 CROSS_HALF_Y(=500) 이다: 종전 +-625는
    바퀴 중심면까지 뻗어 림/스포크를 관통했다(배치4 발견, 293,800mm^3)."""
    L = length_m * 1000
    segs = [((-L / 2, 0, 0), (L / 2, 0, 0), "8080")]        # 척추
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
    """쇼크타워 후방 브레이스 받침 새들(강판). 척추 상면에 얹히고 양 측면 T슬롯에 체결.
    프레임 로컬 좌표(척추 중심 z=0). 좌우 타워가 공용으로 쓴다."""
    s = SADDLE
    parts = []
    top = bd.Pos(s["x"], 0, Z_TOP + s["t"] / 2) * bd.Box(s["lx"], s["ly"], s["t"])
    top.label = "STEEL_saddle"                      # 상판: 하면 z=+40 = 척추 상면 접촉
    parts.append(top)
    for sd in (+1, -1):                             # 측면 플랜지(슬롯 z=+20 체결)
        fl = bd.Pos(s["x"], sd * (SPINE_HALF_W + s["flange_t"] / 2),
                    Z_TOP - s["flange_h"] / 2) * \
            bd.Box(s["lx"], s["flange_t"], s["flange_h"])
        fl.label = "STEEL_saddle_flange"            # 내측면 y=+-40 = 척추 측면 접촉
        parts.append(fl)
    return parts


def saddle_tie(wheelbase_m=2.1, axle_clear=150.0):
    """새들 -> 전축 크로스 X방향 타이 플레이트(강재, 좌우 타워 공용 1장).

    형상(프레임 로컬): 새들 상판 위 랩(z 48~54) -> 스텝 -> 척추/크로스 상면 종주판
    (z 40~44) -> 크로스 상면 T슬롯에 물리는 전단 키 2조각(z 35~40).
    새들이 -X로 미끄러지려 하면 키가 슬롯 벽에 '기하학적으로' 걸린다(마찰 무관)."""
    t = SADDLE_TIE
    x_slot = cross_x(wheelbase_m, axle_clear)        # 4080 상면 T슬롯 중심 X(셀 1개)
    x0, x1 = t["lap_x"]
    z_lap0 = Z_TOP + SADDLE["t"]                     # 새들 상판 상면 = +48
    z_lap1 = z_lap0 + t["lap_t"]
    lap = bd.Pos((x0 + x1) / 2, 0, (z_lap0 + z_lap1) / 2) * \
        bd.Box(x1 - x0, t["lap_w"], t["lap_t"])
    xs1 = x1 + t["step_x"]                           # 스텝: 랩 상면 -> 종주판 하면
    step = bd.Pos((x1 + xs1) / 2, 0, (Z_TOP + z_lap1) / 2) * \
        bd.Box(t["step_x"], t["run_w"], z_lap1 - Z_TOP)
    run_x1 = x_slot + PROFILES[CROSS_PROFILE]["w"] / 2.0     # 크로스 전면(x=920)까지
    run = bd.Pos((x1 + run_x1) / 2, 0, Z_TOP + t["run_t"] / 2) * \
        bd.Box(run_x1 - x1, t["run_w"], t["run_t"])
    solid = lap + step + run
    ky = t["run_w"] / 2.0 - t["key_inset"]           # 키 바깥 끝(종주판보다 2mm 안쪽)
    for sd in (+1, -1):                              # 중앙 key_gap 은 체결볼트용 공백
        y0, y1 = sd * t["key_gap"] / 2.0, sd * ky
        solid = solid + bd.Pos(x_slot, (y0 + y1) / 2, Z_TOP - t["key_d"] / 2) * \
            bd.Box(t["key_w"], abs(y1 - y0), t["key_d"])
    solid.label = "STEEL_saddle_tie"
    return [solid]


def seat_mounts():
    """시트 하중경로(프레임 로컬): 척추 하면 횡빔 2 + 종레일 4 + 측면 클램프 4."""
    m = SEAT_MOUNT
    bw, bh, bt = m["beam_sec"]
    rw, rh, rt = m["rail_sec"]
    cx, cy, cz = m["clamp"]
    parts = []
    for xb in m["beam_x"]:
        beam_z = Z_BOT - bh / 2.0                   # 상면 = 척추 하면(z=-40) 접촉
        tb = bd.Pos(xb, 0, beam_z) * _rect_tube(bw, 2 * m["beam_half_y"], bh, bt, axis="Y")
        tb.label = "STEEL_seat_beam"
        parts.append(tb)
        for sd in (+1, -1):                         # 척추 측면 클램프(빔 상면~슬롯 z=+20)
            cl = bd.Pos(xb, sd * (SPINE_HALF_W + cy / 2), Z_BOT + cz / 2) * \
                bd.Box(cx, cy, cz)
            cl.label = "STEEL_seat_clamp"
            parts.append(cl)
    rx0, rx1 = m["rail_x"]
    for sd in (+1, -1):
        for yr in m["rail_y"]:
            rl = bd.Pos((rx0 + rx1) / 2, sd * yr, SEAT_Z_TOP - rh / 2) * \
                _rect_tube(rx1 - rx0, rw, rh, rt, axis="X")
            rl.label = "STEEL_seat_rail"            # 하면 z=-40(빔 상면), 상면 z=+5(시트 하면)
            parts.append(rl)
    return parts


def build_frame(length_m=3.0, width_m=1.5, mounts=True, **kw):
    parts = []
    for p1, p2, prof in _segments(length_m):
        bar = beam(p1, p2, prof)
        bar.label = f"AL{prof}"
        parts.append(bar)
    if mounts:                                      # B4: 하중경로 마운트(강재)
        parts += spine_saddle()
        parts += saddle_tie()                        # D-6: 새들 X 정지구조
        parts += seat_mounts()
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


def strength_report(m_total_kg=337.0, wheelbase_m=2.1, track_m=1.25, dyn=2.0,
                    foot_fx=TOWER_FOOT_FX):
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
                             SF_sum=AL_YIELD / s_sum))


def _Z_hollow(b, h, t):
    """중공 사각단면 굽힘 단면계수 Z=I/(h/2) [mm^3] (b=폭, h=높이, 하중은 h방향)."""
    I = (b * h ** 3 - (b - 2 * t) * (h - 2 * t) ** 3) / 12.0
    return I / (h / 2.0), I


def seat_mount_report(occupant_kg=100.0, dyn=2.0, y_cg=360.0, n_beam=2):
    """시트 마운트 강도(공식): 탑승자 100kg x 2g -> 횡빔 캔틸레버 굽힘 + 레일 등분포.

    척추 하면 연속빔이라 좌우 시트 모멘트는 빔 내부에서 상쇄되고, 척추 조인트는
    수직 전단만 받는다(볼트 커플 인발 없음). 굽힘 최대점 = 척추 측면(y=+-40).
    """
    m = SEAT_MOUNT
    bw, bh, bt = m["beam_sec"]
    rw, rh, rt = m["rail_sec"]
    W = occupant_kg * 9.81 * dyn                    # 시트 1개 동하중 [N]
    per_beam = W / n_beam                           # 빔 1개가 받는 시트 하중
    arm = y_cg - SPINE_HALF_W                       # 캔틸레버 팔(척추 측면->시트 CG)
    M = per_beam * arm                              # [N.mm]
    Zb, Ib = _Z_hollow(bw, bh, bt)
    sig_b = M / Zb
    dfl = per_beam * arm ** 3 / (3 * STEEL_E * Ib)  # 캔틸레버 처짐 근사
    span = m["rail_x"][1] - m["rail_x"][0]
    Mr = per_beam * span / 8.0                      # 레일 등분포 단순지지 M=wL^2/8
    Zr, _Ir = _Z_hollow(rw, rh, rt)
    sig_r = Mr / Zr
    shear_joint = W * 2 / n_beam                    # 빔 1개당 척추 전달 전단(좌우 시트)
    return dict(W=W, M_Nm=M / 1000, sigma_beam=sig_b, SF_beam=STEEL_YIELD / sig_b,
                defl=dfl, sigma_rail=sig_r, SF_rail=STEEL_YIELD / sig_r,
                shear_joint=shear_joint, arm=arm, Zb=Zb, Zr=Zr)


def saddle_report(F_brace=5838.0, e_brace=(-0.690, -0.437, -0.576)):
    """새들 강도: 쇼크타워 후방 브레이스 반력(기본값 = suspension3d.tower_report 산출)."""
    s = SADDLE
    Fz = abs(F_brace * e_brace[2])                  # 수직 성분
    Fx = abs(F_brace * e_brace[0])                  # 전후 성분(T슬롯 길이방향 = 마찰지배)
    arm = s["foot_y"] - SPINE_HALF_W                # 척추 측면 밖 15mm 지점 가력
    M = Fz * arm
    Z = s["lx"] * s["t"] ** 2 / 6.0                 # 상판 굽힘(폭 lx, 두께 t)
    sig = M / Z
    return dict(Fz=Fz, Fx=Fx, M_Nm=M / 1000, sigma=sig, SF=STEEL_YIELD / sig,
                friction_demand=Fx)


def saddle_stop_report(F_brace=5838.0, e_brace=(-0.690, -0.437, -0.576),
                       n_side=2, mu=0.20, tnut_preload=3000.0, n_flange_bolt=4):
    """새들 X 정지구조(타이 플레이트) 폐합 검증 — 공식.

    수요: 브레이스 X분력 x 좌우 타워 수(n_side). 새들은 좌우 공용 1개이므로 두 타워의
    -X 분력이 '합산'된다(Y분력은 상쇄). 종전 saddle_report 는 측당 값만 봤다.
    용량경로: (1) 종주판 인장 (2) 랩 볼트군 전단(강-강) (3) 전단 키 -> 크로스 상면
    T슬롯 립 베어링(AL, 지배 예상). (4)는 참고용 종전 경로(플랜지 볼트 마찰).
    """
    t = SADDLE_TIE
    Fx1 = abs(F_brace * e_brace[0])                  # 측당 X 수요 [N]
    Fx = Fx1 * n_side                                # 새들 총 X 수요 [N]
    A_run = t["run_w"] * t["run_t"]                  # 종주판 인장 단면
    sig_run = Fx / A_run
    V_bolt = Fx / t["n_bolt"]                        # 랩 볼트 1개 전단력
    L_key = t["run_w"] - 2 * t["key_inset"] - t["key_gap"]   # 유효 키 접촉 길이
    A_brg = L_key * SLOT_LIP_T                       # 슬롯 립 베어링 면적(보수)
    sig_brg = Fx / A_brg
    F_fric = n_flange_bolt * tnut_preload * mu       # 종전 경로(마찰) 용량
    return dict(Fx1=Fx1, Fx=Fx, A_run=A_run, sigma_run=sig_run,
                SF_run=STEEL_YIELD / sig_run, V_bolt=V_bolt,
                L_key=L_key, A_brg=A_brg, sigma_brg=sig_brg,
                SF_brg=AL_YIELD / sig_brg, F_fric=F_fric, SF_fric=F_fric / Fx)


if __name__ == "__main__":
    import os
    comp = build_frame()
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/frame.step")
    length, mass = frame_length_mass()
    r = strength_report()
    print(f"알루미늄 부재 3개(척추1+축크로스2) . 총길이 {length:.1f}m . 중량 {mass:.0f}kg")
    print(f"척추 8080: 굽힘 {r['spine']['sigma']:.1f}MPa SF {r['spine']['SF']:.1f} 처짐 {r['spine']['delta']:.1f}mm")
    cx = r["cross_x"]
    print(f"축크로스 4080 (Y반폭 {CROSS_HALF_Y:.0f}, 종전 625 -> 바퀴 관통 해소):")
    print(f"  강축 캔틸레버 팔 {r['cross']['arm']:.0f}mm(타워 발A): "
          f"{r['cross']['sigma']:.1f}MPa SF {r['cross']['SF']:.2f}")
    print(f"  약축 면내굽힘(발 X반력 M {cx['M_Nm']:.0f}Nm, Zz {cx['Zz']:.0f}mm3): "
          f"{cx['sigma']:.1f}MPa SF {cx['SF']:.2f}")
    print(f"  코너 합산 {cx['sigma_sum']:.1f}MPa SF {cx['SF_sum']:.2f}"
          + ("" if cx["SF_sum"] >= 2.0 else "  [!] SF<2"))
    # --- B4 마운트 부재 강도(공식) ---
    sm = seat_mount_report()
    print(f"[B4 시트마운트] 시트동하중 {sm['W']:.0f}N(100kg x2g) . 빔1개 캔틸레버팔 "
          f"{sm['arm']:.0f}mm M {sm['M_Nm']:.0f}Nm")
    print(f"  횡빔 40x40x2 각강관: Z {sm['Zb']:.0f}mm3 굽힘 {sm['sigma_beam']:.1f}MPa "
          f"SF {sm['SF_beam']:.2f} 처짐 {sm['defl']:.2f}mm")
    print(f"  종레일 40x45x2: 굽힘 {sm['sigma_rail']:.1f}MPa SF {sm['SF_rail']:.1f} "
          f"(척추 조인트 전단 요구 {sm['shear_joint']:.0f}N)")
    sd = saddle_report()
    print(f"[B4 척추새들] 브레이스 수직분력 {sd['Fz']:.0f}N 팔 15mm M {sd['M_Nm']:.1f}Nm "
          f"-> 상판 8t 굽힘 {sd['sigma']:.1f}MPa SF {sd['SF']:.2f}")
    # --- D-6: 새들 X방향 정지구조(타이 플레이트) ---
    st = saddle_stop_report()
    t = SADDLE_TIE
    print(f"[D-6 새들 X정지구조] 수요 측당 {st['Fx1']:.0f}N x 좌우2 = {st['Fx']:.0f}N "
          f"(-X. Y분력은 좌우 상쇄)")
    print(f"  종전 경로(플랜지 볼트 마찰만): 용량 {st['F_fric']:.0f}N "
          f"SF {st['SF_fric']:.2f}  [!] 미끄럼 지배 -> 구조적 정지구조로 대체")
    print(f"  (1) 종주판 {t['run_w']:.0f}x{t['run_t']:.0f} 인장 A {st['A_run']:.0f}mm2: "
          f"{st['sigma_run']:.1f}MPa SF {st['SF_run']:.1f}")
    print(f"  (2) 새들 상판 랩 볼트 {t['n_bolt']}xM8 전단력 {st['V_bolt']:.0f}N/볼트 "
          f"(볼트 상세 -> joints.py)")
    print(f"  (3) 전단 키 -> 크로스 T슬롯 립 베어링 L {st['L_key']:.0f}mm x "
          f"립 {SLOT_LIP_T:.1f}mm = {st['A_brg']:.0f}mm2: {st['sigma_brg']:.1f}MPa "
          f"SF {st['SF_brg']:.2f}" + ("" if st["SF_brg"] >= 3.0 else "  [!] SF<3"))
    print(f"  지배모드: 슬롯 립 베어링(AL) SF {st['SF_brg']:.2f} >= 3 요구 충족"
          if st["SF_brg"] >= 3.0 else "  [!] 지배모드 SF<3")
    # --- 교차확인: 하드코딩한 타워 반력이 suspension3d 실측과 맞는지 ---
    try:
        import sys as _s, os as _o
        _s.path.insert(0, _o.path.dirname(_o.path.dirname(_o.path.abspath(__file__))))
        from ev.suspension3d import tower_report
        import numpy as _np
        tr = tower_report(side=+1)
        n = tr["nodes"]
        fy_a = float(n["feet"][0][1])
        fx = []
        for i in (0, 1):
            e = (n["feet"][i] - n["p0"]) / _np.linalg.norm(n["feet"][i] - n["p0"])
            fx.append((float(n["feet"][i][1]), float(-tr["legs"][i]["N"] * e[0])))
        eC = (n["feet"][2] - n["p0"]) / _np.linalg.norm(n["feet"][2] - n["p0"])
        fxC = float(-tr["legs"][2]["N"] * eC[0])
        ok_y = abs(fy_a - CROSS_LOAD_Y) < 0.5 and fy_a + 40.0 <= CROSS_HALF_Y
        ok_fx = all(abs(a[1] - b[1]) < 60 for a, b in zip(fx, TOWER_FOOT_FX))
        ok_sd = abs(abs(fxC) - saddle_stop_report()["Fx1"]) < 60
        print(f"[교차확인] suspension3d 실측 발A y={fy_a:.0f} (CROSS_LOAD_Y {CROSS_LOAD_Y:.0f}, "
              f"크로스 끝 {CROSS_HALF_Y:.0f}) -> {'OK' if ok_y else '[!] 불일치'}")
        print(f"  발 X반력 실측 {[(f'{y:.0f}', f'{v:+.0f}') for y, v in fx]} vs 상수 "
              f"{[(f'{y:.0f}', f'{v:+.0f}') for y, v in TOWER_FOOT_FX]} "
              f"-> {'OK' if ok_fx else '[!] 불일치'}")
        print(f"  새들 X 실측 {fxC:+.0f}N/측 -> {'OK' if ok_sd else '[!] 불일치'}")
    except Exception as exc:                            # pragma: no cover
        print(f"[교차확인] suspension3d 로드 실패: {exc}")
    print(f"vols>0: {all(c.volume > 0 for c in comp.children)}  "
          f"부재 {len(comp.children)}개(AL 3 + 강재 마운트 {len(comp.children)-3})")
    print("-> car/outputs/frame.step")
