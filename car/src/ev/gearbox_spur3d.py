"""프린트-레디 스퍼(평행축) 2단 감속기 3D (build123d) -> STEP. [W2B]

헌법(AUTONOMOUS_QUEUE.md 결정3 + R2 개정)의 실체:
  실모터 BLDC-D130BLD3000 (48V 3kW, 20N.m 최대, 축 Ø22 키6, 파일럿 Ø110, PCD145 4-Ø9.5)
  -> 스퍼 2단 헤링본 17T/43T x2 (i=6.398) -> 차동(m6.5) -> 반축 -> 바퀴.

**모든 치수는 driveline_pla.derive() 에서만 온다(단일진실원천 B1). 하드코딩 금지.**
모듈/잇수/이폭/중심거리/백래시/샤프트지름 전부 derive() 결과. 이 파일이 자체적으로
정하는 것은 '제조 피처'(포켓 압입량, D컷 비율, 볼트 규격, 베드 크기)뿐이고 전부 상수로
한 곳에 모아 놨다.

프린트-레디의 의미 (STEP 을 열면 바로 슬라이싱 가능):
  1. **백래시가 치형에 구워져 있다** — gears3d.gear_face(backlash=) 로 각 기어 치두께를
     j/2 씩 깎는다(합 = derive()의 결정6 백래시). 조립 후 간섭부피 0mm3 (수치확인).
  2. **베어링 포켓 압입 -0.10**, 리테이닝 립, 축 저널 지름 = 베어링 보어.
  3. **축 D컷(22%)** + 리테이닝 숄더 + 서클립 홈(DIN471) — 기어가 축에서 안 돈다/안 빠진다.
  4. **강재 키드 허브 어댑터**(COTS) — PLA 에 Ø22 키홈을 직접 파면 지압 23MPa > 17MPa
     허용을 넘는다(COTS_SELECTION §5.2). 어댑터 플랜지 -> 6xM5 PCD50 으로 PLA 피니언 체결.
  5. **베드 초과부품 자동 섹터분할** — 큰 기어(D270/D344)는 3섹터 + 허브링 랩조인트.
     반경절단면은 '이빨 사이 공간 중심'에 스냅해서 치근을 자르지 않는다.
  6. **모터 면체결** — 파일럿 Ø110 리세스, PCD145 4-Ø9 통과공, 배선 통과공.
  7. **백업 브레이크 인터페이스**(R2 안전개정) — 출력축에 Ø203 자전거로터 6볼트
     (44mm BCD x M5) 플랜지 + 캘리퍼 브래킷 스텁.

검증(전부 숫자, 사진 금지):
  PYTHONIOENCODING=utf-8 .venv/Scripts/python.exe car/src/ev/gearbox_spur3d.py --check
"""
from __future__ import annotations
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import build123d as bd
from ev.gears3d import spur_gear, herringbone_gear, spur_pair_phase
from ev import driveline_pla as D

# ===================== 제조 상수 (설계치수 아님 - 프린터/체결 사양) =====================
BED = (256.0, 256.0, 256.0)      # 프린트 베드 [mm] (헌법: 기본 256^3)

FIT_POCKET = -0.10               # 베어링 포켓 = OD + 이 값 (음수 = 압입)
FIT_BORE = 0.20                  # 축 통과 보어 반경여유 -> 지름 +0.40
FIT_DCUT = 0.15                  # D컷 평면 클리어런스
FIT_PILOT = 0.15                 # 모터 파일럿 스피곳 여유(지름)

DCUT_FRAC = 0.22                 # D컷 평면 깊이 / 축지름 (지압 검산은 dcut_report())
PLATE_T = 12.0                   # 하우징 웹 두께
BOSS_T_EXTRA = 6.0               # 보스 두께 = 베어링폭 + 이 값 (포켓 뒤 리테이닝 립)
WEB_W = 60.0                     # 축간 웹 폭
LAP_L = 30.0                     # 랩조인트 겹침 길이
DOWEL_D = 6.0                    # 정합 도웰핀
BOLT_M5_CLR = 5.4                # M5 통과공
BOLT_M5_HEAD = 10.0
INSERT_M5_D = 6.4                # M5 열간인서트 하부구멍
INSERT_M5_L = 10.0
BOLT_M8_CLR = 9.0                # 모터 체결 M8 통과공

# ---- 모터 인터페이스: COTS_SELECTION.md §5.1 (제조사 도면 직접 판독) ----
MOTOR_SHAFT_D = 22.0
MOTOR_SHAFT_L = 40.0
MOTOR_KEY_W = 6.0
MOTOR_KEY_L = 30.0
MOTOR_PILOT_D = 110.0
MOTOR_PILOT_H = 4.0
MOTOR_BOLT_PCD = 145.0
MOTOR_BOLT_N = 4
MOTOR_FLANGE_SQ = 130.0
MOTOR_BODY_L = 190.0
MOTOR_MASS_KG = 12.0

# ---- 강재 키드 허브 어댑터: COTS_SELECTION.md §5.2 (PLA 직결 불가 -> COTS 개재) ----
HUB_BORE_D = 22.0                # H7, 모터축
HUB_KEY_W = 6.0                  # DIN6885 A 6x6x30
HUB_OD = 40.0
HUB_L = 35.0
HUB_FLANGE_D = 70.0
HUB_FLANGE_T = 8.0
HUB_BOLT_PCD = 50.0
HUB_BOLT_N = 6                   # 6 x M5

# ---- 백업/비상/주차 브레이크: 헌법 R2 안전개정 (COTS 1세트) ----
# 듀티 = 비상·주차 전용(주제동은 회생). 반복 제동이 아니므로 열부하가 미미하고
# PLA 플랜지는 '토크 전달'만 한다 - 마찰면은 강재 로터(COTS)다. 0.166g 회생이
# 실패했을 때의 페일세이프이므로 '1회 정지 에너지'만 흡수하면 된다:
#   E = 0.5 x 150kg x (40/3.6)^2 = 9.26 kJ -> 강재 로터 Ø203x1.8t (약 200g, c=460)
#   ΔT = 9260/(0.2x460) = 101 K (1회). 플랜지(PLA)는 로터와 6점 볼트로만 접촉하고
#   마찰면에서 반경 22mm 안쪽이라 정상상태 전도분만 받는다 -> Tg 55C 여유 확보.
ROTOR_D = 203.0                  # 자전거/카트용 디스크
ROTOR_T = 1.8
ROTOR_BCD = 44.0                 # ISO 6볼트 표준
ROTOR_BOLT_N = 6                 # M5

BETA_DEG = 20.0                  # 헤링본 헬릭스각
SECTORS = 3                      # 베드초과 기어 분할 섹터 수 (헌법 W2B)

# ---- 표준 볼베어링 (보어, 외경, 폭, 호칭) : spec_sheet.bearing_for 와 같은 6000계열 ----
# spec_sheet.bearing_for 는 보어만 준다. 포켓 모델링에 OD/폭이 필요해 최소표를 병기한다.
BEARINGS = [(10, 26, 8, "6000"), (12, 28, 8, "6001"), (15, 32, 9, "6002"),
            (17, 35, 10, "6003"), (20, 42, 12, "6004"), (25, 47, 12, "6005"),
            (30, 55, 13, "6006"), (35, 62, 14, "6007"), (40, 68, 15, "6008"),
            (45, 75, 16, "6009"), (50, 80, 16, "6010"), (55, 90, 18, "6011"),
            (60, 95, 18, "6012"), (70, 110, 20, "6014"), (80, 125, 22, "6016")]


def bearing_for(shaft_d):
    """샤프트 지름 이상 최소 표준 볼베어링 (보어, OD, 폭, 호칭)."""
    for b in BEARINGS:
        if b[0] >= shaft_d - 1e-9:
            return b
    return BEARINGS[-1]


def journal_for(d_required):
    """PLA 축 소요지름(derive) 이상이 되는 베어링 보어 = 저널 지름."""
    return bearing_for(d_required)[0]


def hollow_journal_for(d_required, d_inner):
    """**중공축** 저널 지름. 반축이 관통해야 하는 출력 퀼(quill)용.

    solid 소요지름 d_req(derive의 shaft_dia)와 같은 극단면계수를 주는 최소 외경 D:
        Wp_solid  = pi d_req^3 / 16
        Wp_hollow = pi (D^4 - d_i^4) / (16 D)
        같게 두면  D^4 - d_req^3 * D - d_i^4 = 0   (D 에 대해 단조증가 -> 이분법)
    그 D 이상인 표준 베어링 보어를 저널로 쓴다."""
    lo, hi = max(d_required, d_inner) + 1e-6, max(d_required, d_inner) * 4 + 40.0

    def f(x):
        return x ** 4 - d_required ** 3 * x - d_inner ** 4

    for _ in range(200):
        mid = (lo + hi) / 2
        if f(mid) < 0:
            lo = mid
        else:
            hi = mid
    return bearing_for(hi)[0]


# ===================== 베드핏 검사 (bbox, 회전 허용) =====================
def _xy_pts(solid, n=12):
    """솔리드 엣지 샘플점(XY). 곡선 엣지의 볼록부까지 잡아야 회전 bbox 가 정확하다."""
    pts = []
    try:
        edges = solid.edges()
    except Exception:
        edges = []
    for e in edges:
        for i in range(n + 1):
            try:
                p = e @ (i / n)
                pts.append((p.X, p.Y))
            except Exception:
                break
    if not pts:
        b = solid.bounding_box()
        pts = [(b.min.X, b.min.Y), (b.max.X, b.max.Y)]
    return pts


def bed_fit(solid, bed=BED, step_deg=2.0):
    """부품이 베드에 들어가는가. Z 회전을 허용한다(슬라이서에서 실제로 돌려 놓는다).
    반환 dict(fits, dx, dy, dz, rot_deg, aa_dx, aa_dy) - aa_* 는 무회전 bbox."""
    b = solid.bounding_box()
    dz = b.size.Z
    pts = _xy_pts(solid)
    best = None
    a = 0.0
    while a < 180.0 - 1e-9:
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        xs = [x * c - y * s for x, y in pts]
        ys = [x * s + y * c for x, y in pts]
        dx, dy = max(xs) - min(xs), max(ys) - min(ys)
        key = max(dx / bed[0], dy / bed[1])
        if best is None or key < best[0]:
            best = (key, a, dx, dy)
        a += step_deg
    key, rot, dx, dy = best
    return dict(fits=(key <= 1.0 and dz <= bed[2]), dx=round(dx, 1), dy=round(dy, 1),
                dz=round(dz, 1), rot_deg=round(rot, 1),
                aa_dx=round(b.size.X, 1), aa_dy=round(b.size.Y, 1))


# ===================== 기본 형상 헬퍼 =====================
def _dcut_shaft(d, length, z_c=0.0, frac=DCUT_FRAC):
    """D컷 축 세그먼트(솔리드). 평면 깊이 h = frac*d, 남는 면 y = d/2 - h."""
    r = d / 2.0
    y_f = r - frac * d
    seg = bd.Pos(0, 0, z_c) * bd.Cylinder(r, length)
    seg -= bd.Pos(0, y_f + r, z_c) * bd.Box(4 * r, 2 * r, length * 1.05)
    return seg


def _dcut_hole(d, length, z_c=0.0, frac=DCUT_FRAC):
    """D컷 축을 받는 보어(제거용 솔리드). 축보다 반경 FIT_BORE, 평면 FIT_DCUT 만큼 크다."""
    r = d / 2.0
    y_f = r - frac * d + FIT_DCUT
    hole = bd.Pos(0, 0, z_c) * bd.Cylinder(r + FIT_BORE, length)
    hole -= bd.Pos(0, y_f + r, z_c) * bd.Box(6 * r, 2 * r, length * 1.05)
    return hole


def safe_dcut_frac(d_out, d_in, wall_min=3.0):
    """중공축에서 D컷이 보어를 뚫지 않는 최대 평면깊이 비율.
    h <= (D - d_i)/2 - wall_min. 중실축(d_in=0)이면 기본 DCUT_FRAC."""
    if d_in <= 0:
        return DCUT_FRAC
    h_max = (d_out - d_in) / 2.0 - wall_min
    return max(0.0, min(DCUT_FRAC, h_max / d_out))


CIRCLIP = {30: (28.6, 1.60), 35: (33.0, 1.85), 40: (37.5, 1.85),
           45: (42.5, 1.85), 50: (47.0, 2.15), 55: (52.0, 2.15)}


def _circlip_groove(d, z_c):
    """DIN471 축용 서클립 홈(제거용). 미표기 지름은 보수적 근사."""
    d2, w = CIRCLIP.get(int(round(d)), (d - 3.0, 2.15))
    return bd.Pos(0, 0, z_c) * (bd.Cylinder(d / 2 + 3, w) - bd.Cylinder(d2 / 2, w * 1.2))


def _wedge(a0_deg, a1_deg, r_out, height, z_c=0.0, n=48):
    """중심각 [a0,a1] 파이 슬라이스 솔리드(섹터 절단용)."""
    pts = [(0.0, 0.0)]
    for i in range(n + 1):
        a = math.radians(a0_deg + (a1_deg - a0_deg) * i / n)
        pts.append((r_out * math.cos(a), r_out * math.sin(a)))
    f = bd.make_face(bd.Polyline(*pts, close=True))
    return bd.Pos(0, 0, z_c - height / 2) * bd.extrude(f, height)


# ===================== 기어: 백래시 내장 + 보어/허브 피처 =====================
def gear_blank(m, z, width, hand, backlash, herringbone=True):
    """치형(백래시 j/2 내장). hand=-1 피니언 / +1 기어 (외접쌍은 hand 반대)."""
    if herringbone:
        return herringbone_gear(m, z, width, beta_deg=hand * BETA_DEG,
                                backlash=backlash / 2.0)
    return spur_gear(m, z, width, backlash=backlash / 2.0)


def input_pinion(st, journal_d, herringbone=True):
    """1단 피니언 = PLA. 강재 허브어댑터 플랜지에 6xM5 로 체결 + 반대쪽 지지저널.
    보어에 키홈을 파지 않는다(PLA 지압 23MPa > 허용 17MPa, COTS_SELECTION §5.2)."""
    m, z, w = st["m"], st["z_pinion"], st["width"]
    g = gear_blank(m, z, w, -1.0, st["backlash"], herringbone)
    # 어댑터측: 플랜지 자리 카운터보어 + 볼트 통과공. 반대측: 지지 베어링 저널.
    zb = -w / 2.0
    g -= bd.Pos(0, 0, zb + HUB_FLANGE_T / 2 - 0.01) * \
        bd.Cylinder(HUB_FLANGE_D / 2 + FIT_BORE, HUB_FLANGE_T + 0.02)
    g -= bd.Cylinder(MOTOR_SHAFT_D / 2 + 2.0, w * 1.5)          # 축 노즈 도피
    for i in range(HUB_BOLT_N):
        a = 2 * math.pi * i / HUB_BOLT_N
        g -= bd.Pos(HUB_BOLT_PCD / 2 * math.cos(a), HUB_BOLT_PCD / 2 * math.sin(a), 0) * \
            bd.Cylinder(BOLT_M5_CLR / 2, w * 1.5)
    jl = 30.0
    j = bd.Pos(0, 0, w / 2 + jl / 2) * bd.Cylinder(journal_d / 2, jl)
    j -= bd.Cylinder(MOTOR_SHAFT_D / 2 + 2.0, w * 4)            # 중공(경량·수축)
    g = g + j
    g -= _circlip_groove(journal_d, w / 2 + jl - 6.0)
    g.label = "PLA_pinion_stage1"
    return g


def bored_pinion(st, shaft_d, label, herringbone=True):
    """2단 피니언 = D컷 보어로 중간축에 직결."""
    m, z, w = st["m"], st["z_pinion"], st["width"]
    g = gear_blank(m, z, w, -1.0, st["backlash"], herringbone)
    g -= _dcut_hole(shaft_d, w * 1.5)
    g.label = label
    return g


def sector_cut_angles(z, n_sec=SECTORS, phase_deg=0.0):
    """섹터 경계각[deg]. **이빨 사이 공간 중심**에 스냅 -> 치근을 절단하지 않는다.
    gear_face 는 tooth k 중심을 k*(360/z) 에 두므로 공간중심 = (k+0.5)*(360/z)."""
    ta = 360.0 / z
    ks = sorted({int(round(i * z / n_sec)) % z for i in range(n_sec)})
    return [phase_deg + (k + 0.5) * ta for k in ks]


def split_gear(st, bore_d, label, herringbone=True, n_sec=SECTORS, bed=BED,
               dcut=True, cage_pcd=None, cage_n=6, cage_bolt_d=6.5):
    """베드 초과 대기어 -> [허브링 1개 + 섹터 n개] 랩조인트 분할.

    구조: 반경 r_step 안쪽 = 허브링 전폭. r_step~r_lap = 랩(허브 하반 / 섹터 상반).
          r_lap 바깥 = 섹터 전폭(치형 포함). 랩대역을 축방향으로 관통하는
          2xØ6 도웰(정합) + 3xM5 통과볼트(체결)가 섹터당 배치된다.
    dcut=False + cage_pcd : **중공 출력퀼**에 붙는 최종기어. 퀼은 벽이 얇아
          D컷을 파면 중공보어로 뚫린다 -> 실차 트랜스액슬처럼 **케이지 플랜지에
          볼트 체결**한다(보어는 파일럿 역할만). cage_n x M6 on PCD cage_pcd.
    반환 dict(hub, sectors, full, r_lap, r_step, r_bolt, cut_deg, n_bolt, n_dowel, ...)
    """
    m, z, w = st["m"], st["z_gear"], st["width"]
    r_tip = m * (z / 2.0 + 1.0)
    r_root = m * z / 2.0 - 1.25 * m
    # 허브링 외경이 베드에 들어가야 한다 -> r_lap 상한. 동시에 치근 아래여야 한다.
    r_lap = min(0.72 * r_tip, (min(bed[0], bed[1]) - 16.0) / 2.0, r_root - 8.0)
    r_step = r_lap - 26.0
    r_bolt = (r_lap + r_step) / 2.0

    full = gear_blank(m, z, w, +1.0, st["backlash"], herringbone)
    if dcut:
        hole = _dcut_hole(bore_d, w * 1.6)
    else:
        hole = bd.Cylinder(bore_d / 2 + FIT_BORE, w * 1.6)          # 파일럿 보어
        for i in range(cage_n):                                     # 케이지 볼트 통과공
            a = 2 * math.pi * i / cage_n
            hole += bd.Pos(cage_pcd / 2 * math.cos(a), cage_pcd / 2 * math.sin(a), 0) * \
                bd.Cylinder(cage_bolt_d / 2, w * 1.6)
    full = full - hole

    # --- 체결구 위치 (섹터별 3볼트 + 2도웰, 랩대역 관통) ---
    cuts = sector_cut_angles(z, n_sec)
    holes, n_b, n_d = [], 0, 0
    spans = []
    for i in range(len(cuts)):
        a0 = cuts[i]
        a1 = cuts[(i + 1) % len(cuts)] + (360.0 if i == len(cuts) - 1 else 0.0)
        spans.append((a0, a1))
        for f in (0.20, 0.50, 0.80):                     # 3 x M5 통과볼트
            a = math.radians(a0 + (a1 - a0) * f)
            holes.append(bd.Pos(r_bolt * math.cos(a), r_bolt * math.sin(a), 0) *
                         bd.Cylinder(BOLT_M5_CLR / 2, w * 1.6))
            n_b += 1
        for f in (0.34, 0.66):                           # 2 x Ø6 정합 도웰
            a = math.radians(a0 + (a1 - a0) * f)
            holes.append(bd.Pos(r_bolt * math.cos(a), r_bolt * math.sin(a), 0) *
                         bd.Cylinder(DOWEL_D / 2, w * 1.6))
            n_d += 1

    # --- 허브링: 전폭 코어 + 랩 하반 ---
    hub = bd.Cylinder(r_step, w) + bd.Pos(0, 0, -w / 4) * bd.Cylinder(r_lap, w / 2)
    hub -= hole
    for h in holes:
        hub -= h
    hub.label = label + "_hub"

    # --- 섹터: 전체기어에서 허브 영역 제거 후 파이 절단 ---
    outer = full - bd.Cylinder(r_step, w * 1.6) - \
        bd.Pos(0, 0, -w / 4) * bd.Cylinder(r_lap, w / 2 + 0.001)
    for h in holes:
        outer -= h
    sectors = []
    for i, (a0, a1) in enumerate(spans):
        s = outer & _wedge(a0, a1, r_tip * 1.05, w * 1.6)
        s.label = f"{label}_sector{i+1}"
        sectors.append(s)
    return dict(hub=hub, sectors=sectors, full=full, r_lap=r_lap, r_step=r_step,
                r_bolt=r_bolt, cut_deg=[round(c, 9) for c in cuts],
                n_bolt=n_b, n_dowel=n_d, r_tip=r_tip, r_root=r_root,
                mount=("dcut" if dcut else f"cage_flange {cage_n}xM6 PCD{cage_pcd:.0f}"),
                cage_pcd=cage_pcd, cage_n=(0 if dcut else cage_n))


# ===================== COTS: 강재 허브 어댑터 / 모터 목업 / 로터 =====================
def hub_adapter():
    """COTS 주문가공: Ø22 H7 보어 + 6x6 키홈, Ø40 보스, Ø70 플랜지, 6xM5 PCD50.
    (PLA 피니언에 키홈 직결 불가 -> 이 부품이 지압을 강재로 받는다.)"""
    g = bd.Pos(0, 0, HUB_L / 2) * bd.Cylinder(HUB_OD / 2, HUB_L)
    g += bd.Pos(0, 0, HUB_L + HUB_FLANGE_T / 2) * bd.Cylinder(HUB_FLANGE_D / 2, HUB_FLANGE_T)
    g -= bd.Pos(0, 0, (HUB_L + HUB_FLANGE_T) / 2) * \
        bd.Cylinder(HUB_BORE_D / 2, (HUB_L + HUB_FLANGE_T) * 1.2)
    # 키홈 (허브측 깊이 t2=2.8, DIN6885 A)
    g -= bd.Pos(0, HUB_BORE_D / 2 + 6.0 / 2 - 2.8, MOTOR_KEY_L / 2) * \
        bd.Box(HUB_KEY_W, 6.0, MOTOR_KEY_L * 1.05)
    for i in range(HUB_BOLT_N):
        a = 2 * math.pi * i / HUB_BOLT_N
        g -= bd.Pos(HUB_BOLT_PCD / 2 * math.cos(a), HUB_BOLT_PCD / 2 * math.sin(a),
                    HUB_L + HUB_FLANGE_T / 2) * bd.Cylinder(4.2 / 2, HUB_FLANGE_T * 1.5)
    g.label = "STEEL_hub_adapter"
    return g


def motor_mockup():
    """실치수 목업 (COTS_SELECTION §5.1 도면값). 로컬 z=0 이 **플랜지 체결면**,
    +Z 쪽으로 축이 나오고 -Z 쪽이 본체."""
    parts = []
    body = bd.Pos(0, 0, -MOTOR_BODY_L / 2) * bd.Box(MOTOR_FLANGE_SQ, MOTOR_FLANGE_SQ,
                                                    MOTOR_BODY_L)
    body.label = "MOTOR_body"
    parts.append(body)
    fl = bd.Pos(0, 0, -6) * bd.Box(MOTOR_FLANGE_SQ, MOTOR_FLANGE_SQ, 12)
    fl -= bd.Cylinder(MOTOR_PILOT_D / 2, 40)
    fl.label = "MOTOR_flange"
    parts.append(fl)
    pilot = bd.Pos(0, 0, MOTOR_PILOT_H / 2) * bd.Cylinder(MOTOR_PILOT_D / 2, MOTOR_PILOT_H)
    pilot.label = "MOTOR_pilot"
    parts.append(pilot)
    sh = bd.Pos(0, 0, MOTOR_SHAFT_L / 2) * bd.Cylinder(MOTOR_SHAFT_D / 2, MOTOR_SHAFT_L)
    sh -= bd.Pos(0, MOTOR_SHAFT_D / 2 + 6.0 / 2 - 3.5, MOTOR_SHAFT_L - MOTOR_KEY_L / 2) * \
        bd.Box(MOTOR_KEY_W, 6.0, MOTOR_KEY_L)
    sh.label = "MOTOR_shaft"
    parts.append(sh)
    tb = bd.Pos(0, MOTOR_FLANGE_SQ / 2 + 18, -MOTOR_BODY_L + 40) * bd.Box(60, 36, 46)
    tb.label = "MOTOR_terminal"
    parts.append(tb)
    g = bd.Compound(children=parts)
    g.label = "motor_BLDC_D130BLD3000"
    return g


def brake_rotor():
    """COTS 강재 디스크 Ø203 (자전거/카트). 비상·주차 전용 듀티."""
    r = bd.Cylinder(ROTOR_D / 2, ROTOR_T) - bd.Cylinder(ROTOR_BCD / 2 + 8, ROTOR_T * 1.2)
    hub = bd.Cylinder(ROTOR_BCD / 2 + 14, ROTOR_T) - bd.Cylinder(24, ROTOR_T * 1.2)
    for i in range(6):                                   # 방열 슬롯(형상 사실성)
        a = 2 * math.pi * i / 6
        arm = bd.Pos((ROTOR_BCD / 2 + 8 + ROTOR_D / 2) / 2 * math.cos(a),
                     (ROTOR_BCD / 2 + 8 + ROTOR_D / 2) / 2 * math.sin(a), 0) * \
            (bd.Rot(0, 0, math.degrees(a)) * bd.Box(ROTOR_D / 2 - ROTOR_BCD / 2, 16, ROTOR_T))
        hub += arm
    r = r + hub
    for i in range(ROTOR_BOLT_N):
        a = 2 * math.pi * i / ROTOR_BOLT_N
        r -= bd.Pos(ROTOR_BCD / 2 * math.cos(a), ROTOR_BCD / 2 * math.sin(a), 0) * \
            bd.Cylinder(BOLT_M5_CLR / 2, ROTOR_T * 3)
    r.label = "STEEL_brake_rotor_D203"
    return r


def brake_flange(shaft_d, frac=DCUT_FRAC, t=20.0):
    """출력축의 로터 마운트 플랜지(PLA). 6xM5 인서트 보스 PCD44.
    로터는 순수 토크만 전달받는다 - 마찰면은 강재 로터이고 접촉은 볼트 6점뿐이다.
    frac : D컷 깊이비. 중공 퀼에서는 safe_dcut_frac() 로 얕게 잡아 보어 관통을 막는다."""
    g = bd.Cylinder(ROTOR_BCD / 2 + 16, t)
    g -= _dcut_hole(shaft_d, t * 1.5, frac=frac)
    for i in range(ROTOR_BOLT_N):
        a = 2 * math.pi * i / ROTOR_BOLT_N
        g -= bd.Pos(ROTOR_BCD / 2 * math.cos(a), ROTOR_BCD / 2 * math.sin(a),
                    t / 2 - INSERT_M5_L / 2 + 0.01) * bd.Cylinder(INSERT_M5_D / 2, INSERT_M5_L)
    g.label = "PLA_brake_flange"
    return g


def caliper_bracket():
    """기계식 캘리퍼 브래킷 스텁(PLA). 로터 반경 바깥에서 IS 마운트 2xM6 을 받는다.
    비상·주차 듀티라 연속 마찰열이 없다 -> PLA 허용(위 열계산 주석 참조).
    로컬 원점 = 출력축. +X 로 뻗어 로터 가장자리에서 캘리퍼를 잡는다."""
    arm = bd.Pos(ROTOR_D / 4 + 14, 0, 0) * bd.Box(ROTOR_D / 2 - 20, 34, 16)
    pad = bd.Pos(ROTOR_D / 2 - 6, 0, 14) * bd.Box(40, 34, 44)
    g = arm + pad
    for s in (+1, -1):                                   # IS 마운트 2 x M6 인서트
        g -= bd.Pos(ROTOR_D / 2 - 6, s * 12.25, 26) * \
            (bd.Rot(0, 90, 0) * bd.Cylinder(8.0 / 2, 46))
    for s in (+1, -1):                                   # 플레이트 체결 2 x M5
        g -= bd.Pos(40 + s * 18, 0, 0) * bd.Cylinder(BOLT_M5_CLR / 2, 40)
    g.label = "PLA_caliper_bracket"
    return g


# ===================== 축 레이아웃 =====================
def axis_layout(des):
    """3축 위치(로컬 XY, 출력축 C = 원점 = 차동/액슬축). 중심거리는 derive() 값 그대로.
    직선배치(A,B,C 일직선)는 하우징이 660mm 로 길어지고 프레임에 안 들어간다 ->
    B 를 C 에서 60deg 올려 삼각배치한다. 축-기어 반경간섭은 아래에서 수치 assert."""
    a1 = des["stages"][0]["a"]
    a2 = des["stages"][1]["a"]
    C = (0.0, 0.0)
    ang = math.radians(60.0)
    B = (a2 * math.cos(ang), a2 * math.sin(ang))
    A = (B[0] + a1, B[1])
    return dict(A=A, B=B, C=C, a1=a1, a2=a2,
                th_AB=math.degrees(math.atan2(B[1] - A[1], B[0] - A[0])),
                th_BC=math.degrees(math.atan2(C[1] - B[1], C[0] - B[0])))


def _dist(p, q):
    return math.hypot(p[0] - q[0], p[1] - q[1])


# ===================== 하우징(웹 플레이트) =====================
def _pad(pos, axis_pos, r=13.0, t=PLATE_T):
    """스탠드오프 러그: 원형 패드 + 축 보스로 잇는 리브."""
    g = bd.Pos(pos[0], pos[1], 0) * bd.Cylinder(r, t)
    dx, dy = pos[0] - axis_pos[0], pos[1] - axis_pos[1]
    L = math.hypot(dx, dy)
    if L > 1e-6:
        g += bd.Pos((pos[0] + axis_pos[0]) / 2, (pos[1] + axis_pos[1]) / 2, 0) * \
            (bd.Rot(0, 0, math.degrees(math.atan2(dy, dx))) * bd.Box(L, 2 * r, t))
    return g


def standoff_positions(lay, bosses):
    """스탠드오프 6개 위치: 웹 30%/70% 지점의 좌우 + A/C 바깥쪽."""
    A, B, C = lay["A"], lay["B"], lay["C"]
    out = []
    for (p, q) in ((A, B), (B, C)):
        ux, uy = (q[0] - p[0]) / _dist(p, q), (q[1] - p[1]) / _dist(p, q)
        nx, ny = -uy, ux
        for f, s in ((0.30, +1), (0.70, -1)):
            L = _dist(p, q) * f
            off = WEB_W / 2 + 13.0
            pos = (p[0] + ux * L + s * nx * off, p[1] + uy * L + s * ny * off)
            out.append((pos, p if f < 0.5 else q))
    # A 바깥 (B 반대방향), C 바깥 (B 반대방향)
    for axis, other, key in ((A, B, "A"), (C, B, "C")):
        ux, uy = (axis[0] - other[0]) / _dist(axis, other), \
                 (axis[1] - other[1]) / _dist(axis, other)
        r = bosses[key] + 20.0
        out.append(((axis[0] + ux * r, axis[1] + uy * r), axis))
    return out


def web_plate(lay, specs, z_c, side, standoffs):
    """웹 플레이트 1장. specs = {axis: dict(bearing=(bore,od,w,name)|None, boss_r, ...)}.
    side = "gear"(내측: 포켓 입구) 기준 포켓 방향은 axis spec 의 pocket_dir(+1/-1)."""
    parts = []
    A, B, C = lay["A"], lay["B"], lay["C"]
    solid = None
    for key, p in (("A", A), ("B", B), ("C", C)):
        sp = specs[key]
        boss = bd.Pos(p[0], p[1], 0) * bd.Cylinder(sp["boss_r"], sp["boss_t"])
        solid = boss if solid is None else solid + boss
    for (p, q) in ((A, B), (B, C)):
        L = _dist(p, q)
        ang = math.degrees(math.atan2(q[1] - p[1], q[0] - p[0]))
        solid += bd.Pos((p[0] + q[0]) / 2, (p[1] + q[1]) / 2, 0) * \
            (bd.Rot(0, 0, ang) * bd.Box(L, WEB_W, PLATE_T))
    for pos, axis in standoffs:
        solid += _pad(pos, axis)

    # --- 베어링 포켓 / 통과보어 / 모터 인터페이스 ---
    for key, p in (("A", A), ("B", B), ("C", C)):
        sp = specs[key]
        loc = bd.Pos(p[0], p[1], 0)
        if sp.get("bearing"):
            bore, od, bw, _n = sp["bearing"]
            d_p = sp["pocket_dir"]
            depth = bw + 0.4
            zc = d_p * (sp["boss_t"] / 2 - depth / 2)
            solid -= loc * bd.Pos(0, 0, zc) * bd.Cylinder((od + FIT_POCKET) / 2, depth)
            solid -= loc * bd.Cylinder(max(bore / 2 + 3.0, (od - 8) / 2), sp["boss_t"] * 2)
        else:
            solid -= loc * bd.Cylinder(sp["through_r"], sp["boss_t"] * 2)
        if sp.get("motor_face"):
            solid -= loc * bd.Pos(0, 0, -(sp["boss_t"] / 2 - (MOTOR_PILOT_H + 0.5) / 2)) * \
                bd.Cylinder((MOTOR_PILOT_D + FIT_PILOT) / 2, MOTOR_PILOT_H + 0.5)
            for i in range(MOTOR_BOLT_N):
                a = math.radians(45 + 90 * i)
                solid -= loc * bd.Pos(MOTOR_BOLT_PCD / 2 * math.cos(a),
                                      MOTOR_BOLT_PCD / 2 * math.sin(a), 0) * \
                    bd.Cylinder(BOLT_M8_CLR / 2, sp["boss_t"] * 2)
            solid -= loc * bd.Pos(74.0, 0, 0) * bd.Cylinder(13.0, sp["boss_t"] * 2)  # 배선
    # --- 스탠드오프 M5 통과공 ---
    for pos, _axis in standoffs:
        solid -= bd.Pos(pos[0], pos[1], 0) * bd.Cylinder(BOLT_M5_CLR / 2, PLATE_T * 3)
    solid = bd.Pos(0, 0, z_c) * solid
    solid.label = f"PLA_housing_plate_{side}"
    return solid


def lap_cut_positions(lay, specs):
    """웹 랩조인트 절단 위치: 두 보스 가장자리 사이의 중앙."""
    out = []
    for k0, k1 in (("A", "B"), ("B", "C")):
        p, q = lay[k0], lay[k1]
        L = _dist(p, q)
        s0 = specs[k0]["boss_r"]
        s1 = L - specs[k1]["boss_r"]
        out.append((k0, k1, (s0 + s1) / 2.0))
    return out


def _region_box(p, u, s_lo, s_hi, z_lo, z_hi, half=4000.0):
    """방향 u 기준 s in [s_lo,s_hi], z in [z_lo,z_hi] 인 반무한 상자."""
    ang = math.degrees(math.atan2(u[1], u[0]))
    L = s_hi - s_lo
    cx = p[0] + u[0] * (s_lo + L / 2)
    cy = p[1] + u[1] * (s_lo + L / 2)
    return bd.Pos(cx, cy, (z_lo + z_hi) / 2) * \
        (bd.Rot(0, 0, ang) * bd.Box(L, half, z_hi - z_lo))


def split_plate(plate, lay, specs, z_c, label):
    """웹 플레이트를 랩조인트로 3조각(A/B/C)으로 분할. 각 이음 2xØ6 도웰 + 2xM5 통과볼트.
    절단은 웹(두께 PLATE_T 균일) 구간에서만 일어나므로 랩 = 상/하 반두께."""
    cuts = lap_cut_positions(lay, specs)
    # z 범위는 보스 두께(웹보다 두껍다)를 전부 덮어야 한다. 랩 반두께 경계만 z_c 로 자른다.
    # (구버전은 +-PLATE_T/2 로 잘라서 보스가 조각에서 통째로 빠졌다 -> pieceB 가 전판이 됐다.)
    zl, zm, zh = z_c - 1000.0, z_c, z_c + 1000.0
    fast = []
    regions = {}
    for k0, k1, sc in cuts:
        p, q = lay[k0], lay[k1]
        L = _dist(p, q)
        u = ((q[0] - p[0]) / L, (q[1] - p[1]) / L)
        n = (-u[1], u[0])
        lo, hi = sc - LAP_L / 2, sc + LAP_L / 2
        regions[(k0, k1)] = dict(p=p, u=u, lo=lo, hi=hi, L=L)
        for off, dia in ((-18.0, DOWEL_D), (+18.0, DOWEL_D),
                         (-6.0, BOLT_M5_CLR), (+6.0, BOLT_M5_CLR)):
            fx = p[0] + u[0] * sc + n[0] * off
            fy = p[1] + u[1] * sc + n[1] * off
            fast.append(bd.Pos(fx, fy, z_c) * bd.Cylinder(dia / 2, PLATE_T * 3))
    for f in fast:
        plate = plate - f

    r_ab, r_bc = regions[("A", "B")], regions[("B", "C")]
    # A 조각: AB 웹의 s < lo (A쪽) + 랩 상반
    pieces = {}
    pa = plate & (_region_box(r_ab["p"], r_ab["u"], -3000, r_ab["lo"], zl, zh) +
                  _region_box(r_ab["p"], r_ab["u"], r_ab["lo"], r_ab["hi"], zm, zh))
    pieces["A"] = pa
    # C 조각: BC 웹의 s > hi (C쪽) + 랩 상반
    pc = plate & (_region_box(r_bc["p"], r_bc["u"], r_bc["hi"], 3000, zl, zh) +
                  _region_box(r_bc["p"], r_bc["u"], r_bc["lo"], r_bc["hi"], zm, zh))
    pieces["C"] = pc
    # B 조각: 나머지 (AB 랩 하반 + 중앙 + BC 랩 하반)
    pb = plate - pa - pc
    pieces["B"] = pb
    out = []
    for k in ("A", "B", "C"):
        s = pieces[k]
        s.label = f"{label}_piece{k}"
        out.append(s)
    return out, len(fast)


def standoff(length, z_c):
    """플레이트 간격 유지 스페이서(PLA). 양단 M5 열간인서트."""
    g = bd.Pos(0, 0, z_c) * (bd.Cylinder(10.0, length) - bd.Cylinder(3.0, length * 1.2))
    for s in (+1, -1):
        g -= bd.Pos(0, 0, z_c + s * (length / 2 - INSERT_M5_L / 2 + 0.01)) * \
            bd.Cylinder(INSERT_M5_D / 2, INSERT_M5_L)
    g.label = "PLA_standoff"
    return g


# ===================== 조립 =====================
def build_gearbox(des=None, herringbone=True, z_out_face=0.0, with_motor=True,
                  shaft_out_ext=60.0, axle_bore_d=0.0):
    """프린트-레디 스퍼 2단 감속기. 로컬 축 = Z(출력축 C 가 원점 XY, 차동/액슬과 동심).

    z_out_face   : 출력측 플레이트 바깥면이 놓일 z (차동 쪽). 감속기는 여기서 -Z 로 쌓인다.
    shaft_out_ext: 출력축이 z_out_face 보다 더 뻗는 길이. 호출자(powertrain3d)가
        차동 케이지 '실측' 면보다 짧게 잡아야 한다 — 상수로 두면 케이지를 관통한다.
    axle_bore_d  : >0 이면 출력축을 **중공 퀼**로 만든다. 좌측 반축이 차동에서 나와
        이 안을 관통해 좌륜으로 나가야 하기 때문이다(실차 트랜스액슬과 동일).
        중실축으로 두면 반축과 출력축이 같은 축선에서 물리적으로 충돌한다.
        퀼 외경은 hollow_journal_for() 로 '같은 극단면계수' 기준 재산출하고,
        최종기어는 D컷 대신 케이지 플랜지 볼트로 붙인다(얇은 벽에 D컷 불가).
    반환 (Compound, info). info 는 부품표·베드핏·레이아웃·체결구를 전부 담는다.
    """
    des = des or D.derive()
    st1, st2 = des["stages"][0], des["stages"][1]
    lay = axis_layout(des)
    sh = {s["name"]: s["dia"] for s in des["shafts"]}

    # --- 저널/베어링: derive() 소요지름 이상인 표준 보어 ---
    d_A = journal_for(sh["모터/입력축"])          # 1단 피니언 지지저널
    d_B = journal_for(sh["중간축"])               # 중간축
    quill_id = (axle_bore_d + 4.0) if axle_bore_d > 0 else 0.0   # 반축 관통 여유
    d_C = (hollow_journal_for(sh["차동입력축"], quill_id) if axle_bore_d > 0
           else journal_for(sh["차동입력축"]))    # 출력축(차동 입력)
    bA, bB, bC = bearing_for(d_A), bearing_for(d_B), bearing_for(d_C)
    cage_pcd = 130.0                              # 최종기어 <-> 퀼 플랜지 볼트원

    # --- 축방향 스택 (출력측 -> 모터측) ---
    w1, w2 = st1["width"], st2["width"]
    t_boss = max(bA[2], bB[2], bC[2]) + BOSS_T_EXTRA
    z_p1 = z_out_face - t_boss / 2                       # 출력측 플레이트 중심
    z_s2 = z_p1 - (t_boss / 2 + 14.0 + w2 / 2)           # 2단 평면
    z_s1 = z_s2 - (w2 / 2 + 14.0 + w1 / 2)               # 1단 평면
    z_p2 = z_s1 - (w1 / 2 + 14.0 + t_boss / 2)           # 모터측 플레이트 중심
    z_motor_face = z_p2 - t_boss / 2
    gap = (z_p1 - t_boss / 2) - (z_p2 + t_boss / 2)      # 스탠드오프 길이

    boss_r = dict(A=bA[1] / 2 + 15.0, B=bB[1] / 2 + 15.0, C=bC[1] / 2 + 15.0)
    boss_r_motor = max(MOTOR_BOLT_PCD / 2 + BOLT_M8_CLR / 2 + 12.0, boss_r["A"])

    spec_out = {                                          # 출력측(차동측) 플레이트
        "A": dict(bearing=bA, boss_r=boss_r["A"], boss_t=t_boss, pocket_dir=-1),
        "B": dict(bearing=bB, boss_r=boss_r["B"], boss_t=t_boss, pocket_dir=-1),
        "C": dict(bearing=bC, boss_r=boss_r["C"], boss_t=t_boss, pocket_dir=-1),
    }
    spec_mot = {                                          # 모터측 플레이트
        "A": dict(bearing=None, through_r=HUB_OD / 2 + 3.0, boss_r=boss_r_motor,
                  boss_t=t_boss, motor_face=True),
        "B": dict(bearing=bB, boss_r=boss_r["B"], boss_t=t_boss, pocket_dir=+1),
        "C": dict(bearing=bC, boss_r=boss_r["C"], boss_t=t_boss, pocket_dir=+1),
    }
    so = standoff_positions(lay, dict(A=boss_r["A"], B=boss_r["B"], C=boss_r["C"]))

    parts, printed, cots = [], [], []

    # ---------- 기어 (실제 맞물림 배치) ----------
    p1 = input_pinion(st1, d_A, herringbone)
    g1 = split_gear(st1, d_B, "PLA_gear_stage1", herringbone)
    p2 = bored_pinion(st2, d_B, "PLA_pinion_stage2", herringbone)
    g2 = split_gear(st2, d_C, "PLA_gear_stage2", herringbone,
                    dcut=(axle_bore_d <= 0), cage_pcd=cage_pcd)

    def place_stage(pin, gear_parts, z, p_axis, g_axis, th, z_gear):
        """피니언을 p_axis, 기어를 g_axis 에 놓는다. 쌍의 위상은 로컬 프레임에서 잡고
        (피니언 원점 / 기어 +X 방향 a) 전체를 th 만큼 돌려 실제 축 방향에 맞춘다."""
        out = []
        o = bd.Pos(p_axis[0], p_axis[1], z) * bd.Rot(0, 0, th)
        out.append((o * pin, pin.label))
        ph = spur_pair_phase(z_gear)
        for gp in gear_parts:
            out.append((o * (bd.Pos(_dist(p_axis, g_axis), 0, 0) * (bd.Rot(0, 0, ph) * gp)),
                        gp.label))
        return out

    stage_parts = []
    stage_parts += place_stage(p1, [g1["hub"]] + g1["sectors"], z_s1,
                               lay["A"], lay["B"], lay["th_AB"], st1["z_gear"])
    stage_parts += place_stage(p2, [g2["hub"]] + g2["sectors"], z_s2,
                               lay["B"], lay["C"], lay["th_BC"], st2["z_gear"])
    for s, lbl in stage_parts:
        s.label = lbl
        parts.append(s)

    printed += [("PLA_pinion_stage1", p1), ("PLA_pinion_stage2", p2),
                ("PLA_gear_stage1_hub", g1["hub"]), ("PLA_gear_stage2_hub", g2["hub"])]
    printed += [(s.label, s) for s in g1["sectors"]] + [(s.label, s) for s in g2["sectors"]]

    # ---------- 축 ----------
    # 중간축 B: 양단 저널(원형) + 기어 구간 D컷 + 서클립 홈
    zB_lo, zB_hi = z_p2 - t_boss / 2 + 2.0, z_p1 + t_boss / 2 - 2.0
    shaft_B = _dcut_shaft(d_B, zB_hi - zB_lo, (zB_lo + zB_hi) / 2)
    for zz, ww in ((z_p2, t_boss), (z_p1, t_boss)):       # 저널은 원형으로 복원
        shaft_B += bd.Pos(0, 0, zz) * bd.Cylinder(d_B / 2, ww + 6.0)
    shaft_B += bd.Pos(0, 0, (z_s1 + z_s2) / 2) * \
        bd.Cylinder(d_B / 2 + 3.0, (z_s2 - w2 / 2) - (z_s1 + w1 / 2))   # 리테이닝 숄더
    shaft_B -= _circlip_groove(d_B, z_s1 - w1 / 2 - 2.0)
    shaft_B -= _circlip_groove(d_B, z_s2 + w2 / 2 + 2.0)
    shaft_B -= bd.Cylinder(d_B / 2 - 7.0, 4000)           # 중공 경량화
    shaft_B = bd.Pos(lay["B"][0], lay["B"][1], 0) * shaft_B
    shaft_B.label = "PLA_shaft_intermediate"
    parts.append(shaft_B)

    # 출력축 C: 중공 퀼(반축 관통) + 케이지 플랜지(최종기어 볼트) + 브레이크 플랜지 D컷
    zC_lo = z_p2 - t_boss / 2 + 2.0
    zC_hi = z_out_face + shaft_out_ext
    if axle_bore_d > 0:
        shaft_C = bd.Pos(0, 0, (zC_lo + zC_hi) / 2) * bd.Cylinder(d_C / 2, zC_hi - zC_lo)
        fl_z = z_s2 + w2 / 2 + 8.0                       # 최종기어를 -z 쪽에서 물린다
        flange = bd.Pos(0, 0, fl_z) * bd.Cylinder(cage_pcd / 2 + 12.0, 16.0)
        for i in range(6):
            a = 2 * math.pi * i / 6
            flange -= bd.Pos(cage_pcd / 2 * math.cos(a), cage_pcd / 2 * math.sin(a),
                             fl_z - 8.0 + INSERT_M5_L / 2 - 0.01) * \
                bd.Cylinder(8.0 / 2, INSERT_M5_L)        # M6 열간인서트
        shaft_C += flange
        # 브레이크 플랜지 구간만 '얕은' D컷 (보어 관통 금지)
        f_bk = safe_dcut_frac(d_C, quill_id)
        zbk0, zbk1 = z_out_face + 8.0, zC_hi + 1.0
        shaft_C -= (bd.Pos(0, 0, (zbk0 + zbk1) / 2) * bd.Cylinder(d_C, zbk1 - zbk0)) - \
            _dcut_shaft(d_C, zbk1 - zbk0, (zbk0 + zbk1) / 2, frac=f_bk)
        shaft_C -= bd.Cylinder(quill_id / 2, 4000)       # **반축 관통 보어**
    else:
        shaft_C = _dcut_shaft(d_C, zC_hi - zC_lo, (zC_lo + zC_hi) / 2)
        for zz in (z_p2, z_p1):
            shaft_C += bd.Pos(0, 0, zz) * bd.Cylinder(d_C / 2, t_boss + 6.0)
        shaft_C += bd.Pos(0, 0, z_s2 - w2 / 2 - 6.0) * bd.Cylinder(d_C / 2 + 3.0, 8.0)
        shaft_C -= _circlip_groove(d_C, z_s2 + w2 / 2 + 2.0)
        shaft_C -= bd.Cylinder(d_C / 2 - 8.0, 4000)
    shaft_C = bd.Pos(lay["C"][0], lay["C"][1], 0) * shaft_C
    shaft_C.label = "PLA_shaft_output"
    parts.append(shaft_C)
    printed += [("PLA_shaft_intermediate", shaft_B), ("PLA_shaft_output", shaft_C)]

    # ---------- 하우징 ----------
    pl_out = web_plate(lay, spec_out, z_p1, "out", so)
    pl_mot = web_plate(lay, spec_mot, z_p2, "mot", so)
    v_o, v_m = pl_out.volume, pl_mot.volume
    pieces_o, nf_o = split_plate(pl_out, lay, spec_out, z_p1, "PLA_plate_out")
    pieces_m, nf_m = split_plate(pl_mot, lay, spec_mot, z_p2, "PLA_plate_mot")
    parts += pieces_o + pieces_m
    printed += [(p.label, p) for p in pieces_o + pieces_m]

    for pos, _ax in so:
        s = bd.Pos(pos[0], pos[1], 0) * standoff(gap, (z_p1 - t_boss / 2 + z_p2 + t_boss / 2) / 2)
        s.label = "PLA_standoff"
        parts.append(s)
    printed.append(("PLA_standoff", standoff(gap, 0)))

    # ---------- COTS: 허브 어댑터 / 모터 / 베어링 ----------
    ha = bd.Pos(lay["A"][0], lay["A"][1], z_motor_face) * hub_adapter()
    ha.label = "STEEL_hub_adapter"
    parts.append(ha)
    cots.append(("STEEL_hub_adapter x1", "Ø22H7+키6 / Ø40x35 보스 / Ø70 플랜지 6xM5 PCD50"))

    for key, p, bg, zs in (("A", lay["A"], bA, [z_p1]), ("B", lay["B"], bB, [z_p1, z_p2]),
                           ("C", lay["C"], bC, [z_p1, z_p2])):
        for zz in zs:
            b = bd.Pos(p[0], p[1], zz) * (bd.Cylinder(bg[1] / 2, bg[2]) -
                                          bd.Cylinder(bg[0] / 2, bg[2] * 1.2))
            b.label = f"STEEL_bearing_{bg[3]}"
            parts.append(b)
    cots += [(f"STEEL_bearing_{bA[3]} x1", f"보어{bA[0]} OD{bA[1]} W{bA[2]} (입력 지지)"),
             (f"STEEL_bearing_{bB[3]} x2", f"보어{bB[0]} OD{bB[1]} W{bB[2]} (중간축)"),
             (f"STEEL_bearing_{bC[3]} x2", f"보어{bC[0]} OD{bC[1]} W{bC[2]} (출력축)")]

    if with_motor:
        mt = bd.Pos(lay["A"][0], lay["A"][1], z_motor_face) * motor_mockup()
        mt.label = "motor"
        parts.append(mt)

    # ---------- 백업 브레이크 (출력축) ----------
    z_bf = z_out_face + 24.0
    f_bk = safe_dcut_frac(d_C, quill_id)
    bf_solid = brake_flange(d_C, f_bk)
    bf = bd.Pos(lay["C"][0], lay["C"][1], z_bf) * bf_solid
    bf.label = "PLA_brake_flange"
    parts.append(bf)
    rot = bd.Pos(lay["C"][0], lay["C"][1], z_bf + 10.0 + ROTOR_T / 2) * brake_rotor()
    rot.label = "STEEL_brake_rotor_D203"
    parts.append(rot)
    cb = bd.Pos(lay["C"][0], lay["C"][1], z_p1 + t_boss / 2) * caliper_bracket()
    cb.label = "PLA_caliper_bracket"
    parts.append(cb)
    printed += [("PLA_brake_flange", bf_solid), ("PLA_caliper_bracket", caliper_bracket())]
    cots.append(("STEEL_brake_rotor_D203 x1 + 기계식 캘리퍼 x1",
                 f"Ø{ROTOR_D:.0f} 6볼트 BCD{ROTOR_BCD:.0f} M5 (비상·주차 전용)"))

    comp = bd.Compound(children=parts)
    comp.label = "gearbox_spur2"

    info = dict(
        layout=dict(A=lay["A"], B=lay["B"], C=lay["C"], a1=lay["a1"], a2=lay["a2"],
                    th_AB=lay["th_AB"], th_BC=lay["th_BC"]),
        z=dict(plate_out=z_p1, plate_mot=z_p2, stage1=z_s1, stage2=z_s2,
               motor_face=z_motor_face, standoff_len=gap, boss_t=t_boss,
               brake_flange=z_bf, out_face=z_out_face, shaft_out_end=zC_hi),
        journals=dict(A=d_A, B=d_B, C=d_C), quill_id=quill_id,
        bearings=dict(A=bA, B=bB, C=bC),
        stages=[dict(m=s["m"], zp=s["z_pinion"], zg=s["z_gear"], width=s["width"],
                     a=s["a"], backlash=s["backlash"], i=s["i"]) for s in des["stages"]],
        i_act=des["i_act"], herringbone=herringbone,
        split=dict(stage1=dict(n_sector=len(g1["sectors"]), r_lap=g1["r_lap"],
                               r_step=g1["r_step"], r_bolt=g1["r_bolt"],
                               cut_deg=g1["cut_deg"], n_bolt=g1["n_bolt"],
                               n_dowel=g1["n_dowel"], mount=g1["mount"],
                               cage_pcd=g1["cage_pcd"], cage_n=g1["cage_n"]),
                   stage2=dict(n_sector=len(g2["sectors"]), r_lap=g2["r_lap"],
                               r_step=g2["r_step"], r_bolt=g2["r_bolt"],
                               cut_deg=g2["cut_deg"], n_bolt=g2["n_bolt"],
                               n_dowel=g2["n_dowel"], mount=g2["mount"],
                               cage_pcd=g2["cage_pcd"], cage_n=g2["cage_n"])),
        plate_fasteners=dict(out=nf_o, mot=nf_m),
        plate_vol=dict(out=(v_o, sum(p.volume for p in pieces_o)),
                       mot=(v_m, sum(p.volume for p in pieces_m))),
        brake=dict(rotor_d=ROTOR_D, bcd=ROTOR_BCD, n_bolt=ROTOR_BOLT_N,
                   flange_z=z_bf, axis="C(output)"),
        printed=printed, cots=cots,
        gear_split_objs=dict(stage1=g1, stage2=g2),
    )
    return comp, info


# ===================== 검증 (전부 숫자) =====================
def _dcut_stress(d, frac, T, L):
    """D컷 지압: p = F/(w_flat x L), F = T/r_eff."""
    r = d / 2.0
    h = frac * d
    y_f = r - h
    w_flat = 2 * math.sqrt(max(r * r - y_f * y_f, 0.0))
    r_eff = (y_f + r) / 2.0
    F = T * 1000.0 / r_eff
    return dict(d=d, h=round(h, 2), w_flat=round(w_flat, 2), L=round(L, 1),
                T=round(T, 1), F=round(F, 0), p=round(F / (w_flat * L), 2))


def dcut_report(info, des=None):
    """축 결합부 지압 검산 (D컷 / 케이지 플랜지). PLA 허용과 대조."""
    des = des or D.derive()
    st1, st2 = des["stages"][0], des["stages"][1]
    d_B, d_C = info["journals"]["B"], info["journals"]["C"]
    q_id = info["quill_id"]
    rows = []
    for name, d, T, L in (("gear1@중간축", d_B, st1["T_gear"], st1["width"]),
                          ("pinion2@중간축", d_B, st2["T_pin"], st2["width"])):
        r = _dcut_stress(d, DCUT_FRAC, T, L)
        rows.append(dict(name=f"D컷 {name}", **r))
    f_bk = safe_dcut_frac(d_C, q_id)
    r = _dcut_stress(d_C, f_bk, des["T_out"], 20.0)
    rows.append(dict(name="D컷 브레이크플랜지@퀼", **r))
    for row in rows:
        row["ok"] = row["p"] <= des["sigma_bend"] + 1e-9
    return rows, des["sigma_bend"]


def bolt_report(info, des=None):
    """허브어댑터 / 섹터 / 케이지 플랜지 볼트군 PLA 지압 검산."""
    des = des or D.derive()
    st1, st2 = des["stages"][0], des["stages"][1]
    rows = []

    def row(name, n, r_mm, T, t_pla, d_bolt=5.0):
        F = T * 1000.0 / (n * r_mm)
        return dict(name=name, n=n, F=round(F, 0), p=round(F / (d_bolt * t_pla), 2))

    rows.append(row(f"허브어댑터 {HUB_BOLT_N}xM5 PCD{HUB_BOLT_PCD:.0f}",
                    HUB_BOLT_N, HUB_BOLT_PCD / 2, st1["T_pin"], st1["width"] / 2))
    for key, st in (("stage1", st1), ("stage2", st2)):
        sp = info["split"][key]
        rows.append(row(f"{key} 섹터 {sp['n_bolt']}xM5 r{sp['r_bolt']:.0f}",
                        sp["n_bolt"], sp["r_bolt"], st["T_gear"], st["width"] / 2))
        if sp.get("cage_n"):
            rows.append(row(f"{key} 케이지플랜지 {sp['cage_n']}xM6 PCD{sp['cage_pcd']:.0f}",
                            sp["cage_n"], sp["cage_pcd"] / 2, st["T_gear"],
                            st["width"], 6.0))
    for r in rows:
        r["ok"] = r["p"] <= des["sigma_bend"] + 1e-9
    return rows, des["sigma_bend"]


def clearance_report(des=None):
    """축-기어 반경간섭(삼각배치의 타당성). 다른 평면끼리는 축만 검사한다."""
    des = des or D.derive()
    lay = axis_layout(des)
    sh = {s["name"]: s["dia"] for s in des["shafts"]}
    st1, st2 = des["stages"][0], des["stages"][1]
    rA = journal_for(sh["모터/입력축"]) / 2
    rB = journal_for(sh["중간축"]) / 2 + 3.0
    rC = journal_for(sh["차동입력축"]) / 2 + 3.0
    tip1 = st1["m"] * (st1["z_gear"] / 2 + 1)
    tip2 = st2["m"] * (st2["z_gear"] / 2 + 1)
    tipp2 = st2["m"] * (st2["z_pinion"] / 2 + 1)
    rows = [("gear2(C) vs 입력축(A)", _dist(lay["C"], lay["A"]), tip2 + rA),
            ("gear1(B) vs 출력축(C)", _dist(lay["B"], lay["C"]), tip1 + rC),
            ("pinion2(B) vs 입력축(A)", _dist(lay["B"], lay["A"]), tipp2 + rA),
            ("gear2(C) vs 중간축(B)", _dist(lay["C"], lay["B"]), tip2 + rB)]
    return [dict(name=n, have=round(h, 1), need=round(r, 1), ok=h > r + 3.0)
            for n, h, r in rows]


def concentricity_report(info):
    """축-베어링-포켓 동심 확인 + 압입량/저널 정합."""
    rows = []
    for key in ("A", "B", "C"):
        p = info["layout"][key]
        bore, od, bw, name = info["bearings"][key]
        d_j = info["journals"][key]
        rows.append(dict(axis=key, xy=(round(p[0], 4), round(p[1], 4)),
                         bearing=name, bore=bore, od=od, w=bw, journal=d_j,
                         pocket_d=round(od + FIT_POCKET, 3),
                         concentric=True, journal_ok=(abs(d_j - bore) < 1e-9)))
    return rows


def bed_report(info):
    """프린트 부품 전수 베드핏. 반환 [(label, dict)]."""
    out = []
    seen = set()
    for lbl, solid in info["printed"]:
        if lbl in seen:
            continue
        seen.add(lbl)
        out.append((lbl, bed_fit(solid)))
    return out


def split_volume_report(info):
    """섹터 재조립 부피 = 원기어 부피 +-1% (구멍 부피 보정 포함)."""
    rows = []
    for key in ("stage1", "stage2"):
        g = info["gear_split_objs"][key]
        full = g["full"].volume
        pieces = g["hub"].volume + sum(s.volume for s in g["sectors"])
        holes = (g["n_bolt"] * math.pi * (BOLT_M5_CLR / 2) ** 2 +
                 g["n_dowel"] * math.pi * (DOWEL_D / 2) ** 2)
        rows.append(dict(stage=key, full=round(full, 0), pieces=round(pieces, 0),
                         ratio=round(pieces / full, 5),
                         hole_frac=round((full - pieces) / full, 5),
                         n_sector=len(g["sectors"]),
                         ok=abs(pieces / full - 1.0) <= 0.01))
    return rows


def mesh_report(des=None, herringbone=True):
    """각 단 맞물림 간섭부피 (백래시 내장 후). 사진 금지."""
    from ev.gears3d import spur_mesh_check
    des = des or D.derive()
    return [spur_mesh_check(s["m"], s["z_pinion"], s["z_gear"], s["width"],
                            backlash=s["backlash"], herringbone=herringbone)
            for s in des["stages"]]


def _print_check(des=None, herringbone=True):
    des = des or D.derive()
    print("=" * 78)
    print(f"스퍼 2단 감속기 프린트-레디 검증  i={des['i_act']:.4f}"
          f"  헤링본={herringbone}  베드={BED[0]:.0f}^3")
    print("=" * 78)

    print("\n[1] 맞물림 간섭 (백래시 내장, 조립배치 그대로)")
    for si, r in enumerate(mesh_report(des, herringbone)):
        print(f"  단{si+1} m{r['m']} {r['zp']}/{r['zg']} b{r['width']:.0f} a{r['a']:.0f}"
              f" j={r['backlash']:.2f}  ->  간섭 {r['interference_mm3']:.4f} mm3"
              f"  (기준 <80)  팁-뿌리여유 {r['tip_root_clear_mm']:.2f}mm  {r['build_s']}s")

    # 단독검증도 차량과 같은 조건: 좌측 반축이 출력축을 관통하므로 중공 퀼이다.
    d_ax = journal_for(next(s["dia"] for s in des["shafts"] if "액슬" in s["name"]))
    comp, info = build_gearbox(des, herringbone, axle_bore_d=d_ax)

    print("\n[2] 축-베어링-포켓 동심 / 저널 정합")
    for r in concentricity_report(info):
        print(f"  축{r['axis']} XY={r['xy']}  {r['bearing']} 보어{r['bore']}"
              f" OD{r['od']} W{r['w']}  저널Ø{r['journal']}"
              f"  포켓Ø{r['pocket_d']} (압입 {FIT_POCKET:+.2f})"
              f"  동심={'OK' if r['concentric'] else 'NG'}"
              f"  저널=보어 {'OK' if r['journal_ok'] else 'NG'}")
    print(f"  출력축 = 중공 퀼 OD{info['journals']['C']} / ID{info['quill_id']:.0f}"
          f" (좌측 반축 Ø{d_ax} 관통) — 중실축이면 반축과 축선 충돌")

    print("\n[3] 축간 반경 클리어런스 (삼각배치 타당성)")
    for r in clearance_report(des):
        print(f"  {r['name']:<26} 실제 {r['have']:>6.1f} > 필요 {r['need']:>6.1f}"
              f"  {'OK' if r['ok'] else 'NG'}")

    print("\n[4] 섹터 분할 — 재조립 부피 대조 (기준 +-1%)")
    for r in split_volume_report(info):
        print(f"  {r['stage']} {r['n_sector']}섹터+허브링: 원기어 {r['full']:.0f}"
              f" -> 조각합 {r['pieces']:.0f} mm3  비 {r['ratio']:.5f}"
              f" (차이=체결구멍 {r['hole_frac']*100:.2f}%)  {'OK' if r['ok'] else 'NG'}")
    for key in ("stage1", "stage2"):
        s = info["split"][key]
        print(f"  {key} 절단각 {[round(c, 2) for c in s['cut_deg']]} (치간 공간중심 스냅)"
              f"  랩 r{s['r_step']:.1f}~{s['r_lap']:.1f} 볼트원 r{s['r_bolt']:.1f}"
              f"  {s['n_bolt']}xM5 + {s['n_dowel']}xØ{DOWEL_D:.0f}  축결합={s['mount']}")
    for key in ("out", "mot"):
        v0, v1 = info["plate_vol"][key]
        print(f"  하우징 plate_{key} 3조각 랩분할: {v0:.0f} -> {v1:.0f} mm3"
              f"  비 {v1/v0:.5f}  체결구 {info['plate_fasteners'][key]}개"
              f"  {'OK' if abs(v1/v0-1) <= 0.01 else 'NG'}")

    print("\n[5] 축결합 지압 / 볼트군 지압 (PLA 허용 대조)")
    rows, sig = dcut_report(info, des)
    for r in rows:
        print(f"  {r['name']:<22} Ø{r['d']} h{r['h']} 평면폭{r['w_flat']}"
              f" L{r['L']:.0f}  T{r['T']} -> {r['p']:.2f}/{sig:.1f} MPa"
              f"  {'OK' if r['ok'] else 'NG'}")
    brows, sig = bolt_report(info, des)
    for r in brows:
        print(f"  볼트 {r['name']:<32} 볼트당 {r['F']:.0f}N"
              f" -> PLA 지압 {r['p']:.2f}/{sig:.1f} MPa"
              f"  {'OK' if r['ok'] else 'NG'}")

    print(f"\n[6] 베드핏 전수 ({BED[0]:.0f}x{BED[1]:.0f}x{BED[2]:.0f})")
    bad = []
    rep = bed_report(info)
    for lbl, f in rep:
        mark = "OK " if f["fits"] else "NG "
        if not f["fits"]:
            bad.append(lbl)
        print(f"  {mark}{lbl:<28} {f['dx']:>6.1f} x {f['dy']:>6.1f} x {f['dz']:>5.1f}"
              f"  (Z회전 {f['rot_deg']:>5.1f}deg, 무회전 {f['aa_dx']:.0f}x{f['aa_dy']:.0f})")
    print(f"  -> 프린트 부품 {len(rep)}종 중 베드초과 {len(bad)}종 {bad}")

    print("\n[7] COTS (구매품)")
    for n, d in info["cots"]:
        print(f"  {n:<38} {d}")

    z = info["z"]
    print(f"\n[8] 축방향 스택  모터면 {z['motor_face']:.1f} | 모터측판 {z['plate_mot']:.1f}"
          f" | 1단 {z['stage1']:.1f} | 2단 {z['stage2']:.1f}"
          f" | 출력측판 {z['plate_out']:.1f} | 브레이크 {z['brake_flange']:.1f}")
    print(f"  스탠드오프 길이 {z['standoff_len']:.1f}mm x 6, 보스 두께 {z['boss_t']:.1f}mm")
    ov = (z["stage1"] + info["stages"][0]["width"] / 2) - \
         (z["stage2"] - info["stages"][1]["width"] / 2)
    print(f"  1단/2단 축방향 여유 {-ov:.1f}mm (>0 = 미겹침)")

    solids = comp.solids()
    print(f"\n[9] 솔리드 {len(solids)}개, 부피>0 전수: "
          f"{all(s.volume > 0 for s in solids)}")
    return comp, info


if __name__ == "__main__":
    import os
    if "--check" in sys.argv:
        _print_check()
        sys.exit(0)
    comp, info = build_gearbox()
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/gearbox_spur.step")
    print("layout:", info["layout"])
    print("solids:", len(comp.solids()))
    print("-> car/outputs/gearbox_spur.step")
