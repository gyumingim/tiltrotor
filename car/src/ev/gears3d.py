"""유성 감속기 3D 생성기 (build123d, 외부 의존 없음).

인볼류트 스퍼기어 생성 -> 유성세트(sun/planet x N/내접 ring) + 캐리어 + 샤프트 -> STEP.
유성 조건(자동차 유성기어 조사 근거):
  메싱   : Zr = Zs + 2 Zp
  조립   : (Zs + Zr) mod N == 0   (등간격 배치)
  무간섭 : Zr - Zp > 9            (트로코이드 간섭 회피)
  무충돌 : (Zs+Zp) sin(pi/N) > Zp + 2
내접 링기어(B3, 2026-07-30 진짜 인볼류트화):
  링의 '이빨 사이 공간' = 같은 (m,Zr) 외부기어 이빨의 형상(정확한 인볼류트 음형).
  이 공간 1개를 단일 폐면 커터로 만들고 Zr개 극배열로 조각컷 -> 자기교차/음부피 회피.
  (구버전은 직사각 캐슬형 근사였고 실제로는 물리지 않았다. DEFECTS_LOG D1/D4 참조.)
B3 에서 같이 잡은 부수 결함 (맞물림 간섭부피로 발견, 전부 수치검증):
  (1) 치고 부족 — 이빨 사이가 기초원 rb 에서 멈춰 표준 뿌리원 rf=rp-1.25m 까지 안 파였다.
      9T 는 치고가 표준의 57%뿐이어서 상대 팁이 뿌리를 5.6mm 파고들었다(태양-유성 1416mm3).
      gear_face(root=True, 기본)이 rf 까지 파낸다 -> 태양-유성 간섭 0.0000mm3.
      **치근이 얇아졌으므로 fea_gear.py / K_F 계열은 재계산 대상이고, fea_gear 의
      root_edges() 필터(r 90.0~90.35 = 구 rb)는 rf=86.0 으로 고쳐야 한다.**
  (2) 유성 자전위상 부재 — 유성을 회전 없이 배치해 Zp 가 N 의 배수가 아닌 조합
      (예: 27/13/53, N=5 세트)이나 Zp 짝수 조합에서 이빨-이빨로 부딪혔다. build_planetary
      가 psi=theta*(Zs+Zp)/Zp (+Zp 짝수면 반피치)로 회전시킨다.
  (3) 링 팁 릴리프 0.2m — 유성 뿌리를 트로코이드 대신 반경직선으로 근사한 탓에 남는
      국소 침투(0.4mm)를 제거. 실기어의 팁 챔퍼와 같은 조치. 링-유성 34.6 -> 2.7mm3.
전위(profile shift): gear_face(..., shift=x) — 팁/뿌리 +x*m, 피치원 치폭 +2*x*m*tan(PA).
  잇수 17 미만(예: 유성 9T)은 언더컷이므로 양의 전위(x~+0.3~0.5) 사용 권장.
  트로코이드 언더컷 자체는 미모델링(반경직선 근사) — 위 (3)이 그 잔차를 흡수한다.
  build_planetary(shift_p=x): planet +x / sun -x / ring +x 로 배분 -> 외접쌍 합 0,
  내접쌍 차 0 이므로 중심거리 a=m(Zs+Zp)/2 불변. 27/13/53 m4 와 31/9/49 m6 (N=5)에서
  스퍼 간섭 0.0000mm3 (전위 없을 때는 1.6mm3) — 전위가 오히려 맞물림을 개선한다.
이뿌리 필렛 (req~root-fillet~2, 2026-08-01): 이빨공간 바닥의 재진입 코너 2개에
  r = driveline_pla.ROOT_FILLET_PER_M * m 의 **접선 원호**를 폴리곤에 직접 넣는다.
  왜: FEA(fea_gear)가 0.50*m 필렛에서 Kt=1.81~2.09 를 재고 그 값으로 KF_EXT=2.09 를
  세웠는데, 정작 인쇄용 치형은 샤프 루트였다 = 인쇄물이 해석조건 미충족. 이제 일치한다.
  spur_gear/herringbone_gear/spur_pair/ring_* 는 기본으로 이 상수를 쓴다(gear_face 만
  기본 None = 구거동 - fea_gear 가 샤프 코너를 찾아 자체 3D 필렛을 걸기 때문).
  실적용 반지름은 root_fillet_geom()/ring_root_fillet_geom() 이 숫자로 낸다:
  외접치(17T/43T)는 목표 0.50*m 그대로, 내접 링은 뿌리쪽 공간이 좁아 0.43~0.47*m 로
  클램프된다(랜드=0, 두 원호가 서로 접하는 단일 곡선). 접점은 전부 SAP(유효플랭크
  시작) 아래 1.6~2.4mm 이므로 맞물림 간섭 델타 = 0.0000mm3 (측정).
헤링본 hand (B2, 2026-07-30): 외접-외접은 hand 반대, 외접-내접은 hand 같음.
  build_planetary(herringbone=True) 가 sun=-beta / planet=+beta / ring=+beta 를 적용하고,
  ring_gear(beta_deg=...) 가 로프트 커터로 내접 헬리컬 치형을 낸다.
  구버전(전 기어 +beta, 링은 스퍼)은 실제로 물리지 않았다: sun-planet 891mm3.
  현재 수치(N=5 승인설계, 전위 x=0.3): sun-planet <=0.05mm3, ring-planet <=24.6mm3
  (링 부피의 0.007%, 국소 침투깊이 ~0.06mm = 프린트 공차 이하. 클리어런스 스케일 잔차).
"""
from __future__ import annotations
import math
import build123d as bd

PA = math.radians(20.0)


def valid_planetary(ratio: float, N: int = 3, zs_range=range(14, 26)):
    """i = 1 + Zr/Zs 에 가장 가까운, 전 조건 만족 (Zs,Zp,Zr) 반환."""
    best = None
    for Zs in zs_range:
        for Zp in range(7, 6 * Zs):        # Zp<Zs (저비율)도 탐색
            Zr = Zs + 2 * Zp
            if (Zs + Zr) % N != 0:
                continue
            if Zr - Zp <= 9:
                continue
            if (Zs + Zp) * math.sin(math.pi / N) <= Zp + 2:
                continue
            i = 1 + Zr / Zs
            err = abs(i - ratio)
            if best is None or err < best[0]:
                best = (err, Zs, Zp, Zr, i)
    if not best:
        raise ValueError("no valid planetary teeth")
    return best[1], best[2], best[3], best[4]


def _involute(rb, t):
    return (rb * (math.cos(t) + t * math.sin(t)),
            rb * (math.sin(t) - t * math.cos(t)))


def _inv_ang(rb, r):
    """반경 r 에서의 인볼류트 극각 inv = tan(a)-a = t-atan(t) (r<rb 는 0으로 클램프)."""
    t = math.sqrt(max((r / rb) ** 2 - 1.0, 0.0))
    return t - math.atan(t)


# ===================== 이뿌리 필렛 (req~root-fillet~2) =====================
# 왜 필요한가: fea_gear 는 뿌리에 r = ROOT_FILLET_PER_M*m 원호를 넣고 Kt=1.81~2.09 를
#   실측했고 driveline_pla.KF_EXT=2.09 는 **그 형상에서만** 유효하다. 그런데 인쇄용
#   치형(gear_face)의 뿌리는 샤프 코너(랜드 현 x 반경직선)였다 -> 내보낸 STL/STEP 이
#   해석조건을 만족하지 않는 상태였다. 아래가 그 재진입 코너에 실제 원호를 넣는다.
# 근사수준(정직하게): 진짜 뿌리곡선은 공구 팁이 그리는 트로코이드다. 여기서는
#   **랜드선과 플랭크 양쪽에 정확히 접하는 원호**를 폴리곤에 직접 삽입한다
#   (제도의 'full round root' 근사). 접선조건이 정확하므로 코너 특이점은 사라지고,
#   접점이 인볼류트 위에 있으므로 유효 플랭크(SAP 위)는 한 점도 건드리지 않는다.
# 클램프: 뿌리 랜드가 필렛 2개를 못 담으면(대잇수) 랜드=0 에서 두 원호가 서로 접하는
#   단일 곡선으로 줄이고 **실제 적용 r 을 낮춰 보고한다**(root_fillet_geom 의 r_actual).

_FIL_DEFAULT = object()          # "driveline_pla.ROOT_FILLET_PER_M 을 쓰라"는 센티넬


def _fil_coef(v):
    """필렛계수 해석: None=필렛 없음(레거시) / 센티넬=단일진실원천 상수 / 수치=그대로.

    driveline_pla 는 gears3d 를 import 하므로 여기서는 **지연 import** 해야 한다
    (순환 회피). 값을 복기하지 않는다 - req~single-source~1.
    """
    if v is _FIL_DEFAULT:
        from ev.driveline_pla import ROOT_FILLET_PER_M
        return ROOT_FILLET_PER_M
    return v


def _dedupe(pts, tol=1e-6):
    """폴리라인 중복점 제거(닫힘 포함). 랜드가 완전히 소진되면(클램프) 위/아래
    필렛의 랜드 접점이 한 점으로 만나 0-길이 엣지가 생긴다 -> OCC 가 거부한다."""
    out = []
    for p in pts:
        if not out or math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > tol:
            out.append(p)
    while len(out) > 3 and math.hypot(out[0][0] - out[-1][0],
                                      out[0][1] - out[-1][1]) <= tol:
        out.pop()
    return out


def _tooth_geom(m, z, shift=0.0, backlash=0.0, root=True):
    """gear_face 가 쓰는 치형 기준수치. gear_face/필렛/보고가 이 한 곳만 본다."""
    rp = m * z / 2
    rb = rp * math.cos(PA)
    ra = rp + m * (1.0 + shift)
    r0 = rb + max(shift, 0.0) * m
    rf = rp - 1.25 * m + shift * m
    half = math.pi / (2 * z) + shift * m * math.tan(PA) / rp - (backlash / 2.0) / rp
    if shift != 0.0 or backlash != 0.0:   # 전위/백래시 과다 시 팁 첨예화(자기교차) 방지
        eps = 0.02 * math.pi / (2 * z)
        inv_p = _inv_ang(rb, rp)
        while ra > r0 + 1e-6 and half - (_inv_ang(rb, ra) - inv_p) < eps:
            ra -= 0.02 * m
    t_max = math.sqrt(max((ra / rb) ** 2 - 1, 1e-6))
    t_0 = math.sqrt(max((r0 / rb) ** 2 - 1, 0.0))
    t_p = math.sqrt(max((rp / rb) ** 2 - 1, 1e-9))
    xpi, ypi = _involute(rb, t_p)
    ang_p = math.atan2(ypi, xpi)
    x0i, y0i = _involute(rb, t_0)
    d0 = math.atan2(y0i, x0i) - ang_p
    ta = 2 * math.pi / z
    deep = root and rf < r0 - 1e-9        # 뿌리 반경방향 연장이 필요한가
    hw = half - d0                        # 뿌리 코너의 반각(치형 기준)
    return dict(rp=rp, rb=rb, ra=ra, r0=r0, rf=rf, half=half, t_max=t_max, t_0=t_0,
                ang_p=ang_p, d0=d0, ta=ta, deep=deep, hw=hw,
                r_root=(rf if deep else r0),   # 실제 이빨공간 바닥 반경
                s0=ta / 2 - hw)                # 바닥에서의 '공간' 반각


def _flank_center(rho, rb, r, s0, r_ref, sig):
    """공간 로컬 프레임(공간중심=각 0, 위쪽 플랭크)에서 반경 r 의 플랭크점 F 와
    거기서 안쪽 법선으로 rho 떨어진 원 중심 C. sig=+1 외접(바깥으로 갈수록 공간이
    넓어짐) / -1 내접 링(안쪽으로). 반환 (Fx,Fy,Cx,Cy)."""
    t = math.sqrt(max((r / rb) ** 2 - 1.0, 0.0))
    s = s0 + sig * (_inv_ang(rb, r) - _inv_ang(rb, r_ref))
    q = math.sqrt(1.0 + t * t)
    fx, fy = r * math.cos(s), r * math.sin(s)
    nx = (math.sin(s) + sig * t * math.cos(s)) / q     # 공간 안쪽 단위법선
    ny = (sig * t * math.sin(s) - math.cos(s)) / q
    return fx, fy, fx + rho * nx, fy + rho * ny


def _fillet_place(rho, rb, r_root, s0, r_ref, sig, r_far, straight=0.0):
    """반지름 rho 원호를 '랜드선 + 플랭크' 양쪽 접하게 앉힌다.

    랜드(두 코너를 잇는 현)는 로컬에서 직선 x = r_root*cos(s0) 이므로 중심은
    Cx = x0 + sig*rho 를 만족해야 한다. 그 조건을 플랭크 접점반경에 대해 푼다
    (직선구간은 해석해, 인볼류트 구간은 이분법). 반환 (r_t, (Cx,Cy), (Fx,Fy)) 또는 None.
    """
    x0 = r_root * math.cos(s0)
    if straight > 0.0:                                  # 반경직선 구간 해석해
        u = rho * math.tan(math.pi / 4 - s0 / 2)        # 코너에서 접점까지 반경거리
        if u <= straight + 1e-12:
            r_t = r_root + u
            fx, fy = r_t * math.cos(s0), r_t * math.sin(s0)
            return r_t, (fx + rho * math.sin(s0), fy - rho * math.cos(s0)), (fx, fy)
    lo, hi = (r_root + straight, r_far) if sig > 0 else (r_far, r_root)
    if hi - lo <= 1e-9:
        return None
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        fx, fy, cx, cy = _flank_center(rho, rb, mid, s0, r_ref, sig)
        if sig * (cx - x0) - rho < 0.0:                 # 아직 랜드에 못 미침
            lo, hi = (mid, hi) if sig > 0 else (lo, mid)
        else:
            lo, hi = (lo, mid) if sig > 0 else (mid, hi)
    r_t = 0.5 * (lo + hi)
    fx, fy, cx, cy = _flank_center(rho, rb, r_t, s0, r_ref, sig)
    if abs(sig * (cx - x0) - rho) > 1e-6 * max(rho, 1.0):
        return None                                     # 접점 없음(형상 퇴화)
    return r_t, (cx, cy), (fx, fy)


def _fillet_corner(rho_t, rb, r_root, s0, r_ref, sig, r_far, straight=0.0, n_pts=9):
    """코너 필렛 1개(위쪽 플랭크측)를 만든다. 랜드가 모자라면 r 을 줄여 클램프.

    반환 dict(r_target, r_actual, clamped, land_before, land_after, r_tangent,
              pts=[(반경, 로컬각)] 랜드접점 -> 플랭크접점 순서) 또는 None.
    """
    if rho_t <= 0.0 or s0 <= 1e-9:
        return None
    land0 = 2.0 * r_root * math.sin(s0)                 # 필렛 전 랜드 길이

    def cy_of(rho):
        pl = _fillet_place(rho, rb, r_root, s0, r_ref, sig, r_far, straight)
        return (None if pl is None else pl[1][1]), pl

    cy, pl = cy_of(rho_t)
    if pl is None:
        return None
    rho, clamped = rho_t, False
    if cy < 0.0:                                        # 랜드 소진 -> 랜드=0 로 클램프
        clamped = True
        lo, hi = 0.0, rho_t
        for _ in range(60):
            rho = 0.5 * (lo + hi)
            cy, pl = cy_of(rho)
            if pl is None or cy < 0.0:
                hi = rho
            else:
                lo = rho
        rho = lo
        cy, pl = cy_of(rho)
        if pl is None or rho <= 1e-9:
            return None
    r_t, (cx, cy), (fx, fy) = pl
    x0 = r_root * math.cos(s0)
    a1 = math.atan2(0.0, x0 - cx)                       # 랜드 접점 방향 (pi 또는 0)
    a2 = math.atan2(fy - cy, fx - cx)                   # 플랭크 접점 방향
    while a2 - a1 > math.pi:
        a2 -= 2 * math.pi
    while a1 - a2 > math.pi:
        a2 += 2 * math.pi
    pts = []
    for i in range(n_pts):
        a = a1 + (a2 - a1) * i / (n_pts - 1)
        px, py = cx + rho * math.cos(a), cy + rho * math.sin(a)
        pts.append((math.hypot(px, py), math.atan2(py, px)))
    pts[-1] = (math.hypot(fx, fy), math.atan2(fy, fx))  # 끝점은 정확한 접점으로
    return dict(r_target=rho_t, r_actual=rho, clamped=clamped, land_before=land0,
                land_after=max(2.0 * cy, 0.0), r_tangent=r_t, pts=pts)


def root_fillet_geom(m, z, shift=0.0, backlash=0.0, coef=_FIL_DEFAULT, root=True,
                     n_pts=9):
    """외접 치형의 이뿌리 필렛 실적용치 (gear_face 가 쓰는 그 계산 그대로).

    coef 기본 = driveline_pla.ROOT_FILLET_PER_M. 반환 dict 에 r_target/r_actual/
    clamped/land_before/land_after/r_tangent(플랭크 접점반경) 이 들어 있다 -
    소잇수·대잇수에서 실제로 적용된 반지름을 '숫자로' 보고하기 위한 공개 API.
    """
    c = _fil_coef(coef)
    if not c:
        return None
    g = _tooth_geom(m, z, shift, backlash, root)
    out = _fillet_corner(c * m, g["rb"], g["r_root"], g["s0"], g["r0"], +1.0,
                         0.995 * g["ra"],
                         straight=(g["r0"] - g["rf"] if g["deep"] else 0.0),
                         n_pts=n_pts)
    if out is None:
        return None
    out.update(m=m, z=z, coef=c, r_root=g["r_root"], deep=g["deep"],
               per_m=out["r_actual"] / m)
    return out


def gear_face(m, z, samples=6, shift=0.0, root=True, backlash=0.0,
              root_fillet_per_m=None, fillet_pts=9):
    """외부 인볼류트 스퍼기어 2D 페이스.

    shift : 전위계수 x (반경방향 x*m). 팁 ra=rp+m(1+x), 인볼류트 시작 rb+max(x,0)*m,
            피치원 치폭 +2*x*m*tan(PA) (반각 += x*m*tan(PA)/rp).
            잇수<17(유성 9T 등)은 언더컷 -> 양의 전위 권장(x=+0.3~0.5).
    backlash : **이 기어 자신의** 피치원 치두께 감소량 [mm] (반각 -= (backlash/2)/rp).
            치두께 = 2*half*rp 이므로 호 감소량 = backlash 그대로.
            맞물리는 한 쌍의 총 원주백래시 j 를 원하면 **양쪽에 j/2 씩** 넘긴다
            (백래시 = 두 기어 치두께 감소량의 합. FDM 공차 흡수용, 결정6).
            0.0(기본) = 구거동 유지 -> 기존 유성 API 무영향.
    root  : True(기본) = 이빨 사이를 표준 뿌리원 rf=rp-1.25m(+x*m)까지 파낸다.
            rf<rb 구간은 인볼류트가 없으므로 기초원에서의 각을 유지한 반경방향 연장
            (= 인볼류트의 t=0 접선방향).
            False = 구버전(2026-07-30 이전) 거동: 뿌리가 rb 에서 멈춘다.
            **구버전은 치고(working depth)가 표준의 ~57%(9T)여서 상대기어 팁이
            뿌리를 5.6mm 파고들었다(태양-유성 간섭 1416mm3). root=True 가 이를 해소한다.
            대신 치근 두께가 얇아지므로 fea_gear/K_F 계열은 재계산 대상.**
    root_fillet_per_m : 이뿌리 필렛 반지름/모듈. **None(기본)=필렛 없음(구거동 호환)**,
            수치면 이빨공간 바닥 양쪽 재진입 코너에 r=계수*m 접선 원호를 삽입한다
            (fillet_pts 점). 실제 적용 반지름은 root_fillet_geom() 으로 조회한다.
            생성경로(spur_gear/herringbone_gear/ring_*)는 기본으로
            driveline_pla.ROOT_FILLET_PER_M 을 쓴다 - 3D 가 스펙·FEA 조건과 일치.
    """
    g = _tooth_geom(m, z, shift, backlash, root)
    rb, ra, r0, rf = g["rb"], g["ra"], g["r0"], g["rf"]
    half, t_max, t_0, ang_p, ta = g["half"], g["t_max"], g["t_0"], g["ang_p"], g["ta"]
    deep = g["deep"]
    fil = None
    if root_fillet_per_m:
        fil = root_fillet_geom(m, z, shift, backlash, coef=root_fillet_per_m,
                               root=root, n_pts=fillet_pts)
    t_skip = -1.0
    if fil is not None and fil["r_tangent"] > r0 + 1e-9:   # 접점이 인볼류트 위
        t_skip = math.sqrt(max((fil["r_tangent"] / rb) ** 2 - 1.0, 0.0))
    pts = []
    for k in range(z):
        base = k * ta
        left, right = [], []
        if fil is not None:
            # 왼쪽 플랭크 = (base - ta/2) 중심 공간의 위쪽, 오른쪽 = (base + ta/2) 의 아래쪽
            for r, a in fil["pts"]:
                left.append((r * math.cos(base - ta / 2 + a),
                             r * math.sin(base - ta / 2 + a)))
                right.append((r * math.cos(base + ta / 2 - a),
                              r * math.sin(base + ta / 2 - a)))
        for i in range(samples + 1):
            t = t_0 + (t_max - t_0) * i / samples
            if t <= t_skip + 1e-12:       # 필렛이 덮은 구간(비유효 플랭크)은 건너뛴다
                continue
            x, y = _involute(rb, t)
            r = math.hypot(x, y)
            d = math.atan2(y, x) - ang_p
            left.append((r * math.cos(base - half + d), r * math.sin(base - half + d)))
            right.append((r * math.cos(base + half - d), r * math.sin(base + half - d)))
        if deep and fil is None:          # 기초원 -> 뿌리원 반경방향 연장(샤프 루트)
            al, ar = base - half + g["d0"], base + half - g["d0"]
            left.insert(0, (rf * math.cos(al), rf * math.sin(al)))
            right.insert(0, (rf * math.cos(ar), rf * math.sin(ar)))
        pts += left + list(reversed(right))
    return bd.make_face(bd.Polyline(*_dedupe(pts), close=True))


def spur_gear(m, z, width, bore=0.0, shift=0.0, backlash=0.0,
              root_fillet_per_m=_FIL_DEFAULT):
    # z-중심 정렬(-w/2..w/2)로 모든 부품 정렬
    g = bd.Pos(0, 0, -width / 2) * bd.extrude(
        gear_face(m, z, shift=shift, backlash=backlash,
                  root_fillet_per_m=_fil_coef(root_fillet_per_m)), width)
    if bore > 0:
        g -= bd.Cylinder(bore / 2, width * 1.2)
    return g


def herringbone_gear(m, z, width, beta_deg=20.0, bore=0.0, shift=0.0, backlash=0.0,
                     root_fillet_per_m=_FIL_DEFAULT):
    """V자 이중헬리컬(헤링본): 양끝 +phi 비틀림, 중앙 0 -> 로프트. 축추력 상쇄·자기정렬.
    beta_deg 부호 = 헬릭스 hand. **맞물림 규칙(B2, 2026-07-30 수치확인):**
      외접-외접(sun-planet)은 hand 가 반대여야 한다 -> sun 은 -beta, planet 은 +beta.
      외접-내접(planet-ring)은 hand 가 같아야 한다  -> ring 도 +beta.
      (구버전은 sun 도 +beta 여서 sun-planet 간섭 891mm3 = 실제로 안 물렸다.
       -beta 로 바로잡으면 0.8mm3 이하. build_planetary 가 이 규칙을 적용한다.)
    실패 시 스퍼로 폴백(견고성)."""
    rp = m * z / 2
    phi = math.degrees((width / 2) * math.tan(math.radians(beta_deg)) / rp)
    fil = _fil_coef(root_fillet_per_m)
    try:
        f_end = bd.Rot(0, 0, phi) * gear_face(m, z, shift=shift, backlash=backlash,
                                              root_fillet_per_m=fil)
        s_bot = bd.Pos(0, 0, -width / 2) * f_end
        s_mid = gear_face(m, z, shift=shift, backlash=backlash, root_fillet_per_m=fil)
        s_top = bd.Pos(0, 0, width / 2) * f_end
        g = bd.loft([s_bot, s_mid, s_top])
        if bore > 0:
            g -= bd.Cylinder(bore / 2, width * 1.5)
        return g
    except Exception:
        return spur_gear(m, z, width, bore, shift=shift, backlash=backlash,
                         root_fillet_per_m=fil)


# ===================== 스퍼(평행축) 외접쌍 — W2B 추가 (유성 API 무영향) ==============

def spur_pair_phase(z_gear):
    """피니언 tooth0 이 +X(중심선상)일 때, 중심거리 a 만큼 +X 에 놓인 기어의 위상[deg].

    외접쌍은 중심선에서 한쪽 '이빨'과 다른 쪽 '이빨공간'이 만나야 한다.
    gear_face 는 tooth k 의 중심을 k*(360/z) 에 둔다 -> 이빨공간 중심은 (k+0.5)*(360/z).
    기어 로컬 180deg(= 피니언을 바라보는 방향)에 공간중심이 오려면 (k+0.5)=z/2,
    즉 **z 가 홀수면 무회전으로 자동 만족**, 짝수면 반피치(180/z) 돌린다.
    (17/43 은 둘 다 홀수 -> 위상 0. 그래도 일반해로 둔다.)
    """
    return 0.0 if z_gear % 2 == 1 else 180.0 / z_gear


def spur_pair(m, zp, zg, width, backlash=0.0, herringbone=True, beta_deg=20.0,
              bore_p=0.0, bore_g=0.0, shift=0.0, root_fillet_per_m=_FIL_DEFAULT):
    """외접 스퍼/헤링본 한 쌍을 '실제 맞물림 배치'로 만든다. 피니언 원점, 기어 (a,0,0).

    backlash : 이 메시의 **총** 원주백래시[mm]. 양 기어에 j/2 씩 치두께로 반영(baked-in).
    herringbone : True 면 **외접쌍이므로 hand 를 반대로** 준다(피니언 -beta / 기어 +beta).
        (같은 hand 로 만들면 끝면에서 서로 반대방향으로 비틀려 실제로는 물리지 않는다 —
         유성 sun/planet 에서 이미 수치로 확인된 규칙 B2 와 같은 규칙.)
    반환 (pinion_solid, gear_solid, a). a = m(zp+zg)/2.
    """
    a = m * (zp + zg) / 2.0
    jb = backlash / 2.0

    fil = _fil_coef(root_fillet_per_m)

    def mk(z, bore, hand):
        if herringbone:
            return herringbone_gear(m, z, width, beta_deg=hand * beta_deg,
                                    bore=bore, shift=shift, backlash=jb,
                                    root_fillet_per_m=fil)
        return spur_gear(m, z, width, bore=bore, shift=shift, backlash=jb,
                         root_fillet_per_m=fil)

    pin = mk(zp, bore_p, -1.0)
    gr = bd.Pos(a, 0, 0) * (bd.Rot(0, 0, spur_pair_phase(zg)) * mk(zg, bore_g, +1.0))
    return pin, gr, a


def spur_mesh_check(m, zp, zg, width, backlash=0.0, herringbone=True, beta_deg=20.0,
                    root_fillet_per_m=_FIL_DEFAULT):
    """스퍼 외접쌍 맞물림을 '숫자'로 확인 (사진 금지).
    간섭부피 ~0 = 백래시 클리어런스로 실제로 물린다. 0 이면 접촉선만 스치는 정상.
    root_fillet_per_m=None 으로 부르면 필렛 없는 구치형과 직접 비교할 수 있다
    (필렛은 뿌리에만 들어가므로 간섭 델타가 0 이어야 한다 - 회귀 증거)."""
    import time
    t0 = time.time()
    pin, gr, a = spur_pair(m, zp, zg, width, backlash=backlash,
                           herringbone=herringbone, beta_deg=beta_deg,
                           root_fillet_per_m=root_fillet_per_m)
    inter = (pin & gr).volume
    ra_p = m * (zp / 2 + 1.0)
    rf_g = m * zg / 2 - 1.25 * m
    return dict(m=m, zp=zp, zg=zg, width=width, a=a, hb=herringbone,
                backlash=backlash, build_s=round(time.time() - t0, 2),
                fillet_per_m=_fil_coef(root_fillet_per_m),
                interference_mm3=round(inter, 4),
                pinion_vol=round(pin.volume, 1), gear_vol=round(gr.volume, 1),
                # 팁-뿌리 여유(반경): 표준치형이면 0.25m
                tip_root_clear_mm=round(a - ra_p - rf_g, 4))


# ============ 외접치 '이빨공간' 커터 - MECH-1 직선베벨(Tredgold)용 추가 헬퍼 ============
# 왜 필요한가: gear_face 는 z 개 이빨을 한 폴리라인으로 뽑는다 -> (1) z 가 정수여야 하고
#   (2) 평면 압출 전제다. 직선베벨의 Tredgold 등가스퍼는 **등가잇수 z_v = z/cos(delta)
#   가 실수**(24T side -> 43.267)이고, 이빨 1개를 back cone 접평면에서 만들어 콘 정점으로
#   스케일 로프트한 뒤 **실제 잇수 z 만큼 축 둘레로 극배열**해야 한다.
#   -> '공간 1개' 커터 페이스가 필요하다. 치형 수식은 gear_face 와 **같은 _tooth_geom /
#      root_fillet_geom** 을 쓴다(백래시·전위·루트필렛 전부 동일 경로. 재유도 없음).
# 왜 tooth(양각)가 아니라 space(음각)인가: 블랭크에서 빼면 이끝면이 블랭크의 이끝콘
#   그대로 남는다(양각 로프트는 이끝을 현으로 근사한다). ring_gear 가 쓰는 방식과 같다.

def gear_space_face(m, z, shift=0.0, backlash=0.0, root=True,
                    root_fillet_per_m=_FIL_DEFAULT, samples=8, fillet_pts=9,
                    over_tip=None):
    """외접 인볼류트치의 **이빨 사이 공간 1개** 폐면 (각도 0 중심). z 는 실수 허용.

    양 플랭크는 gear_face 와 정확히 같은 인볼류트다:
        a(r) = ta/2 - half + inv(r) - inv(rp)      (ta=2pi/z, half=치두께 반각)
    바닥은 뿌리원 랜드(현), 그 양쪽 재진입 코너에 root_fillet_geom 의 접선 원호가
    들어간다(= gear_face 가 넣는 그 원호. 커터의 볼록코너 -> 솔리드의 오목코너).
    바깥은 이끝 r_a 를 넘어 over_tip(기본 1.0*m) 만큼 인볼류트를 연장해 관통을 보장한다.

    backlash : **이 기어 자신의** 피치원 치두께 감소량[mm] (공간이 그만큼 넓어진다).
               한 메시의 총 원주백래시 j 를 원하면 양쪽에 j/2 씩 - spur_pair 와 같은 규약.
    반환 : bd.Face (XY 평면, 공간 중심 = +X 방향).
    """
    g = _tooth_geom(m, z, shift, backlash, root)
    rb, ra, rp, ta = g["rb"], g["ra"], g["rp"], g["ta"]
    half, ang_p = g["half"], g["ang_p"]
    c = _fil_coef(root_fillet_per_m)
    fil = (root_fillet_geom(m, z, shift, backlash, coef=c, root=root, n_pts=fillet_pts)
           if c else None)
    r_far = ra + (over_tip if over_tip is not None else 1.0 * m)
    t_far = math.sqrt(max((r_far / rb) ** 2 - 1.0, 1e-6))
    t_lo = g["t_0"]
    if fil is not None and fil["r_tangent"] > g["r0"] + 1e-9:
        t_lo = math.sqrt(max((fil["r_tangent"] / rb) ** 2 - 1.0, 0.0))

    plus = []                                   # (x, y) 공간 '+' 플랭크: 바닥 -> 바깥
    if fil is not None:
        plus += [(r * math.cos(a), r * math.sin(a)) for r, a in fil["pts"]]
    elif g["deep"]:                             # 필렛 없음 = 구거동(샤프 루트 코너)
        s0 = g["s0"]
        plus.append((g["r_root"] * math.cos(s0), g["r_root"] * math.sin(s0)))
    for i in range(samples + 1):
        t = t_lo + (t_far - t_lo) * i / samples
        x, y = _involute(rb, t)
        r = math.hypot(x, y)
        a = ta / 2 - half + (math.atan2(y, x) - ang_p)
        plus.append((r * math.cos(a), r * math.sin(a)))
    minus = [(x, -y) for x, y in reversed(plus)]
    return bd.make_face(bd.Polyline(*_dedupe(minus + plus), close=True))


def ring_root_fillet_geom(m, z, backlash=0.15, shift=0.0, coef=_FIL_DEFAULT, n_pts=9,
                          _rb=None, _r_hi=None, _s0=None, _r_far=None):
    """내접 링 이빨뿌리(공간의 r_hi 코너) 필렛 실적용치. ring_space_face 와 같은 계산.

    링은 뿌리쪽 '공간'이 좁아(내접치는 뿌리에서 이가 두껍다) 대개 클램프된다 -
    반환 dict 의 r_actual/per_m 이 **실제로 인쇄되는 반지름**이다(외접치와 다르다).
    밑줄 인자는 ring_space_face 가 이미 계산한 값을 넘겨 재유도를 막기 위한 것.
    """
    c = _fil_coef(coef)
    if not c:
        return None
    rp = m * z / 2
    rb = _rb if _rb is not None else rp * math.cos(PA)
    r_hi = _r_hi if _r_hi is not None else rp + 1.25 * m + shift * m
    if _s0 is None:
        half = math.pi / (2 * z) + shift * m * math.tan(PA) / rp + (backlash / 2.0) / rp
        _s0 = half - (_inv_ang(rb, r_hi) - _inv_ang(rb, rp))
    r_far = _r_far if _r_far is not None else rp - m + shift * m
    out = _fillet_corner(c * m, rb, r_hi, _s0, r_hi, -1.0, r_far, n_pts=n_pts)
    if out is not None:
        out.update(m=m, z=z, coef=c, r_root=r_hi, per_m=out["r_actual"] / m, ring=True)
    return out


def mesh_sweep_2d(m, zp, zg, backlash=0.0, root_fillet_per_m=_FIL_DEFAULT, steps=24):
    """**회전 스윕** 맞물림 검사 (spur_mesh_check 의 한 자세 한계를 메운다).

    한 자세만 보면 상대 팁이 그리는 트로코이드가 뿌리 필렛을 갉는지 알 수 없다
    (필렛은 팁-뿌리 여유 0.25m 보다 위까지 올라온다). 여기서는 피니언을 한 피치
    돌리며 기어를 켤레회전(-th*zp/zg)시켜 전 위상의 간섭면적을 잰다.
    2D 로 충분한 이유: 헤링본의 모든 z-슬라이스는 같은 2D 단면의 위상차일 뿐이므로
    한 피치 스윕이 3D 전체를 덮는다. 반환 dict(worst_mm2, worst_deg, mean_mm2)."""
    a = m * (zp + zg) / 2.0
    fil = _fil_coef(root_fillet_per_m)
    fp = gear_face(m, zp, backlash=backlash / 2.0, root_fillet_per_m=fil)
    fg = gear_face(m, zg, backlash=backlash / 2.0, root_fillet_per_m=fil)
    ph = spur_pair_phase(zg)
    worst, worst_th, tot = 0.0, 0.0, 0.0
    for i in range(steps):
        th = 360.0 / zp * i / steps
        inter = (bd.Rot(0, 0, th) * fp) & \
            (bd.Pos(a, 0, 0) * (bd.Rot(0, 0, ph - th * zp / zg) * fg))
        v = inter.area if inter else 0.0
        tot += v
        if v > worst:
            worst, worst_th = v, th
    return dict(m=m, zp=zp, zg=zg, backlash=backlash, fillet_per_m=fil, steps=steps,
                worst_mm2=round(worst, 5), worst_deg=round(worst_th, 3),
                mean_mm2=round(tot / steps, 5))


def ring_space_face(m, z, backlash=0.15, samples=8, relief=0.0, r_lo=None, r_hi=None,
                    shift=0.0, root_fillet_per_m=_FIL_DEFAULT, fillet_pts=9):
    """내접 링의 '이빨 사이 공간' 1개(각도 0 중심) 폐면 = 맞물리는 외부기어 이빨의 형상.

    양 플랭크는 링과 같은 기초원 rb=rp*cos(PA) 의 인볼류트 -> 진짜 인볼류트 내접치.
    반경 r 에서 공간 반각 h(r) = pi/(2z) - (inv(r)-inv(rp)) + 백래시 (외부기어 치형과 동일:
    링 기준으로는 바깥(뿌리)으로 갈수록 공간이 좁아진다 = 링 이빨이 두꺼워진다).
    r<rb 는 인볼류트 미정의 -> rb 의 각을 유지(반경방향 연장). 잇수 큰 링에서는 발생 안 함.
    backlash : 피치원 원주 백래시[mm] 총량(양 플랭크로 절반씩 분배) -> 맞물림 시 간섭 0.
    relief   : 링 이빨 팁 릴리프(챔퍼) 반경깊이[mm]. 팁에서 relief 만큼을 45deg 로 깎는다.
               상대 피니언(잇수<17)의 뿌리를 트로코이드 대신 반경직선으로 근사한 탓에
               링 팁 코너가 국소적으로 파고드는 것을 없앤다(실기어의 팁 챔퍼와 동일 조치).
    shift    : 링 전위계수 x. 내접기어는 전 반경이 +x*m 로 커진다(=이가 짧아진다):
               팁 rp-m+x*m . 뿌리 rp+1.25m+x*m . 피치원 공간 반각 +x*m*tan(PA)/rp.
               맞물리는 유성과 '같은' x 를 주면 내접쌍 차(x_r-x_p)=0 -> 중심거리 불변,
               유성 전위분(팁 상승·치폭 증가)을 링 공간이 정확히 수용한다(간섭 수치확인).
    root_fillet_per_m : 링 **이빨 뿌리**(= 이 공간의 바깥쪽 r_hi 코너) 필렛 반지름/모듈.
               기본 = driveline_pla.ROOT_FILLET_PER_M (req~root-fillet~2 - 내접치도
               같은 조건을 만족해야 한다). 커터의 볼록코너를 둥글리면 링 솔리드의
               재진입 코너가 그 반지름의 원호가 된다. None 이면 구거동(샤프).
    """
    rp = m * z / 2
    rb = rp * math.cos(PA)
    r_tip = rp - m + shift * m                 # 링 이빨 팁(안쪽)
    if r_lo is None:
        r_lo = r_tip - min(1.0, 0.2 * m)       # 링 팁보다 안쪽(관통컷 보장)
    if r_hi is None:
        r_hi = rp + 1.25 * m + shift * m       # 링 뿌리(=피니언 팁 + 0.25m 클리어런스)
    half = math.pi / (2 * z) + shift * m * math.tan(PA) / rp + (backlash / 2.0) / rp
    inv_p = _inv_ang(rb, rp)
    h_min = 0.05 / rp                          # 자기교차 방지 하한(호 0.05mm)

    def h(r):
        hh = half - (_inv_ang(rb, r) - inv_p)
        if relief > 0.0 and r < r_tip + relief:            # 45deg 팁 챔퍼
            hh += (r_tip + relief - r) / r
        return max(hh, h_min)

    rs = sorted(set([r_lo + (r_hi - r_lo) * i / samples for i in range(samples + 1)]
                    + ([r_tip, r_tip + relief] if relief > 0.0 else [])))
    # 링 이빨 뿌리(공간의 r_hi 코너 2개)에 접선 원호. 커터의 볼록코너 라운드 =
    # 링 솔리드의 재진입 코너 필렛. sig=-1 (플랭크가 안쪽으로 가며 공간이 넓어진다).
    fil = ring_root_fillet_geom(m, z, backlash=backlash, shift=shift,
                                coef=root_fillet_per_m, n_pts=fillet_pts,
                                _rb=rb, _r_hi=r_hi, _s0=h(r_hi),
                                _r_far=max(r_lo, r_tip))
    r_keep = fil["r_tangent"] if fil else r_hi + 1.0
    rs = [r for r in rs if r < r_keep - 1e-9] if fil else rs
    lo_side = [(r * math.cos(-h(r)), r * math.sin(-h(r))) for r in rs]
    hi_side = [(r * math.cos(h(r)), r * math.sin(h(r))) for r in reversed(rs)]
    if fil:
        arc_hi = [(r * math.cos(a), r * math.sin(a)) for r, a in fil["pts"]]
        arc_lo = [(x, -y) for x, y in reversed(arc_hi)]
        pts = lo_side + arc_lo + arc_hi + hi_side
    else:
        pts = lo_side + hi_side
    return bd.make_face(bd.Polyline(*_dedupe(pts), close=True))


def ring_gear(m, z, width, rim=8.0, backlash=0.15, phase=0.0, samples=8,
              relief=None, group=6, shift=0.0, beta_deg=None,
              root_fillet_per_m=_FIL_DEFAULT):
    """내접 인볼류트 링기어. 환형(팁~외경)에서 z개 인볼류트 이빨공간을 극배열로 컷.

    이빨: 팁 r=rp-m(안쪽), 뿌리 r=rp+1.25m(바깥). z-중심 정렬(-w/2..w/2).
    조각컷(group개씩 boolean) — 풀 인볼류트 단일 폴리곤은 대잇수에서 자기교차로
    무효솔리드(음부피)를 만든다(D1/D4). 커터는 서로 분리된 면이므로 자기교차 불가.
    phase : 링 치형 위상[rad] (0 = 각도 0 방향에 '이빨공간' 중심). build_planetary 가 계산.
    shift : 링 전위계수 x (ring_space_face 참조). 반경 전부 +x*m.
    beta_deg : None=스퍼(직선 압출). 값을 주면 **내접 헤링본**(B2 해소):
        커터를 [끝(+phi) - 중앙(0) - 끝(+phi)] 로프트로 만들어 V자 헬리컬 치형을 낸다.
        헬릭스율은 링 자신의 피치반경 기준 tan(beta)/rp -> 상대 유성과 같은 hand·같은
        beta 가 되어 전 z 슬라이스에서 동시 맞물린다(내접쌍은 hand 가 같아야 한다).
        커터를 폭의 +-0.6w 까지 같은 헬릭스율로 연장해 관통컷을 보장한다.
    """
    rp = m * z / 2
    r_tip = rp - m + shift * m
    r_out = rp + 1.25 * m + shift * m + rim
    if relief is None:
        relief = 0.20 * m                      # 표준 팁 챔퍼(모듈의 20%)
    ring = bd.Cylinder(r_out, width) - bd.Cylinder(r_tip, width * 1.2)
    face = ring_space_face(m, z, backlash=backlash, samples=samples, relief=relief,
                           shift=shift, root_fillet_per_m=root_fillet_per_m)
    ta = 360.0 / z
    ph = math.degrees(phase)
    if beta_deg is None:
        cutters = [bd.extrude(bd.Rot(0, 0, ph + k * ta) * face, width * 0.7, both=True)
                   for k in range(z)]
    else:
        z_ext = 0.6 * width                    # 관통 여유(같은 헬릭스율로 연장)
        phi = math.degrees(z_ext * math.tan(math.radians(beta_deg)) / rp)
        cutters = []
        for k in range(z):
            a0 = ph + k * ta
            f_end = bd.Rot(0, 0, a0 + phi) * face
            cutters.append(bd.loft([bd.Pos(0, 0, -z_ext) * f_end,
                                    bd.Rot(0, 0, a0) * face,
                                    bd.Pos(0, 0, z_ext) * f_end]))
    try:                                        # 1) 일괄 컷(가장 빠름). 커터는 서로 분리됨
        one = ring - cutters
        if one.volume > 0:
            return one
    except Exception:
        pass
    for i0 in range(0, z, group):               # 2) 조각컷 폴백
        grp = cutters[i0:i0 + group]
        try:
            ring = ring - grp
        except Exception:                       # 3) 1개씩 폴백(견고성 > 우아함)
            for c in grp:
                ring = ring - c
    return ring


def ring_phase(Zp, Zr):
    """유성(Zp)이 무회전(tooth0 = +X)일 때 링이 sun/planet 과 동시 맞물리는 위상.
    유성0 의 바깥쪽 이빨중심이 각도 0 을 향하므로 링은 각도 0 에 '이빨공간' 중심 필요.
    단, 유성이 태양쪽(180deg)에 '이빨공간'을 가지려면 Zp 가 홀수여야 한다.
    Zp 가 짝수면 링을 반피치 돌려 각도 0 에 '이빨'이 오게 한다."""
    return 0.0 if Zp % 2 == 1 else math.pi / Zr


def build_planetary(m, Zs, Zp, Zr, N, width, sun_bore=16.0, herringbone=False,
                    beta_deg=20.0, shift_p=0.0, root_fillet_per_m=_FIL_DEFAULT):
    """유성세트(sun + planet x N + 내접 ring). z-중심 정렬. 중심거리 a=m(Zs+Zp)/2.

    herringbone=True : 전 기어 V자 이중헬리컬. **hand 규칙(B2)**
        sun = -beta (외접-외접은 반대손) / planet = +beta / ring = +beta (내접은 같은손).
        구버전은 sun 도 +beta 여서 실제로는 물리지 않았다(간섭 891mm3 -> 0.8mm3).
    shift_p : 유성 전위계수 x (>0). planet +x / sun -x / ring +x 로 배분하므로
        외접쌍 합 = 0, 내접쌍 차 = 0 -> 중심거리 a 불변. 유성 잇수<=13 언더컷 보정용
        (driveline_pla.planet_shift 가 stages[i]['shift_p'] 로 정한다).
    """
    fil = _fil_coef(root_fillet_per_m)

    def ext(z, bore, shift, hand):
        if herringbone:
            return herringbone_gear(m, z, width, beta_deg=hand * beta_deg,
                                    bore=bore, shift=shift, root_fillet_per_m=fil)
        return spur_gear(m, z, width, bore=bore, shift=shift, root_fillet_per_m=fil)

    parts = []
    sun = ext(Zs, sun_bore, -shift_p, -1.0); sun.label = "PLA_sun"
    parts.append(sun)
    a = m * (Zs + Zp) / 2                       # 캐리어 반경(sun-planet 중심거리)
    for i in range(N):
        ang = 2 * math.pi * i / N
        # 유성 자전위상: 태양 고정 롤링 psi = theta*(Zs+Zp)/Zp (+ Zp 짝수면 반피치).
        # 태양 tooth0 이 +X 이므로 유성은 태양쪽(local 180deg)에 '이빨공간'이 와야 한다:
        # Zp 홀수면 무회전으로 만족, Zp 짝수면 반피치(180/Zp) 돌려야 한다(짝수면 링도 반피치).
        # 조립조건 (Zs+Zr)%N==0 이 태양측·링측 요구위상의 동시만족을 보증한다.
        psi = math.degrees(ang * (Zs + Zp) / Zp) + (0.0 if Zp % 2 else 180.0 / Zp)
        pl = bd.Pos(a * math.cos(ang), a * math.sin(ang), 0) * \
            (bd.Rot(0, 0, psi) * ext(Zp, 8.0, +shift_p, +1.0))
        pl.label = f"PLA_planet{i+1}"
        parts.append(pl)
    ring = ring_gear(m, Zr, width, phase=ring_phase(Zp, Zr), shift=+shift_p,
                     beta_deg=(beta_deg if herringbone else None),
                     root_fillet_per_m=fil)                       # 진짜 인볼류트 내접치
    ring.label = "PLA_ring"
    parts.append(ring)
    return bd.Compound(children=parts)


def make(ratio=7.63, N=3, module=4.0, width=20.0, herringbone=True, shift_p=0.0):
    Zs, Zp, Zr, i = valid_planetary(ratio, N)
    comp = build_planetary(module, Zs, Zp, Zr, N, width, herringbone=herringbone,
                           shift_p=shift_p)
    return comp, dict(Zs=Zs, Zp=Zp, Zr=Zr, N=N, ratio=round(i, 3),
                      module=module, herringbone=herringbone, shift_p=shift_p)


def mesh_check(m=8, Zs=24, Zp=9, Zr=42, N=3, width=32.0, herringbone=False,
               shift_p=0.0, comp=None):
    """맞물림을 '숫자'로 확인 (사진 금지). 간섭부피 ~0 = 백래시 클리어런스로 물린다.
    comp 를 주면 이미 만들어진 유성세트(예: powertrain 배치본)를 그대로 검사한다."""
    import time
    t0 = time.time()
    if comp is None:
        comp = build_planetary(m, Zs, Zp, Zr, N, width, sun_bore=60.0,
                               herringbone=herringbone, shift_p=shift_p)
    k = {c.label: c for c in comp.children}
    dt = time.time() - t0
    rp_r, a = m * Zr / 2, m * (Zs + Zp) / 2
    p_tip = a + m * Zp / 2 + m * (1 + shift_p)             # 유성 팁(링 중심 기준)
    out = dict(m=m, Zs=Zs, Zp=Zp, Zr=Zr, N=N, hb=herringbone, x=shift_p,
               build_s=round(dt, 2),
               ring_vol=round(k["PLA_ring"].volume, 1),
               overlap_mm=round(p_tip - (rp_r - m + shift_p * m), 3),
               root_clear_mm=round((rp_r + 1.25 * m + shift_p * m) - p_tip, 3))
    for i in range(1, N + 1):
        p = k[f"PLA_planet{i}"]
        out[f"ring_planet{i}"] = round((k["PLA_ring"] & p).volume, 4)
        out[f"sun_planet{i}"] = round((k["PLA_sun"] & p).volume, 4)
    return out


def sap_radius(m, z, z_mate, a):
    """상대 기어의 팁이 만드는 **유효 플랭크 시작반경**(SAP, start of active profile).
    작용선 기하: L_tot = a*sin(PA), 상대팁 접촉점까지 sqrt(ra_m^2-rb_m^2).
    필렛 접점이 이보다 아래면 맞물리는 면을 한 점도 건드리지 않는다(플랭크 불변 증명)."""
    rb = m * z / 2 * math.cos(PA)
    rb_m, ra_m = m * z_mate / 2 * math.cos(PA), m * (z_mate / 2 + 1.0)
    L = a * math.sin(PA) - math.sqrt(max(ra_m ** 2 - rb_m ** 2, 0.0))
    return math.hypot(rb, max(L, 0.0))


def arc_chord_error(fil):
    """필렛 원호를 n점 폴리곤으로 근사할 때의 최대 반경오차[mm] = r(1-cos(dA/2)).
    이 값이 FDM 층/노즐 분해능 이하면 '원호를 인쇄한다'고 말해도 정직하다."""
    p = fil["pts"]
    if len(p) < 2:
        return 0.0
    x = [(r * math.cos(a), r * math.sin(a)) for r, a in p]
    chord = math.hypot(x[-1][0] - x[0][0], x[-1][1] - x[0][1])
    sweep = 2.0 * math.asin(min(1.0, chord / (2.0 * fil["r_actual"])))
    return fil["r_actual"] * (1.0 - math.cos(sweep / (2.0 * (len(p) - 1))))


def fillet_report(des=None):
    """이뿌리 필렛 실적용 수치표 (req~root-fillet~2 의 증거).

    목표 r 대비 **실제 적용 r**, 뿌리 랜드 잔량, 단면적 증가율, 그리고 필렛 접점이
    유효플랭크(SAP) 아래라는 여유를 전부 숫자로 낸다. 사진 판단 금지.
    """
    import sys as _s
    from pathlib import Path as _P
    _s.path.insert(0, str(_P(__file__).resolve().parent.parent))
    from ev import driveline_pla as _D
    des = des or _D.derive()
    c = _D.ROOT_FILLET_PER_M
    print(f"[이뿌리 필렛] 단일진실원천 driveline_pla.ROOT_FILLET_PER_M = {c:.2f}*m")
    print(f"{'기어':<18}{'m':>6}{'z':>5}{'r목표':>8}{'r실제':>8}{'/m':>7}"
          f"{'랜드전':>8}{'랜드후':>8}{'접점r':>9}{'SAP여유':>9}{'단면적증':>9}"
          f"{'호오차':>8}")
    rows = []
    for si, s in enumerate(des["stages"], start=1):
        m, a, jb = s["m"], s["a"], s["backlash"] / 2.0
        for tag, z, zm in (("피니언", s["z_pinion"], s["z_gear"]),
                           ("기어", s["z_gear"], s["z_pinion"])):
            g = root_fillet_geom(m, z, backlash=jb, coef=c)
            a0 = gear_face(m, z, backlash=jb).area
            a1 = gear_face(m, z, backlash=jb, root_fillet_per_m=c).area
            sap = sap_radius(m, z, zm, a)
            err = arc_chord_error(g)
            print(f"{f'{si}단 {tag}':<18}{m:>6.2f}{z:>5d}{g['r_target']:>8.3f}"
                  f"{g['r_actual']:>8.3f}{g['per_m']:>7.3f}{g['land_before']:>8.3f}"
                  f"{g['land_after']:>8.3f}{g['r_tangent']:>9.3f}"
                  f"{sap - g['r_tangent']:>+9.3f}{(a1/a0-1)*100:>8.3f}%{err:>8.4f}"
                  + ("  [클램프]" if g["clamped"] else ""))
            rows.append(dict(g, stage=si, tag=tag, sap=sap, arc_err=err,
                             sap_margin=sap - g["r_tangent"], area_gain=a1 / a0 - 1))
    print("  주: SAP여유>0 = 필렛이 유효 플랭크 아래에서 끝난다(맞물림 불변).")
    print("      단면적증 = 뿌리에 채워진 재료(치근 두께 증가) - 플랭크는 불변.")
    print("      호오차 = 원호를 폴리곤 9점으로 근사할 때의 최대 반경오차[mm]"
          " (FDM 층두께 이하).")
    print("[회전 스윕] 한 피치 전 위상 간섭면적 - 상대 팁 트로코이드가 필렛을 갉는가")
    for si, s in enumerate(des["stages"], start=1):
        for tag, fl in (("필렛없음", None), (f"필렛{c:.2f}m", c)):
            r = mesh_sweep_2d(s["m"], s["z_pinion"], s["z_gear"],
                              backlash=s["backlash"], root_fillet_per_m=fl)
            print(f"  {si}단 m{s['m']:.2f} {s['z_pinion']}/{s['z_gear']} {tag:<10}"
                  f" 최대 {r['worst_mm2']:.5f} mm2 / 평균 {r['mean_mm2']:.5f} mm2"
                  f" ({r['steps']}스텝)")
    return rows


if __name__ == "__main__":
    import os, sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    if "--fillet" in sys.argv:                # 필렛 수치표만 (빠름, 3D 빌드 없음)
        fillet_report()
        raise SystemExit(0)
    from ev import driveline_pla as _D
    for st in ((6, 24, 9, 42, 3, 24.0), (8, 24, 9, 42, 3, 32.0)):
        print("mesh:", mesh_check(*st))
    # 프로젝트 기본(N=5 승인설계) 단들: 스퍼 vs 헤링본 + 전위. 유도는 derive() 에서만.
    _des = _D.derive()
    for s in _des["stages"]:
        for hb in (False, True):
            print("mesh:", mesh_check(s["m"], s["Zs"], s["Zp"], s["Zr"],
                                      _des["n_planet"], s["width"],
                                      herringbone=hb, shift_p=s["shift_p"]), flush=True)
    comp, info = make()
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/planetary.step")
    print("info:", info)
    print("bodies:", len(comp.children), "-> car/outputs/planetary.step")
