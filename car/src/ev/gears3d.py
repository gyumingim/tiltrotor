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


def gear_face(m, z, samples=6, shift=0.0, root=True, backlash=0.0):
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
            (= 인볼류트의 t=0 접선방향, 트로코이드 필렛 없는 샤프 루트 근사).
            False = 구버전(2026-07-30 이전) 거동: 뿌리가 rb 에서 멈춘다.
            **구버전은 치고(working depth)가 표준의 ~57%(9T)여서 상대기어 팁이
            뿌리를 5.6mm 파고들었다(태양-유성 간섭 1416mm3). root=True 가 이를 해소한다.
            대신 치근 두께가 얇아지므로 fea_gear/K_F 계열은 재계산 대상.**
    """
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
    xp, yp = _involute(rb, t_p)
    ang_p = math.atan2(yp, xp)
    ta = 2 * math.pi / z
    deep = root and rf < r0 - 1e-9        # 뿌리 반경방향 연장이 필요한가
    pts = []
    for k in range(z):
        base = k * ta
        left, right = [], []
        for i in range(samples + 1):
            t = t_0 + (t_max - t_0) * i / samples
            x, y = _involute(rb, t)
            r = math.hypot(x, y)
            d = math.atan2(y, x) - ang_p
            left.append((r * math.cos(base - half + d), r * math.sin(base - half + d)))
            right.append((r * math.cos(base + half - d), r * math.sin(base + half - d)))
        if deep:                          # 기초원 -> 뿌리원 반경방향 연장
            x0, y0 = _involute(rb, t_0)
            d0 = math.atan2(y0, x0) - ang_p
            al, ar = base - half + d0, base + half - d0
            left.insert(0, (rf * math.cos(al), rf * math.sin(al)))
            right.insert(0, (rf * math.cos(ar), rf * math.sin(ar)))
        pts += left + list(reversed(right))
    return bd.make_face(bd.Polyline(*pts, close=True))


def spur_gear(m, z, width, bore=0.0, shift=0.0, backlash=0.0):
    # z-중심 정렬(-w/2..w/2)로 모든 부품 정렬
    g = bd.Pos(0, 0, -width / 2) * bd.extrude(
        gear_face(m, z, shift=shift, backlash=backlash), width)
    if bore > 0:
        g -= bd.Cylinder(bore / 2, width * 1.2)
    return g


def herringbone_gear(m, z, width, beta_deg=20.0, bore=0.0, shift=0.0, backlash=0.0):
    """V자 이중헬리컬(헤링본): 양끝 +phi 비틀림, 중앙 0 -> 로프트. 축추력 상쇄·자기정렬.
    beta_deg 부호 = 헬릭스 hand. **맞물림 규칙(B2, 2026-07-30 수치확인):**
      외접-외접(sun-planet)은 hand 가 반대여야 한다 -> sun 은 -beta, planet 은 +beta.
      외접-내접(planet-ring)은 hand 가 같아야 한다  -> ring 도 +beta.
      (구버전은 sun 도 +beta 여서 sun-planet 간섭 891mm3 = 실제로 안 물렸다.
       -beta 로 바로잡으면 0.8mm3 이하. build_planetary 가 이 규칙을 적용한다.)
    실패 시 스퍼로 폴백(견고성)."""
    rp = m * z / 2
    phi = math.degrees((width / 2) * math.tan(math.radians(beta_deg)) / rp)
    try:
        f_end = bd.Rot(0, 0, phi) * gear_face(m, z, shift=shift, backlash=backlash)
        s_bot = bd.Pos(0, 0, -width / 2) * f_end
        s_mid = gear_face(m, z, shift=shift, backlash=backlash)
        s_top = bd.Pos(0, 0, width / 2) * f_end
        g = bd.loft([s_bot, s_mid, s_top])
        if bore > 0:
            g -= bd.Cylinder(bore / 2, width * 1.5)
        return g
    except Exception:
        return spur_gear(m, z, width, bore, shift=shift, backlash=backlash)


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
              bore_p=0.0, bore_g=0.0, shift=0.0):
    """외접 스퍼/헤링본 한 쌍을 '실제 맞물림 배치'로 만든다. 피니언 원점, 기어 (a,0,0).

    backlash : 이 메시의 **총** 원주백래시[mm]. 양 기어에 j/2 씩 치두께로 반영(baked-in).
    herringbone : True 면 **외접쌍이므로 hand 를 반대로** 준다(피니언 -beta / 기어 +beta).
        (같은 hand 로 만들면 끝면에서 서로 반대방향으로 비틀려 실제로는 물리지 않는다 —
         유성 sun/planet 에서 이미 수치로 확인된 규칙 B2 와 같은 규칙.)
    반환 (pinion_solid, gear_solid, a). a = m(zp+zg)/2.
    """
    a = m * (zp + zg) / 2.0
    jb = backlash / 2.0

    def mk(z, bore, hand):
        if herringbone:
            return herringbone_gear(m, z, width, beta_deg=hand * beta_deg,
                                    bore=bore, shift=shift, backlash=jb)
        return spur_gear(m, z, width, bore=bore, shift=shift, backlash=jb)

    pin = mk(zp, bore_p, -1.0)
    gr = bd.Pos(a, 0, 0) * (bd.Rot(0, 0, spur_pair_phase(zg)) * mk(zg, bore_g, +1.0))
    return pin, gr, a


def spur_mesh_check(m, zp, zg, width, backlash=0.0, herringbone=True, beta_deg=20.0):
    """스퍼 외접쌍 맞물림을 '숫자'로 확인 (사진 금지).
    간섭부피 ~0 = 백래시 클리어런스로 실제로 물린다. 0 이면 접촉선만 스치는 정상."""
    import time
    t0 = time.time()
    pin, gr, a = spur_pair(m, zp, zg, width, backlash=backlash,
                           herringbone=herringbone, beta_deg=beta_deg)
    inter = (pin & gr).volume
    ra_p = m * (zp / 2 + 1.0)
    rf_g = m * zg / 2 - 1.25 * m
    return dict(m=m, zp=zp, zg=zg, width=width, a=a, hb=herringbone,
                backlash=backlash, build_s=round(time.time() - t0, 2),
                interference_mm3=round(inter, 4),
                pinion_vol=round(pin.volume, 1), gear_vol=round(gr.volume, 1),
                # 팁-뿌리 여유(반경): 표준치형이면 0.25m
                tip_root_clear_mm=round(a - ra_p - rf_g, 4))


def ring_space_face(m, z, backlash=0.15, samples=8, relief=0.0, r_lo=None, r_hi=None,
                    shift=0.0):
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
    pts = [(r * math.cos(-h(r)), r * math.sin(-h(r))) for r in rs]
    pts += [(r * math.cos(h(r)), r * math.sin(h(r))) for r in reversed(rs)]
    return bd.make_face(bd.Polyline(*pts, close=True))


def ring_gear(m, z, width, rim=8.0, backlash=0.15, phase=0.0, samples=8,
              relief=None, group=6, shift=0.0, beta_deg=None):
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
                           shift=shift)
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
                    beta_deg=20.0, shift_p=0.0):
    """유성세트(sun + planet x N + 내접 ring). z-중심 정렬. 중심거리 a=m(Zs+Zp)/2.

    herringbone=True : 전 기어 V자 이중헬리컬. **hand 규칙(B2)**
        sun = -beta (외접-외접은 반대손) / planet = +beta / ring = +beta (내접은 같은손).
        구버전은 sun 도 +beta 여서 실제로는 물리지 않았다(간섭 891mm3 -> 0.8mm3).
    shift_p : 유성 전위계수 x (>0). planet +x / sun -x / ring +x 로 배분하므로
        외접쌍 합 = 0, 내접쌍 차 = 0 -> 중심거리 a 불변. 유성 잇수<=13 언더컷 보정용
        (driveline_pla.planet_shift 가 stages[i]['shift_p'] 로 정한다).
    """
    def ext(z, bore, shift, hand):
        if herringbone:
            return herringbone_gear(m, z, width, beta_deg=hand * beta_deg,
                                    bore=bore, shift=shift)
        return spur_gear(m, z, width, bore=bore, shift=shift)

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
                     beta_deg=(beta_deg if herringbone else None))  # 진짜 인볼류트 내접치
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


if __name__ == "__main__":
    import os, sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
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
