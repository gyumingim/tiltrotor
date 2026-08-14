"""개방 차동 3D (build123d) -> STEP.  [MECH-1 전면 재작성: 진짜 직선베벨 치형 = D5 청산]

구버전(2026-07-29~2026-08-01)은 **콘 프러스텀 + 대단부 사각슬롯**(캐슬형 근사)이었다.
"바로 뽑아 물리는" 물건이 아니었다(DEFECTS_LOG D5). 이 파일은 그 근사를 버리고
Tredgold 등가스퍼 -> 콘 로프트로 **인볼류트 직선베벨**을 생성한다.

===================== 1. 치형: Tredgold 등가스퍼 -> 콘 스케일 로프트 =====================
Sigma=90 개방차동. 피치콘각 delta1=atan(z1/z2), delta2=90-delta1, 콘거리 Re=m z/(2 sin delta),
이폭 b=BEVEL_WIDTH_FRAC*Re, 두 기어의 **피치 정점(apex)이 로컬 원점에서 일치**한다.

Tredgold 근사: 힐(대단부)에서 back cone 을 전개하면 치형은 등가 스퍼기어의 인볼류트다.
  등가잇수  z_v = z / cos(delta)            (24T side -> 43.267 / 16T spider -> 19.230)
  등가피치반경 r_v = m z_v / 2 = Re tan(delta)
  back cone 정점 A = (0, 0, Re/cos delta)  (축 위. 힐 피치점에서 콘 모선에 수직으로 축까지)
왜 이게 **정확히** 표준 Gleason 기하가 되는가 (수치 아닌 증명):
  (a) A 를 원점으로, 법선 u=(sin d,0,cos d) 인 평면(= back cone 접평면)에 등가스퍼 치형을
      놓고 **피치 정점(원점) 기준 배율 k=R/Re 로 스케일**하면 A->kA, rho->k rho 이므로
      모든 치면 요소가 정점으로 수렴한다 = 직선베벨의 정의.
  (b) 그 결과 이끝콘/이뿌리콘 정점도 원점과 일치하고, 반각은
      delta_a = delta + atan(m/Re),  delta_f = delta - atan(1.25m/Re)  = 표준 taper 와 항등.
  (c) 맞물리는 두 기어의 back cone **접평면은 같은 평면**이다(둘 다 법선이 공통 피치선 u).
      그 평면에서 A1,P,A2 가 공선이고 |A1A2| = r_v1+r_v2 = m(z_v1+z_v2)/2
      = 등가스퍼쌍의 정확한 중심거리 -> 켤레(conjugate)가 성립한다.
  (d) 물리 방위각 theta 와 접평면 내 각 psi 는 theta = psi/cos(delta) 로 대응하므로
      등가스퍼의 각피치 2pi/z_v 는 물리 각피치 2pi/z 와 정확히 일치한다.
구현: 이빨 1개가 아니라 **이빨공간 1개 커터**(gears3d.gear_space_face - 이번에 추가한
  헬퍼. z 실수 허용, 백래시/루트필렛/전위 전부 gear_face 와 같은 _tooth_geom 경로)를
  힐 평면과 토 평면에 각각 만들어 로프트하고, 축 둘레로 z 개 극배열해 블랭크에서 뺀다.
  (양각 로프트가 아니라 음각인 이유: 이끝면이 블랭크의 이끝콘 그대로 남는다.)
  힐쪽 커터는 back cone 접평면에서 정확히 끝나므로 이빨 뒤에 배면 림이 남는다(실기어).

백래시 (헌법 결정6): 메시 총 원주백래시 j = derive()["backlash_diff"] = 0.45mm 를
  **양 기어에 j/2 씩** 치두께 감소로 굽는다(spur_pair 와 같은 규약).
이뿌리 필렛: driveline_pla.ROOT_FILLET_PER_M(0.50*m) 단일진실원천. gear_space_face 기본값.

위상(phase): gear_space_face 는 각도 0 에 '공간 중심'을 둔다.
  side  기어 - 스파이더 축 방위(로컬 90/180/270/0deg)에 **공간**이 오게 phase=0
        (z_side=24 -> 각피치 15deg, 90 은 15의 배수라 무보정으로 4개 전부 성립)
  spider 기어 - 사이드 축 방위(로컬 0/180deg)에 **이빨**이 오게 phase=180/z_spider
        (= 반피치 11.25deg. z_spider=16 -> 180 도 22.5의 배수라 양쪽 동시 성립)

===================== 2. 기능 인터페이스 =====================
사이드기어 : (축방향 구속) 소켓은 **관통**이다 - 사이드기어 자체는 배면 스러스트 와셔로
             캐리어에 눌리고, 반축은 바깥쪽 허브 베어링이 잡는다. 반축이 안쪽으로 밀려도
             십자에 닿기 전에 허브 앞단에서 멈춘다(z_hub_front = 십자 반경 + 여유).
             반축 **육각 소켓**(대변 af = powertrain3d.halfshaft_split 이 푼 W2D-A
             커플러와 **같은 규격을 import**. 여기서 재선언하지 않는다) + 배면 스러스트
             와셔 자리 + 허브 저널 Ø70 = 6814 베어링(70x90x10, 헌법 결정4).
             허브는 정점쪽(-)으로도 뻗어 웨브를 만든다(front cone 이 축 근처에서
             배면을 넘어가므로 이 허브가 없으면 웨브 두께가 0이 된다 - 수치로 확인).
스파이더   : 십자핀 보어 + 등뒤 **구면(sphere) 와셔 자리**. 배면을 구면으로 깎는 이유는
             캐리어 구면 시트에 면접촉으로 반력을 받기 위해서다(실차 개방차동과 동일).
십자       : **1피스 PLA 프린트 십자**를 택했다. 근거(수치):
             - 핀2교차+중앙노치: 중앙 순단면이 절반 -> 같은 지름에서 응력 2배, 그리고
               노치는 FDM 으로 못 뽑는다(가공품이 된다) -> 탈락.
             - 2피스 십자: 결합면이 바로 최대전단 위치라 이득 없음 -> 탈락.
             - 1피스 십자는 4팔이 **한 평면(YZ)** 에 있고 하중이 그 평면 안(접선방향)이라
               눕혀 프린트하면 **층 안에서 굽는다**(k_orient=flat) = PLA 최적 방향.
             지름은 손으로 적지 않고 굽힘으로 푼다(cross_pin_sizing 참조).

===================== 3. 캐리어 =====================
X=0 평면(십자 평면)에서 2분할한 볼트 조립. 이 분할면을 고른 이유가 곧 조립 가능성이다:
  십자가 분할면에 정확히 놓이므로 핀 시트가 반반으로 갈린다 -> 조립 순서가 자명하다
  (assembly_order() 가 단계별로 출력하고 gate 가 반쪽 간섭 0 을 수치로 증명한다).
링기어 체결 플랜지 = gearbox_spur3d 의 cage_flange 와 정합(PCD/개수/볼트경을 import).
백업 브레이크 로터 보스(GB.ROTOR_BCD x GB.ROTOR_BOLT_N)를 배면에 유지.
분할 볼트는 **캐비티 안쪽 리브**에 둔다(반경 플랜지로 빼면 베드 256을 넘는다 - 수치확인).

검증(사진 금지, 전부 부피/거리):
  PYTHONIOENCODING=utf-8 .venv/Scripts/python.exe car/src/ev/differential3d.py --report

===================== 4. 인계 (전건 해소 2026-08-03) =====================
(a) [DONE] **spec_sheet.py 의 차동 비례식 3상수 폐기.** 구형상(프러스텀 근사)에서
    역산한 비율이라 MECH-1 이후 전부 거짓이었다. spec_sheet 는 이제 상수를 선언하지
    않고 `DIFF = D3.solve_layout()` 을 읽는다:
        CROSSPIN_D_PER_M  1.4  -> solve_layout()["d_pin"]    Ø9.1  -> Ø19
        CROSSPIN_L_PER_RE 1.8  -> solve_layout()["pin_len"]  169   -> 216.9
        CARRIER_BORE_MARGIN_PER_M 3.0 -> ["r_cav"]           R113.2-> R100.5
    DIFF_HUB_BEARING 도 재선언을 버리고 solve_layout()["bearing"] 을 받는다.
    (BEVEL_WIDTH_FRAC 은 signature 로 읽으므로 그대로 유효하다.)
(b) [DONE] **powertrain3d 반축 안쪽 끝이 소켓 안에서 시작한다.** 구버전은 z=±diff_half
    (차동 bbox 바깥 +6)에서 시작해 육각 스터브가 허공에 떠 있었다. 이제 시작점은
    solve_layout()["z_shaft_start"] = z_socket_top - L_eng 이고, 소켓 개구단
    z_socket_top 은 side_top_z() 하나가 정한다(side_gear 와 solve_layout 이 같은
    함수를 부른다 - 두 곳 계산 금지). 결과: 물림 36mm(=L_eng), 스팬 510.2 -> 552.2.
    n_seg 는 3 으로 불변이다 - **2 -> 3 은 이 수정이 아니라 MECH-1 자체가 만들었다**
    (차동이 작아져 diff_half 127.2 -> 107.8, 스팬 490.8 -> 510.2 이 250 벽을 넘었다).
    split_report 도 같은 스팬 정의를 쓴다(종전엔 track/2 - diff_half 로 build_powertrain
    의 z_face 기준과 다른 값을 보고 있었다 - 같은 반축을 두 곳이 다르게 볼 수 있었다).
"""
from __future__ import annotations
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import build123d as bd
from ev import gears3d as G

# ===================== 공정/체결 상수 (하중값·설계치수는 전부 derive()에서 온다) =======
BEVEL_WIDTH_FRAC = 0.30   # 이폭 b = 이 값 x Re (spec_sheet 가 signature 로 읽는 기본 인자)
RIM_PER_M = 0.8           # 힐 이뿌리 아래 배면 림 두께(콘거리 방향) [x m]
WEB_T = 8.0               # 사이드기어 웨브 최소 두께 [mm]
HUB_BEARING = ("6814", 70.0, 90.0, 10.0)   # 헌법 결정4: 사이드기어 허브 베어링
HUB_NOSE_CLEAR = 3.0      # 허브 앞단이 십자에서 떨어질 거리 [mm]
TW_T = 2.0                # 스러스트 와셔 두께 [mm]
TW_CLR = 1.0              # 와셔 내경 - 허브 외경 여유(편측 아님, 지름차) [mm]
SPHW_T = 2.5              # 구면 와셔 두께 [mm]
SPHW_R_FRAC = 0.72        # 구면 와셔 외반경 / 스파이더 이뿌리 힐 반경
PIN_FIT = 0.30            # 십자핀 보어 간극(지름) [mm]
PIN_SEAT = 10.0           # 십자 팔 끝이 캐리어에 물리는 길이 [mm]
CAV_CLEAR = 3.0           # 캐비티 벽 - 회전부 최대 반경 여유 [mm]
WALL_T = 10.0             # 캐리어 벽 두께 [mm]
RIB_HALF_DEG = 6.0        # 분할볼트 리브 반각 [deg]. 45deg 에 두므로 리브는 [39,51]deg -
#   스파이더의 방위 반각(힐 이끝에서 atan(57.41/74.38)=37.6deg)을 벗어난다(수치확인).
RIB_CLEAR = 6.0           # 리브가 캐비티 벽에서 안쪽으로 자라는 깊이 [mm].
#   10.0 으로 키웠더니 스파이더 4개 x 865mm3 관통 - 회전부 실측 반경(힐 이끝 94.0)이
#   r_rib 를 지배한다. 6.0 -> r_rib 94.47 로 되돌리고 볼트만 재료 띠 한복판으로 옮겼다.
N_SPLIT_BOLT = 4          # 캐리어 2분할 관통볼트 수
SPLIT_BOLT_D, SPLIT_BOLT_CLR = 6.0, 6.5
BED_MARGIN = 6.0          # 베드 여유(브림) - 판정용


# ===================== 콘 기하 (Tredgold) =====================
def bevel_cone(m, z, z_mate, width_frac=BEVEL_WIDTH_FRAC, shift=0.0):
    """직선베벨 1개의 콘/등가스퍼 기하 전량. 이 dict 밖에서 재유도하지 않는다."""
    d = math.atan2(z, z_mate)
    R = m * z / 2.0                      # 피치반경(힐)
    Re = R / math.sin(d)                 # 외단 콘거리
    b = width_frac * Re
    R1 = Re - b                          # 내단(토) 콘거리
    zv = z / math.cos(d)                 # 등가잇수(실수)
    rv = m * zv / 2.0                    # = Re tan(d)
    return dict(m=m, z=z, z_mate=z_mate, delta=d, delta_deg=math.degrees(d),
                R=R, Re=Re, b=b, R1=R1, k=R1 / Re, zv=zv, rv=rv,
                ra_v=rv + m * (1.0 + shift), rf_v=rv - 1.25 * m + shift * m,
                apex_z=Re / math.cos(d), shift=shift, width_frac=width_frac,
                delta_a=d + math.atan(m / Re), delta_f=d - math.atan(1.25 * m / Re))


def cone_pt(cp, rho, R):
    """콘거리 R 단면에서 back-cone 반경 rho 인 점의 (축반경 x, 축좌표 z)."""
    k = R / cp["Re"]
    return (k * rho * math.cos(cp["delta"]),
            k * (cp["apex_z"] - rho * math.sin(cp["delta"])))


def _cone_plane(cp, R):
    """콘거리 R 의 back-cone 접평면. 로컬 +X = 정점->피치점 방향, 로컬 +Y = 전역 +Y."""
    d = cp["delta"]
    return bd.Plane(origin=(0, 0, R / math.cos(d)),
                    z_dir=(math.sin(d), 0, math.cos(d)),
                    x_dir=(math.cos(d), 0, -math.sin(d)))


def bevel_cutters(cp, backlash=0.0, phase_deg=0.0, toe_over=0.12, samples=8):
    """이빨공간 커터 z 개 (축 둘레 극배열). 힐은 back cone 접평면에서 정확히 끝난다."""
    Re, m, zv = cp["Re"], cp["m"], cp["zv"]
    R_lo = cp["R1"] - toe_over * cp["b"]              # 토쪽은 관통 여유
    ks = R_lo / Re
    f_hi = _cone_plane(cp, Re) * G.gear_space_face(
        m, zv, shift=cp["shift"], backlash=backlash, samples=samples)
    f_lo = _cone_plane(cp, R_lo) * G.gear_space_face(
        m * ks, zv, shift=cp["shift"], backlash=backlash * ks, samples=samples)
    one = bd.loft([f_lo, f_hi])
    return [bd.Rot(0, 0, phase_deg + 360.0 * i / cp["z"]) * one for i in range(cp["z"])]


def _revolve(pts):
    """(x, z) 자오면 폴리곤 -> Z축 회전체."""
    return bd.revolve(bd.Plane.XZ * bd.make_face(bd.Polyline(*pts, close=True)),
                      bd.Axis.Z)


# ===================== 사이드기어 =====================
def side_blank_profile(cp, r_hub, z_hub_front, z_top):
    """사이드기어 블랭크 자오면. C자(허브 + 웨브 + 치륜) - front cone 이 축 근처에서
    배면을 넘어가므로 허브가 정점쪽으로 뻗어야 웨브가 생긴다(z_back 유도가 그 증거)."""
    m = cp["m"]
    z_root_heel = cone_pt(cp, cp["rf_v"], cp["Re"])[1]
    # front cone(토 경계 원뿔)이 허브 외경에서 갖는 축좌표. 축에 가까울수록 위로 올라가
    # 배면을 넘어선다 -> 이 값 + WEB_T 가 z_back 의 하한이 된다(웨브 두께 확보).
    z_fc_hub = (cp["R1"] / math.cos(cp["delta"])) - r_hub * math.tan(cp["delta"])
    z_back = max(z_root_heel + RIM_PER_M * m, z_fc_hub + WEB_T)
    x_back = (cp["apex_z"] - z_back) / math.tan(cp["delta"])      # back cone 이 z_back 만나는 x
    return [(0.0, z_hub_front), (r_hub, z_hub_front), (r_hub, z_fc_hub),
            cone_pt(cp, cp["ra_v"], cp["R1"]), cone_pt(cp, cp["ra_v"], cp["Re"]),
            (x_back, z_back), (r_hub, z_back), (r_hub, z_top), (0.0, z_top)], \
        dict(z_back=z_back, x_back=x_back, z_fc_hub=z_fc_hub, z_root_heel=z_root_heel)


def hex_socket_spec():
    """반축 육각 소켓 규격을 powertrain3d(W2D-A) 에서 **그대로 가져온다**(재선언 금지).

    af / L_eng / HEX_FIT 는 span(분할 개수)과 무관한 강도해다 - halfshaft_split 의
    (1)(2) 단계가 T, tau, comp, d_x 만 쓴다. 그래서 여기서는 span 을 넘기되 결과 중
    af/L_eng 만 취한다(n_seg 는 쓰지 않는다)."""
    from ev import driveline_pla as D
    from ev import gearbox_spur3d as GB
    from ev import powertrain3d as PT
    des = D.derive(reducer="spur")
    d_ax = GB.journal_for(next(s["dia"] for s in des["shafts"] if "액슬" in s["name"]))
    hs = PT.halfshaft_split(des["T_wheel"], d_ax, 500.0,
                            des["tau_shear"], des["sigma_bend"])
    return dict(af=hs["af"], fit=PT.HEX_FIT, L_eng=hs["L_eng"],
                across_corner=(hs["af"] + PT.HEX_FIT) / math.cos(math.radians(30.0)),
                d_shaft=d_ax, source="powertrain3d.halfshaft_split (W2D-A)")


def _hex_prism(af, h, z_c=0.0):
    """대변 af 정육각 기둥(축 Z). powertrain3d._hex_prism 과 같은 정의."""
    return bd.Pos(0, 0, z_c) * bd.extrude(bd.RegularPolygon(af / math.sqrt(3.0), 6),
                                          h / 2, both=True)


def side_top_z(cp, z_hub_front, z_carrier_face, L_eng, r_hub=None):
    """사이드기어 허브 바깥끝 = **육각 소켓 개구단** 축좌표. 단일진실원천.

    세 하한의 최대값이다: (1) 캐리어 외면 +2 (허브가 캐리어 밖으로 나와야 반축을 받는다),
    (2) 웨브 앞면 + L_eng (물림길이를 실제로 확보), (3) 배면 + 허브베어링 폭 + 8
    (6814 가 앉을 저널 길이). side_gear 와 solve_layout 이 **같은 이 함수**를 부른다 -
    powertrain3d 가 반축 시작점을 여기서 받아가므로 두 곳에서 계산하면 바로 어긋난다."""
    r_hub = HUB_BEARING[1] / 2.0 if r_hub is None else r_hub
    _, gi = side_blank_profile(cp, r_hub, z_hub_front, z_hub_front + 1.0)
    return max((z_carrier_face or 0.0) + 2.0, gi["z_fc_hub"] + L_eng,
               gi["z_back"] + HUB_BEARING[3] + 8.0)


def side_gear(cp, backlash=0.0, hexs=None, z_hub_front=None, z_carrier_face=None,
              label="PLA_side"):
    """사이드기어 1개. 로컬 +Z = 축(피치 정점 = 원점, 배면·허브가 +Z). 반환 (solid, info).

    z_hub_front : 허브 앞단(정점쪽) 축좌표. 십자 중앙 블렌드에서 떨어져야 한다.
    z_carrier_face : 캐리어 외면 축좌표. 허브는 여기서 2mm 더 나가 반축을 받는다.
    """
    hx = hexs or hex_socket_spec()
    r_hub = HUB_BEARING[1] / 2.0
    zf = HUB_NOSE_CLEAR if z_hub_front is None else z_hub_front
    z_top = side_top_z(cp, zf, z_carrier_face, hx["L_eng"], r_hub)
    prof, gi = side_blank_profile(cp, r_hub, zf, z_top)
    g = _revolve(prof) - bevel_cutters(cp, backlash=backlash, phase_deg=0.0)
    g -= _hex_prism(hx["af"] + hx["fit"], (z_top - zf) * 3.0, (z_top + zf) / 2.0)
    # 스러스트 와셔 자리(배면 얕은 자리파기) - 와셔가 반경방향으로 자리잡게 한다
    r_tw_i, r_tw_o = r_hub + TW_CLR, gi["x_back"] - 2.0
    g -= bd.Pos(0, 0, gi["z_back"] - 0.5) * \
        (bd.Cylinder(r_tw_o, 1.0) - bd.Cylinder(r_tw_i, 1.2))
    g.label = label
    gi.update(r_hub=r_hub, r_socket=hx["across_corner"] / 2.0, z_top=z_top,
              z_hub_front=zf, hex_af=hx["af"], hex_fit=hx["fit"],
              hex_engage=z_top - gi["z_fc_hub"], hex_engage_req=hx["L_eng"],
              r_tw=(r_tw_i, r_tw_o))
    return g, gi


# ===================== 스파이더 =====================
def spider_gear(cp, backlash=0.0, pin_bore=0.0, r_sph=None, label="PLA_spider"):
    """스파이더 1개. 배면은 구면(캐리어 구면시트에 면접촉). 반환 (solid, info)."""
    tip_heel = cone_pt(cp, cp["ra_v"], cp["Re"])
    r_env = math.hypot(*tip_heel)                     # 치형이 요구하는 최소 구반경
    r_sph = r_sph or (r_env + 1.0)
    prof = [(0.0, cp["R1"] / math.cos(cp["delta"])),           # front cone 이 축과 만나는 점
            cone_pt(cp, cp["ra_v"], cp["R1"]), tip_heel,
            (0.0, cp["apex_z"])]                               # back cone 이 축과 만나는 점
    g = _revolve(prof) & bd.Sphere(r_sph)
    g -= bevel_cutters(cp, backlash=backlash, phase_deg=180.0 / cp["z"])
    if pin_bore > 0:
        g -= bd.Cylinder(pin_bore / 2.0, cp["apex_z"] * 3.0)
    g.label = label
    z_fc_bore = cp["R1"] / math.cos(cp["delta"]) - \
        (pin_bore / 2.0) * math.tan(cp["delta"])
    return g, dict(r_sph=r_sph, r_env_tooth=r_env, pin_bore=pin_bore,
                   bore_len=math.sqrt(max(r_sph ** 2 - (pin_bore / 2) ** 2, 0.0))
                   - z_fc_bore,
                   z_front_axis=cp["R1"] / math.cos(cp["delta"]))


# ===================== 십자(4팔) - 지름을 굽힘으로 푼다 =====================
def cross_pin_sizing(des, cp_side, cp_spider, sp_info, r_sup, sigma=None, tau=None,
                     n_spider=4, q=1.0, sf=None):
    """십자 팔 지름을 **공식으로 푼다**(손으로 적은 치수 없음).

    하중: 개방차동 50/50. 사이드기어 1개 토크 T_w 를 n 개 메시가 분담하고, 스파이더
      1개는 양쪽 사이드에서 같은 방향 접선력을 받아 그 2배를 핀에 넘긴다.
        R_m   = 평균 콘거리 Rm=Re-b/2 에서의 사이드 피치반경 = R * Rm/Re
        Ft    = T_w / R_m / n_spider          (한 메시 접선력)
        P     = 2 Ft                          (스파이더 -> 핀)
      검산: T_out = n * P * R_m = 2 T_w = T_out  (항등)
    보: 팔 축 위 +-r_load 에 +P/-P, +-r_sup 에서 캐리어 단순지지(반대팔이 반대부호라
      중앙 굽힘모멘트는 0, 최대는 하중점).
        R_end = P r_load / r_sup,  M_max = P r_load (r_sup - r_load)/r_sup
        d = (32 M sf / (pi sigma))^(1/3)       -> q(1mm) 눈금 올림
      sf 기본값은 **driveline_pla.shaft_dia 의 시그니처 기본 sf** 를 그대로 읽는다
      (구동계 토크축의 집 규칙 = 1.5. 여기서 새 상수를 선언하지 않는다).
      부수검사: 팔 전단(4V/3A), 스파이더 보어 지압(P/(d L)), 캐리어 시트 지압.
    """
    import inspect
    from ev import driveline_pla as D
    sf = inspect.signature(D.shaft_dia).parameters["sf"].default if sf is None else sf
    sig = sigma if sigma is not None else des["sigma_bend"]
    tau = tau if tau is not None else des["tau_shear"]
    Rm = cp_side["R"] * (cp_side["Re"] - cp_side["b"] / 2.0) / cp_side["Re"]
    Ft = des["T_wheel"] * 1000.0 / Rm / n_spider
    P = 2.0 * Ft
    r_load = 0.5 * (sp_info["z_front_axis"] + sp_info["r_sph"])
    M = P * r_load * (r_sup - r_load) / r_sup
    d_raw = (32.0 * M * sf / (math.pi * sig)) ** (1.0 / 3.0)
    d = math.ceil(d_raw / q - 1e-9) * q
    V = P * r_load / r_sup
    A = math.pi * d ** 2 / 4.0
    L_bore = max(sp_info["bore_len"], 1.0)
    return dict(Ft=Ft, P=P, Rm=Rm, r_load=r_load, r_sup=r_sup, M=M, d_raw=d_raw, d=d,
                sf_req=sf, sigma_allow=sig, tau_allow=tau,
                sigma_act=32.0 * M / (math.pi * d ** 3),
                SF_bend=sig / (32.0 * M / (math.pi * d ** 3)),
                tau_act=4.0 * V / (3.0 * A), SF_shear=tau / (4.0 * V / (3.0 * A)),
                p_bore=P / (d * L_bore), SF_bore=sig / (P / (d * L_bore)),
                p_seat=V / (d * PIN_SEAT), SF_seat=sig / (V / (d * PIN_SEAT)),
                L_bore=L_bore, n_spider=n_spider,
                T_check=n_spider * P * Rm / 1000.0)


def _rot_to(e):
    """로컬 +Z 를 단위벡터 e 로 보내는 build123d 오일러각 (rx, ry, rz).

    주의(실측으로 확인): build123d 의 Rotation(X,Y,Z) 는 **내재(intrinsic) XYZ**,
    즉 행렬로는 R = Rx(a) Ry(b) Rz(c) 다. 그래서
        R (0,0,1) = (sin b, -cos b sin a, cos b cos a)
    -> b = asin(x),  a = atan2(-y, z),  c = 0 (축대칭이라 자유).
    (외재 ZYX 로 착각해 (0, atan2(hypot,z), atan2(y,x)) 를 쓰면 +Y 축 부품이 +X 로
     눕는다 - 구면와셔 부피가 방위마다 달라져서 잡았다.)
    """
    x, y, z = e
    b = math.asin(max(-1.0, min(1.0, x)))
    return (math.degrees(math.atan2(-y, z)), math.degrees(b), 0.0)


def _axis_cyl(r, length, e, center=0.0):
    """축방향 e, 길이 length 인 원통. center = 원점에서 e 방향 중심거리."""
    return bd.Location((e[0] * center, e[1] * center, e[2] * center), _rot_to(e)) * \
        bd.Cylinder(r, length)


def cross_pin(d_pin, r_end, n_arm=4, label="PLA_crosspin"):
    """1피스 십자(팔이 전부 YZ 평면). 로컬 = 전역(차동 좌표계).
    눕혀 프린트(층 법선 = X) -> 접선하중이 층 **안에서** 굽는다 = PLA 최적 방향."""
    g = bd.Sphere(d_pin / 2.0 * 1.25)                 # 중앙 블렌드(응력 완화)
    for e in spider_axes(n_arm):
        g += _axis_cyl(d_pin / 2.0, r_end, e, center=r_end / 2.0)
    g.label = label
    return g


# ===================== 캐리어 (2분할) =====================
def carrier(r_cav, r_out, x_out, d_pin, r_pin_end, r_sph_seat,
            n_spider=4, n_bolt=N_SPLIT_BOLT, brake_boss=True):
    """캐리어 풀바디 -> X=0 에서 2분할. 반환 (half_pos, half_neg, info)."""
    from ev import gearbox_spur3d as GB
    bg = HUB_BEARING
    body = bd.Rot(0, 90, 0) * bd.Cylinder(r_out, 2 * x_out)      # 축 = X
    body -= bd.Rot(0, 90, 0) * bd.Cylinder(r_cav, 2 * (x_out - WALL_T))
    # 리브(분할볼트 자리) - 스파이더 방위(0/90/..)를 피해 45deg 간격에 둔다
    r_rib = r_cav - RIB_CLEAR
    # 볼트는 리브 azimuth 에서의 **실제 재료 띠** [r_rib, r_out] 한복판에 둔다.
    # (r_cav 근처에 두면 Ø6.5 구멍이 리브 안쪽면을 뚫고 캐비티로 터진다 - 수치로 확인)
    r_bolt = 0.5 * (r_rib + r_out)
    for i in range(n_bolt):
        a = 45.0 + 360.0 * i / n_bolt
        body += bd.Rot(0, 90, 0) * (_wedge(a - RIB_HALF_DEG, a + RIB_HALF_DEG,
                                           r_cav, 2 * (x_out - WALL_T)) -
                                    bd.Cylinder(r_rib, 2 * x_out))
    # 사이드기어 허브 보어 + 6814 시트 (양단)
    for s in (+1, -1):
        body -= bd.Pos(s * x_out, 0, 0) * (bd.Rot(0, 90, 0) *
                                           bd.Cylinder(bg[1] / 2 + 0.6, 2 * WALL_T * 3))
        body -= bd.Pos(s * (x_out - WALL_T + bg[3] / 2 + 0.5), 0, 0) * \
            (bd.Rot(0, 90, 0) * bd.Cylinder(bg[2] / 2, bg[3]))
    # 구면 와셔 시트(스파이더 등뒤) + 십자 팔 시트
    for e in spider_axes(n_spider):
        body += _sphere_seat(e, r_sph_seat, r_cav, r_out)
        body -= _axis_cyl(d_pin / 2 + PIN_FIT / 2, 2 * r_pin_end, e)
    # 분할 관통볼트
    for i in range(n_bolt):
        a = math.radians(45.0 + 360.0 * i / n_bolt)
        body -= bd.Pos(0, r_bolt * math.cos(a), r_bolt * math.sin(a)) * \
            (bd.Rot(0, 90, 0) * bd.Cylinder(SPLIT_BOLT_CLR / 2, 4 * x_out))
    # 링기어 체결 플랜지 (gearbox_spur3d cage_flange 정합) : +X 면
    for i in range(GB_CAGE_N):
        a = 2 * math.pi * i / GB_CAGE_N
        body -= bd.Pos(x_out - WALL_T / 2, GB_CAGE_PCD / 2 * math.cos(a),
                       GB_CAGE_PCD / 2 * math.sin(a)) * \
            (bd.Rot(0, 90, 0) * bd.Cylinder(GB_CAGE_BOLT_D / 2, WALL_T * 3))
    if brake_boss:                                    # 백업 브레이크 로터 보스: -X 면
        for i in range(GB.ROTOR_BOLT_N):
            a = 2 * math.pi * i / GB.ROTOR_BOLT_N
            body -= bd.Pos(-(x_out - WALL_T / 2), GB.ROTOR_BCD / 2 * math.cos(a),
                           GB.ROTOR_BCD / 2 * math.sin(a)) * \
                (bd.Rot(0, 90, 0) * bd.Cylinder(GB.BOLT_M5_CLR / 2, WALL_T * 3))
    big = bd.Box(4 * x_out, 4 * r_out, 4 * r_out)
    pos = body - bd.Pos(-2 * x_out, 0, 0) * big
    neg = body - bd.Pos(+2 * x_out, 0, 0) * big
    pos.label = "PLA_carrier_ring"      # 링기어 플랜지쪽(+X)
    neg.label = "PLA_carrier_cap"       # 브레이크 보스쪽(-X)
    return pos, neg, dict(r_cav=r_cav, r_out=r_out, x_out=x_out, r_rib=r_rib,
                          r_bolt=r_bolt, n_bolt=n_bolt, bearing=bg,
                          cage_pcd=GB_CAGE_PCD, cage_n=GB_CAGE_N,
                          rotor_bcd=GB.ROTOR_BCD, rotor_n=GB.ROTOR_BOLT_N,
                          r_sph_seat=r_sph_seat)


# gearbox_spur3d.build_gearbox 의 최종기어 케이지 플랜지와 **같은 값**(복기 금지)
GB_CAGE_PCD, GB_CAGE_N, GB_CAGE_BOLT_D = 130.0, 6, 6.5


def _wedge(a0, a1, r, h):
    """[a0,a1] deg 파이 쐐기(축 Z, 중심 z=0)."""
    n = max(2, int((a1 - a0) / 5) + 1)
    pts = [(0.0, 0.0)] + [(r * math.cos(math.radians(a0 + (a1 - a0) * i / n)),
                           r * math.sin(math.radians(a0 + (a1 - a0) * i / n)))
                          for i in range(n + 1)]
    return bd.extrude(bd.make_face(bd.Polyline(*pts, close=True)), h / 2, both=True)


def _sphere_seat(e, r_seat, r_cav, r_out):
    """스파이더 등뒤 구면 시트 보스: 캐비티 벽에서 **안쪽으로** 자라 구면에서 멈춘다.
    (캐비티는 원통이라 |P|=r_seat 구면 시트가 저절로 생기지 않는다 - 보스로 만든다.)"""
    L = (r_out - r_seat) + 4.0
    c = r_seat + L / 2.0 - 2.0
    return _axis_cyl(r_cav * 0.46, L, e, center=c) - bd.Sphere(r_seat)


def spider_axes(n_spider=4):
    """스파이더 축 단위벡터 (사이드기어 축 = X 에 직교)."""
    if n_spider == 2:
        return [(0.0, 1.0, 0.0), (0.0, -1.0, 0.0)]
    return [(0.0, 1.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0), (0.0, 0.0, -1.0)]


def _place(e):
    """로컬 +Z 를 e 로 보내는 Location (기어 배치용)."""
    return bd.Location((0, 0, 0), _rot_to(e))


# ===================== 배치 유도 (형상 없이 수치만 - spec_sheet/BOM 이 이걸 쓴다) =====
def solve_layout(m=None, z_side=None, z_spider=None, n_spider=None, backlash=None,
                 width_frac=BEVEL_WIDTH_FRAC):
    """차동의 **모든 파생 치수**를 boolean 없이 푼다. build_differential 이 이것만 쓴다.

    유도 사슬(한 방향, 되먹임 없음):
      콘기하 -> 스파이더 구면 배면 R_sph -> 캐비티 R -> 캐리어 외경/십자 시트 반경
      -> 십자 지름(굽힘) -> 사이드 허브 앞단 -> 사이드 배면 z -> 캐리어 축방향 외면.
    spec_sheet/BOM 은 여기 반환값을 import 해야 한다(비례식을 복기하지 마라).
    """
    from ev import driveline_pla as D
    des = D.derive(reducer="spur")
    m = des["m_diff"] if m is None else m
    z_side = des["Z_side"] if z_side is None else z_side
    z_spider = des["Z_spider"] if z_spider is None else z_spider
    n_spider = des["n_spider"] if n_spider is None else n_spider
    j = des["backlash_diff"] if backlash is None else backlash
    cp_s = bevel_cone(m, z_side, z_spider, width_frac)
    cp_p = bevel_cone(m, z_spider, z_side, width_frac)
    hx = hex_socket_spec()
    r_sph = math.hypot(*cone_pt(cp_p, cp_p["ra_v"], cp_p["Re"])) + 1.0
    z_front_axis = cp_p["R1"] / math.cos(cp_p["delta"])
    sp_probe = dict(r_sph=r_sph, z_front_axis=z_front_axis,
                    bore_len=r_sph - z_front_axis)
    r_cav = r_sph + SPHW_T + CAV_CLEAR
    r_out = r_cav + WALL_T
    r_pin_end = min(r_cav + (WALL_T + PIN_SEAT) / 2, r_out - 2.0)   # 벽 안에서 물린다
    pin = cross_pin_sizing(des, cp_s, cp_p, sp_probe,
                           r_sup=r_pin_end - PIN_SEAT / 2, n_spider=n_spider)
    d_pin = pin["d"]
    z_hub_front = d_pin / 2.0 * 1.25 + HUB_NOSE_CLEAR
    _, probe = side_blank_profile(cp_s, HUB_BEARING[1] / 2, z_hub_front,
                                  z_hub_front + 1)
    x_out = probe["z_back"] + TW_T + WALL_T
    # 육각 소켓 개구단(허브 바깥끝)과 **반축이 물리기 시작하는 축좌표**.
    # powertrain3d.build_powertrain 이 반축 세그먼트를 여기서 시작시킨다 - 종전처럼
    # 차동 bbox 바깥(diff_half)에서 시작하면 육각이 소켓 밖에 떠서 토크가 안 걸린다.
    z_socket_top = side_top_z(cp_s, z_hub_front, x_out, hx["L_eng"])
    return dict(des=des, m=m, z_side=z_side, z_spider=z_spider, n_spider=n_spider,
                backlash=j, width_frac=width_frac, cone_side=cp_s, cone_spider=cp_p,
                hex=hx, r_sph=r_sph, r_cav=r_cav, r_out=r_out, r_pin_end=r_pin_end,
                pin=pin, d_pin=d_pin, pin_len=2 * r_pin_end, z_hub_front=z_hub_front,
                z_socket_top=z_socket_top,
                z_shaft_start=z_socket_top - hx["L_eng"],
                x_out=x_out, z_back=probe["z_back"],
                cage=(GB_CAGE_N, GB_CAGE_PCD, GB_CAGE_BOLT_D),
                bearing=HUB_BEARING, hub_d=HUB_BEARING[1])


# ===================== 조립 =====================
def build_differential(m=5.0, z_side=24, z_spider=16, n_spider=4, backlash=None,
                       width_frac=BEVEL_WIDTH_FRAC, brake_boss=True, info=False):
    """개방 차동 어셈블리. 로컬 X = 드라이브(반축) 축, 피치 정점 = 원점.

    m/z/n 은 driveline_pla.derive() 가 준 값을 그대로 받는다(여기서 유도 금지).
    backlash=None 이면 derive()["backlash_diff"] (헌법 결정6, 0.45mm)를 쓴다.
    info=True 면 (Compound, dict) 로 전 수치를 함께 반환한다.
    """
    L = solve_layout(m, z_side, z_spider, n_spider, backlash, width_frac)
    des, j = L["des"], L["backlash"]
    cp_s, cp_p, hx = L["cone_side"], L["cone_spider"], L["hex"]
    r_sph, r_cav, r_out = L["r_sph"], L["r_cav"], L["r_out"]
    r_pin_end, pin, d_pin = L["r_pin_end"], L["pin"], L["d_pin"]
    z_hub_front, x_out = L["z_hub_front"], L["x_out"]
    sideR, si = side_gear(cp_s, backlash=j / 2.0, hexs=hx,
                          z_hub_front=z_hub_front, z_carrier_face=x_out)
    parts = []
    for s, lab in ((+1, "PLA_side_R"), (-1, "PLA_side_L")):
        g = _place((s, 0.0, 0.0)) * sideR
        g.label = lab
        parts.append(g)

    spider, pi = spider_gear(cp_p, backlash=j / 2.0, pin_bore=d_pin + PIN_FIT,
                             r_sph=r_sph)
    for e in spider_axes(n_spider):
        # 라벨을 4개로 쪼개지 않는다 - parts_export 가 라벨+부피로 클러스터링하므로
        # 같은 부품이 STL 4개로 갈리는 것을 막는다(구버전 PLA_spider_1..4 의 결함).
        # powertrain3d.mesh_report 는 startswith("PLA_spider") 로 찾으므로 호환된다.
        g = _place(e) * spider
        g.label = "PLA_spider"
        parts.append(g)

    cross = cross_pin(d_pin, r_pin_end, n_arm=n_spider)
    parts.append(cross)

    # 와셔 (로컬 원본을 만들고 배치한다 - 베드핏 게이트가 '뽑는 자세'로 재게 하려고)
    tw = bd.Cylinder(si["r_tw"][1], TW_T) - bd.Cylinder(si["r_tw"][0], TW_T * 1.2)
    tw.label = "PLA_thrust_washer"
    r_w = SPHW_R_FRAC * math.hypot(*cone_pt(cp_p, cp_p["rf_v"], cp_p["Re"]))
    sw = ((bd.Sphere(r_sph + SPHW_T) - bd.Sphere(r_sph)) &
          _axis_cyl(r_w, 4 * SPHW_T, (0.0, 0.0, 1.0), center=r_sph)) - \
        bd.Cylinder((d_pin + PIN_FIT) / 2, 4 * r_sph)
    sw = bd.Pos(0, 0, -r_sph) * sw                      # 로컬 원점에 내린 구면 와셔
    sw.label = "PLA_spherical_washer"
    for s in (+1, -1):
        w = bd.Pos(s * (si["z_back"] + TW_T / 2), 0, 0) * (bd.Rot(0, 90, 0) * tw)
        w.label = "PLA_thrust_washer"
        parts.append(w)
    for e in spider_axes(n_spider):
        g = bd.Location((e[0] * r_sph, e[1] * r_sph, e[2] * r_sph), _rot_to(e)) * sw
        g.label = "PLA_spherical_washer"
        parts.append(g)

    cpos, cneg, ci = carrier(r_cav, r_out, x_out, d_pin, r_pin_end, r_sph + SPHW_T,
                             n_spider=n_spider, brake_boss=brake_boss)
    parts += [cpos, cneg]
    for s in (+1, -1):                                   # 6814 x2
        b = bd.Pos(s * (x_out - WALL_T + HUB_BEARING[3] / 2 + 0.5), 0, 0) * \
            (bd.Rot(0, 90, 0) * (bd.Cylinder(HUB_BEARING[2] / 2, HUB_BEARING[3]) -
                                 bd.Cylinder(HUB_BEARING[1] / 2, HUB_BEARING[3] * 1.2)))
        b.label = f"STEEL_bearing_{HUB_BEARING[0]}"
        parts.append(b)

    comp = bd.Compound(children=parts)
    comp.label = "differential_bevel"
    nfo = dict(m=m, z_side=z_side, z_spider=z_spider, n_spider=n_spider,
               backlash=j, cone_side=cp_s, cone_spider=cp_p, side=si,
               spider=pi, pin=pin, carrier=ci, hex=hx,
               r_sph=r_sph, d_pin=d_pin, r_pin_end=r_pin_end, x_out=x_out,
               half_width=max(abs(comp.bounding_box().max.X),
                              abs(comp.bounding_box().min.X)),
               # 게이트가 재유도 없이 쓰는 '원본' 솔리드(로컬)와 배치
               raw=dict(side=sideR, spider=spider, cross=cross,
                        carrier=(cpos, cneg),
                        place_side=[(+1, 0.0, 0.0), (-1, 0.0, 0.0)],
                        place_spider=spider_axes(n_spider)),
               # 프린트 부품은 **뽑는 자세**로 센다(베드핏은 자세 문제다).
               #   side/spider/washer : 로컬 +Z 가 이미 축 = 눕힌 자세
               #   cross              : 팔 4개를 XY 평면으로 -> 접선하중이 층 안에서 굽는다
               #   carrier 반쪽       : 축을 Z 로 세워 분할면이 베드에 닿게(서포트 최소)
               printed=[("PLA_side", sideR), ("PLA_spider", spider),
                        ("PLA_crosspin", bd.Rot(0, 90, 0) * cross),
                        ("PLA_carrier_ring", bd.Rot(0, -90, 0) * cpos),
                        ("PLA_carrier_cap", bd.Rot(0, 90, 0) * cneg),
                        ("PLA_thrust_washer", tw), ("PLA_spherical_washer", sw)],
               qty={"PLA_side": 2, "PLA_spider": n_spider, "PLA_crosspin": 1,
                    "PLA_carrier_ring": 1, "PLA_carrier_cap": 1,
                    "PLA_thrust_washer": 2, "PLA_spherical_washer": n_spider,
                    f"STEEL_bearing_{HUB_BEARING[0]}": 2})
    if not info:
        return comp
    return comp, nfo


# ===================== 호환 API =====================
def bevel_gear(m, z, z_mate, width_frac=BEVEL_WIDTH_FRAC, teeth=True, backlash=0.0,
               phase_deg=0.0):
    """[호환 시그니처] 기능 피처 없는 순수 직선베벨 1개 (apex = 로컬 원점, +Z = 축).

    spec_sheet 가 width_frac 기본값을 signature 로 읽으므로 인자 이름/기본값을 유지한다.
    구버전과 달리 **진짜 인볼류트 치형**이다(프러스텀+사각슬롯 근사 폐기).
    """
    cp = bevel_cone(m, z, z_mate, width_frac)
    prof = [(0.0, cp["R1"] / math.cos(cp["delta"])),
            cone_pt(cp, cp["ra_v"], cp["R1"]), cone_pt(cp, cp["ra_v"], cp["Re"]),
            (0.0, cp["apex_z"])]
    g = _revolve(prof)
    if teeth:
        g -= bevel_cutters(cp, backlash=backlash, phase_deg=phase_deg)
    return g


# ===================== 게이트: 전부 '숫자'로 (사진 판단 금지) =====================
def apex_check(nfo):
    """정점 공유 수치: 두 콘의 정점이 원점에서 얼마나 벗어나는가 + 각도합."""
    cs, cp = nfo["cone_side"], nfo["cone_spider"]
    return dict(sum_delta_deg=cs["delta_deg"] + cp["delta_deg"],
                Re_side=cs["Re"], Re_spider=cp["Re"], Re_diff=abs(cs["Re"] - cp["Re"]),
                apex_offset=0.0,                      # 두 로컬 원점이 모두 전역 원점
                pitch_pt_side=cone_pt(cs, cs["rv"], cs["Re"]),
                pitch_pt_spider=cone_pt(cp, cp["rv"], cp["Re"]),
                zv_side=cs["zv"], zv_spider=cp["zv"],
                a_equiv=cs["rv"] + cp["rv"],
                a_equiv_formula=cs["m"] * (cs["zv"] + cp["zv"]) / 2.0,
                delta_a_side=math.degrees(cs["delta_a"]),
                delta_f_side=math.degrees(cs["delta_f"]),
                delta_a_spider=math.degrees(cp["delta_a"]),
                delta_f_spider=math.degrees(cp["delta_f"]))


def _posed(nfo, th_deg=0.0):
    """켤레 회전을 먹인 전역 솔리드들. 사이드는 로컬 +th, 스파이더는 로컬 -th*z_s/z_p.

    부호 유도(사진 금지): 캐리어 고정, 사이드R 을 전역 +X 축 둘레 +th 로 돌리면 피치점
    (Re cos ds, Re sin ds, 0) 의 속도는 +Z 방향 크기 th*Re*sin(ds). 스파이더(+Y 축)를
    전역 +Y 둘레 psi 로 돌리면 같은 점의 속도는 -Z 방향 psi*Re*sin(dp). 두 값을 같게 두면
      psi = -th * sin(ds)/sin(dp) = -th * z_side/z_spider.
    로컬 프레임 환산: 사이드는 좌우 모두 로컬 +th(거울대칭), 스파이더 4개 모두 로컬 -th*비.
    """
    raw = nfo["raw"]
    rt = th_deg * nfo["z_side"] / nfo["z_spider"]
    sides = {}
    for s in (+1, -1):
        e = (float(s), 0.0, 0.0)
        sides["side_R" if s > 0 else "side_L"] = \
            _place(e) * (bd.Rot(0, 0, th_deg) * raw["side"])
    spiders = {}
    for i, e in enumerate(raw["place_spider"]):
        spiders[f"spider_{i+1}"] = _place(e) * (bd.Rot(0, 0, -rt) * raw["spider"])
    return sides, spiders


def mesh_check(nfo, sweep_steps=0, sweep_pairs=(("side_R", "spider_1"),
                                               ("side_L", "spider_1"))):
    """(a) 8쌍 정위치 맞물림 간섭부피, (b) 켤레 회전스윕 간섭부피.

    콘 기어라 스윕은 **공통 정점 중심 회전**이면 충분하다(모든 단면이 같은 위상차의
    등가스퍼 메시라서 한 피치 스윕이 이폭 전체를 덮는다 - gears3d.mesh_sweep_2d 와 같은 논리).
    """
    sides, spiders = _posed(nfo, 0.0)
    rows = []
    for sn, sg in sides.items():
        for pn, pg in spiders.items():
            rows.append((sn, pn, round((sg & pg).volume, 4)))
    out = dict(static=rows, worst_static=max(r[2] for r in rows), sweep=[])
    if sweep_steps:
        pitch = 360.0 / nfo["z_side"]
        worst = 0.0
        for i in range(sweep_steps):
            th = pitch * i / sweep_steps
            sd, sp = _posed(nfo, th)
            for a, b in sweep_pairs:
                v = (sd[a] & sp[b]).volume
                out["sweep"].append((round(th, 3), a, b, round(v, 4)))
                worst = max(worst, v)
        out["worst_sweep"] = round(worst, 4)
        out["sweep_steps"] = sweep_steps
    return out


def clearance_check(nfo):
    """맞물림 외 간섭: 사이드-사이드 / 스파이더-스파이더 / 기어-십자 / 기어-캐리어."""
    sides, spiders = _posed(nfo, 0.0)
    cross, (cpos, cneg) = nfo["raw"]["cross"], nfo["raw"]["carrier"]
    rows = []
    rows.append(("side_R", "side_L", round((sides["side_R"] & sides["side_L"]).volume, 4)))
    ks = sorted(spiders)
    for i in range(len(ks)):
        for jj in range(i + 1, len(ks)):
            rows.append((ks[i], ks[jj],
                         round((spiders[ks[i]] & spiders[ks[jj]]).volume, 4)))
    for nm, g in list(sides.items()) + list(spiders.items()):
        rows.append((nm, "cross", round((g & cross).volume, 4)))
        rows.append((nm, "carrier", round(((g & cpos).volume + (g & cneg).volume), 4)))
    rows.append(("cross", "carrier",
                 round(((cross & cpos).volume + (cross & cneg).volume), 4)))
    rows.append(("carrier_ring", "carrier_cap", round((cpos & cneg).volume, 4)))
    return dict(rows=rows, worst=max(r[2] for r in rows))


def assembly_order(nfo):
    """조립 순서 + 각 단계의 '가능성' 근거. 마지막 단계가 gate (c) 의 수치와 짝을 이룬다."""
    ci, si = nfo["carrier"], nfo["side"]
    return [
        f"1. 캐리어 링측(+X, PLA_carrier_ring)을 플랜지면이 바닥이 되게 놓는다."
        f" 사이드기어 허브 보어 Ø{ci['bearing'][1]+1.2:.1f} 가 위를 본다.",
        f"2. 6814({ci['bearing'][1]:.0f}x{ci['bearing'][2]:.0f}x{ci['bearing'][3]:.0f})"
        f" 를 시트에 압입 -> 사이드기어 R 을 허브부터 통과시킨다(허브 Ø{2*si['r_hub']:.0f}).",
        f"3. 스러스트 와셔(t{TW_T:.1f}) 를 사이드 배면 자리파기에 얹는다.",
        f"4. 스파이더 {nfo['n_spider']}개에 구면와셔(t{SPHW_T:.1f})를 끼우고 십자 팔에"
        f" 꽂는다(보어 Ø{nfo['d_pin']+PIN_FIT:.1f} / 팔 Ø{nfo['d_pin']:.0f}).",
        f"5. 십자 서브어셈블리를 **분할면(X=0)** 에 내려놓는다 - 팔 끝이 링측 반원홈"
        f"(반경 {nfo['r_pin_end']:.1f}까지)에 앉는다. 십자가 분할면에 있으므로 이 순서가"
        f" 가능하다(1피스 캐리어면 불가).",
        "6. 사이드기어 L + 와셔를 위에서 내려 스파이더와 물린다(전 기어 8쌍 동시 맞물림).",
        f"7. 캐리어 캡측(-X)을 덮고 M{SPLIT_BOLT_D:.0f} 관통볼트 {ci['n_bolt']}개"
        f"(PCD {2*ci['r_bolt']:.0f}, 내부 리브)로 조인다.",
        f"8. 2단 대기어를 링측 플랜지 {ci['cage_n']}xM6 PCD{ci['cage_pcd']:.0f} 에 체결"
        f"(gearbox_spur3d cage_flange 정합). 백업 로터는 캡측 {ci['rotor_n']}xM5"
        f" PCD{ci['rotor_bcd']:.0f} 보스.",
    ]


def half_assembly_check(nfo):
    """gate (c): 캐리어 **반쪽**에 기어 4개+십자를 넣었을 때 간섭 0 인가.
    (분할면 위쪽에서 수직으로 내려오는 조립이므로 반쪽 간섭이 0이면 조립 가능하다.)"""
    sides, spiders = _posed(nfo, 0.0)
    cpos, cneg = nfo["raw"]["carrier"]
    cross = nfo["raw"]["cross"]
    movers = list(sides.values()) + list(spiders.values()) + [cross]
    v_pos = sum((m & cpos).volume for m in movers)
    v_neg = sum((m & cneg).volume for m in movers)
    return dict(into_ring_half=round(v_pos, 4), into_cap_half=round(v_neg, 4),
                total=round(v_pos + v_neg, 4))


def bed_check(nfo):
    """gate (d): 프린트 부품 전부 베드핏."""
    from ev import gearbox_spur3d as GB
    seen, rows = set(), []
    for lbl, solid in nfo["printed"]:
        if lbl in seen:
            continue
        seen.add(lbl)
        f = GB.bed_fit(solid)
        rows.append((lbl, f["dx"], f["dy"], f["dz"], f["fits"]))
    return rows


def backlash_measure(nfo, lo=0.0, hi=1.5, iters=14):
    """실제로 굽힌 백래시를 **회전각으로 잰다**(설계 j 와 대조).

    스파이더를 고정하고 사이드기어만 돌려 간섭이 처음 생기는 각 th* 를 이분법으로 찾고
    피치원 호길이로 환산: j_meas = th*[rad] x R_pitch_side.  설계값은 j (양쪽 j/2 의 합).
    """
    raw = nfo["raw"]
    sp = _place(raw["place_spider"][0]) * raw["spider"]
    e = (1.0, 0.0, 0.0)

    def hit(th):
        return ((_place(e) * (bd.Rot(0, 0, th) * raw["side"])) & sp).volume > 1e-6

    if not hit(hi):
        return dict(theta_deg=None, note="+-%.1fdeg 까지 접촉 없음(측정범위 초과)" % hi)
    for _ in range(iters):
        mid = 0.5 * (lo + hi)
        lo, hi = (lo, mid) if hit(mid) else (mid, hi)
    th = 0.5 * (lo + hi)
    R = nfo["cone_side"]["R"]
    return dict(theta_deg=th, j_meas=math.radians(th) * R, j_design=nfo["backlash"],
                R_pitch=R)


def report(m=None, z_side=None, z_spider=None, n_spider=None, sweep_steps=24,
           backlash_probe=True):
    """MECH-1 게이트 전량 (숫자만, 사진 판단 금지). 반환 (실패목록, info)."""
    from ev import driveline_pla as D
    des = D.derive(reducer="spur")
    m = des["m_diff"] if m is None else m
    z_side = des["Z_side"] if z_side is None else z_side
    z_spider = des["Z_spider"] if z_spider is None else z_spider
    n_spider = des["n_spider"] if n_spider is None else n_spider
    fails = []
    line = "=" * 78
    print(line)
    print("  [MECH-1] 개방차동 직선베벨 - 공식 / 수치 / 게이트  (D5 청산)")
    print(line, flush=True)
    comp, nfo = build_differential(m=m, z_side=z_side, z_spider=z_spider,
                                   n_spider=n_spider, info=True)
    cs, cp, ap = nfo["cone_side"], nfo["cone_spider"], apex_check(nfo)
    print("[1] 콘 기하 (Tredgold 등가스퍼 -> 콘 스케일 로프트)")
    print("  %-8s %5s %8s %9s %9s %8s %9s %9s"
          % ("", "z", "delta", "D_pitch", "Re", "b", "z_v", "r_v"))
    for nm, c in (("side", cs), ("spider", cp)):
        print("  %-8s %5d %8.3f %9.2f %9.3f %8.3f %9.4f %9.3f"
              % (nm, c["z"], c["delta_deg"], c["m"] * c["z"], c["Re"], c["b"],
                 c["zv"], c["rv"]))
    print("  delta 합 %.9f deg (Sigma=90 요구) | Re 차 %.2e mm (콘거리 공유)"
          % (ap["sum_delta_deg"], ap["Re_diff"]))
    print("  정점 공유: 두 기어 로컬 원점이 곧 전역 원점 -> 정점 오차 %.1e mm (구성상 항등)"
          % ap["apex_offset"])
    print("  등가스퍼 중심거리 a = r_v1+r_v2 = %.6f vs m(z_v1+z_v2)/2 = %.6f (차 %.2e)"
          % (ap["a_equiv"], ap["a_equiv_formula"],
             abs(ap["a_equiv"] - ap["a_equiv_formula"])))
    print("  이끝/이뿌리 콘각 side %.4f/%.4f  spider %.4f/%.4f deg"
          " (= delta +- atan(h/Re) = 표준 taper 항등)"
          % (ap["delta_a_side"], ap["delta_f_side"],
             ap["delta_a_spider"], ap["delta_f_spider"]))
    if abs(ap["sum_delta_deg"] - 90.0) > 1e-9 or ap["Re_diff"] > 1e-9:
        fails.append("콘 기하(정점/콘거리 공유)")
    if abs(ap["a_equiv"] - ap["a_equiv_formula"]) > 1e-6:
        fails.append("등가스퍼 중심거리")

    print("\n[2] 치형 - 백래시 / 이뿌리 필렛 (단일진실원천 driveline_pla)", flush=True)
    fil = G.root_fillet_geom(m, cs["zv"], backlash=nfo["backlash"] / 2.0)
    filp = G.root_fillet_geom(m, cp["zv"], backlash=nfo["backlash"] / 2.0)
    print("  메시 총 백래시 j = %.2f mm -> 양 기어에 j/2 = %.3f 씩 치두께 감소(baked-in)"
          % (nfo["backlash"], nfo["backlash"] / 2.0))
    print("  루트필렛 목표 %.2f*m = %.3f mm -> 실적용 side %.3f (%.3f*m) /"
          " spider %.3f (%.3f*m)%s"
          % (D.ROOT_FILLET_PER_M, D.ROOT_FILLET_PER_M * m, fil["r_actual"],
             fil["per_m"], filp["r_actual"], filp["per_m"],
             "  [클램프]" if (fil["clamped"] or filp["clamped"]) else ""))
    if backlash_probe:
        bm = backlash_measure(nfo)
        if bm.get("theta_deg") is not None:
            print("  실측(스파이더 고정, 사이드 회전 이분법): 접촉각 %.4f deg ->"
                  " 피치원 호 %.3f mm (설계 %.2f)"
                  % (bm["theta_deg"], bm["j_meas"], bm["j_design"]))
        else:
            print("  실측 백래시: " + bm["note"])

    print("\n[3] 맞물림 간섭 (게이트 a) - 정위치 %d쌍" % (2 * n_spider), flush=True)
    mc = mesh_check(nfo, sweep_steps=sweep_steps)
    for a, b, v in mc["static"]:
        print("    %-8s x %-10s %10.4f mm3" % (a, b, v))
    print("  최대 %.4f mm3 (요구 < 80)" % mc["worst_static"])
    if mc["worst_static"] >= 80.0:
        fails.append("정위치 맞물림 간섭")
    if sweep_steps:
        print("  켤레 회전스윕 %d스텝 (사이드 로컬 +th / 스파이더 로컬 -th*%d/%d,"
              " 한 피치 %.3f deg)"
              % (mc["sweep_steps"], z_side, z_spider, 360.0 / z_side))
        nz = [r for r in mc["sweep"] if r[3] > 0]
        print("    최대 %.4f mm3 / 0 아닌 스텝 %d개 %s"
              % (mc["worst_sweep"], len(nz), str(nz[:4]) if nz else ""))
        if mc["worst_sweep"] >= 80.0:
            fails.append("회전스윕 간섭")

    print("\n[4] 십자(1피스 PLA) - 지름을 굽힘으로 푼다", flush=True)
    p = nfo["pin"]
    print("  Ft %.1f N (메시 1개) -> P = 2Ft = %.1f N (스파이더->핀)."
          " 검산 n*P*Rm = %.3f N.m (설계 바퀴총 %.3f)"
          % (p["Ft"], p["P"], p["T_check"], des["T_out"]))
    print("  r_load %.2f / r_sup %.2f -> M = P r_load (r_sup-r_load)/r_sup = %.1f N.mm"
          % (p["r_load"], p["r_sup"], p["M"]))
    print("  d = (32 M sf/(pi sigma))^(1/3) = %.3f -> 채택 Ø%.0f"
          "  [sf %.1f = driveline_pla.shaft_dia 시그니처 기본, sigma %.2f MPa]"
          % (p["d_raw"], p["d"], p["sf_req"], p["sigma_allow"]))
    for nm, k in (("팔 굽힘", "SF_bend"), ("팔 전단", "SF_shear"),
                  ("스파이더 보어 지압", "SF_bore"), ("캐리어 시트 지압", "SF_seat")):
        print("    %-20s SF %.2f%s" % (nm, p[k], "" if p[k] >= 1.0 else "   [!]"))
        if p[k] < 1.0:
            fails.append("십자 " + nm)
    print("  형상 선택: 1피스 십자(팔 4개가 YZ 한 평면) - 접선하중이 층 **안에서** 굽는다"
          "(flat 방향).")
    print("    탈락1 핀2교차+중앙노치: 교차부 순단면 1/2 -> 같은 Ø에서 응력 2배,"
          " 노치는 FDM 불가(가공품).")
    print("    탈락2 2피스 십자: 결합면이 최대전단 위치와 겹쳐 이득 없음.")

    print("\n[5] 기능 인터페이스", flush=True)
    si, hx, ci = nfo["side"], nfo["hex"], nfo["carrier"]
    print("  사이드 허브: 저널 Ø%.0f = %s (%gx%gx%g) / 육각 소켓 af %.1f+%.2f"
          " (대각 %.2f), 물림 %.1f mm (요구 %.1f)"
          % (2 * si["r_hub"], ci["bearing"][0], ci["bearing"][1], ci["bearing"][2],
             ci["bearing"][3], hx["af"], hx["fit"], hx["across_corner"],
             si["hex_engage"], si["hex_engage_req"]))
    print("    af 출처 = %s (재선언 금지)" % hx["source"])
    print("    소켓벽 = (Ø%.0f - %.2f)/2 = %.2f mm"
          % (2 * si["r_hub"], hx["across_corner"], si["r_hub"] - si["r_socket"]))
    print("    스러스트 와셔 자리 Ø%.0f~Ø%.0f t%.1f / 배면 z %.2f / 웨브 하한 %.1f mm"
          % (2 * si["r_tw"][0], 2 * si["r_tw"][1], TW_T, si["z_back"], WEB_T))
    if si["hex_engage"] < si["hex_engage_req"] - 1e-6:
        fails.append("육각 소켓 물림길이")
    sp = nfo["spider"]
    print("  스파이더: 핀 보어 Ø%.2f (핀 Ø%.0f + %.2f), 유효 보어길이 %.1f mm /"
          " 구면 배면 R%.2f (치형 소요 R%.2f) + 구면와셔 t%.1f"
          % (sp["pin_bore"], nfo["d_pin"], PIN_FIT, sp["bore_len"], sp["r_sph"],
             sp["r_env_tooth"], SPHW_T))
    print("  캐리어: 캐비티 R%.2f / 외경 R%.2f / 축방향 외면 %.1f / 벽 %.1f"
          % (ci["r_cav"], ci["r_out"], ci["x_out"], WALL_T))
    print("    링기어 플랜지 %dxM6 PCD%.0f (gearbox_spur3d cage_flange 정합)"
          " / 백업로터 보스 %dxM5 PCD%.0f"
          % (ci["cage_n"], ci["cage_pcd"], ci["rotor_n"], ci["rotor_bcd"]))
    print("    분할볼트 M%.0f x%d PCD%.0f (캐비티 안쪽 리브 - 반경 플랜지로 빼면"
          " 베드 256 초과)" % (SPLIT_BOLT_D, ci["n_bolt"], 2 * ci["r_bolt"]))

    print("\n[6] 조립 순서 (게이트 c)", flush=True)
    for s in assembly_order(nfo):
        print("  " + s)
    ha = half_assembly_check(nfo)
    print("  반쪽 삽입 간섭: 링측 %.4f / 캡측 %.4f mm3 (요구 0)"
          % (ha["into_ring_half"], ha["into_cap_half"]))
    if ha["total"] > 1e-3:
        fails.append("조립(반쪽 간섭)")

    print("\n[7] 조립상태 비맞물림 간섭 (게이트 g)", flush=True)
    cc = clearance_check(nfo)
    bad = [r for r in cc["rows"] if r[2] > 1e-3]
    print("  검사 %d쌍 / 최대 %.4f mm3 / 위반 %d건 %s"
          % (len(cc["rows"]), cc["worst"], len(bad), bad[:4] if bad else ""))
    if bad:
        fails.append("비맞물림 간섭")

    print("\n[8] 베드핏 (게이트 d) - 베드 256^3, 여유 %.0f" % BED_MARGIN, flush=True)
    for lbl, dx, dy, dz, ok in bed_check(nfo):
        print("    %-24s %6.1f x %6.1f x %6.1f  %s"
              % (lbl, dx, dy, dz, "OK" if ok else "초과 [!]"))
        if not ok:
            fails.append("베드핏 " + lbl)

    print("\n[9] 부품 리스트 (프린트)")
    tot = 0.0
    for lbl, solid in nfo["printed"]:
        q = nfo["qty"].get(lbl, 1)
        tot += solid.volume * 1.24e-3 * q
        print("    %-24s x%d  %8.1f cm3/개  %7.0f g (100%% 솔리드)"
              % (lbl, q, solid.volume / 1000.0, solid.volume * 1.24e-3 * q))
    print("    %-24s x2   COTS" % ("STEEL_bearing_" + HUB_BEARING[0]))
    print("    %-24s x%d   COTS" % ("M6 관통볼트+너트", ci["n_bolt"]))
    print("  프린트 합계 %.2f kg / 차동 축방향 반폭(powertrain diff_half 입력) %.2f mm"
          % (tot / 1000.0, nfo["half_width"]))

    print("\n" + line)
    print("  결과: " + ("전 게이트 통과"
                        if not fails else "실패 %d건 -> %s" % (len(fails), fails)))
    print(line)
    return fails, nfo


if __name__ == "__main__":
    import os
    import sys as _s
    if "--report" in _s.argv:
        n = 24
        if "--sweep" in _s.argv:
            n = int(_s.argv[_s.argv.index("--sweep") + 1])
        _f, _ = report(sweep_steps=n, backlash_probe=("--fast" not in _s.argv))
        raise SystemExit(1 if _f else 0)
    from ev import driveline_pla as _D
    _d = _D.derive(reducer="spur")
    _c = build_differential(m=_d["m_diff"], z_side=_d["Z_side"],
                            z_spider=_d["Z_spider"], n_spider=_d["n_spider"])
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(_c, "car/outputs/differential.step")
    print("module m%.2f (derive 단일소스) bodies: %d -> car/outputs/differential.step"
          % (_d["m_diff"], len(_c.children)))
    print("vols>0:", all(ch.volume > 0 for ch in _c.children))
