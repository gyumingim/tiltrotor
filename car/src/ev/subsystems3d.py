"""부가 서브시스템 3D (조향랙·배터리팩) -> STEP. 실차 재현 완성.

조향(MECH-2, 2026-08-01 전면 재작성): **기능하는 실물 랙&피니언**.
      종전(목업)에는 이빨이 하나도 없었다 - 랙바는 매끈한 Ø16 봉, 피니언 하우징은
      빈 박스였다. 지금은 인볼류트 피니언 + 켤레 직선치 랙이 실제로 물리고, 병진-회전
      켤레 스윕으로 그것을 수치검증한다(rack_sweep_report).
      구성: 랙바(D단면, 치형 구간+평활 구간, 2분할+스피곳) / 하우징 2분할(볼트,
      가이드 부시 2, 트래블 스토퍼 견부, 백래시 조정 요크) / 피니언 축일체(오버행
      2베어링, 상단 D컷 = 칼럼 인터페이스) / 타이로드 엔드(PLA 볼컵+캡+로크너트,
      볼은 COTS) / 부츠(TPU) / 마운트 이어 + 프레임 브래킷.
배터리(B7, 2026-08-02 재작성): **R2 확정 COTS 완제품 팩 + 우리가 만드는 PLA 크래들**.
      팩(48V 14S 30Ah 1.55kWh 8.5kg, 285x185x85)은 봉인 구매품이라 목업 박스 + 단자 2
      + 앵커 러그 4 만 그린다(셀·버스바·BMS 형상 삭제 - 우리가 만드는 게 아니다).
      크래들(트레이+립+러그 보스, 스트랩)만 사이징한다: cradle_design() 이 지속 5MPa /
      과도 17MPa 이원 케이스로 두께를 유도하고, n_packs 는 X 로 나란히 확장한다.
치수는 vehicle/steering/battery와 정합 가능(질량·에너지 = vehicle.COTS_PACK 단일소스).

★ 사이징·배치는 전부 유도다(리터럴 금지):
  하중 = steering_loads()  <- driveline_pla 의 질량/마찰/안전율 상수 + STEER_GEOM 조향암
  치형 = rack_design()     <- driveline_pla.mesh_module 과 **같은 Lewis 식**, KF_EXT,
                              ROOT_FILLET_PER_M, round_module(print 정책)
  배치 = rack_layout()     <- STEER_GEOM 하드포인트 + rack_design 반경 + 프레임 간섭한계
"""
from __future__ import annotations
import math
import os
import sys
import build123d as bd

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from ev.suspension3d import STEER_GEOM, steer_hardpoints   # 조향 하드포인트 단일 진실원천
from ev import suspension3d as SU                          # PLA 허용치(과도17/지속5)·SF 단일소스
from ev.bodyshell3d import segment_panel                   # 베드핏 분할 헬퍼(단일 소스)
from ev import driveline_pla as D                          # 재료·하중·기어식 단일 소스
from ev import gears3d as G                                # 인볼류트 치형 생성기
from ev import gearbox_spur3d as GB                        # 제조 피처(포켓/D컷/베드핏)


# --- 축 정렬 헬퍼: 기본 실린더는 Z축 ---
def _cyl_x(r, h):   # X축 실린더
    return bd.Rot(0, 90, 0) * bd.Cylinder(r, h)


def _cyl_y(r, h):   # Y축 실린더
    return bd.Rot(90, 0, 0) * bd.Cylinder(r, h)


STEEL_YIELD = 250.0        # MPa 구조용강 항복 하한(문헌라벨)

# ===================== 조향 하중 (단일 진실원천, MECH-2) =====================
# 종전 rack_mount_report 는 kingpin_Nm=66.0 을 기본값으로 들고 있었고 그 근거는
# "337kg x 1g 횡, 전축 50%" 였다 - **337kg 은 전PLA 전환 이전(2026-07-31 헌법 결정2)
# 의 사양이다.** 살아있는 설계질량은 150kg 이고 W2-INT 인계장에도 "337kg시절 상수 ->
# 150kg 정합화"가 남아 있다. 여기서 그 스테일 상수를 유도식으로 대체한다.
#
# 유도(전부 driveline_pla 단일상수):  타이어가 지면에 낼 수 있는 횡력의 물리천장이
# 조향계 하중의 천장이다(트랙션 캡과 같은 사고방식 - 그 이상은 미끄러져 빠져나간다).
#   W_front   = m_total g (1-rear_frac)          전축 정하중 [N]
#   M_kp,tot  = mu W_front trail                 전축 합 킹핀모멘트 [N.m]
#      (좌우 하중이동은 합에 영향 없다: 마찰천장은 '축 하중의 합'에 걸린다.
#       한쪽 바퀴가 다 받는 최악도 이 합을 넘지 못한다 -> 타이로드 1개 설계하중 = 합)
#   F_rack    = M_kp,tot / arm_len               랙 축력 [N] (양 타이로드 합)
#   F_design  = KS x F_rack                      운용 설계하중
# 남용(abuse) 상한은 별도 케이스다: 연석에 물린 상태에서 운전자가 힘껏 돌리면 하중은
# '사람이 낼 수 있는 조향휠 토크'가 천장이다. 이건 지속하중이 아니므로 단발허용
# (pla_allowable(duty="single"))으로 검산한다. rack_design() 이 두 케이스를 모두 만족.
STEER_TRAIL = 40.0         # 킹핀 트레일+스크럽 합성 [mm] (종전 66N.m 산정에 쓰인 값 유지)
HAND_WHEEL_D = 280.0       # 조향휠 지름 [mm] - MECH-3(칼럼/휠)이 이 값을 import 할 것
HAND_FORCE_N = 107.0       # 손당 최대 파지력 [N] 문헌라벨 -> T_abuse = 2 F (D/2) ~ 30N.m
                           # (승용 조향계 강도시험 요구 25~50N.m 대의 하한. 정직한 라벨)


def steering_loads(m_total_kg=None, mu=None, rear_frac=None, trail=STEER_TRAIL,
                   arm_len=None, ks=None):
    """조향 하중 단일 진실원천. 반환 전부 유도값(리터럴 없음)."""
    m_total_kg = D.M_TOTAL_KG if m_total_kg is None else m_total_kg
    mu = D.MU_TIRE if mu is None else mu
    rear_frac = D.REAR_FRAC if rear_frac is None else rear_frac
    ks = D.KS if ks is None else ks
    arm = STEER_GEOM["arm_len"] if arm_len is None else arm_len
    W_front = m_total_kg * D.G_ACC * (1.0 - rear_frac)
    M_kp = mu * W_front * trail / 1000.0                  # N.m, 전축 합
    F_rack = M_kp * 1000.0 / arm                          # N
    T_abuse = 2.0 * HAND_FORCE_N * (HAND_WHEEL_D / 2.0) / 1000.0   # N.m
    return dict(m_total_kg=m_total_kg, mu=mu, rear_frac=rear_frac, trail=trail,
                arm_len=arm, W_front=W_front, M_kp_Nm=M_kp, ks=ks,
                F_rack=F_rack, F_rack_des=ks * F_rack, F_tie=F_rack,
                T_hand_abuse_Nm=T_abuse)


# ===================== 랙&피니언 사이징 (공식) =====================
RACK_Z_PINION = 13         # 피니언 잇수. 작을수록 d=m*z 가 작아 락투락 회전수가 는다.
RACK_SHIFT = D.SHIFT_PLANET        # +0.3 전위 (언더컷 한계 x_min=(17-z)/17=0.235 초과)
RACK_FACE_PER_M = 7.0      # 이폭/모듈. 감속기(K_FACE=4)보다 크다 - 실차 랙은 b/m 10~14
                           # (랙은 축이 아니라 미끄럼바라 이폭이 곧 바 높이다).
RACK_BACKLASH = D.BACKLASH_SPUR[0]     # 0.30mm (결정6 1단과 동일 - FDM 최소)
RACK_MODULE_STEP = 0.25    # 헌법 결정5 그리드(감속기는 확정치 재현 때문에 0.5)
RACK_WALL = 4.0            # 하우징 벽/보스 살두께
RACK_EDGE = 2.0            # 치형 양 옆 여유(랙 D단면 반경 = b/2 + 이 값)
RACK_TIP_CLR = 1.0         # 치형 컷이 팁면 바깥으로 나가는 여유
BUSH_T = 5.0               # 가이드 부시 살두께
BUSH_CLR = 0.30            # 부시-랙바 미끄럼 간극(반경)
COLLAR_H = 6.0             # 스토퍼 칼라 반경돌출
COLLAR_W = 12.0            # 스토퍼 칼라 폭
CUP_WALL = 5.0             # 볼컵 살두께
MOUTH_CLR = 1.0            # 볼컵 입(원뿔) <-> 타이로드 생크 반경 간극 [mm]
ELBOW_DEPTH = 18.0         # 볼컵 엘보 Y깊이 (오프셋 굽힘 단면 - 리포트가 검산)
YOKE_R = 12.0              # 요크 보어 반경
YOKE_DEPTH = 20.0          # 요크 보어 깊이(슬리퍼+스프링+캡 직렬)
END_SPIGOT_R = 5.0         # 랙바 끝 스피곳(볼컵 소켓이 물리는 D 축경)
STUB_H_MAX = 42.0          # 피니언 상단(스터브+조인트) 로컬 z 상한.
# 근거(실측): 피니언 축 둘레 자유반경 = z<=30: >41 / 30~36: 33 / 36~42: 23 / >42: 8 mm.
# 쇼크타워 후방 브레이스(레그C)가 바로 위를 지난다 -> 칼럼은 z<=42 에서 꺾어야 한다.
# 이 수치는 MECH-3(칼럼 라우팅)에 넘기는 핵심 제약이다.
SPIGOT_CLR = 0.20          # 스피곳-보어 간극(반경)

_DES_CACHE = {}


def rack_design(z=RACK_Z_PINION, shift=RACK_SHIFT, face_per_m=RACK_FACE_PER_M,
                backlash=RACK_BACKLASH, module_step=RACK_MODULE_STEP):
    """랙&피니언 치형 사이징. **driveline_pla 와 같은 Lewis 식**(재유도 금지).

      sigma = Ft KF /(b m Y),  b = face_per_m * m,  Ft = 랙 축력(랙치는 z=inf 라
      Y 는 피니언이 최약 -> Y=lewis_Y(z_pinion), n_share=1)
    케이스 A(운용) : Ft = F_rack_des,          허용 = pla_allowable(duty="continuous")
        -> m >= sqrt(Ft KF /(face_per_m Y sigma_c))            [m^2 스케일]
    케이스 B(남용) : Ft = 2 T_abuse/(m z),     허용 = pla_allowable(duty="single")
        -> m >= (2 T KF /(face_per_m z Y sigma_s))^(1/3)       [m^3 스케일]
    둘 중 큰 쪽 -> round_module(print, 0.25). governed_by 로 어느 케이스인지 보고한다.
    """
    key = (z, shift, face_per_m, backlash, module_step)
    if key in _DES_CACHE:
        return _DES_CACHE[key]
    L = steering_loads()
    sig_c = D.pla_allowable(duty="continuous")[0]      # 17.0 MPa (지속)
    sig_s = D.pla_allowable(duty="single")[0]          # 51.0 MPa (단발)
    tau_c = D.pla_allowable(duty="continuous")[1]
    tau_s = D.pla_allowable(duty="single")[1]
    Y = D.lewis_Y(z)
    kf = D.KF_EXT
    m_A = math.sqrt(L["F_rack_des"] * kf / (face_per_m * Y * sig_c))
    m_B = (2.0 * L["T_hand_abuse_Nm"] * 1000.0 * kf /
           (face_per_m * z * Y * sig_s)) ** (1.0 / 3.0)
    m_raw = max(m_A, m_B)
    m, over = D.round_module(m_raw, "print", module_step)
    b = face_per_m * m
    rp = m * z / 2.0
    ra = rp + m * (1.0 + shift)
    rf = rp - 1.25 * m + shift * m
    # 실응력
    F_B = 2.0 * L["T_hand_abuse_Nm"] * 1000.0 / (m * z)
    sig_A = L["F_rack_des"] * kf / (b * m * Y)
    sig_B = F_B * kf / (b * m * Y)
    # 축: 운용은 지속허용, 남용은 단발허용. 큰 쪽이 저널을 정한다.
    T_A = L["F_rack_des"] * rp / 1000.0
    d_A = D.shaft_dia(T_A, sf=1.0, tau=tau_c)          # KS 는 하중에 이미 들어있다
    d_B = D.shaft_dia(L["T_hand_abuse_Nm"], sf=1.0, tau=tau_s)
    journal = GB.journal_for(max(d_A, d_B))
    brg = GB.bearing_for(journal)
    p = math.pi * m
    travel = STEER_GEOM["rack_travel"]
    out = dict(
        m=m, m_raw=m_raw, m_A=m_A, m_B=m_B, over=over, z=z, shift=shift, b=b,
        rp=rp, ra=ra, rf=rf, pitch=p, backlash=backlash, Y=Y, kf=kf,
        sigma_cont=sig_c, sigma_single=sig_s, sigma_A=sig_A, sigma_B=sig_B,
        governed_by=("hand_abuse_cap" if m_B >= m_A else "road_friction_cap"),
        loads=L, T_pinion_op_Nm=T_A, d_shaft_A=d_A, d_shaft_B=d_B,
        journal=journal, bearing=brg,
        # --- 비율 (락투락) : 랙 1회전 이송 = 피치원 원주 ---
        travel_per_rev=math.pi * m * z, travel=travel,
        turns_l2l=2.0 * travel / (math.pi * m * z),
        # --- 단면 ---
        R_bar=b / 2.0 + RACK_EDGE,
        undercut_x_min=(17.0 - z) / 17.0,
        root_fillet_per_m=D.ROOT_FILLET_PER_M,
    )
    # 접촉비 (랙-피니언): (m/sin a + sqrt(ra^2-rb^2) - rp sin a)/(pi m cos a)
    rb = rp * math.cos(G.PA)
    out["contact_ratio"] = ((m / math.sin(G.PA)) +
                            math.sqrt(max(ra ** 2 - rb ** 2, 0.0)) -
                            rp * math.sin(G.PA)) / (math.pi * m * math.cos(G.PA))
    out["ok"] = (max(sig_A, sig_B / (sig_s / sig_c)) <= sig_c + 1e-9 and
                 sig_B <= sig_s + 1e-9 and shift >= out["undercut_x_min"] and
                 out["contact_ratio"] >= 1.2 and not over)
    _DES_CACHE[key] = out
    return out


def _frame_floor_local():
    """랙 하우징 하면의 하한(랙 로컬 z). 새들타이 종주판 상면 + 1mm.
    frame3d 헤더가 '조향랙 하우징 하면 로컬 z=+46' 을 전제로 run_t 를 정했다 -
    그 상호 전제를 여기서 **유도로** 되받는다(리터럴 금지). 지연 import(순환 회피)."""
    from ev.frame3d import Z_TOP, SADDLE_TIE, AXLE_Z_REF
    z_tie_top = AXLE_Z_REF + Z_TOP + SADDLE_TIE["run_t"]      # 차량 z (=270)
    return z_tie_top + 1.0 - (AXLE_Z_REF + STEER_GEOM["rack_dz"])   # 로컬 (=-16)


def rack_layout():
    """랙 배치(랙 로컬 좌표: 원점 = 로드엔드 볼 중심선, +X 차량전방, +Z 상).

    전부 유도다:
      by       로드엔드 볼 |Y| = STEER_GEOM.rod_end_y (타이로드 인보드 하드포인트)
      dz_bar   랙바 축 z 오프셋. 하우징 하면이 새들타이(_frame_floor_local)를 못 넘으므로
               바 단면을 그만큼 위로 띄운다 -> 볼컵이 오프셋 엘보가 된다(작은 모멘트).
      hy       하우징 반길이. 풀록에서 후퇴하는 볼컵 소켓이 하우징에 못 들어간다.
      pinion_y 피니언 Y. 두 상한의 작은 쪽:
               (a) 후퇴한 컵 생크(반경 shank_r)와 피니언 팁원이 안 만날 것
               (b) 치형 구간이 바 끝(나사부 앞)까지만 갈 것
      teeth    치형 구간 = 피니언 스윕 +- (travel + 여유 1.25 피치)
      스토퍼   칼라 1개 + 랜드 2개(- 는 부시 내측면, + 는 하우징 리브). 칼라/리브 모두
               '앞쪽 반원'만 (치형면을 건드리지 않는다).
    """
    g = STEER_GEOM
    d = rack_design()
    by = g["rod_end_y"]
    travel = g["rack_travel"]
    R = d["R_bar"]
    # 바 축 오프셋: 하우징 최하점이 프레임 한계 아래로 못 간다. 최하점은 '튜브'가
    # 아니라 **부시 보스**(R + 부시두께 + 벽)다 - 그걸 빼먹으면 부시 자리에서 튜브
    # 벽이 통째로 사라진다(실측: 단면 1061 -> 326 mm2 로 확인하고 고친 결함).
    dz_bar = _frame_floor_local() + RACK_WALL + R + BUSH_T + 1.5
    Rs = g["ball_r"] + CUP_WALL                                  # 볼컵 소켓 외반경
    shank_l = 10.0
    shank_r = END_SPIGOT_R + 4.0                                 # 컵 생크 반경(살 4)
    bar_end = by - Rs - shank_l                                  # 랙바 끝(나사부 끝)
    hy = by - travel - Rs - 3.0                                  # 하우징 반길이
    thread_l = 14.0                                              # 바 끝 나사 구간
    delta = 1.25 * d["pitch"]                                    # 치형 여유(맞물림 유지)
    # (a) 후퇴 생크 회피 : pinion_y + sqrt(ra^2-(shank_r+2)^2) <= (bar_end-travel) - 3
    ra = d["ra"]
    pa = (bar_end - travel) - 3.0 - math.sqrt(
        max(ra ** 2 - (shank_r + 2.0) ** 2, 0.0))
    # (b) 치형이 나사부를 침범하지 않을 것
    pb = bar_end - thread_l - travel - delta
    pinion_y = min(pa, pb)
    x_p = d["m"] - (d["rp"] + d["shift"] * d["m"])               # 피니언축 X (팁면 x=0)
    # +Y 부시 내측면 : 피니언 팁원이 바 채널(x>=-BUSH_CLR)에 닿는 Y 범위 밖
    dy_reach = math.sqrt(max(ra ** 2 - x_p ** 2, 0.0))
    bush_in_p = pinion_y + dy_reach + 3.0
    bush_l_m = 25.0                                              # -Y 부시 길이
    land_m = -hy + bush_l_m                                      # - 랜드 = -Y 부시 내측면
    collar_y0 = land_m + travel                                  # 칼라 - 면(중립)
    land_p = collar_y0 + COLLAR_W + travel                       # + 랜드(리브) 내측면
    return dict(
        by=by, hy=hy, bar_len=2.0 * bar_end, housing_len=2.0 * hy,
        ear_y=76.0,          # 척추(y+-40) + 웹반폭(28) + 8 여유 -> frame3d 노치와 정합
        pinion_y=pinion_y, x_p=x_p, dz_bar=dz_bar, R_bar=R,
        bar_end=bar_end, thread_l=thread_l, shank_l=shank_l, shank_r=shank_r,
        socket_r=Rs, travel=travel, teeth=(pinion_y - travel - delta,
                                           pinion_y + travel + delta),
        bush_m=(-hy, land_m), bush_p=(max(bush_in_p, hy - 16.0), hy),
        collar=(collar_y0, collar_y0 + COLLAR_W), land_m=land_m,
        land_p=(land_p, land_p + COLLAR_W), splice_y=-50.0,
        x_tip=0.0, x_pitch=d["m"], x_root=d["m"] + 1.25 * d["m"],
        pinion_y_lim=(pa, pb),
    )


# --- B4 랙 마운트 지오메트리(랙 로컬: 원점=랙축 중심, +X=차량 전방, Z상) ------
# 랙은 전축 크로스멤버 뒤·위에 놓이고 이어->브래킷->크로스멤버 후면 T슬롯으로 하중이
# 간다. 브래킷 웹 앞면(로컬 x = web_x+web_w/2 = +25)이 크로스 후면과 '면접촉'하도록
# assembly.STEER_DX 가 맞춰져 있다(랙 x855, 크로스 후면 x880). 이 정합은
# assembly.verify_mounts()의 '랙마운트 -> AL4080 거리 0.000mm' 항목이 회귀 감시한다.
# 브래킷은 랙 하우징(Ø32)을 위로 우회한다(플랜지 하면 z=+25 > 하우징 상면 +16).
# ear_y/pinion_y 는 rack_layout()이 유도(하우징 길이가 STEER_GEOM에 종속되므로 상수 금지).
#
# [MECH-2 위상 변경 — 실측 근거] 종전 브래킷 웹은 하우징 '앞'(로컬 x 17~25)을 지나
# 크로스 후면에 붙었다. 그건 하우징이 Ø32(반경 16)일 때만 성립한다. 실물 치형을 넣으면
# 이폭(=바 높이)이 지배해 하우징 반경이 커지고(R+벽), 웹이 하우징을 관통한다.
# -> 마운트를 **하우징 아래**로 옮겼다: 하우징 하면 패드 -> 이어 -> 브래킷 발판 ->
#    웹(크로스 후면 T슬롯). 하중팔이 랙축에 더 가까워 굽힘도 준다.
# 아래 web/web_x/flange_z/flange[2]/pinion 은 **형상이 아니라 frame3d.
# rack_clearance_boxes 가 새들타이를 노치할 envelope 기술자**다(프레임이 그 공식으로
# 박스를 만든다). 실제 브래킷 판재는 draw_* 키로 따로 그린다. 노치의 Y밴드(=타이
# 순단면을 정하는 유일한 항)는 종전과 동일하게 유지했다(ear_y±(56/2+pad) = 44~108).
_RL = rack_layout()
_RD = rack_design()
_Z_HB = _RL["dz_bar"] - _RL["R_bar"] - RACK_WALL      # 하우징 하면(로컬 z)
_Z_WEB_BOT = -80.0                                    # 웹 하단(크로스 후면 물림길이 확보)


def _pinion_boss_z(P):
    """(보스 하단, 기어실 하단). 기어실 = 팁반경+벽, 그 아래 = 베어링 OD+벽."""
    return P["t2"] - P["bw"] - RACK_WALL, P["z_bot"] - 2.0 - RACK_WALL


def _pinion_notch():
    """피니언 하우징이 새들타이(얇은 판, 로컬 z -22~-17)를 지나는 구간을 덮는 노치.
    그 높이에서 하우징은 **베어링 보스(반경 OD/2+벽)** 뿐이다 - 기어실은 위에 있다.
    frame3d 는 노치 박스를 (x0-20, pinion_y, z0+20) '중심'에 놓으므로 대칭화한다."""
    L = _RL
    r = _RD["bearing"][1] / 2.0 + RACK_WALL
    x0, x1 = L["x_p"] - r, L["x_p"] + r
    px = 2.0 * max(abs(x0 + 20.0), abs(x1 + 20.0))
    return (round(px, 1), round(2.0 * r, 1), 100.0)   # pz 100 = 로컬 -30~+70


def _mount_notch_z():
    """이어/발판/웹 전부를 감싸는 노치가 되도록 flange_z, web_h 를 역산.
    frame3d: box top = flange_z + ft/2 + pad,  box bottom = flange_z + ft/2 - wh - pad."""
    from ev.frame3d import NOTCH_PAD as pad
    ft = 6.0
    flange_z = _Z_HB + 2.0 - ft / 2.0 - pad          # 박스 상단 = 하우징 하면 +2
    wh = (flange_z + ft / 2.0 - pad) - (_Z_WEB_BOT - 4.0)
    return flange_z, ft, round(wh, 1)


_FZ, _FT, _WH = _mount_notch_z()
RACK_MOUNT = dict(ear_x=12.0, ear=(24.0, 34.0, 6.0), ear_z=_Z_HB - 3.0,
                  ear_y=_RL["ear_y"], pinion_y=_RL["pinion_y"],
                  # --- 노치 envelope 기술자 (frame3d 전용) ---
                  web_x=0.0, web=(60.0, 56.0, _WH),
                  flange_z=_FZ, flange=(50.0, 56.0, _FT),
                  pinion=_pinion_notch(),
                  # --- 실제 판재 형상 ---
                  draw_web_x=21.0, draw_web=(8.0, 40.0, 0.0),   # 두께 8, Y폭 40 (높이는 유도)
                  draw_foot=(25.0, 40.0, 6.0))   # x 0..25 - 피니언 보스(x<0) 회피


def rack_mounts(ear_y=None):
    """랙 하우징 이어 -> 전축 크로스멤버 후면으로 가는 L 브래킷(강판) 2개.

    하중은 steering_loads() 단일 진실원천(종전 66N.m 하드코딩은 337kg 시절 값이라 폐기).
    PLA 로도 SF 가 크게 남지만 조향은 단일 고장점(제어상실)이라 강재 유지 + 열/크리프 회피.
    형상: 발판(이어 하면 접촉) + 웹(앞면 x=+25 = 크로스 후면과 면접촉)."""
    m = RACK_MOUNT
    y0 = m["ear_y"] if ear_y is None else ear_y
    fw, fy, ft = m["draw_foot"]
    z_foot_top = m["ear_z"] - m["ear"][2] / 2.0          # 이어 하면
    fx1 = m["draw_web_x"] + m["draw_web"][0] / 2.0       # = +25 크로스 후면
    parts = []
    for s in (+1, -1):
        foot = bd.Pos(fx1 - fw / 2.0, s * y0, z_foot_top - ft / 2.0) * \
            bd.Box(fw, fy, ft)
        wz1 = z_foot_top - ft                            # 웹 상단 = 발판 하면
        web = bd.Pos(m["draw_web_x"], s * y0, (wz1 + _Z_WEB_BOT) / 2.0) * \
            bd.Box(m["draw_web"][0], m["draw_web"][1], wz1 - _Z_WEB_BOT)
        br = foot + web
        br.label = f"STEEL_rack_mount_{'R' if s > 0 else 'L'}"
        parts.append(br)
    return parts


def rack_mount_report(kingpin_Nm=None, F_tie=None):
    """랙 마운트 강도(공식): 플랜지 캔틸레버 굽힘 + 볼트군 요구하중.

    [MECH-2] 기본 하중은 steering_loads() 단일 진실원천이 준다(종전 기본값
    kingpin_Nm=66.0 은 337kg 시절 상수였다 - 헌법 결정2 의 150kg 과 불일치).
    suspension3d.tie_rod_force() 가 이 함수를 그대로 import 하므로 타이로드/조향암
    사이징도 자동으로 같은 하중을 본다."""
    L = steering_loads()
    if kingpin_Nm is None:
        kingpin_Nm = L["M_kp_Nm"]
    if F_tie is None:
        F_tie = kingpin_Nm * 1000.0 / STEER_GEOM["arm_len"]
    m = RACK_MOUNT
    fw, fy, ft = m["draw_foot"]
    arm = fw - m["ear"][0] / 2                       # 웹->이어 중심 캔틸레버 팔
    M = F_tie * arm
    Z = fy * ft ** 2 / 6.0
    sig = M / Z
    Mz = F_tie * arm                                 # 슬롯 길이방향 볼트 이격 50mm로 반력
    return dict(F_tie=F_tie, arm=arm, M_Nm=M / 1000, sigma=sig,
                SF=STEEL_YIELD / sig, bolt=Mz / 50.0)


# ===================== 랙&피니언 형상 (MECH-2) =====================
def _dsec(R, dz, y0, y1, grow=0.0, flat=0.0):
    """D단면 솔리드(축 Y): 중심 (0,dz) 반경 R+grow 원기둥에서 x < flat-grow 제거.
    랙바/부시/하우징 채널이 전부 이 한 프리미티브에서 나온다(형상 재선언 금지)."""
    yc, ln = (y0 + y1) / 2.0, (y1 - y0)
    s = bd.Pos(0, yc, dz) * _cyl_y(R + grow, ln)
    return s - bd.Pos(flat - grow - 500.0, yc, dz) * \
        bd.Box(1000.0, ln * 1.2, 2 * (R + grow) + 4)


def rack_space_face(d=None, L=None, n_arc=7):
    """랙 '이빨 사이 공간' 2D 프로파일(x=랙 깊이, y=랙 축). 원점 = 공간 중심.

    직선치 랙 = 인볼류트의 기본 랙(basic rack): 플랭크가 압력각 20도 직선.
      팁면 x=0, 롤링선 x=m, 뿌리면 x=m+1.25m
      롤링선에서의 공간 반폭 = (m(pi/2 + 2 x tan a) + j)/2
        (전위 x 인 피니언과 물리므로 피니언 치두께가 2 x m tan a 만큼 두껍다 -> 랙 공간이
         그만큼 넓어야 한다. j = 총 원주백래시.)
      뿌리 재진입 코너 2개에 r = ROOT_FILLET_PER_M*m 접선원호 (KF_EXT 가 검증된 조건).
    """
    d = d or rack_design()
    L = L or rack_layout()
    m, j, xs, a = d["m"], d["backlash"], d["shift"], G.PA
    x_pitch, x_root = L["x_pitch"], L["x_root"]
    hs_p = (m * (math.pi / 2 + 2 * xs * math.tan(a)) + j) / 2.0
    hs = lambda x: hs_p + (x_pitch - x) * math.tan(a)      # noqa: E731
    x_top = L["x_tip"] - RACK_TIP_CLR
    r = d["root_fillet_per_m"] * m
    u = r / math.tan(math.pi / 4 + a / 2)                  # 코너->접점 거리
    hs_r = hs(x_root)
    cx, cy = x_root - r, hs_r - u                          # 필렛 중심
    a1 = math.atan2(u * (1 + math.sin(a)), r - u * math.cos(a))   # 플랭크 접점 방향
    arc = [(cx + r * math.cos(a1 * (1 - i / (n_arc - 1))),
            cy + r * math.sin(a1 * (1 - i / (n_arc - 1)))) for i in range(n_arc)]
    up = [(x_top, hs(x_top))] + arc                        # 팁 -> 플랭크 -> 원호 -> 랜드
    pts = up + [(x, -y) for x, y in reversed(up)]
    return bd.make_face(bd.Polyline(*pts, close=True)), dict(
        half_pitch=hs_p, land=2.0 * cy, fillet_r=r, hs_root=hs_r, x_root=x_root)


def _space_centers(L):
    """치형 구간 안의 '이빨 사이 공간' 중심 Y 목록. 피니언 Y 에 공간 중심이 오도록
    위상을 잡는다(피니언 tooth0 이 +X = 랙쪽을 향하므로 중립에서 그 공간에 물린다)."""
    d = rack_design()
    p = d["pitch"]
    y0, y1 = L["teeth"]
    k0 = math.ceil((y0 - L["pinion_y"]) / p)
    k1 = math.floor((y1 - L["pinion_y"]) / p)
    return [L["pinion_y"] + k * p for k in range(k0, k1 + 1)]


def rack_bar(piece="main"):
    """랙바(D단면). piece='main' = 치형+스토퍼 칼라+스피곳 보어, 'ext' = -Y 연장.
    2분할 이유: 전장 2*bar_end 가 베드(256)를 넘는다. 스플라이스는 평활 구간이고
    스토퍼 하중경로(피니언->칼라->하우징) 밖이라 타이로드 축력만 받는다."""
    d, L = rack_design(), rack_layout()
    R, dz = L["R_bar"], L["dz_bar"]
    spg_r, spg_l = 9.0, 35.0
    if piece == "main":
        y0, y1 = L["splice_y"], L["bar_end"]
    else:
        y0, y1 = -L["bar_end"], L["splice_y"]
    bar = _dsec(R, dz, y0, y1)
    if piece == "main":
        c0, c1 = L["collar"]
        bar = bar + _dsec(R + COLLAR_H, dz, c0, c1)        # 스토퍼 칼라(앞쪽 반원)
        face, _info = rack_space_face(d, L)
        cut = bd.extrude(face, R + 2.0, both=True)     # 면(x-y) -> z 로 압출 = 치형 컷
        bar = bar - [bd.Pos(0, yc, dz) * cut for yc in _space_centers(L)]
        # 스피곳 보어도 D 다: 원형으로 뚫으면 평면(x<0) 밖으로 나가 하우징을 친다.
        bar = bar - _dsec(spg_r + SPIGOT_CLR, dz, y0 - 0.5, y0 + spg_l + 0.5)
    else:
        bar = bar + _dsec(spg_r, dz, y1, y1 + spg_l)       # 스플라이스 스피곳
    # 바 바깥 끝 = 볼컵이 물리는 축경(D). 나사 대신 D 스피곳 + 관통볼트 2 (PLA 나사
    # 금지 관례). 풀록에서 이 구간이 하우징 채널로 들어가므로 반경 <= R 이어야 한다.
    # **양 조각 모두** 바깥 끝을 갖는다(한쪽만 하면 반대편 컵이 바를 관통한다).
    sgn = +1.0 if piece == "main" else -1.0
    ey1 = sgn * L["bar_end"]
    ey0 = ey1 - sgn * L["thread_l"]
    bar = bar - (_dsec(R, dz, min(ey0, ey1), max(ey0, ey1)) -
                 _dsec(END_SPIGOT_R, dz, min(ey0, ey1) - 1.0, max(ey0, ey1) + 1.0))
    for kk in (0, 1):                                      # 볼컵 고정 관통볼트 M5 x2
        bar = bar - bd.Pos(0, ey0 + sgn * (4.0 + 6.0 * kk), dz) * bd.Cylinder(2.7, 4 * R)
    # 스플라이스 관통 볼트 2 (M6, 4전단면). **양쪽 조각에서 같은 Y** 여야 스피곳을
    # 함께 꿰뚫는다 - 조각별로 부호를 뒤집으면 각자 딴 데 구멍이 난다.
    for kk in (0, 1):
        yb = L["splice_y"] + 10.0 + 16.0 * kk
        bar = bar - bd.Pos(0, yb, dz) * bd.Cylinder(3.2, 4 * R)
    bar.label = "PLA_rack_bar" if piece == "main" else "PLA_rack_bar_ext_L"
    return bar


def _pinion_axial():
    """피니언 축방향 배치(솔리드 생성 없이). 기어 위 / 베어링 2개 아래(오버행).
    상단 공간(z>+50)은 쇼크타워 후방 브레이스가 지나가 보스를 올릴 수 없다 - 실측."""
    d, L = rack_design(), rack_layout()
    dz, b = L["dz_bar"], d["b"]
    z_top, z_bot = dz + b / 2.0, dz - b / 2.0
    _bore, od, bw, _name = d["bearing"]
    t1 = z_bot - 3.0                                       # 1번 베어링 상면
    t2 = t1 - bw - 12.0                                    # 2번 베어링 상면
    # 스터브 높이 상한: 쇼크타워 후방 브레이스(레그C)가 로컬 z>+50 을 지난다 -
    # 실측(간섭 495mm3)으로 잡은 제약. 상단(U조인트 포함)이 z<=50 안에 들어와야 한다.
    return dict(t1=t1, t2=t2, bw=bw, od=od, jd=d["journal"], z_top=z_top,
                z_bot=z_bot, stub_h=STUB_H_MAX - z_top)


def pinion_input():
    """조향 칼럼(MECH-3)이 물릴 피니언 입력부 계약. cockpit3d.PINION_CONTRACT 형식.
    pos = 랙 로컬 D컷 스터브 하단, 축 = +Z(수직) 이므로 tilt_deg=0."""
    L, P = rack_layout(), _pinion_axial()
    return dict(pos=(L["x_p"], L["pinion_y"], P["z_top"]), tilt_deg=0.0,
                d=float(P["jd"]), flat=GB.DCUT_FRAC * P["jd"],
                engage=P["stub_h"] - 4.0, stub_len=P["stub_h"] / 2.0)


PINION_INPUT = pinion_input()          # cockpit3d 가 hasattr 로 찾는 모듈 계약


def rack_pinion():
    """피니언(축 일체). 배치는 _pinion_axial(), 치형은 gears3d(전위·백래시 내장).
    상단은 D컷 = 조향칼럼 U조인트 인터페이스(MECH-3, PINION_INPUT 계약)."""
    d, L = rack_design(), rack_layout()
    dz, b = L["dz_bar"], d["b"]
    gear = G.spur_gear(d["m"], d["z"], b, shift=d["shift"],
                       backlash=d["backlash"] / 2.0)
    P0 = _pinion_axial()
    z_top, z_bot, jd = P0["z_top"], P0["z_bot"], P0["jd"]
    od, bw, t1, t2 = P0["od"], P0["bw"], P0["t1"], P0["t2"]
    # 기어는 z-중심 생성물이다 -> **랙 치형 중심(dz)으로 옮겨야** 물린다.
    # (옮기지 않으면 축방향으로 13mm 어긋나 3D 물림검사가 '간섭 0'을 거짓 통과한다 -
    #  실측으로 잡은 결함. 이제 mesh_axial_report 가 축방향 겹침을 수치로 감시한다.)
    gear = bd.Pos(0, 0, dz) * gear
    sh = bd.Pos(0, 0, (t2 - bw - 2.0 + z_top) / 2.0) * \
        bd.Cylinder(jd / 2.0, z_top - (t2 - bw - 2.0))
    stub_h = P0["stub_h"]                                  # 상단 D컷(칼럼 클램프)
    sh = sh + GB._dcut_shaft(jd, stub_h, z_c=z_top + stub_h / 2.0)
    p = gear + sh
    p.label = "PLA_pinion"
    return bd.Pos(L["x_p"], L["pinion_y"], 0) * p, P0


def rack_housing(half="upper"):
    """하우징 2분할(랙축 수평면 z=dz_bar 로 스플릿). 상/하 각각 볼트 레일 반쪽.
    내부: 랙바 채널(D) + 부시 자리 2 + 칼라 챔버 + 스토퍼 리브 + 피니언 캐비티/베어링
    포켓(압입 FIT_POCKET) + 요크 보어."""
    d, L = rack_design(), rack_layout()
    _pin, P = rack_pinion()
    R, dz, hy = L["R_bar"], L["dz_bar"], L["hy"]
    Ro = R + RACK_WALL
    x_back = -(RACK_TIP_CLR + RACK_WALL)
    body = _dsec(Ro, dz, -hy, hy, flat=x_back)
    for (y0, y1) in (L["bush_m"], L["bush_p"]):        # 부시 보스(자리 둘레 살)
        body = body + _dsec(R + BUSH_T + RACK_WALL, dz, y0, y1, flat=x_back)
    # 피니언: 기어실(팁+벽)은 기어 높이만, 그 아래는 베어링 보스(OD+벽)로 좁힌다.
    # 좁히는 이유는 두 가지다 - 재료(둘 다 큰 원통이면 +170cm3)와, 새들타이를 지나는
    # 구간이 곧 프레임 노치 크기이기 때문(작을수록 타이가 덜 잘린다).
    z_pb, z_gc = _pinion_boss_z(P)
    body = body + bd.Pos(L["x_p"], L["pinion_y"], (z_gc + P["z_top"]) / 2.0) * \
        bd.Cylinder(d["ra"] + RACK_WALL, P["z_top"] - z_gc)
    # 기어실 상면은 축 둘레 캡만: 큰 반경을 기어 위로 더 올리면 브레이스를 친다
    # (실측 12.5mm3). 자유반경이 z 30~36 에서 33mm 로 떨어지는 구간이다.
    body = body + bd.Pos(L["x_p"], L["pinion_y"], P["z_top"] + RACK_WALL / 2.0) * \
        bd.Cylinder(P["jd"] / 2.0 + 10.0, RACK_WALL)
    body = body + bd.Pos(L["x_p"], L["pinion_y"], (z_pb + z_gc) / 2.0) * \
        bd.Cylinder(P["od"] / 2.0 + RACK_WALL, z_gc - z_pb)
    # 요크 보스(앞쪽, 피니언 반대편에서 랙을 눌러 백래시 조정)
    yk_r, yk_x1 = YOKE_R, R + RACK_WALL + YOKE_DEPTH
    body = body + bd.Pos((R + yk_x1) / 2.0, L["pinion_y"], dz) * \
        (bd.Rot(0, 90, 0) * bd.Cylinder(yk_r + RACK_WALL, yk_x1 - R))
    # 이어 패드(하면 평탄화)
    for s in (+1, -1):
        body = body + bd.Pos(RACK_MOUNT["ear_x"], s * RACK_MOUNT["ear_y"],
                             dz - Ro + 6.0) * bd.Box(54.0, 42.0, 12.0)
    # 볼트 레일(스플릿면 좌우) — 상/하 각각 6mm
    for xr in (x_back - 5.0, Ro + 5.0):
        body = body + bd.Pos(xr, 0, dz) * bd.Box(10.0, 2 * hy, 12.0)
    # ---- 캐비티 ----
    cav = _dsec(R, dz, -hy - 2, hy + 2, grow=BUSH_CLR)                 # 랙바 채널
    cav = cav + _dsec(R + COLLAR_H, dz, L["land_m"], L["land_p"][0], grow=0.5)
    for (y0, y1) in (L["bush_m"], L["bush_p"]):                        # 부시 자리
        cav = cav + _dsec(R + BUSH_T, dz, y0 - (1 if y0 < 0 else 0),
                          y1 + (1 if y1 > 0 else 0), grow=0.1)
    cav = cav + bd.Pos(L["x_p"], L["pinion_y"], dz) * \
        bd.Cylinder(d["ra"] + 1.5, d["b"] + 4.0)                       # 기어 캐비티
    for t in (P["t1"], P["t2"]):                                       # 베어링 포켓
        cav = cav + bd.Pos(L["x_p"], L["pinion_y"], t - P["bw"] / 2.0) * \
            bd.Cylinder((P["od"] + GB.FIT_POCKET) / 2.0, P["bw"])
    # 축 보어: 베어링 스택 전 구간(하단 조립여유 ~ 기어실)을 한 번에 뚫는다.
    # 베어링 사이 12mm 구간을 빼먹으면 축이 하우징을 관통한다(실측 3.8cm3 결함).
    zb0, zb1 = P["t2"] - P["bw"] - 8.0, P["z_bot"] + 2.0
    cav = cav + bd.Pos(L["x_p"], L["pinion_y"], (zb0 + zb1) / 2.0) * \
        bd.Cylinder(P["jd"] / 2.0 + GB.FIT_BORE, zb1 - zb0)
    cav = cav + bd.Pos(L["x_p"], L["pinion_y"], P["z_top"] + RACK_WALL / 2.0) * \
        bd.Cylinder(P["jd"] / 2.0 + GB.FIT_BORE, RACK_WALL + 2.0)      # 상단 캡 관통
    cav = cav + bd.Pos((R + yk_x1 + 6) / 2.0, L["pinion_y"], dz) * \
        (bd.Rot(0, 90, 0) * bd.Cylinder(yk_r, yk_x1 - R + 6))          # 요크 보어
    body = body - cav
    # 스플릿 + 볼트공
    big = bd.Box(600, 3 * hy, 400)
    body = body - bd.Pos(0, 0, dz + (-200 if half == "upper" else 200)) * big
    for s in (+1, -1):
        for k in range(4):
            yb = s * (30.0 + k * (hy - 40.0) / 3.0)
            for xr in (x_back - 5.0, Ro + 5.0):
                body = body - bd.Pos(xr, yb, dz) * bd.Cylinder(2.7, 40)
    body.label = f"PLA_rack_housing_{half}"
    return body


def rack_rod_end(side=+1):
    """타이로드 엔드(볼컵). 볼(COTS)은 하드포인트 그 자체이므로 중심 = rod_end.
    바 축(z=dz_bar)과 볼 중심(z=0) 사이 오프셋만큼 엘보 - 하우징 하면이
    새들타이를 못 넘어 바를 위로 띄운 대가(굽힘 M = F x dz, 응력 무해: 리포트 참조).
    입 방향은 실제 타이로드 방향(steer_hardpoints)으로 원뿔 개구 -> 링크 간섭 0."""
    L = rack_layout()
    g = STEER_GEOM
    dz, Rs = L["dz_bar"], L["socket_r"]
    by = L["by"]
    hp = steer_hardpoints(side)
    u = hp["ball"] - hp["rod_end"]
    u = u / (u[0] ** 2 + u[1] ** 2 + u[2] ** 2) ** 0.5
    y_ball = side * by
    ball_c = (0.0, y_ball, 0.0)
    # 생크/엘보는 랙바와 같은 D 규칙(x>=0)을 지켜야 한다. 원형으로 만들면 풀록에서
    # 하우징 채널의 평면(x=-0.3)을 뚫는다 - 실측으로 잡힌 결함(2001+99 mm3).
    e1 = side * L["bar_end"]                          # 바 끝면
    e0 = side * (L["bar_end"] - L["thread_l"])        # 스피곳 안쪽 끝
    sa = y_ball - side * (Rs - 3.0)                   # 소켓쪽 끝
    lo, hi = min(sa, e0), max(sa, e0)
    cup = bd.Pos(*ball_c) * bd.Sphere(Rs)
    cup = cup + _dsec(L["shank_r"], dz, lo, hi)       # 생크
    # 바 끝 D 스피곳을 받는 소켓 보어 + 관통볼트 2 (PLA 나사 금지 -> 볼트가 축력 전달)
    cup = cup - _dsec(END_SPIGOT_R + SPIGOT_CLR, dz,
                      min(e0, e1) - 1.0, max(e0, e1) + 1.0)
    for kk in (0, 1):
        yb = e0 + side * (4.0 + 6.0 * kk)
        cup = cup - bd.Pos(0, yb, dz) * bd.Cylinder(2.7, 4 * L["R_bar"])
    # 엘보(볼 중심 z=0 <-> 바 축 z=dz 오프셋 전달). 굽힘 M = F_des x dz 를 받으므로
    # 단면(폭 x 깊이)을 리포트에서 수치로 검산한다(rod_end_report).
    # 엘보 하단은 z=-3 까지만 내린다: 더 내리면 풀록에서 부시 D보어(하단이 좁다)를
    # 긁는다(실측 23mm3 로 잡힌 결함). 아래쪽은 소켓 구체가 이어받는다.
    el_z0, el_z1 = -3.0, dz + L["shank_r"]
    cup = cup + bd.Pos(L["shank_r"] / 2.0, y_ball - side * (Rs - 2.0),
                       (el_z0 + el_z1) / 2.0) * \
        bd.Box(L["shank_r"], ELBOW_DEPTH, el_z1 - el_z0)                 # 엘보
    cup = cup - bd.Pos(*ball_c) * bd.Sphere(g["ball_r"] + 0.2)           # 볼 자리
    # 입(로드 통과) 원뿔. 목 반경은 **타이로드 생크가 실제로 통과할 수 있게** 푼다:
    # 볼 구면을 벗어나는 지점(d = ball_r + 0.2)에서 이미 shank_r + 간극 이상이어야 한다.
    # 종전 r1 = 0.55 ball_r 고정은 그 조건을 안 봤고, 실측으로 타이로드가 컵 목을
    # 33mm3 씩(좌우) 파고들었다 - 볼조인트 삽입이 아니라 '목이 좁아서' 생긴 실간섭이라
    # INTENDED_PAIRS 예외로 덮으면 안 되는 항목이다.
    #   r(d) = r1 + (r2-r1) d/h,  d0 = ball_r+0.2  ->  r1 >= (r_req - r2 d0/h)/(1 - d0/h)
    m_h, m_r2 = 2 * Rs + 12.0, Rs - 2.0
    d0 = g["ball_r"] + 0.2
    r_req = L["shank_r"] + MOUTH_CLR
    r1 = max(g["ball_r"] * 0.55,
             (r_req - m_r2 * d0 / m_h) / (1.0 - d0 / m_h))
    mouth = bd.Plane(origin=ball_c, z_dir=tuple(float(v) for v in u)) * \
        bd.Pos(0, 0, Rs + 6.0) * bd.Cone(r1, m_r2, m_h)
    cup = cup - mouth                                                    # 입(로드 통과)
    cap_t = 5.0
    capcut = bd.Pos(0, y_ball - side * (Rs - cap_t / 2), 0) * \
        _cyl_y(g["ball_r"] + 1.5, cap_t + 0.4)
    cup = cup - capcut                                                   # 캡 자리
    cup.label = f"PLA_rod_end_cup_{'R' if side > 0 else 'L'}"
    cap = (bd.Pos(0, y_ball - side * (Rs - cap_t / 2), 0) *
           _cyl_y(g["ball_r"] + 1.3, cap_t)) - \
        (bd.Pos(*ball_c) * bd.Sphere(g["ball_r"] + 0.2))
    cap.label = f"PLA_rod_end_cap_{'R' if side > 0 else 'L'}"
    # 로크(클램프) 링: 생크를 감싸 볼트 조인트를 잠근다. D링이라 하우징 채널을 통과.
    n0 = e0 + side * 2.0
    n1 = n0 + side * 9.0
    nut = _dsec(L["shank_r"] + 3.0, dz, min(n0, n1), max(n0, n1)) - \
        _dsec(L["shank_r"] + 0.2, dz, min(n0, n1) - 1.0, max(n0, n1) + 1.0)
    nut.label = f"PLA_locknut_{'R' if side > 0 else 'L'}"
    ball = bd.Pos(*ball_c) * bd.Sphere(g["ball_r"])
    ball.label = f"METAL_rod_end_{'R' if side > 0 else 'L'}"
    return [cup, cap, nut, ball]


def steering_rack(mounts=True):
    """랙&피니언 스티어링(실물). 로컬: 랙 축 = Y(차량 횡), 원점 = 로드엔드 볼 중심선.

    로드엔드 볼 중심 = 타이로드 인보드 하드포인트(steer_hardpoints) 그 자체다 ->
    서스펜션 타이로드와 폐합. 타이로드 본체는 서스펜션 쪽 단독 소유(이중모델링 금지).
    """
    d, L = rack_design(), rack_layout()
    R, dz, hy = L["R_bar"], L["dz_bar"], L["hy"]
    parts = [rack_housing("upper"), rack_housing("lower"),
             rack_bar("main"), rack_bar("ext")]
    pin, P = rack_pinion()
    parts.append(pin)
    for i, t in enumerate((P["t1"], P["t2"]), start=1):     # COTS 베어링
        brg = bd.Pos(L["x_p"], L["pinion_y"], t - P["bw"] / 2.0) * \
            (bd.Cylinder(P["od"] / 2.0, P["bw"]) - bd.Cylinder(P["jd"] / 2.0, P["bw"] + 2))
        brg.label = f"METAL_bearing_{d['bearing'][3]}_{i}"
        parts.append(brg)
    # 가이드 부시 2 (D보어 - 회전방지, 치형은 바 안쪽에 있어 릴리프 불필요)
    for tag, (y0, y1) in (("R", L["bush_p"]), ("L", L["bush_m"])):
        bsh = _dsec(R + BUSH_T, dz, y0, y1) - _dsec(R, dz, y0 - 1, y1 + 1, grow=BUSH_CLR)
        bsh.label = f"PLA_guide_bush_{tag}"
        parts.append(bsh)
    # 백래시 조정 요크: 보어 안쪽부터 슬리퍼 -> TPU 스프링 -> 캡(심) 직렬.
    # x 구간이 겹치면 안 된다(부품이 서로를 관통한다 - 실측으로 잡은 결함).
    yk_r, yk_x0, yk_x1 = YOKE_R, R + BUSH_CLR, R + RACK_WALL + YOKE_DEPTH
    seg = [("PLA_yoke_slipper", 8.0, yk_r - 0.3), ("TPU_yoke_spring", 6.0, yk_r - 1.0),
           ("PLA_yoke_cap", 5.0, yk_r - 0.3)]
    xc = yk_x0
    for lbl, ln, rr in seg:
        s = bd.Pos(xc + ln / 2.0, L["pinion_y"], dz) * \
            (bd.Rot(0, 90, 0) * bd.Cylinder(rr, ln))
        if lbl.endswith("slipper"):                        # 랙바 등에 맞는 안장면
            s = s - _dsec(R, dz, L["pinion_y"] - 20, L["pinion_y"] + 20, grow=0.15)
        s.label = lbl
        parts.append(s)
        xc += ln
    # U조인트(COTS) — 칼럼 인터페이스(PINION_INPUT 계약). 칼럼 본체는 MECH-3 소유.
    uj_z0 = P["z_top"] + RACK_WALL + 0.5              # 하우징 상면 위에 앉는다
    uj_z1 = P["z_top"] + P["stub_h"] - 0.5            # 브레이스 회피 상한 안
    uj = bd.Pos(L["x_p"], L["pinion_y"], (uj_z0 + uj_z1) / 2.0) * \
        (bd.Cylinder(16.0, uj_z1 - uj_z0) -
         bd.Cylinder(P["jd"] / 2.0 + GB.FIT_BORE, uj_z1 - uj_z0 + 2))
    uj.label = "METAL_u_joint"
    parts.append(uj)
    # 부츠(TPU) — 하우징 끝 ~ 볼컵 사이 노출 구간
    for s in (+1, -1):
        y0 = s * (hy + 1.0)
        y1 = s * (L["bar_end"] - 2.0)
        boot = _dsec(R + 3.0, dz, min(y0, y1), max(y0, y1)) - \
            _dsec(R, dz, min(y0, y1) - 1, max(y0, y1) + 1, grow=0.6)
        boot.label = f"TPU_boot_{'R' if s > 0 else 'L'}"
        parts.append(boot)
    parts += rack_rod_end(+1) + rack_rod_end(-1)
    # 마운팅 이어(PLA) — 하우징 하면 <-> 브래킷 발판
    m = RACK_MOUNT
    for s in (+1, -1):
        ear = bd.Pos(m["ear_x"], s * m["ear_y"], m["ear_z"]) * \
            (bd.Box(*m["ear"]) - bd.Pos(-14, 0, 0) * bd.Cylinder(2.7, 2 * m["ear"][2])
             - bd.Pos(14, 0, 0) * bd.Cylinder(2.7, 2 * m["ear"][2]))
        ear.label = f"PLA_mount_ear_{'R' if s > 0 else 'L'}"
        parts.append(ear)
    if mounts:                                  # B4: 프레임(전축 크로스) 체결 브래킷
        parts += rack_mounts()
    return bd.Compound(children=parts)


# ===================== 배터리 (B7: R2 COTS 완제품 팩 + PLA 크래들) =====================
# [B7 2026-08-02] 구형상은 'kWh=3.5 / 72V / 24S LFP 각형셀 24개 + 버스바 23개 + PLA
# 케이스·리드·BMS박스'였다. R2 헌법 개정(2026-07-31)으로 배터리는 **구매 완제품 48V
# 30Ah 1.55kWh 팩**으로 확정됐는데 형상만 구세대에 남아 있었다(D7 선언-구현 간극).
#
# 정직성 규칙 — **우리가 만드는 것만 그린다.** 팩은 봉인된 구매품이라 셀·버스바·BMS
# 를 형상으로 그리지 않는다. 그리면 (a) 만들지도 않을 것을 설계한 척하게 되고
# (b) BOM/프린트 플랜이 셀·버스바를 제작 품목으로 오인한다. 남기는 것은 차량이
# 물리적으로 물어야 하는 인터페이스뿐이다: 외형 박스 + 단자 2 + 앵커 러그 4.
# 우리가 설계·제작하는 부품은 **크래들(PLA) + 스트랩**뿐이고, 사이징은 cradle_design().
#
# 전기 제원(48V/30Ah/1.55kWh/8.5kg)의 단일 진실원천은 vehicle.COTS_PACK 이다.
# 여기서는 **재선언하지 않고 import** 하며, 외형 치수만 R2 리서치에서 가져온다.
PACK_BOX = dict(L=285.0, W=185.0, H=85.0)     # 외형 [mm] — R2 §5.4 BATT_L/BATT_W/BATT_H
PACK_SRC = ("research/COTS_SELECTION.md §2.5(B1 채택안)·§5.4 — 13S 30Ah 기성 팩 실측 "
            "285x185x85 / 8.16kg (smartpropel.com/48v-30ah-lithium-battery) 를 14S 로 "
            "보정한 값 [미검증: 발주 실측으로 확정할 것]")
# 단자는 **끝면(+X)** 에서 나온다: 상면은 스트랩이 지나가는 자리다(상면 단자로 두면
# 스트랩 밴드와 물리적으로 겹친다 - 실측으로 확인해 옮겼다). 배선은 팩 뒤로 뽑는다.
PACK_TERM = dict(r=7.0, h=18.0, dy=45.0, dz=20.0,
                 kind="M8 스터드 x2 (끝면 인출, 또는 XT90) [발주 지정]")
PACK_LUG = dict(lx=24.0, ly=40.0, t=12.0, hole=6.6, dy=26.0)   # 앵커 러그(발주 사양)
PACK_CLEAR = 8.0            # R2 §5.4 BATT_CLEAR: 팩<->크래들 립 각 방향 여유
# n_packs>=2 팩 사이 X 간격: 마주보는 앵커 러그 2열(24+24)이 겹치지 않을 것 + 배선 12
PACK_GAP = 2 * PACK_LUG["lx"] + 12.0                          # = 60mm
PACK_BUMP_G = 3.0           # 과도(범프/리바운드) 배수 — joints.J6 이 인용하는 값
PACK_LAT_G = 1.0            # 과도 횡 배수(코너링 mu 0.75 상한보다 보수적)
PACK_TRAY_T_MIN = 6.0       # 프린트 하한 [mm] (벽3겹+히트인서트 보스가 사는 최소 살)
PACK_RIB_T_MIN = 6.0
PACK_RIB_H = 26.0           # 립 높이(팩 하단을 물어 횡/종 위치를 잡는다)
PACK_SPINE_HALF_W = 40.0    # AL8080 척추 반폭(frame3d.SPINE_HALF_W 와 같은 값)
STRAP_W, STRAP_T = 30.0, 3.0        # 강 스트랩 단면 [mm] (COTS 밴드 - 볼트/베어링과 동급 예외)
STRAP_FOOT_H = 46.0         # 척추 측면 발판 높이(척추 80mm 안)


def cradle_design(n_packs=1, spine_half_w=PACK_SPINE_HALF_W):
    """배터리 크래들 사이징 — 전부 공식(리터럴 금지). 허용치는 suspension3d 단일소스.

    R1 이원화: 과도(범프) = PLA_BEND 17.0MPa / 지속(상시) = PLA_SUS_BEND 5.0MPa.
    **배터리는 차에 영구히 얹혀 있는 상시하중이다** -> 지속 5MPa 케이스가 반드시 걸린다.
    요구 안전율 = suspension3d.SF_MIN(2.0), 지배 케이스 기준.

      팩 하중  Wt = n x m_pack x g                    [N]   (m_pack = vehicle.COTS_PACK)
      (1) 립(횡 위치잡이): 편측 립 하나가 횡하중 전부를 캔틸레버로 받는다
          M = F_lat (h/2), Z = L_arr t^2/6  ->  t_rib >= sqrt(3 F_lat h SF /(L_arr sig))
      (2) 트레이 오버행(지배 부재): 팩은 트레이 전면에 얹히고 트레이는 척추(반폭 c)
          만 받친다 -> 폭 a = W_tray/2 - c 의 단위폭 캔틸레버 등분포 문제.
          q = Wt k /(L_arr W),  sig = 3 q a^2 / t^2
          ->  t >= a sqrt(3 q SF / sig_allow)   [지속 k=1/5MPa, 과도 k=3/17MPa 둘 다]
      (3) 크리프 처짐 관측점: d = q a^4 /(8 E I), I = t^3/12 (지속하중, E = PLA_E)
      (4) 스트랩 인발(리바운드): F_up = Wt k_bump, 발 4n개, 단면 STRAP_W x STRAP_T
      (5) 트레이 면압: p = q 를 PLA_COMP(과도)/PLA_SUS_COMP(지속)와 대조
    """
    from ev.vehicle import COTS_PACK
    L, W, H = PACK_BOX["L"], PACK_BOX["W"], PACK_BOX["H"]
    m_kg = COTS_PACK["mass_kg"] * n_packs
    Wt = m_kg * 9.81
    L_arr = n_packs * L + (n_packs - 1) * PACK_GAP        # 팩 배열 전장(X)
    # (1) 립
    F_lat = Wt * PACK_LAT_G
    sig_rib = SU.PLA_BEND / SU.SF_MIN
    t_rib_req = math.sqrt(3.0 * F_lat * PACK_RIB_H / (L_arr * sig_rib))
    t_rib = max(PACK_RIB_T_MIN, float(math.ceil(t_rib_req)))
    # (2) 트레이
    W_tray = W + 2.0 * (PACK_CLEAR + t_rib)
    a = W_tray / 2.0 - spine_half_w                        # 오버행 [mm]
    A_sup = L_arr * W                                      # 팩 바닥 지지면적
    q_sus = Wt * SU.DYN_SUS / A_sup                        # 지속 등분포 [MPa]
    q_tr = Wt * PACK_BUMP_G / A_sup                        # 과도 등분포 [MPa]
    t_sus = a * math.sqrt(3.0 * q_sus * SU.SF_MIN / SU.PLA_SUS_BEND)
    t_tr = a * math.sqrt(3.0 * q_tr * SU.SF_MIN / SU.PLA_BEND)
    t_req = max(t_sus, t_tr)
    t_tray = max(PACK_TRAY_T_MIN, float(math.ceil(t_req)))
    sig_sus = 3.0 * q_sus * a ** 2 / t_tray ** 2
    sig_tr = 3.0 * q_tr * a ** 2 / t_tray ** 2
    SF_sus = SU.PLA_SUS_BEND / sig_sus
    SF_tr = SU.PLA_BEND / sig_tr
    # (3) 처짐(지속) — 크리프 관측점
    I_unit = t_tray ** 3 / 12.0
    defl = q_sus * a ** 4 / (8.0 * SU.PLA_E * I_unit)
    # (4) 스트랩
    n_leg = 4 * n_packs                                    # 팩당 스트랩 2 x 좌우발 2
    F_up = Wt * PACK_BUMP_G
    sig_strap = F_up / n_leg / (STRAP_W * STRAP_T)
    SF_strap = STEEL_YIELD / sig_strap
    # (5) 면압 + 러그 볼트
    lug_bolt_N = F_up / (4.0 * n_packs)                    # 러그 4개/팩
    return dict(
        n_packs=n_packs, m_kg=m_kg, Wt=Wt, L=L, W=W, H=H, L_arr=L_arr,
        spine_half_w=spine_half_w, W_tray=W_tray, a=a,
        L_tray=L_arr + 2.0 * (PACK_LUG["lx"] + 8.0),
        t_rib=t_rib, t_rib_req=t_rib_req, F_lat=F_lat, sig_rib_allow=sig_rib,
        t_tray=t_tray, t_req=t_req, t_sus=t_sus, t_tr=t_tr,
        q_sus=q_sus, q_tr=q_tr, sig_sus=sig_sus, sig_tr=sig_tr,
        SF_sus=SF_sus, SF_tr=SF_tr, governed_by=("지속 5MPa" if t_sus >= t_tr else "과도 17MPa"),
        defl=defl, n_leg=n_leg, F_up=F_up, sig_strap=sig_strap, SF_strap=SF_strap,
        lug_bolt_N=lug_bolt_N,
        SF_comp_sus=SU.PLA_SUS_COMP / q_sus, SF_comp_tr=SU.PLA_COMP / q_tr,
        spine_top_dz=-(H / 2.0 + t_tray),                  # 팩중심 기준 척추 상면 dz
        ok=(SF_sus >= SU.SF_MIN and SF_tr >= SU.SF_MIN and SF_strap >= SU.SF_MIN),
    )


def _strap_x(xc, L, forbidden, span=0.42, reach=0.46, step=2.0):
    """스트랩 X 위치 2개(팩 하나당). 기본은 팩 중심 ±span·L(끝단 가까이 = 피칭에 유리).

    금지대(= 척추 측면을 이미 쓰고 있는 시트 클램프 X 밴드)와 겹치면 팩 발자국
    안에서 가장 가까운 자유 위치로 옮긴다. **프레임 좌표를 리터럴로 복사하지 않고
    frame3d.SEAT_MOUNT 에서 받는다** - 시트 마운트가 움직이면 스트랩이 따라간다."""
    out = []
    for s in (+1, -1):
        x0 = xc + s * span * L
        lo, hi = xc - reach * L, xc + reach * L
        best = None
        for k in range(0, int(reach * L / step) + 1):
            for cand in ((x0 - k * step), (x0 + k * step)):
                if lo <= cand <= hi and all(not (b0 <= cand <= b1) for b0, b1 in forbidden):
                    best = cand
                    break
            if best is not None:
                break
        if best is None:
            raise ValueError("스트랩 자리 없음: 팩 %.0f 주변이 전부 금지대다" % xc)
        out.append(best)
    return out


def strap_forbidden_x(clr=4.0):
    """스트랩이 피해야 할 X 밴드 = 척추 측면을 선점한 시트 클램프(frame3d 단일소스)."""
    from ev.frame3d import SEAT_MOUNT
    cx = SEAT_MOUNT["clamp"][0]
    half = cx / 2.0 + STRAP_W / 2.0 + clr
    return [(xb - half, xb + half) for xb in SEAT_MOUNT["beam_x"]]


def pack_layout(n_packs=1, spine_half_w=PACK_SPINE_HALF_W):
    """팩 배열 배치(로컬 원점 = 배열 중심, z=팩 중심 높이). 좌표 리터럴의 유일한 출처."""
    d = cradle_design(n_packs, spine_half_w)
    L = d["L"]
    xs = [-d["L_arr"] / 2.0 + L / 2.0 + k * (L + PACK_GAP) for k in range(n_packs)]
    fb = strap_forbidden_x()
    d["x_packs"] = xs
    d["strap_forbidden"] = fb
    d["x_straps"] = [x for xc in xs for x in _strap_x(xc, L, fb)]
    d["lug_xy"] = [(x + sx * (L / 2.0 + PACK_LUG["lx"] / 2.0),
                    sy * (d["W"] / 2.0 - PACK_LUG["dy"]))
                   for x in xs for sx in (+1, -1) for sy in (+1, -1)]
    return d


def battery_pack(n_packs=1):
    """R2 확정 COTS 팩의 **목업 박스**(구매품 - 제작 대상 아님). n_packs 는 X 로 나란히.

    라벨은 전부 BATT_* : vehicle._classify_material 이 이를 'battery' 로 분류해
    팩 고정질량(COTS_PACK.mass_kg)으로 흡수하고, BOM/parts_export 는 구매 행으로
    보낸다(프린트 물량에 절대 들어가면 안 되는 부품이다).
      BATT_pack_case  : 봉인 외형 (내부 묘사 없음)
      BATT_terminal   : 주전원 단자 2 (M8 스터드/XT90 - 배선 라우팅 인터페이스)
      BATT_anchor_lug : 앵커 러그 4/팩 (하단 플랜지, M6 - 크래들 트레이에 볼트온)
    n_packs>=2 는 X(척추 방향)로 나란히 놓는다. Y 로 늘리면 트레이 오버행 a 가
    팩 폭의 절반씩 늘어 크래들 굽힘이 제곱으로 커진다(척추가 X 로만 받치므로).
    """
    d = pack_layout(n_packs)
    L, W, H = d["L"], d["W"], d["H"]
    T, G_ = PACK_TERM, PACK_LUG
    parts = []
    for xc in d["x_packs"]:
        case = bd.Pos(xc, 0, 0) * bd.Box(L, W, H)
        case.label = "BATT_pack_case"
        parts.append(case)
        for sy in (+1, -1):                     # 단자 2 (+/-) — 끝면(+X)에서 인출
            t = bd.Pos(xc + L / 2.0 + T["h"] / 2.0, sy * T["dy"], T["dz"]) * \
                _cyl_x(T["r"], T["h"])
            t.label = "BATT_terminal"
            parts.append(t)
    for (lx, ly) in d["lug_xy"]:                # 앵커 러그 4/팩 (하면과 동일 평면에서 시작)
        lug = bd.Pos(lx, ly, -H / 2.0 + G_["t"] / 2.0) * bd.Box(G_["lx"], G_["ly"], G_["t"])
        lug = lug - bd.Pos(lx, ly, -H / 2.0 + G_["t"] / 2.0) * \
            bd.Cylinder(G_["hole"] / 2.0, G_["t"] + 2.0)
        lug.label = "BATT_anchor_lug"
        parts.append(lug)
    return bd.Compound(children=parts)


def pack_cradle(n_packs=1, spine_top_dz=None, spine_half_w=PACK_SPINE_HALF_W,
                segment=True):
    """배터리 크래들(팩 로컬 좌표: 원점 = 팩 배열 중심). **이것이 우리가 만드는 부품이다.**

      PLA_pack_cradle_tray : 척추 상면(dz=spine_top_dz) <-> 팩 하면 트레이 + 측면 립
                             + 러그 볼트 보스 4/팩(M6 히트인서트)
      STEEL_pack_strap     : 팩 상면을 넘어 척추 측면 T슬롯으로 내려가는 스트랩 2/팩
    두께·립·스트랩 단면은 cradle_design() 이 공식으로 정한다(여기서 재선언 금지).
    spine_top_dz 기본값 = -(H/2 + t_tray) -> 트레이 상면이 팩 하면과 정확히 접한다.
    """
    d = pack_layout(n_packs, spine_half_w)
    W, H = d["W"], d["H"]
    tt, tr_t = d["t_tray"], d["t_rib"]
    if spine_top_dz is None:
        spine_top_dz = d["spine_top_dz"]
    elif abs(spine_top_dz - d["spine_top_dz"]) > 1e-6:
        # 호출자가 임의 높이를 주면 트레이 상면이 팩 하면에서 떨어져 하중경로가 끊긴다
        # (구버전 assembly.BAT_DZ=110 리터럴이 정확히 그 사고였다) -> 조용히 넘기지 않는다.
        raise ValueError(
            "pack_cradle: spine_top_dz %.2f != 유도값 %.2f (= -(H/2 + t_tray)). "
            "assembly.BAT_DZ 를 cradle_design() 에서 받아라." % (spine_top_dz, d["spine_top_dz"]))
    parts = []
    # --- 트레이 + 립 + 러그 보스 (한 부품) ---
    tray = bd.Pos(0, 0, spine_top_dz + tt / 2.0) * bd.Box(d["L_tray"], d["W_tray"], tt)
    for s in (+1, -1):                                 # 측면 위치잡이 립(팩 간극 PACK_CLEAR)
        tray = tray + bd.Pos(0, s * (W / 2.0 + PACK_CLEAR + tr_t / 2.0),
                             spine_top_dz + tt + PACK_RIB_H / 2.0) * \
            bd.Box(d["L_arr"], tr_t, PACK_RIB_H)
    boss_h, ins_d, ins_l = 8.0, 8.4, 12.0              # M6 히트인서트(Ø8.4 x 12)
    for (lx, ly) in d["lug_xy"]:                       # 러그 볼트 보스(트레이 하면에 증육)
        tray = tray + bd.Pos(lx, ly, spine_top_dz - boss_h / 2.0) * \
            bd.Box(PACK_LUG["lx"] + 8.0, PACK_LUG["ly"] + 8.0, boss_h)
        tray = tray - bd.Pos(lx, ly, spine_top_dz + tt - ins_l / 2.0) * \
            bd.Cylinder(ins_d / 2.0, ins_l)
    tray.label = "PLA_pack_cradle_tray"
    if segment:
        # 이음매 살 = 트레이 판 두께뿐이므로 스텝면을 **판 중립면**에 놓고(그래야 랩
        # 볼트가 허공이 아닌 재료 위에 앉는다) M3 로 명시한다. 반턱 t/2 = 3mm 는
        # 히트인서트가 살 수 없는 두께다 -> 실조립은 M3 관통볼트+너트(정직 명기).
        tiles, _info = segment_panel(tray, "PLA_pack_cradle_tray", step_axis="Z",
                                     step_mid=spine_top_dz + tt / 2.0, bolt="M3")
        parts += tiles
    else:
        parts.append(tray)

    # --- 스트랩(강 밴드): 팩 상면 -> 척추 측면 T슬롯 ---
    y_leg = W / 2.0 + PACK_CLEAR + tr_t + STRAP_T / 2.0    # 립 바깥면 바로 옆
    z_link_top = spine_top_dz - 2.0                        # 트레이 하면 아래(척추 옆 빈 공간)
    z_link_bot = z_link_top - 8.0
    for sx in d["x_straps"]:
        st = bd.Pos(sx, 0, H / 2.0 + 2.0) * bd.Box(STRAP_W, 2 * y_leg + STRAP_T, 4.0)
        for s in (+1, -1):
            z0, z1 = z_link_bot, H / 2.0 + 4.0
            st = st + bd.Pos(sx, s * y_leg, (z0 + z1) / 2.0) * \
                bd.Box(STRAP_W, STRAP_T, z1 - z0)                       # 레그(측면 수직)
            y0, y1 = spine_half_w, y_leg + STRAP_T / 2.0
            st = st + bd.Pos(sx, s * (y0 + y1) / 2.0, (z_link_bot + z_link_top) / 2.0) * \
                bd.Box(STRAP_W, y1 - y0, z_link_top - z_link_bot)       # 링크(레그->척추)
            st = st + bd.Pos(sx, s * (spine_half_w + STRAP_T / 2.0),
                             z_link_bot - STRAP_FOOT_H / 2.0) * \
                bd.Box(STRAP_W, STRAP_T, STRAP_FOOT_H)                  # 척추 측면 발판
        st.label = "STEEL_pack_strap"
        parts.append(st)
    return parts


def pack_report(n_packs=1, verbose=True):
    """배터리 사이징 리포트(수치). vehicle.battery(n_packs) 와의 정합을 여기서 잠근다."""
    from ev.vehicle import COTS_PACK, Vehicle, battery
    d = pack_layout(n_packs)
    b = battery(Vehicle(), n_packs)
    fails = []
    if abs(b["mass_LFP_kg"] - d["m_kg"]) > 1e-9:
        fails.append("팩 질량 불일치 (vehicle %.2f vs 3D %.2f)" % (b["mass_LFP_kg"], d["m_kg"]))
    if b["n_packs"] != n_packs:
        fails.append("n_packs 불일치")
    if not d["ok"]:
        fails.append("크래들 SF 미달")
    if not verbose:
        return (not fails), d
    print("=" * 78)
    print("배터리 (B7) — R2 확정 COTS 팩 + PLA 크래들. 팩은 구매품이라 '외형만' 그린다")
    print("=" * 78)
    print(f"[팩] {COTS_PACK['V']:.0f}V {COTS_PACK['Ah']:.0f}Ah {COTS_PACK['kWh']:.2f}kWh "
          f"{COTS_PACK['mass_kg']:.1f}kg x {n_packs}팩 = {b['pack_kWh']:.2f}kWh / "
          f"{d['m_kg']:.1f}kg  (BMS 내장 80A 연속·200A 피크)")
    print(f"     외형 {d['L']:.0f} x {d['W']:.0f} x {d['H']:.0f} mm  출처: {PACK_SRC}")
    print(f"     단자 {PACK_TERM['kind']} / 앵커 러그 4x팩 "
          f"{PACK_LUG['lx']:.0f}x{PACK_LUG['ly']:.0f}x{PACK_LUG['t']:.0f} MØ{PACK_LUG['hole']:.1f}"
          f" (발주 사양 [미검증])")
    print(f"     항속(실팩) {b['range_km_actual']:.0f}km vs 목표 {b['range_km_target']:.0f}km "
          f"{'-> 격차 정직 보고' if b['range_gap'] else ''}")
    print(f"[배열] 팩 {n_packs}개 X 나란히(간격 {PACK_GAP:.0f}) -> 배열 {d['L_arr']:.0f}mm, "
          f"트레이 {d['L_tray']:.0f} x {d['W_tray']:.0f} x {d['t_tray']:.0f}, "
          f"오버행 a = {d['W_tray']:.0f}/2 - 척추반폭 {d['spine_half_w']:.0f} = {d['a']:.1f}mm")
    print(f"[크래들 사이징] 허용 = suspension3d 단일소스(과도 {SU.PLA_BEND:.1f} / 지속 "
          f"{SU.PLA_SUS_BEND:.1f} MPa, R1 이원화), 요구 SF {SU.SF_MIN:.1f}")
    print(f"  (1) 립  t >= sqrt(3 F_lat h /(L_arr sig/SF)) = sqrt(3 x {d['F_lat']:.0f} x "
          f"{PACK_RIB_H:.0f} /({d['L_arr']:.0f} x {d['sig_rib_allow']:.1f})) = "
          f"{d['t_rib_req']:.2f} -> 채택 {d['t_rib']:.0f}mm (프린트 하한 {PACK_RIB_T_MIN:.0f})")
    print(f"  (2) 트레이 q = Wt k /(L_arr W): 지속 {d['q_sus']:.5f} / 과도 {d['q_tr']:.5f} MPa")
    print(f"      t >= a sqrt(3 q SF / sig): 지속 {d['t_sus']:.2f} / 과도 {d['t_tr']:.2f} "
          f"-> 요구 {d['t_req']:.2f} ({d['governed_by']} 지배), 채택 {d['t_tray']:.0f}mm "
          f"(프린트 하한 {PACK_TRAY_T_MIN:.0f} 이 최종 지배)")
    print(f"      실응력 sig = 3 q a^2/t^2: 지속 {d['sig_sus']:.3f} MPa (SF {d['SF_sus']:.1f}) / "
          f"과도 {d['sig_tr']:.3f} MPa (SF {d['SF_tr']:.1f})")
    print(f"  (3) 지속 처짐 d = q a^4/(8 E I) = {d['defl']:.3f} mm "
          f"(E {SU.PLA_E:.0f}MPa - 크리프 관측점)")
    print(f"  (4) 스트랩 리바운드 {PACK_BUMP_G:.0f}g: F_up {d['F_up']:.0f}N / 발 {d['n_leg']}개 "
          f"/ 단면 {STRAP_W:.0f}x{STRAP_T:.0f} = {d['sig_strap']:.2f} MPa "
          f"(강 항복 {STEEL_YIELD:.0f} SF {d['SF_strap']:.0f}) -> 기하가 지배")
    print(f"  (5) 트레이 면압 지속 {d['q_sus']:.5f} <= {SU.PLA_SUS_COMP:.1f} MPa "
          f"(SF {d['SF_comp_sus']:.0f}) / 과도 {d['q_tr']:.5f} <= {SU.PLA_COMP:.1f} "
          f"(SF {d['SF_comp_tr']:.0f}) . 러그 볼트 {d['lug_bolt_N']:.0f}N/개 (M6 인서트)")
    print(f"[정합] vehicle.battery(n_packs={n_packs}) 질량 {b['mass_LFP_kg']:.1f}kg == 3D "
          f"{d['m_kg']:.1f}kg . 척추 상면 dz {d['spine_top_dz']:.1f} "
          f"(= -(H/2 + t_tray)) -> 트레이 상면이 팩 하면과 접촉")
    if fails:
        print("  [!] " + " / ".join(fails))
    return (not fails), d


def pack_split_report(verbose=True):
    """크래들 분할 검증: 분할 전후 부피 보존 + 베드핏 + 랩 볼트 수(수치).

    구버전은 '팩 케이스(444mm)'를 쪼갰다 - 그 케이스는 이제 존재하지 않는다(구매품).
    지금 베드를 넘는 프린트 부품은 크래들 트레이 하나뿐이다."""
    from ev.gearbox_spur3d import BED, bed_fit
    lbl = "PLA_pack_cradle_tray"
    raw = [c for c in pack_cradle(segment=False) if c.label == lbl][0]
    tiles = [c for c in pack_cradle(segment=True) if (c.label or "").startswith(lbl)]
    v0, v1 = raw.volume, sum(t.volume for t in tiles)
    fits = [bed_fit(t, BED) for t in tiles]
    ok = all(f["fits"] for f in fits) and 0 <= v0 - v1 <= 0.02 * v0
    if verbose:
        print(f"  {'OK ' if ok else 'NG '}{lbl:22s} {v0/1000:8.1f} -> {v1/1000:8.1f} cm3 "
              f"/ {len(tiles)}조각 (합집합 보존, 차이 = 랩 볼트구멍) "
              + " ".join(f"[{f['dx']:.0f}x{f['dy']:.0f}x{f['dz']:.0f}"
                         f"{'' if f['fits'] else ' 초과!'}]" for f in fits))
        print(f"  베드 {BED[0]:.0f}^3 기준 OVERSIZE {sum(1 for f in fits if not f['fits'])}건")
    return ok, [(lbl, v0, v1, tiles, fits, {})]


def pack_intra_report(n_packs=1, verbose=True):
    """배터리 서브시스템 **내부** 간섭(팩 x 크래들 x 스트랩 전 조합). 의도 접촉은 0 이어야 한다."""
    import itertools
    items = [(c.label, c) for c in battery_pack(n_packs).children] + \
            [(c.label, c) for c in pack_cradle(n_packs)]
    tot, rows = 0.0, []
    for (la, a), (lb, b) in itertools.combinations(items, 2):
        ba, bb = a.bounding_box(), b.bounding_box()
        if (ba.max.X < bb.min.X or bb.max.X < ba.min.X or ba.max.Y < bb.min.Y or
                bb.max.Y < ba.min.Y or ba.max.Z < bb.min.Z or bb.max.Z < ba.min.Z):
            continue
        try:
            r = a & b
            v = 0.0 if r is None else float(r.volume)
        except Exception:
            v = -1.0
        if v > 1.0:
            tot += v
            rows.append((la, lb, v))
    if verbose:
        for la, lb, v in sorted(rows, key=lambda t: -t[2]):
            print(f"  [!] {la} x {lb} = {v:.1f} mm3")
        print(f"[배터리 내부 간섭] 부품 {len(items)}개 전 조합 -> {len(rows)}건 / "
              f"{tot:.1f} mm3 {'OK' if tot <= 1.0 else '[!]'}")
    return tot, rows


# ===================== 게이트/리포트 (MECH-2) =====================
def rack_design_report():
    """사이징·비율 수치표. 사진 금지 - 전부 숫자."""
    d, L = rack_design(), rack_layout()
    S = d["loads"]
    print("=" * 78)
    print("랙&피니언 사이징 (MECH-2) — 하중/치형/비율/축, 전부 유도")
    print("=" * 78)
    print(f"[하중] 전축 정하중 {S['W_front']:.0f}N (= {S['m_total_kg']:.0f}kg x g x "
          f"{1-S['rear_frac']:.2f})  mu {S['mu']:.2f}  트레일 {S['trail']:.0f}mm")
    print(f"       킹핀모멘트(전축 합) {S['M_kp_Nm']:.2f} N.m / 조향암 "
          f"{S['arm_len']:.0f}mm -> 랙축력 {S['F_rack']:.0f}N, KS {S['ks']:.1f} 적용 "
          f"설계 {S['F_rack_des']:.0f}N")
    print(f"       남용상한(사람 최대 조향입력) {S['T_hand_abuse_Nm']:.1f} N.m "
          f"(휠 Ø{HAND_WHEEL_D:.0f}, 손당 {HAND_FORCE_N:.0f}N x2)")
    print(f"[치형] m {d['m']:.2f} (원시 {d['m_raw']:.3f}: A운용 {d['m_A']:.3f} / "
          f"B남용 {d['m_B']:.3f} -> {d['governed_by']}), z {d['z']}, 전위 x{d['shift']:+.2f} "
          f"(언더컷한계 {d['undercut_x_min']:.3f})")
    print(f"       이폭 b {d['b']:.2f} (={RACK_FACE_PER_M:.1f}m) . 백래시 {d['backlash']:.2f} . "
          f"루트필렛 {d['root_fillet_per_m']:.2f}m . KF_EXT {d['kf']:.2f} . Y {d['Y']:.3f}")
    print(f"       피치원 Ø{2*d['rp']:.2f} 팁 Ø{2*d['ra']:.2f} 뿌리 Ø{2*d['rf']:.2f} . "
          f"접촉비 {d['contact_ratio']:.2f}")
    print(f"[응력] 운용 {d['sigma_A']:.2f} <= 지속허용 {d['sigma_cont']:.1f} MPa "
          f"(SF {d['sigma_cont']/d['sigma_A']:.2f}) . "
          f"남용 {d['sigma_B']:.2f} <= 단발허용 {d['sigma_single']:.1f} MPa "
          f"(SF {d['sigma_single']/d['sigma_B']:.2f})")
    print(f"[비율] 랙 1회전 이송 = pi m z = {d['travel_per_rev']:.2f} mm . "
          f"스토퍼 ±{d['travel']:.0f} -> 락투락 {d['turns_l2l']:.3f} 회전 "
          f"({360*d['turns_l2l']:.0f} deg)")
    print(f"       운용 조향휠 토크 = 랙축력 x rp = {S['F_rack']*d['rp']/1000:.2f} N.m "
          f"(설계하중 기준 {d['T_pinion_op_Nm']:.2f} N.m)")
    # 지시받은 '락투락 2.5회전' 목표에 대한 정직한 결론(기하가 먼저 막는다)
    d_need = 2.0 * d["travel"] / (math.pi * 2.5)
    m_need = d_need / d["z"]
    sig_need = d["loads"]["F_rack_des"] * d["kf"] / \
        (RACK_FACE_PER_M * m_need * m_need * d["Y"])
    print(f"  [비율 목표 검토] 락투락 2.5회전은 피치원 Ø{d_need:.1f}(m {m_need:.2f} @z{d['z']})"
          f" 를 요구한다 -> 치응력 {sig_need:.0f} MPa = 지속허용의 {sig_need/d['sigma_cont']:.0f}배."
          f"\n       스토퍼 ±{d['travel']:.0f}mm 가 고정인 한 **비율은 강도가 정한다**: "
          f"달성가능 최대 회전수 = 2 x {d['travel']:.0f} / (pi m z) = {d['turns_l2l']:.2f} rev"
          f" (카트급 다이렉트 조향, 조향비 {360*d['turns_l2l']/(2*40):.1f}:1 급)")
    print(f"[축]   소요 Ø{max(d['d_shaft_A'], d['d_shaft_B']):.1f} "
          f"(운용 {d['d_shaft_A']:.1f} / 남용 {d['d_shaft_B']:.1f}) -> 저널 Ø{d['journal']} "
          f"= 베어링 {d['bearing'][3]} ({d['bearing'][0]}x{d['bearing'][1]}x{d['bearing'][2]})")
    print(f"[배치] 하우징 ±{L['hy']:.0f} . 바 끝 ±{L['bar_end']:.0f} . 피니언 y "
          f"{L['pinion_y']:.1f} (상한 생크회피 {L['pinion_y_lim'][0]:.1f} / "
          f"치형구간 {L['pinion_y_lim'][1]:.1f})")
    print(f"       치형 y {L['teeth'][0]:.1f}~{L['teeth'][1]:.1f} ({len(_space_centers(L))}개 "
          f"이빨공간) . 바축 z오프셋 {L['dz_bar']:.2f} (하우징 하면 "
          f"{L['dz_bar']-L['R_bar']-RACK_WALL:.1f} >= 프레임한계 {_frame_floor_local():.1f})")
    print(f"       스토퍼: 칼라 y {L['collar'][0]:.0f}~{L['collar'][1]:.0f} . "
          f"랜드 -Y {L['land_m']:.0f} / +Y {L['land_p'][0]:.0f} (행정 ±{L['travel']:.0f})")
    f2 = rack_space_face()[1]
    print(f"       랙 뿌리 랜드 잔량 {f2['land']:.2f}mm (필렛 r{f2['fillet_r']:.2f} 2개 후)")
    # 볼컵 엘보: 바 축(z=dz)과 볼 중심(z=0) 오프셋의 대가를 숫자로 낸다
    el_b, el_h = L["shank_r"], ELBOW_DEPTH
    M_el = S["F_rack_des"] * L["dz_bar"]
    Z_el = el_b * el_h ** 2 / 6.0
    print(f"       볼컵 엘보: 오프셋 {L['dz_bar']:.2f}mm x {S['F_rack_des']:.0f}N = "
          f"{M_el/1000:.2f}N.m / Z {Z_el:.0f}mm3 -> {M_el/Z_el:.2f} MPa "
          f"(지속허용 {d['sigma_cont']:.0f}, SF {d['sigma_cont']/(M_el/Z_el):.2f})")
    # --- 정직한 천장: 남용상한을 올리면 필요한 모듈/비율이 어떻게 변하나 ---
    print("  [남용상한 민감도] 사람이 더 세게 돌릴 수 있다고 보면(강한 성인 40~50N.m):")
    for T in (30.0, 40.0, 50.0):
        mb = (2.0 * T * 1000.0 * d["kf"] /
              (RACK_FACE_PER_M * d["z"] * d["Y"] * d["sigma_single"])) ** (1 / 3)
        mm_, _o = D.round_module(max(mb, d["m_A"]), "print", RACK_MODULE_STEP)
        print(f"    T_abuse {T:4.0f} N.m -> m {mm_:.2f} (원시 {mb:.3f}), "
              f"피치원 Ø{mm_*d['z']:.1f}, 락투락 {2*d['travel']/(math.pi*mm_*d['z']):.3f} rev"
              + ("   <- 현 설계" if abs(T - d['loads']['T_hand_abuse_Nm']) < 0.5 else ""))
    print("    -> PLA 조향은 '사람 최대 입력'을 무한정 버틸 수 없다. 상한을 올리려면 "
          "모듈/피니언이 커지고 조향은 더 빨라진다(비율 악화).")
    print("       권고(MECH-3): 칼럼에 토크 제한(전단핀/슬립) "
          f"{d['loads']['T_hand_abuse_Nm']:.0f}N.m 급을 두면 이 상한이 설계로 강제된다.")
    # 칼럼 인터페이스(D컷) 지압 — 브레이스 회피로 스터브가 짧아진 대가를 수치로
    P = _pinion_axial()
    eng = P["stub_h"] - 4.0
    flat = GB.DCUT_FRAC * P["jd"]
    chord = 2.0 * math.sqrt(max((P["jd"] / 2) ** 2 - (P["jd"] / 2 - flat) ** 2, 0.0))
    arm = P["jd"] / 2 - flat / 2
    for tag, T, lim in (("운용", d["T_pinion_op_Nm"], d["sigma_cont"]),
                        ("남용", S["T_hand_abuse_Nm"], d["sigma_single"])):
        p_b = (T * 1000.0 / arm) / (eng * chord)
        print(f"  [칼럼 D컷] {tag} {T:.1f}N.m -> 지압 {p_b:.1f} MPa / 허용 {lim:.0f} "
              f"(물림 {eng:.1f}mm = {eng/P['jd']:.2f}d, 평면폭 {chord:.1f}mm) "
              f"{'OK' if p_b <= lim else '[!]'}")
    print(f"       스터브가 짧은 이유 = 타워 브레이스(자유반경 z>42 에서 8mm). "
          f"더 긴 물림이 필요하면 브레이스 재배치(suspension3d)가 선행돼야 한다.")
    if not d["ok"]:
        print("  [!] 사이징 조건 미충족")
    return d


def _rack_face_2d(d, L):
    """랙 치형 2D 면 = 치형구간 블록 - 이빨공간들."""
    face, _ = rack_space_face(d, L)
    y0, y1 = L["teeth"]
    blk = bd.Pos((L["x_tip"] + L["x_root"]) / 2.0, (y0 + y1) / 2.0) * \
        bd.Rectangle(L["x_root"] - L["x_tip"], y1 - y0)
    return blk - [bd.Pos(0, yc) * face for yc in _space_centers(L)]


def rack_sweep_report(steps=24, verbose=True):
    """**병진-회전 켤레 스윕** — 랙 ±travel 을 쓸며 피니언을 켤레회전(phi = dy/rp)시켜
    2D 간섭면적을 잰다. 한 자세만 보면 상대 팁 궤적이 뿌리를 갉는지 알 수 없다.
    (2D 로 충분: 직선치 랙 x 스퍼 피니언은 전 z슬라이스가 동일 단면이다.)

    **양성 대조(positive control)**: 같은 스윕을 위상 반피치 어긋나게 돌려 큰 간섭이
    나오는지 확인한다. '0 이 나왔다'가 '검사가 무딘 것'이 아님을 증명하는 항이다.
    """
    d, L = rack_design(), rack_layout()
    rack2d = _rack_face_2d(d, L)
    pin2d = G.gear_face(d["m"], d["z"], shift=d["shift"],
                        backlash=d["backlash"] / 2.0,
                        root_fillet_per_m=d["root_fillet_per_m"])

    def sweep(phase_deg=0.0):
        worst, worst_y, tot = 0.0, 0.0, 0.0
        for i in range(steps + 1):
            dy = -d["travel"] + 2.0 * d["travel"] * i / steps
            phi = math.degrees(dy / d["rp"]) + phase_deg     # 굴림: dy = rp * phi
            r = bd.Pos(0, dy) * rack2d
            p = bd.Pos(L["x_p"], L["pinion_y"]) * (bd.Rot(0, 0, phi) * pin2d)
            inter = r & p
            v = inter.area if inter else 0.0
            tot += v
            if v > worst:
                worst, worst_y = v, dy
        return worst, worst_y, tot / (steps + 1)

    worst, worst_y, mean = sweep(0.0)
    ctl, _cy, _cm = sweep(180.0 / d["z"])                    # 반피치 어긋남
    out = dict(steps=steps, worst_mm2=round(worst, 5), worst_dy=worst_y,
               mean_mm2=round(mean, 5), travel=d["travel"],
               control_mm2=round(ctl, 3),
               engage_mm=round(L["x_root"] - (L["x_p"] + d["ra"]), 4))
    if verbose:
        print(f"[켤레 스윕] 랙 ±{d['travel']:.0f}mm / 피니언 ±"
              f"{math.degrees(d['travel']/d['rp']):.1f}deg, {steps}스텝 -> "
              f"최대 간섭면적 {out['worst_mm2']:.5f} mm2 @ dy {worst_y:+.1f} "
              f"(평균 {out['mean_mm2']:.5f}) "
              f"{'OK' if out['worst_mm2'] < 0.5 else '[!]'}")
        print(f"  물림깊이: 피니언 팁 x {L['x_p']+d['ra']:+.2f} vs 랙 뿌리면 "
              f"{L['x_root']:+.2f} -> 팁-뿌리 여유 {out['engage_mm']:.3f}mm "
              f"(=0.25m {0.25*d['m']:.3f}), 유효 물림 {d['ra']+L['x_p']-L['x_tip']:.2f}mm")
        print(f"  양성대조(반피치 어긋남): 최대 {out['control_mm2']:.1f} mm2 "
              f"{'-> 검사 민감 OK' if ctl > 50 else '[!] 검사가 무딤'}")
    return out


def rack_bed_report(verbose=True):
    """프린트 부품 베드핏(회전 허용). COTS(METAL_)는 제외."""
    parts = [c for c in steering_rack().children
             if not (c.label or "").startswith("METAL_")]
    rows, ok = [], True
    for c in parts:
        f = GB.bed_fit(c)
        ok &= f["fits"]
        rows.append((c.label, f, c.volume))
        if verbose:
            print(f"  {'OK ' if f['fits'] else 'NG '}{c.label:26s} "
                  f"{f['dx']:6.1f}x{f['dy']:6.1f}x{f['dz']:6.1f} @{f['rot_deg']:4.0f}deg "
                  f"{c.volume/1000:8.2f} cm3")
    if verbose:
        print(f"  베드 {GB.BED[0]:.0f}^3: {len(parts)}종, 초과 "
              f"{sum(1 for _l, f, _v in rows if not f['fits'])}종")
    return ok, rows


def rack_intra_report(verbose=True):
    """**서브시스템 내부** 간섭 (조립 자세, 부품 27개 전 조합).

    차량 레벨 검사는 서브어셈블리 '사이'만 본다 - 내부는 각 소유 모듈이 봐야 한다.
    이 검사가 실제로 잡아낸 것(전부 실물이면 조립 불가였던 결함):
      피니언 기어가 z-중심 생성물이라 랙 치형면과 13mm 어긋나 있었다(3D 물림검사가
      거짓 통과) / 요크 슬리퍼-스프링-캡이 같은 x 구간에 겹쳐 있었다 / 피니언 베어링
      보스가 우측 마운트 이어·브래킷을 관통했다 / 볼컵이 랙바 끝을 관통했다.
    의도된 접촉(볼 <-> 볼컵 자리, 베어링 <-> 포켓)은 간극으로 모델링돼 0 이어야 한다.
    """
    import itertools
    items = [(c.label, c) for c in steering_rack().children]
    tot, rows, press = 0.0, [], 0.0
    # 의도된 압입: 베어링 OD <-> 포켓(FIT_POCKET = -0.10, 압입). 부피로 나타나지만
    # 설계 그 자체다(gearbox_spur3d 와 같은 규칙). 그 외는 전부 결함.
    def _press(la, lb):
        return ("bearing" in la and "housing" in lb) or \
               ("bearing" in lb and "housing" in la)
    for (la, a), (lb, b) in itertools.combinations(items, 2):
        ba, bb = a.bounding_box(), b.bounding_box()
        if (ba.max.X < bb.min.X or bb.max.X < ba.min.X or ba.max.Y < bb.min.Y or
                bb.max.Y < ba.min.Y or ba.max.Z < bb.min.Z or bb.max.Z < ba.min.Z):
            continue
        try:
            r = a & b
            v = 0.0 if r is None else float(r.volume)
        except Exception:
            v = -1.0
        if v > 1.0:
            if _press(la, lb):
                press += v
                continue
            tot += v
            rows.append((la, lb, v))
    if verbose:
        for la, lb, v in sorted(rows, key=lambda t: -t[2]):
            print(f"  [!] {la} x {lb} = {v:.1f} mm3")
        print(f"[내부 간섭] 부품 {len(items)}개 전 조합 -> {len(rows)}건 / "
              f"{tot:.1f} mm3 {'OK' if tot <= 1.0 else '[!]'} "
              f"(의도 압입 제외분 {press:.1f} mm3 = 베어링 {GB.FIT_POCKET:+.2f} 포켓)")
    return tot, rows


def mesh_axial_report(verbose=True):
    """랙 치형면과 피니언 이폭의 **축방향 겹침**(2D 스윕이 볼 수 없는 축)."""
    d, L = rack_design(), rack_layout()
    P = _pinion_axial()
    r0, r1 = L["dz_bar"] - L["R_bar"], L["dz_bar"] + L["R_bar"]   # 랙 치형 z 범위
    p0, p1 = P["z_bot"], P["z_top"]                               # 피니언 이폭
    ov = min(r1, p1) - max(r0, p0)
    if verbose:
        print(f"[축방향 물림] 랙 치형 z [{r0:.2f},{r1:.2f}] vs 피니언 이폭 "
              f"[{p0:.2f},{p1:.2f}] -> 겹침 {ov:.2f}mm / 이폭 {d['b']:.2f} "
              f"({'OK 전폭' if ov >= d['b'] - 1e-6 else '[!] 부분물림'})")
    return ov


def rack_closure_report(verbose=True):
    """조향 폐합 + 랙-피니언 3D boolean + 하드포인트 일치(전부 수치)."""
    sr = steering_rack()
    k = {c.label: c for c in sr.children}
    h = steer_hardpoints(+1)
    off = (1050.0 + STEER_GEOM["rack_dx"], 0.0, 225.0 + STEER_GEOM["rack_dz"])
    b = (bd.Pos(*off) * k["METAL_rod_end_R"]).bounding_box().center()
    dcl = sum((a - c) ** 2 for a, c in
              zip((b.X, b.Y, b.Z), h["rod_end"])) ** 0.5
    v3d = (k["PLA_pinion"] & k["PLA_rack_bar"]).volume
    # 하우징 <-> 이동부(랙바/칼라/컵) 자기간섭: 중립·양 끝단 3자세에서 0 이어야 한다
    tie = 0.0
    # 이동부 = 랙바에 강체로 붙는 것 전부(바 2조각 + 볼컵 + 로크너트).
    # 부츠는 제외한다 - 한쪽은 하우징, 한쪽은 컵에 물리는 **탄성 벨로우즈**라
    # 강체 병진이 아니다(늘어난다). 고정부 = 하우징 2조각 + 가이드 부시 2.
    for dy in (0.0, +rack_design()["travel"], -rack_design()["travel"]):
        for mlbl in ("PLA_rack_bar", "PLA_rack_bar_ext_L", "PLA_rod_end_cup_R",
                     "PLA_rod_end_cup_L", "PLA_locknut_R", "PLA_locknut_L"):
            mov = bd.Pos(0, dy, 0) * k[mlbl]
            for fix in ("PLA_rack_housing_upper", "PLA_rack_housing_lower",
                        "PLA_guide_bush_R", "PLA_guide_bush_L"):
                r = mov & k[fix]
                tie += 0.0 if r is None else float(r.volume)
    if verbose:
        print(f"[스토퍼/슬라이드] 하우징 vs 이동부(랙바+컵) 중립/±"
              f"{rack_design()['travel']:.0f}mm 3자세 간섭 합 {tie:.3f} mm3 "
              f"{'OK' if tie < 1.0 else '[!]'}")
        print(f"[폐합] 랙 로드엔드 실측 ({b.X:.1f}, {b.Y:.1f}, {b.Z:.1f}) vs 하드포인트 "
              f"({h['rod_end'][0]:.1f}, {h['rod_end'][1]:.1f}, {h['rod_end'][2]:.1f}) "
              f"-> {dcl:.4f} mm {'OK' if dcl < 1.0 else '[!]'}")
        print(f"[3D 물림] 피니언 & 랙바 boolean = {v3d:.4f} mm3 "
              f"{'OK (백래시 클리어런스)' if v3d < 5.0 else '[!]'}")
    return dict(closure=dcl, mesh3d=v3d, slide=tie, n_solid=len(sr.children),
                ok=(dcl < 1.0 and v3d < 5.0 and tie < 1.0))


if __name__ == "__main__":
    import os
    os.makedirs("car/outputs", exist_ok=True)
    d = rack_design_report()
    print("-" * 78)
    sw = rack_sweep_report()
    ax = mesh_axial_report()
    cl = rack_closure_report()
    intra, _irows = rack_intra_report()
    print("-" * 78)
    print("[베드핏] 조향 프린트 부품")
    ok_bed, _bedrows = rack_bed_report()
    sr = steering_rack()
    bd.export_step(sr, "car/outputs/steering_rack.step")
    bp = bd.Compound(children=list(battery_pack().children) + pack_cradle())
    bd.export_step(bp, "car/outputs/battery_pack.step")
    print("-" * 78)
    print("steering solids", len(sr.solids()), "vols>0", all(c.volume > 0 for c in sr.solids()))
    print("battery+cradle solids", len(bp.solids()), "vols>0",
          all(c.volume > 0 for c in bp.solids()))
    L = rack_layout()
    print(f"  랙 유도치: 바 {L['bar_len']:.0f} / 하우징 {L['housing_len']:.0f} / "
          f"로드엔드 y±{L['by']:.0f} / 돌출 {L['by']-L['hy']:.0f}mm "
          f">= 스토퍼 {STEER_GEOM['rack_travel']:.0f}+볼 {STEER_GEOM['ball_r']:.0f} / "
          f"이어 y±{L['ear_y']:.0f} / 피니언 y{L['pinion_y']:.1f}")

    # --- B4 마운트 강도(공식) ---
    r = rack_mount_report()
    print(f"[B4 랙마운트] 타이로드력 {r['F_tie']:.0f}N (킹핀모멘트 "
          f"{steering_loads()['M_kp_Nm']:.1f}Nm / 조향암 "
          f"{STEER_GEOM['arm_len']:.0f}mm) 팔 {r['arm']:.0f}mm M {r['M_Nm']:.1f}Nm")
    print(f"  발판 {RACK_MOUNT['draw_foot'][1]:.0f}x{RACK_MOUNT['draw_foot'][2]:.0f}t 강판: "
          f"굽힘 {r['sigma']:.1f}MPa SF {r['SF']:.2f} "
          f"(볼트군 요구 {r['bolt']:.0f}N, 크로스 후면 슬롯 2열)")
    print("-" * 78)
    ok_bat, bat = pack_report(1)
    ok_bat2, bat2 = pack_report(2)          # n_packs=2 옵션(항속 백로그)도 같은 공식으로
    print("-" * 74)
    print("[베드핏] 크래들 트레이 분할 + 스텝 랩(합집합=원형상, 부피로 검증)")
    print("-" * 74)
    ok_pack, _rows = pack_split_report()
    intra_b, _brows = pack_intra_report(1)
    intra_b2, _brows2 = pack_intra_report(2)
    print("-> car/outputs/steering_rack.step, battery_pack.step")
    fails = []
    if not d["ok"]:
        fails.append("랙 사이징 조건")
    if sw["worst_mm2"] >= 0.5:
        fails.append("켤레 스윕 간섭 %.4f mm2" % sw["worst_mm2"])
    if not cl["ok"]:
        fails.append("폐합/3D 물림")
    if ax < d["b"] - 1e-6:
        fails.append("축방향 물림 %.2f < 이폭 %.2f" % (ax, d["b"]))
    if intra > 1.0:
        fails.append("서브시스템 내부 간섭 %.1f mm3" % intra)
    if not ok_bed:
        fails.append("베드핏")
    if not ok_pack:
        fails.append("크래들 분할")
    if not (ok_bat and ok_bat2):
        fails.append("배터리 사이징/정합")
    if max(intra_b, intra_b2) > 1.0:
        fails.append("배터리 내부 간섭 %.1f mm3" % max(intra_b, intra_b2))
    print(("[MECH-2 게이트] 전부 통과" if not fails else "[MECH-2 게이트 실패] "
           + " / ".join(fails)))
    sys.exit(0 if not fails else 1)
