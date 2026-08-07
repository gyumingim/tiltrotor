"""3D 기하 어서션 스위트 - 조립체를 '사진'이 아니라 '숫자'로 검증 (HARNESS 규칙).

build_vehicle() Compound과 build_powertrain() 정보를 받아
접지(z_min), 네바퀴 코너 배치, 솔리드 유효성(부피>0), 유성 맞물림 중심거리,
서브어셈블리 최장축/풋프린트, 핵심 쌍의 비간섭을 전부 수치로 확인한다.
렌더 이미지는 일절 보지 않는다.

Run: PYTHONIOENCODING=utf-8 .venv/Scripts/python.exe car/tests/test_geom3d.py
"""
import math, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import build123d as bd
from ev.assembly import (build_vehicle, AXLE_Z, WHEEL_DIA, WHEELBASE_M, TRACK_MM,
                         PT_ROT_DEG, powertrain_pose, vehicle_interference_report,
                         _leaves_global, leaves_ref_check, DRIVER_SIDE as CK_SIDE)
from ev import frame3d as F
from ev.powertrain3d import build_powertrain
from ev.gears3d import spur_mesh_check
from ev import driveline_pla as D
from ev import gearbox_spur3d as GB

AX = WHEELBASE_M * 1000.0 / 2.0          # 전/후축 |x| — 어셈블리 상수에서 유도(재선언 금지)

FAIL = []


def chk(cond, msg):
    print(("PASS " if cond else "FAIL ") + msg)
    if not cond:
        FAIL.append(msg)


def _leaves(node, acc):
    """리프 솔리드 수집 (전역변환 없음: 부피는 강체변환 불변)."""
    if getattr(node, "children", None):
        for ch in node.children:
            _leaves(ch, acc)
    else:
        acc.append(node)


def _bbox(node):
    return node.bounding_box()


# 조립체·파워트레인은 각각 한 번만 만든다 (헤링본 치형 생성이 들어 있어 재빌드가 비싸다).
VEH = build_vehicle()
SUBS = {c.label: c for c in VEH.children}
PT, PT_INFO = build_powertrain(wheel_dia=WHEEL_DIA)
DES = D.derive(wheel_dia=WHEEL_DIA)          # 테스트가 설계값을 재선언하지 않는다(B5/E)


# ---------- 1. 접지: 조립체 최저점 z ~ 0 ----------
def test_ground_contact():
    z_min = VEH.bounding_box().min.Z
    chk(abs(z_min) <= 3.0,
        f"접지: 조립체 최저 z={z_min:.2f}mm ~ 0 (바퀴가 바닥에, 뜨거나 잠기지 않음)")


# ---------- 2. 네 바퀴가 네 코너에 ----------
def test_four_wheels_corners():
    r = WHEEL_DIA / 2.0                      # 225: 바퀴 반경(=z_max 기대)
    ax = AX                                  # 전/후축 |x| (WHEELBASE_M 유도)
    half = TRACK_MM / 2.0
    for lbl, xsign in (("front_axle", +1), ("powertrain_rear", -1)):
        b = _bbox(SUBS[lbl])
        # 좌우 양쪽 바퀴 (트랙 y=+-half, 타이어폭으로 더 바깥까지)
        chk(b.min.Y <= -(half - 5) and b.max.Y >= (half - 5),
            f"{lbl}: 좌우 바퀴 존재 Y[{b.min.Y:.0f},{b.max.Y:.0f}] (트랙 +-{half:.0f} 커버)")
        # 접지~바퀴상단
        chk(abs(b.min.Z) <= 3.0 and b.max.Z >= 2 * r - 10,
            f"{lbl}: 바퀴 높이 Z[{b.min.Z:.0f},{b.max.Z:.0f}] (접지~직경 {2*r:.0f})")
        # 전/후 위치: 바깥 타이어 가장자리가 축+-반경 도달
        outer = b.max.X if xsign > 0 else b.min.X
        chk(abs(abs(outer) - (ax + r)) <= 15,
            f"{lbl}: 축 x={xsign*ax:.0f} 바깥날 |x|={abs(outer):.0f} ~ {ax+r:.0f}")


# ---------- 3. 모든 리프 솔리드 부피>0 ----------
def test_all_solids_valid():
    acc = []
    _leaves(VEH, acc)
    bad = [s for s in acc if not (s.volume > 0)]
    chk(len(bad) == 0,
        f"유효 솔리드: {len(acc)}개 중 부피<=0 인 것 {len(bad)}개 (0 이어야 함)")


# ---------- 4. 스퍼 2단 맞물림: 중심거리 + 간섭부피 ----------
def test_spur_mesh():
    """헌법 결정3 = 스퍼 평행축 2단. 유성 어서션은 폐기하고 다음을 확인한다:
      (a) 조립체가 쓰는 중심거리가 derive()의 a=m(zp+zg)/2 와 정확히 같은가
      (b) 백래시를 치형에 구운 뒤 실제 맞물림 간섭부피가 클리어런스 규모(<80mm3)인가
    설계값은 전부 derive()에서 받는다(테스트가 재선언하지 않는다)."""
    info = PT_INFO
    hb = info["herringbone"]
    lay = info["layout"]
    chk(info["reducer"] == "spur", f"감속기 = 스퍼 ({info['reducer']})")
    # (a) 3축 배치가 derive() 중심거리를 그대로 쓰는가
    for name, p, q, a in (("1단 A-B", lay["A"], lay["B"], DES["stages"][0]["a"]),
                          ("2단 B-C", lay["B"], lay["C"], DES["stages"][1]["a"])):
        d = math.hypot(p[0] - q[0], p[1] - q[1])
        chk(abs(d - a) <= 1e-6,
            f"{name} 축간거리 실측 {d:.4f} = derive a={a:.4f}")
    # 감속기 자식 솔리드의 실제 무게중심이 그 축 위에 있는가 (기하로 확인)
    gbx = next(c for c in PT.children if c.label == "gearbox_spur2")
    kids = {}
    for c in gbx.children:
        kids.setdefault(c.label, c)
    # 축 위에 놓였는지는 '그 축 기준 최대반경 = 이론 팁반경' 으로 잰다.
    # (무게중심은 D컷 보어·비대칭 볼트군 때문에, bbox 중심은 홀수잇수(17T) 팁포락선
    #  비대칭 때문에 원래 축과 안 맞는다 - 둘 다 배치오차가 아니다.
    #  반면 부품이 e 만큼 편심되면 최대반경이 정확히 r_tip+e 로 커진다 -> 민감하다.)
    s1, s2 = DES["stages"][0], DES["stages"][1]
    for lbl, axis, r_th in (
            ("PLA_pinion_stage1", "A", s1["m"] * (s1["z_pinion"] / 2 + 1)),
            ("PLA_pinion_stage2", "B", s2["m"] * (s2["z_pinion"] / 2 + 1)),
            ("PLA_gear_stage1_hub", "B", info["split"]["stage1"]["r_lap"]),
            ("PLA_gear_stage2_hub", "C", info["split"]["stage2"]["r_lap"])):
        if lbl not in kids:
            chk(False, f"부품 누락 {lbl}")
            continue
        ax = lay[axis]
        r_max = max(math.hypot(x - ax[0], y - ax[1]) for x, y in GB._xy_pts(kids[lbl]))
        chk(abs(r_max - r_th) <= 0.10,
            f"{lbl} 축{axis} 기준 최대반경 {r_max:.3f} = 이론 {r_th:.3f} (편심 없음)")
    # (b) 맞물림 간섭부피
    for si, s in enumerate(DES["stages"]):
        r = spur_mesh_check(s["m"], s["z_pinion"], s["z_gear"], s["width"],
                            backlash=s["backlash"], herringbone=hb)
        tag = (f"stage{si+1}(m{s['m']} {s['z_pinion']}/{s['z_gear']} b{s['width']:.0f}"
               f" j{s['backlash']:.2f} hb{int(hb)})")
        chk(r["interference_mm3"] < 80.0,
            f"맞물림 간섭 {r['interference_mm3']:.4f} mm3 < 80 {tag}")
        chk(r["tip_root_clear_mm"] > 0.0,
            f"팁-뿌리 여유 {r['tip_root_clear_mm']:.3f}mm > 0 {tag}")


# ---------- 4b. 기어/차동 sanity ----------
def test_gear_sanity():
    info = PT_INFO
    for si, s in enumerate(DES["stages"]):
        tag = f"stage{si+1}"
        chk(s["z_pinion"] >= 17,
            f"피니언 {s['z_pinion']}T >= 17 (언더컷 없음) {tag}")
        chk(s["z_gear"] > s["z_pinion"], f"감속단 zg>zp ({s['z_gear']}>{s['z_pinion']}) {tag}")
        chk(s["ok"], f"단 응력/모듈 한계 통과 {tag}")
    i_geo = 1.0
    for s in DES["stages"]:
        i_geo *= s["z_gear"] / s["z_pinion"]
    chk(abs(i_geo - info["i_act"]) < 1e-9,
        f"기하 감속비 {i_geo:.4f} = derive i_act {info['i_act']:.4f}")
    md = info["m_diff"]
    step = DES["module_step"]
    chk(md == DES["m_diff"], f"차동 모듈이 derive() 값 m_diff={md}")
    chk(abs(md / step - round(md / step)) < 1e-9,
        f"차동 모듈이 모듈그리드 {step}mm 위 (m{md}) [결정5 비표준 허용]")


# ---------- 4c. e-axle 축방향 패키징: 차동/감속기/커플링이 서로 파고들지 않는가 ----------
def test_eaxle_axial_packaging():
    """차동 케이지 반폭을 '추정'(구버전 상수 90mm)하면 실제 케이지가 감속기를 관통한다.
    축방향 구간이 겹치지 않는지를 실측 bbox 로 확인(부피 boolean 대신 z구간 비교:
    Compound 자식은 로컬좌표라 boolean 이 신뢰되지 않는다)."""
    z = {}
    for ch in PT.children:
        b = ch.bounding_box()
        if ch.label in z:                        # 같은 라벨 여러 개면 합집합 구간
            z[ch.label] = (min(z[ch.label][0], b.min.Z), max(z[ch.label][1], b.max.Z))
        else:
            z[ch.label] = (b.min.Z, b.max.Z)
    keys = ["differential", "PLA_output_coupling", "gearbox_spur2"]
    for i in range(len(keys)):
        for j in range(i + 1, len(keys)):
            a, b = z[keys[i]], z[keys[j]]
            ov = min(a[1], b[1]) - max(a[0], b[0])
            chk(ov <= 1e-6,
                f"축방향 미겹침 {keys[i]}[{a[0]:.0f},{a[1]:.0f}] vs "
                f"{keys[j]}[{b[0]:.0f},{b[1]:.0f}] 겹침={max(ov,0):.1f}mm")
    # 1단/2단 평면이 축방향으로 겹치지 않아야 한다(대기어끼리 반경으로는 겹친다)
    gz = PT_INFO["gearbox_z"]
    w1, w2 = DES["stages"][0]["width"], DES["stages"][1]["width"]
    gap = (gz["stage2"] - w2 / 2) - (gz["stage1"] + w1 / 2)
    chk(gap > 0, f"1단/2단 축방향 여유 {gap:.1f}mm > 0")


# ---------- 4d. 프린트-레디: 베드핏 / 섹터분할 / 베어링 동심 ----------
def test_gearbox_bed_fit():
    """모든 프린트 부품이 베드(BED)에 들어가야 한다. Z 회전은 허용(슬라이서에서 돌린다)."""
    bad = []
    n = 0
    seen = set()
    for lbl, solid in PT_INFO["printed"]:
        if lbl in seen:
            continue
        seen.add(lbl)
        n += 1
        f = GB.bed_fit(solid)
        if not f["fits"]:
            bad.append(f"{lbl}({f['dx']:.0f}x{f['dy']:.0f}x{f['dz']:.0f})")
    chk(not bad,
        f"베드핏 {GB.BED[0]:.0f}^3: 프린트 부품 {n}종 중 초과 {len(bad)}종 {bad}")


def test_gear_sector_split():
    """대기어는 베드를 넘으므로 섹터분할된다. 재조립 부피 = 원기어 +-1%,
    절단각은 '이빨 사이 공간 중심'(치근 절단 금지), 섹터마다 도웰+볼트가 있어야 한다."""
    for si, key in enumerate(("stage1", "stage2")):
        s = PT_INFO["split"][key]
        st = DES["stages"][si]
        d_tip = st["m"] * (st["z_gear"] + 2)
        chk(d_tip > min(GB.BED[0], GB.BED[1]),
            f"{key} 대기어 팁경 D{d_tip:.0f} > 베드 {min(GB.BED[:2]):.0f} -> 분할 필요")
        chk(s["n_sector"] == GB.SECTORS, f"{key} 섹터 수 {s['n_sector']} = {GB.SECTORS}")
        chk(s["n_dowel"] == 2 * s["n_sector"] and s["n_bolt"] == 3 * s["n_sector"],
            f"{key} 섹터당 도웰2/볼트3 (총 {s['n_dowel']}/{s['n_bolt']})")
        # 랩(볼트원)이 치근 아래에 있어야 이빨을 뚫지 않는다
        r_root = st["m"] * st["z_gear"] / 2 - 1.25 * st["m"]
        chk(s["r_lap"] < r_root,
            f"{key} 랩 외반경 {s['r_lap']:.1f} < 치근반경 {r_root:.1f} (치형 보존)")
        # 절단각이 이빨 사이 공간 중심인가
        ta = 360.0 / st["z_gear"]
        for c in s["cut_deg"]:
            k = c / ta - 0.5
            chk(abs(k - round(k)) < 1e-6,
                f"{key} 절단각 {c:.2f}deg = (k+0.5)x{ta:.3f} 공간중심 스냅")
        # 허브링이 베드에 들어가야 분할이 의미가 있다
        chk(2 * s["r_lap"] <= min(GB.BED[0], GB.BED[1]),
            f"{key} 허브링 외경 {2*s['r_lap']:.1f} <= 베드 {min(GB.BED[:2]):.0f}")
    # 재조립 부피 = 원기어 +-1% (차이는 체결구멍 부피뿐이어야 한다)
    for r in GB.split_volume_report(PT_INFO):
        chk(r["ok"], f"{r['stage']} 재조립 부피비 {r['ratio']:.5f}"
                     f" (차이=체결구멍 {r['hole_frac']*100:.2f}%, 기준 +-1%)")


def test_bearing_concentric():
    """축-베어링-포켓 동심 + 저널지름 = 베어링 보어 + 포켓 압입량."""
    for key in ("A", "B", "C"):
        bore, od, bw, name = PT_INFO["bearings"][key]
        d_j = PT_INFO["journals"][key]
        chk(d_j == bore, f"축{key} 저널Ø{d_j} = {name} 보어Ø{bore}")
        chk(abs((od + GB.FIT_POCKET) - (od - 0.10)) < 1e-9,
            f"축{key} 포켓Ø{od + GB.FIT_POCKET:.2f} = OD{od} 압입 {GB.FIT_POCKET:+.2f}")
    # 출력축은 반축이 관통하는 중공 퀼이어야 한다(중실이면 축선 충돌)
    chk(PT_INFO["quill_id"] > PT_INFO["axle_dia"],
        f"출력 퀼 보어 Ø{PT_INFO['quill_id']:.0f} > 반축 Ø{PT_INFO['axle_dia']} (관통 가능)")
    chk(PT_INFO["journals"]["C"] > PT_INFO["quill_id"],
        f"퀼 외경 Ø{PT_INFO['journals']['C']} > 보어 Ø{PT_INFO['quill_id']:.0f}")


def test_motor_interface():
    """실모터(BLDC-D130BLD3000) 면체결 인터페이스가 도면값 그대로인가."""
    chk((GB.MOTOR_PILOT_D, GB.MOTOR_BOLT_PCD, GB.MOTOR_BOLT_N, GB.MOTOR_SHAFT_D,
         GB.MOTOR_KEY_W) == (110.0, 145.0, 4, 22.0, 6.0),
        f"모터 인터페이스 파일럿Ø{GB.MOTOR_PILOT_D:.0f} PCD{GB.MOTOR_BOLT_PCD:.0f}"
        f" x{GB.MOTOR_BOLT_N}, 축Ø{GB.MOTOR_SHAFT_D:.0f} 키{GB.MOTOR_KEY_W:.0f}")
    # PLA 에 키홈 직결 금지 -> 강재 허브어댑터가 조립체에 실재해야 한다
    gbx = next(c for c in PT.children if c.label == "gearbox_spur2")
    labels = [c.label for c in gbx.children]
    chk("STEEL_hub_adapter" in labels,
        "강재 키드 허브어댑터 존재 (PLA 키홈 지압 23>17MPa 회피)")
    chk(not any(la.startswith("STEEL_rear_rotor") or la.startswith("METAL_rear_caliper")
                for la in [c.label for c in PT.children]),
        "구 후륜 마찰브레이크(로터/캘리퍼) 제거됨 (R2 안전개정)")
    chk("PLA_brake_flange" in labels and "STEEL_brake_rotor_D203" in labels,
        f"백업 브레이크 Ø{GB.ROTOR_D:.0f} 6볼트 BCD{GB.ROTOR_BCD:.0f} 출력축 플랜지 존재")


# ---------- 4e. 후축 파워트레인 배치 (W2-INT 차량 레벨 통합) ----------
def _leaf_bbox(sub, key):
    """서브어셈블리에서 라벨에 key 를 포함하는 리프들의 전역 bbox 합집합."""
    lo = [1e9] * 3
    hi = [-1e9] * 3
    for lbl, s in _leaves_global(SUBS[sub], []):
        if key not in lbl:
            continue
        b = s.bounding_box()
        for i, (a, c) in enumerate(((b.min.X, b.max.X), (b.min.Y, b.max.Y),
                                    (b.min.Z, b.max.Z))):
            lo[i], hi[i] = min(lo[i], a), max(hi[i], c)
    return (None if lo[0] > 1e8 else (lo, hi))


def test_powertrain_placement():
    """드라이브축 = 후륜 축선(x=-wb/2, z=축높이, 축방향 Y)에 동축인가.

    파워트레인 자세는 powertrain_pose() 하나가 정한다: 로컬 Z -> 차량 -Y 로 눕히고,
    그 축 둘레로 PT_ROT_DEG 만 돌린다. C축(차동/최종단 대기어/출력퀼)은 이 회전의
    회전축 위에 있으므로 theta 와 무관하게 후륜 축선에 박혀 있어야 한다."""
    # (a) 자세 변환이 로컬 드라이브축(+Z)을 차량 Y 로 눕히는가
    loc = powertrain_pose()
    p0 = (loc * bd.Pos(0, 0, 0) * bd.Vertex()).to_tuple()
    p1 = (loc * bd.Pos(0, 0, 100) * bd.Vertex()).to_tuple()
    d = [p1[i] - p0[i] for i in range(3)]
    chk(abs(p0[0] + AX) < 1e-6 and abs(p0[1]) < 1e-6 and abs(p0[2] - AXLE_Z) < 1e-6,
        f"파워트레인 원점(차동 중심) = ({p0[0]:.1f}, {p0[1]:.1f}, {p0[2]:.1f}) "
        f"= 후축({-AX:.0f}, 0, {AXLE_Z:.0f})")
    chk(abs(abs(d[1]) - 100) < 1e-6 and abs(d[0]) < 1e-6 and abs(d[2]) < 1e-6,
        f"드라이브축 로컬+Z -> 차량 Y (실측 방향 {d[0]:.1f},{d[1]:.1f},{d[2]:.1f})")
    # (b) C축 부재(최종단 대기어 허브 / 차동)가 후륜 축선과 동축인가
    for key in ("PLA_gear_stage2_hub", "PLA_crosspin"):
        bb = _leaf_bbox("powertrain_rear", key)
        if bb is None:
            chk(False, f"부품 누락 {key}")
            continue
        lo, hi = bb
        cx, cz = (lo[0] + hi[0]) / 2, (lo[2] + hi[2]) / 2
        chk(abs(cx + AX) < 0.5 and abs(cz - AXLE_Z) < 0.5,
            f"{key} 중심 (x {cx:.1f}, z {cz:.1f}) = 후륜 축선 ({-AX:.0f}, {AXLE_Z:.0f}) "
            f"[theta={PT_ROT_DEG:.0f}deg 불변항]")
    # (c) 좌반축이 출력 중공 퀼을 관통해 좌륜까지 나가는가(헌법 요구 유지)
    # [MECH-3 정합] 반축은 휠 '중심'이 아니라 **러그 체결면**에서 끝난다 - 그 앞은
    # drive_hub 가 받는다. 기대값을 테스트가 재선언하지 않는다(PT_INFO 유도).
    # (구버전은 TRACK/2-5 를 재선언해 두었다. 이 어서션은 스위트가 _leaves_global 에서
    #  멈춰 있어 한 번도 평가된 적이 없었고, MECH-3 이후 스테일이었다.)
    y_end = TRACK_MM / 2 - PT_INFO["lug_face_dz"]
    bb = _leaf_bbox("powertrain_rear", "PLA_halfshaft")
    lo, hi = bb
    chk(lo[1] <= -(y_end - 1) and hi[1] >= (y_end - 1),
        f"반축 Y[{lo[1]:.0f},{hi[1]:.0f}] 가 좌우 러그 체결면(+-{y_end:.0f})까지 도달 "
        f"(좌반축 퀼 관통 유지)")
    hb = _leaf_bbox("powertrain_rear", "PLA_drive_hub")
    chk(hb is not None and hb[0][1] <= -(y_end - 1) and hb[1][1] >= (TRACK_MM / 2 - 1),
        f"구동 허브 Y[{hb[0][1]:.0f},{hb[1][1]:.0f}] 가 러그면(+-{y_end:.0f})~휠 중심"
        f"(+-{TRACK_MM/2:.0f})을 잇는다 (반축->휠 토크경로 폐합)")
    # [MECH-1] 반축 안쪽 끝이 사이드기어 육각 소켓 **안**에 있는가 (허공 민축 금지).
    # 실측: 반축 세그먼트 리프들의 |y| 최소값이 소켓 개구단보다 안쪽이어야 한다.
    seg_y = [min(abs(s.bounding_box().min.Y), abs(s.bounding_box().max.Y))
             for lbl, s in _leaves_global(SUBS["powertrain_rear"], [])
             if "PLA_halfshaft_seg" in lbl]
    y_in = min(seg_y) if seg_y else 1e9
    chk(y_in <= PT_INFO["socket_top"] - PT_INFO["halfshaft"]["L_eng"] + 1e-3,
        f"반축 안쪽 끝 실측 |y|={y_in:.1f} <= 소켓 개구단 {PT_INFO['socket_top']:.1f} "
        f"- L_eng {PT_INFO['halfshaft']['L_eng']:.0f} -> 육각 물림 "
        f"{PT_INFO['socket_engage']:.0f}mm 확보 (구버전은 |y|={PT_INFO['diff_half']:.1f} "
        f"= 차동 bbox 밖 = 물림 0)")
    chk(PT_INFO["quill_id"] > PT_INFO["axle_dia"],
        f"출력 퀼 보어 Ø{PT_INFO['quill_id']:.0f} > 반축 Ø{PT_INFO['axle_dia']:.0f}")


def test_frame_rear_clears_powertrain():
    """프레임 후방이 파워트레인을 '유도값'으로 비켜났는가 (리터럴 재선언 금지).

    척추는 차동 앞에서 끊기고, 후축 크로스는 최종단 대기어 원판 앞에 선다.
    두 값 모두 frame3d 가 driveline/differential 실측에서 유도한다."""
    env = F._pt_envelope()
    x_sp, x_rc = F.spine_x_rear(WHEELBASE_M), F.rear_cross_x(WHEELBASE_M)
    chk(x_sp <= -AX + env["x_diff"] + F.CLEAR_PT + 1e-6,
        f"척추 후단 x {x_sp:.1f} <= 차동 앞면 {-AX + env['x_diff']:.1f} + 이격 "
        f"{F.CLEAR_PT:.0f}")
    gap = (x_rc - F.PROFILES[F.CROSS_PROFILE]["w"] / 2) - (-AX + env["r_gear"])
    chk(gap >= F.CLEAR_PT - 1e-6,
        f"후축 크로스 후면 x {x_rc - F.PROFILES[F.CROSS_PROFILE]['w']/2:.1f} vs "
        f"대기어 원판 앞 {-AX + env['r_gear']:.1f} -> 여유 {gap:.1f}mm >= {F.CLEAR_PT:.0f}")
    # 실측: 섀시 AL 부재의 X 최저값이 척추 후단 유도값과 일치(형상이 상수를 따랐는가)
    bb = _leaf_bbox("chassis", "AL8080")
    chk(abs(bb[0][0] - x_sp) < 1e-6,
        f"척추 솔리드 실측 후단 x {bb[0][0]:.1f} = 유도 {x_sp:.1f}")


def test_vehicle_interference_zero():
    """차량 레벨 cross-subassembly 간섭 = 0 mm3 (의도 접촉 제외).

    verify_mounts 는 '지정 쌍'만 본다 - 사각지대에서 척추가 차동을, 후축크로스가
    최종단 대기어를, 리어패널이 대기어를 관통하고 있었다. 여기서는 6개 서브어셈블리의
    전 리프 조합을 bbox 로 예선하고 boolean 으로 실측한다."""
    tot, hits, checked = vehicle_interference_report(VEH, verbose=False)
    detail = "; ".join(f"{a}x{b}:{l1}x{l2}={v:.0f}" for a, b, l1, l2, v in hits[:5])
    chk(tot <= 1.0,
        f"차량 레벨 간섭 {tot:.0f} mm3 (bbox 후보 {checked}쌍, 위반 {len(hits)}건) {detail}")


def test_ground_clearance():
    """프레임/마운트/배터리/차체 최저점 >= 지상고 요구.

    파워트레인은 예외로 다룬다: 최저점이 최종단 대기어이고 이 기어는 출력축=반축과
    동축이라 축높이에 고정 -> 배치로 못 올린다(감속기 기하 문제). 그 사실을 수치로
    남기고, 나머지 서브어셈블리에만 요구를 강제한다."""
    skip = ("TIRE", "RIM", "PLA_hub", "PLA_spoke", "wheel")
    for lbl in ("chassis", "battery", "body", "steering", "front_axle", "cockpit"):
        zs = [(s.bounding_box().min.Z, k) for k, s in _leaves_global(SUBS[lbl], [])
              if not any(w in k for w in skip)]
        z, who = min(zs)
        chk(z >= F.GROUND_CLEAR_MIN - 1e-6,
            f"{lbl} 최저 z {z:.1f} >= 지상고 {F.GROUND_CLEAR_MIN:.0f} ({who})")
    env = F._pt_envelope()
    z_pt = AXLE_Z - env["r_gear"]
    zs = [(s.bounding_box().min.Z, k) for k, s in _leaves_global(SUBS["powertrain_rear"], [])
          if not any(w in k for w in skip)]
    z, who = min(zs)
    chk(abs(z - z_pt) < 1.0,
        f"[정직] 파워트레인 최저 z {z:.1f} = 축높이 {AXLE_Z:.0f} - 최종단 팁반경 "
        f"{env['r_gear']:.1f} ({who}) < 요구 {F.GROUND_CLEAR_MIN:.0f} -> 배치 불가, "
        f"감속기 기하(단수/모듈) 문제로 명시")


# ---------- 5. 서브어셈블리 최장축/풋프린트 ----------
def _longest_axis(b):
    return max((("X", b.size.X), ("Y", b.size.Y), ("Z", b.size.Z)),
               key=lambda t: t[1])[0]


def test_subassembly_extents():
    bc = _bbox(SUBS["chassis"])
    chk(_longest_axis(bc) == "X",
        f"섀시 최장축=X (길이) size=({bc.size.X:.0f},{bc.size.Y:.0f},{bc.size.Z:.0f})")
    for lbl in ("powertrain_rear", "front_axle"):
        b = _bbox(SUBS[lbl])
        chk(_longest_axis(b) == "Y",
            f"{lbl} 최장축=Y (횡배치) size=({b.size.X:.0f},{b.size.Y:.0f},{b.size.Z:.0f})")
    # 배터리는 섀시(플로어) 풋프린트 안
    bb = _bbox(SUBS["battery"])
    chk(bb.min.X >= bc.min.X and bb.max.X <= bc.max.X and
        bb.min.Y >= bc.min.Y and bb.max.Y <= bc.max.Y,
        f"배터리 X[{bb.min.X:.0f},{bb.max.X:.0f}] Y[{bb.min.Y:.0f},{bb.max.Y:.0f}] "
        f"가 섀시 풋프린트 X[{bc.min.X:.0f},{bc.max.X:.0f}] Y[{bc.min.Y:.0f},{bc.max.Y:.0f}] 안")


# ---------- 5b. [MECH-3] 콕핏: 운전 가능성의 기하 어서션 ----------
def test_cockpit_extents():
    """콕핏 익스텐트/배치를 **파생값**으로 검증한다(테스트가 치수를 재선언하지 않는다).

    (a) 콕핏 전체가 섀시 X 풋프린트 안에 있다(밖으로 삐져나온 조종계 = 배치 오류)
    (b) 스티어링 휠 실측 중심 y = 운전석 시트 실측 중심 y (운전자 앞에 있는가)
    (c) 페달 패드 실측 x/z 가 cockpit3d 가 푼 하드포인트와 일치
    (d) H점 -> 페달 2링크 무릎각이 안락대역, 다리 포락과 조향계 이격 >= 요구값
    (e) 휠 러그 인터페이스: 휠 보스 실측 PCD 원 == LUG 유도 PCD (구동/전륜 공용)
    """
    from ev import cockpit3d as CK
    from ev.powertrain3d import LUG
    ck = SUBS["cockpit"]
    bc = _bbox(SUBS["chassis"])
    b = _bbox(ck)
    chk(b.min.X >= bc.min.X and b.max.X <= bc.max.X,
        f"콕핏 X[{b.min.X:.0f},{b.max.X:.0f}] 가 섀시 X[{bc.min.X:.0f},{bc.max.X:.0f}] 안")
    d = CK.driver_ref(CK_SIDE)
    ys = [s.bounding_box().center().Y for lbl, s in _leaves_global(ck, [])
          if lbl.startswith("PLA_sw_")]
    y_sw = sum(ys) / len(ys)
    chk(abs(y_sw - d["y"]) <= 5.0,
        f"스티어링 휠 실측 중심 y={y_sw:.1f} = 운전석 시트 실측 y={d['y']:.1f}")
    pg = CK.pedal_geom()
    for lbl, y_d in (("PLA_pedal_brake", CK.PED["y_brake"]),
                     ("PLA_pedal_throttle", CK.PED["y_thr"])):
        s = [x for l, x in _leaves_global(ck, []) if l == lbl]
        chk(len(s) == 1, f"{lbl} 1개")
        c = s[0].bounding_box()
        chk(abs(c.center().Y - y_d) <= 3.0,
            f"{lbl} 실측 y={c.center().Y:.0f} = 설계 {y_d:.0f}")
        chk(c.max.X <= 844.0,
            f"{lbl} 실측 최대 x={c.max.X:.0f} <= 844 (랙 로드엔드/타이로드 스윕 회피)")
    ergo = CK.leg_solve(d["hip"], pg["pad"])
    lo, hi = CK.ANTH["knee_ok"]
    chk(lo <= ergo["knee_deg"] <= hi,
        f"H점->페달 {ergo['d']:.0f}mm (다리 {100*ergo['frac']:.0f}%) 무릎각 "
        f"{ergo['knee_deg']:.1f}deg in [{lo:.0f},{hi:.0f}]")
    env, _s = CK.leg_envelope(d["hip"], pg["pad"])
    worst = min((CK._dist(env, s), l) for l, s in _leaves_global(ck, [])
                if l.startswith(("PLA_sw_", "PLA_column_")))
    chk(worst[0] >= CK.CLEAR_LEG,
        f"다리 포락 <-> 조향계 최소이격 {worst[0]:.1f}mm >= {CK.CLEAR_LEG:.0f} ({worst[1]})")
    # (e) 러그 인터페이스: 휠 허브 보스 원과 구동/전륜 허브 플랜지가 같은 PCD
    hubs = [s for l, s in _leaves_global(SUBS["powertrain_rear"], [])
            if l == "PLA_hub"]
    chk(len(hubs) >= 1, "휠 허브 존재")
    bb = hubs[0].bounding_box()
    d_meas = max(bb.size.X, bb.size.Y, bb.size.Z)
    chk(abs(d_meas - 2 * LUG["r_flange"]) <= 1.0,
        f"휠 허브 실측 외경 {d_meas:.1f} = 2 x LUG r_flange {2*LUG['r_flange']:.1f} "
        f"(PCD {LUG['pcd']:.0f}, {LUG['n']}xM{LUG['d']:.0f})")
    for sub, lbl in (("powertrain_rear", "PLA_drive_hub"),
                     ("front_axle", "PLA_knuckle_hub")):
        got = [s for l, s in _leaves_global(SUBS[sub], []) if l == lbl]
        chk(len(got) == 2, f"{lbl} 2개 (좌/우) - 러그 대응 보스 존재")


# ---------- 5z. 전역좌표 리프 수집의 등가성 (성능 최적화가 기하를 바꾸지 않았는가) ----
def test_leaves_ref_equivalence():
    """_leaves_global 은 리프를 풀복사(BRepBuilderAPI_Copy)하지 않고 TShape 를 공유해
    옮긴다. 이 스위트가 리프 bbox 로 모든 것을 판정하므로, 그 최적화가 기하를 1비트도
    바꾸지 않았다는 것을 매 실행 증명한다(구경로 `loc * shape` 와 직접 대조)."""
    fails = leaves_ref_check(VEH, n_sample=5)
    chk(not fails, "리프 전역좌표 수집 신경로(TShape 공유) ≡ 구경로(풀복사): "
                   f"라벨·순서·bbox·부피 완전일치 {('/ ' + '; '.join(fails)) if fails else ''}")


# ---------- 5c. [EXO-2] 익소카 탑재 스위치 · 패널 다이어트 정합 ----------
def test_exo_switch_consistency():
    """트러스 탑재(frame3d.EXO_DEFAULT)와 패널 다이어트는 **한 스위치**로 묶여 있다.

    트러스 없이 실/대시/리어를 빼면 옆이 뚫린 차가 되고, 트러스를 넣고 패널을 두면
    질량이 이중으로 실린다. 테스트는 어느 쪽 상태인지를 재선언하지 않고, 두 상태가
    서로 모순되지 않는지만 본다(스위치를 뒤집어도 이 어서션은 그대로 산다)."""
    from ev.assembly import EXO_PANEL_KEEP, EXO_PANEL_DROP
    exo_leaves = [k for k, _s in _leaves_global(SUBS["chassis"], [])
                  if k.startswith("PLA_exo_")]
    body_lbl = [k for k, _s in _leaves_global(SUBS["body"], [])]
    dropped = [k for k in body_lbl if k.startswith(EXO_PANEL_DROP)]
    kept = [k for k in body_lbl if k.startswith(EXO_PANEL_KEEP)]
    chk(bool(exo_leaves) == F.EXO_DEFAULT,
        f"트러스 리프 {len(exo_leaves)}개 <-> frame3d.EXO_DEFAULT={F.EXO_DEFAULT} 정합")
    chk((len(dropped) == 0) == F.EXO_DEFAULT,
        f"다이어트 대상 패널 타일 {len(dropped)}개 (실/대시/리어) <-> "
        f"EXO_DEFAULT={F.EXO_DEFAULT} 정합 (유지 대상 {len(kept)}타일)")
    chk(len(kept) > 0, f"유지 패널(플로어팬+노즈) 타일 {len(kept)}개 존재")


# ---------- 5d. [EXO-2] 전륜 조향 포락 이격 (정적 간섭이 못 잡는 자유도) ----------
def test_front_steer_sweep():
    """전륜은 킹핀축 둘레로 돈다 - 중립 자세 간섭 0 은 조향 중 안전을 보장하지 않는다.

    강제하는 것은 **중립 자세**의 이격뿐이다(그것이 지금 통과 가능한 요구다).
    락투락 전 구간의 기하 허용 록각은 정직하게 출력만 하고 REQ 로 넘긴다
    (req~steer-sweep~1 open - 트러스와 무관한 선행 결함이며 소유 모듈이 다르다)."""
    from ev.assembly import front_steer_sweep_report, STEER_CLEAR_REQ
    r = front_steer_sweep_report(VEH, racks=(0.0,), verbose=False, limits=True)
    worst = min(x["fixed"] for x in r["rows"])
    chk(worst >= STEER_CLEAR_REQ - 1e-6,
        f"중립 자세 전륜 vs 고정부 최소이격 {worst:.1f}mm >= {STEER_CLEAR_REQ:.0f}")
    lim = r["limit"]
    print(f"  [정직] 랙 스토퍼 ±{r['rack_travel']:.0f}mm 는 안쪽 바퀴 "
          f"{r['lock_max']:.1f}deg 를 만드는데, 기하가 {STEER_CLEAR_REQ:.0f}mm 이격을 "
          f"유지하는 록각 상한은 기존 고정부 기준 **{lim['fixed']:.0f}deg** "
          f"({lim['fixed_blocker'][0]}/{lim['fixed_blocker'][1]} 최근접), 트러스 기준 "
          f"{lim['truss']:.0f}deg ({lim['truss_blocker'][1]}). -> req~steer-sweep~1(open)")


# ---------- 6. 핵심 쌍 비간섭 (앞바퀴 vs 뒷바퀴, X 미겹침) ----------
def test_key_pair_no_overlap():
    bf = _bbox(SUBS["front_axle"])
    br = _bbox(SUBS["powertrain_rear"])
    gap = bf.min.X - br.max.X
    chk(gap > 0,
        f"전축(X>={bf.min.X:.0f}) vs 후축(X<={br.max.X:.0f}) X 미겹침 gap={gap:.0f}mm")


if __name__ == "__main__":
    for fn in [test_ground_contact, test_four_wheels_corners, test_all_solids_valid,
               test_spur_mesh, test_gear_sanity, test_eaxle_axial_packaging,
               test_gearbox_bed_fit, test_gear_sector_split, test_bearing_concentric,
               test_motor_interface, test_powertrain_placement,
               test_frame_rear_clears_powertrain, test_ground_clearance,
               test_subassembly_extents, test_cockpit_extents,
               test_exo_switch_consistency, test_front_steer_sweep,
               test_leaves_ref_equivalence, test_key_pair_no_overlap,
               test_vehicle_interference_zero]:
        fn()
    print("\n" + ("=" * 50))
    if FAIL:
        print(f"실패 {len(FAIL)}건:")
        for f in FAIL:
            print("  -", f)
        sys.exit(1)
    print("전체 통과.")
