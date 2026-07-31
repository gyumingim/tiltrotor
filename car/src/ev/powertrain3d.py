"""파워트레인 3D (build123d) -> STEP.  [W2B 재작성: 유성 코액셜 -> 스퍼 평행축]

레이아웃 (헌법 결정3 + R2 개정):
  실모터 BLDC-D130BLD3000(48V 3kW, □130/L190, 축Ø22키6, 파일럿Ø110, PCD145 4-Ø9.5)
    -> **스퍼 2단 평행축 헤링본** 17T/43T x2 (i=6.398, m6.0/m8.0)  [gearbox_spur3d]
    -> 차동(직선베벨 24/16, m=derive()["m_diff"]=6.5, 백래시 0.45)
    -> 좌/우 반축 -> 바퀴.
  드라이브축 = 로컬 Z (차동 중심 z=0). 감속기 출력축 C 가 차동과 동심이고,
  중간축 B / 입력축 A 는 XY 평면에서 오프셋된다(평행축이므로 동심이 아니다 - 정상).

구버전과의 차이(왜 바뀌었나):
  - 유성 2단 코액셜은 헌법 결정3("유성 말고 스퍼")으로 폐기됐다. gears3d 의 유성 API 는
    회귀보존용으로 그대로 살아 있고(reducer="planetary"), 차량 조립체만 스퍼로 옮겼다.
  - **후륜 마찰 브레이크(로터x2+캘리퍼x2+브래킷) 삭제.** R2 안전개정에 따라
    백업·비상·주차 제동은 **출력축 1개**의 Ø203 디스크(COTS)로 대체됐다.
    (회생 단독 제동은 Kelly 매뉴얼 "regen is not a safe function" + 실산출 0.166g/38m
     때문에 폐기. 상세는 car/research/COTS_SELECTION.md §7.)
  - 좌측 반축의 '모터 관통 코액셜'도 없어졌다 - 평행축은 관통할 이유가 없다.

치수는 전부 driveline_pla.derive() (단일진실원천 B1). 이 파일은 배치만 한다.
검증: PYTHONIOENCODING=utf-8 .venv/Scripts/python.exe car/src/ev/powertrain3d.py --mesh-check
"""
from __future__ import annotations
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import build123d as bd
from ev import driveline_pla as D
from ev import gearbox_spur3d as GB

HERRINGBONE_3D = True    # 사이징의 HERRINGBONE=1.15 보너스와 기하를 일치시킨다(B2)


def motor(dia=None, length=None, bore=None):
    """[호환 래퍼] 실물 목업은 gearbox_spur3d.motor_mockup() 이 단일소스다.
    구시그니처(dia/length/bore)는 무시된다 - 실모터는 □130 각플랜지라 dia 가 없다."""
    return GB.motor_mockup()


def wheel(dia=450.0, width=150.0, bore=55.0, n_spoke=6):
    """실물형 비공기압 휠: 타이어 + 림 + 허니컴 스포크 + 허브. (변경 없음)"""
    R = dia / 2
    parts = []
    tire = bd.Cylinder(R, width) - bd.Cylinder(R - 42, width + 2)
    tire.label = "TIRE"
    parts.append(tire)
    rim = bd.Cylinder(R - 42, width * 0.72) - bd.Cylinder(R - 42 - 26, width)
    rim.label = "RIM_alloy"
    parts.append(rim)
    hub = bd.Cylinder(46, width * 0.72) - bd.Cylinder(bore / 2, width)
    hub.label = "PLA_hub"
    parts.append(hub)
    for i in range(n_spoke):                            # 스포크(허니컴 느낌 격벽)
        ang = math.radians(360 * i / n_spoke)
        r_mid = (R - 42 - 26 + 46) / 2
        sp = bd.Pos(r_mid * math.cos(ang), r_mid * math.sin(ang), 0) * \
            (bd.Rot(0, 0, math.degrees(ang)) * bd.Box(R - 42 - 26 - 46, 16, width * 0.5))
        sp.label = "PLA_spoke"
        parts.append(sp)
    g = bd.Compound(children=parts); g.label = "wheel"
    return g


def _stage_params(motor_torque=20.0, motor_rpm=3000.0, top_kmh=40.0, wheel_dia=450.0,
                  n_planet=5, n_stages=2):
    """[호환 래퍼] 유도는 driveline_pla.derive() 단일진실원천(B1)이 전담.
    **기본 경로가 스퍼로 바뀌었다** -> stages 원소는 spur_stages() dict
    (z_pinion/z_gear/m/width/a/backlash/T_pin/...). differential3d 는 m_diff 만 쓴다."""
    d = D.derive(motor_torque, motor_rpm, top_kmh, wheel_dia,
                 n_stages=n_stages, duty="continuous")
    return d["stages"], d["m_diff"]


def build_powertrain(motor_torque=20.0, wheel_dia=450.0, track_mm=1250.0, n_planet=5,
                     herringbone=HERRINGBONE_3D):
    """스퍼 2단 e-액슬. 반환 (Compound, info) — 계약 유지.

    n_planet 은 레거시 인자(스퍼에는 유성이 없다). derive() 로 흘려보내 호출부 호환만 유지.
    """
    des = D.derive(motor_torque, wheel_dia=wheel_dia, n_planet=n_planet,
                   n_stages=2, duty="continuous", reducer="spur")
    parts = []

    # --- 차동(베벨 맞물림). sides(X) -> Z축으로 회전 = 반축이 드라이브축 ---
    from ev.differential3d import build_differential
    diff = bd.Rot(0, 90, 0) * build_differential(m=des["m_diff"], z_side=des["Z_side"],
                                                 z_spider=des["Z_spider"],
                                                 n_spider=des["n_spider"])
    diff.label = "differential"
    parts.append(diff)
    # 축방향 반폭은 '실측'한다(추정 금지 — 구버전 상수 90mm 가 케이지 관통을 만들었다).
    diff_half = diff.bounding_box().max.Z + 6.0

    # --- 반축 지름(먼저 정해야 출력 퀼 보어를 뚫는다) ---
    half = track_mm / 2
    d_ax = GB.journal_for(next(s["dia"] for s in des["shafts"] if "액슬" in s["name"]))

    # --- 감속기: 출력측 플레이트 바깥면이 차동 앞에 오도록 -Z 로 쌓는다 ---
    # 브레이크 플랜지(out_face+24, 두께20)와 로터가 이 사이에 들어가므로 50mm 를 띄운다.
    # 출력축은 케이지 '실측' 면보다 8mm 앞에서 끝난다(관통 금지 - 구버전 상수화 교훈).
    # axle_bore_d: **좌측 반축이 출력축을 관통**한다 -> 중공 퀼 필수(실차 트랜스액슬).
    z_cage = -diff_half + 6.0                            # 케이지 좌측 실측면
    z_out_face = -(diff_half + 50.0)
    gbx, gi = GB.build_gearbox(des, herringbone=herringbone, z_out_face=z_out_face,
                               shaft_out_ext=(z_cage - 8.0) - z_out_face,
                               axle_bore_d=d_ax)
    gbx.label = "gearbox_spur2"
    parts.append(gbx)

    # --- 출력축 -> 차동 케이지 커플링 (축 끝 ~ 케이지 실측면 사이만 채운다) ---
    d_out = gi["journals"]["C"]
    z_shaft_end = gi["z"]["shaft_out_end"]
    L = max(z_cage - z_shaft_end, 4.0)
    coupl = bd.Pos(0, 0, (z_shaft_end + z_cage) / 2) * \
        (bd.Cylinder(d_out / 2 + 8.0, L) - bd.Cylinder(d_out / 2 - 6.0, L * 1.2))
    coupl.label = "PLA_output_coupling"
    parts.append(coupl)

    # --- 반축 + 허브 베어링. 좌측 반축은 중공 퀼 안을 관통해 좌륜으로 나간다 ---
    for s in (+1, -1):
        z0, z1 = s * diff_half, s * half
        ax = bd.Pos(0, 0, (z0 + z1) / 2) * bd.Cylinder(d_ax / 2, abs(z1 - z0))
        ax.label = f"PLA_halfshaft_{'R' if s > 0 else 'L'}"
        parts.append(ax)
        bg = GB.bearing_for(d_ax)
        bc = bd.Pos(0, 0, s * (half - 60)) * (bd.Cylinder(bg[1] / 2, bg[2]) -
                                              bd.Cylinder(bg[0] / 2, bg[2] * 1.2))
        bc.label = f"STEEL_bearing_{bg[3]}"
        parts.append(bc)

    # --- 바퀴 2 (반축 끝) ---
    for s in (+1, -1):
        wl = bd.Pos(0, 0, s * half) * wheel(wheel_dia, bore=d_ax)
        wl.label = f"wheel_{'R' if s > 0 else 'L'}"
        parts.append(wl)

    comp = bd.Compound(children=parts)
    comp.label = "powertrain_eaxle_spur"

    info = dict(
        reducer="spur",
        stages=[(s["m"], s["z_pinion"], s["z_gear"]) for s in des["stages"]],
        stage_detail=gi["stages"],
        m_diff=des["m_diff"], Z_side=des["Z_side"], Z_spider=des["Z_spider"],
        n_spider=des["n_spider"], backlash_diff=des["backlash_diff"],
        herringbone=herringbone, i_act=des["i_act"],
        max_gear_dia=des["max_gear_dia"], select_mode=des["select_mode"],
        torque_governed_by=des["torque_governed_by"],
        T_out=des["T_out"], T_wheel=des["T_wheel"],
        layout=gi["layout"], journals=gi["journals"], bearings=gi["bearings"],
        quill_id=gi["quill_id"],
        gearbox_z=gi["z"], split=gi["split"], printed=gi["printed"], cots=gi["cots"],
        gear_split_objs=gi["gear_split_objs"],
        brake_flange=dict(gi["brake"], coupling_len=round(L, 1)),
        diff_half=round(diff_half, 2), axle_dia=d_ax, track_mm=track_mm,
        n_planet=n_planet,                      # 레거시 키(스퍼에선 의미 없음)
    )
    return comp, info


def mesh_report(motor_torque=20.0, wheel_dia=450.0, herringbone=HERRINGBONE_3D):
    """조립된 파워트레인을 '숫자'로 검사 (사진 금지).
    (a) 스퍼 각 단 맞물림 간섭부피, (b) 차동 베벨(m6.5) 맞물림 간섭부피."""
    from ev.gears3d import spur_mesh_check
    from ev.differential3d import build_differential
    des = D.derive(motor_torque, wheel_dia=wheel_dia, n_stages=2, duty="continuous",
                   reducer="spur")
    spur = [spur_mesh_check(s["m"], s["z_pinion"], s["z_gear"], s["width"],
                            backlash=s["backlash"], herringbone=herringbone)
            for s in des["stages"]]
    dif = build_differential(m=des["m_diff"], z_side=des["Z_side"],
                             z_spider=des["Z_spider"], n_spider=des["n_spider"])
    k = {c.label: c for c in dif.children}
    drows = []
    for si in ("PLA_side_R", "PLA_side_L"):
        for sp in sorted(n for n in k if n.startswith("PLA_spider")):
            drows.append((si, sp, round((k[si] & k[sp]).volume, 4)))
    return des, spur, drows


if __name__ == "__main__":
    import os
    if "--mesh-check" in sys.argv:
        des, spur, drows = mesh_report()
        print(f"[맞물림 간섭검사] 스퍼 2단 헤링본={HERRINGBONE_3D}"
              f" i_act={des['i_act']:.4f} 지배={des['torque_governed_by']}")
        for si, r in enumerate(spur):
            print(f"  스퍼 단{si+1} m{r['m']} {r['zp']}/{r['zg']} b{r['width']:.0f}"
                  f" a{r['a']:.0f} j={r['backlash']:.2f}"
                  f" -> 간섭 {r['interference_mm3']:.4f} mm3"
                  f" (팁-뿌리여유 {r['tip_root_clear_mm']:.2f}mm, {r['build_s']}s)")
        print(f"  차동 베벨 m{des['m_diff']} {des['Z_side']}/{des['Z_spider']}"
              f" x{des['n_spider']} 백래시 {des['backlash_diff']:.2f}"
              f" -> 최대 간섭 {max(r[2] for r in drows):.4f} mm3")
        for a, b, v in drows:
            print(f"      {a} & {b} = {v:.4f} mm3")
        sys.exit(0)
    comp, info = build_powertrain()
    os.makedirs("car/outputs", exist_ok=True)
    bd.export_step(comp, "car/outputs/powertrain.step")
    print("info:", {k: v for k, v in info.items()
                    if k in ("reducer", "stages", "m_diff", "i_act", "brake_flange",
                             "diff_half", "axle_dia", "torque_governed_by")})
    print("solids:", len(comp.solids()), "vols>0:", all(x.volume > 0 for x in comp.solids()))
    print("-> car/outputs/powertrain.step")
