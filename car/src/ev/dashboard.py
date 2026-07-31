"""EV 설계 대시보드 생성기 -> 자족 HTML (car/outputs/ev_dashboard.html).

vehicle/driveline 공식 결과 + 다이어그램 PNG(base64 임베드)로 설계 요약 리포트 생성.
입력(모터토크 등) 바꿔 재실행하면 대시보드가 그대로 갱신된다.

★ DEPRECATED (2026-07-31) — **납품 사이트는 onepager.py 다.**
  이 파일은 그 이전 세대의 단일 HTML 대시보드로, regen.py 파이프라인에도 등록되어
  있지 않다(= 자동 재생성·신선도 검사 대상이 아니다). onepager 가 같은 내용을
  스펙시트·BOM·VALIDATION·렌더 매니페스트까지 묶어 대체한다.
  삭제하지 않는 이유는 회귀/비교용 스냅샷이기 때문이며, **신규 작업은 onepager 에
  하라.** 여기서는 구동계 스키마 변경(유성 -> 스퍼 2단)에 맞춘 **최소 수리**만 했다:
  design() 반환이 spur_stages() dict 라 Zs/Zp/Zr/m_planet 키가 더는 없다(KeyError).
"""
import base64, io, contextlib, os, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from ev import vehicle as veh
from ev import driveline_pla as dl

OUT = "car/outputs"


def img_b64(path):
    p = Path(path)
    if not p.exists():
        return ""
    return "data:image/png;base64," + base64.b64encode(p.read_bytes()).decode()


def build(motor_torque=20.0, motor_rpm=3000.0):
    v = veh.Vehicle(motor_torque_Nm=motor_torque, motor_rpm=motor_rpm)
    with contextlib.redirect_stdout(io.StringIO()):
        rep = veh.design_report(v)
        dd = dl.design(motor_torque, motor_rpm)   # 기본 경로 = 스퍼 2단(_report_spur)
    m, rl, br, st, bat, mb = (rep["mass"], rep["roadload"], rep["brakes"],
                              rep["steering"], rep["battery"], rep["mass"])

    def card(title, rows):
        r = "".join(f"<tr><td>{k}</td><td class='n'>{val}</td></tr>" for k, val in rows)
        return f"<section class='card'><h2>{title}</h2><table>{r}</table></section>"

    total = mb["total_with_driver"]
    powertrain = card("파워트레인", [
        ("순항 파워", f"{rl['P_cruise_kW']:.2f} kW"),
        ("15% 등판 파워", f"{rl['P_grade_kW']:.2f} kW"),
        ("바퀴 수요토크", f"{rl['T_demand_axle']:.0f} N·m"),
        ("트랙션 한계", f"{rl['T_traction_axle']:.0f} N·m"),
        ("총 감속비", f"{rl['i_total']:.2f} : 1"),
    ])
    stg = dd["stages"]                       # spur_stages() dict 리스트
    teeth = " / ".join(f"{s['z_pinion']}T→{s['z_gear']}T" for s in stg)
    mods = " / ".join(f"m{s['m']:.1f}" for s in stg)
    drivetrain = card("구동계 (PLA 스퍼 2단 헤링본)", [
        ("단별 잇수", teeth),
        ("단별 모듈", mods),
        ("차동 공통모듈", f"m{dd['m_diff']:.2f} (베벨 {dd['Z_side']}/{dd['Z_spider']}T)"),
        ("실 감속비", f"{dd['i_act']:.3f} : 1"),
        ("설계토크 지배", dd["torque_governed_by"]),
        ("바퀴 총/개별 토크", f"{dd['T_out']:.0f} / {dd['T_wheel']:.0f} N·m"),
    ])
    brakes = card("제동 (회생 주제동 + 기계식 백업)", [
        ("요구 감속(참조)", f"{br['decel_g']:.1f} g"),
        ("정지거리(40km/h)", f"{br['stop_dist_m']:.1f} m"),
        ("앞바퀴 요구토크", f"{br['T_front_wheel']:.0f} N·m"),
        ("뒤바퀴 요구토크", f"{br['T_rear_wheel']:.0f} N·m"),
    ])
    steering = card("조향 (애커먼)", [
        ("휠베이스 / 트랙", f"{st['wheelbase_m']:.2f} / {st['track_m']:.2f} m"),
        ("안쪽 / 바깥 조향각", f"{st['inner_deg']:.0f}° / {st['outer_deg']:.0f}°"),
        ("회전반경", f"{st['turn_radius_m']:.1f} m"),
    ])
    battery = card(f"배터리 ({bat['V_sys']:.0f}V 산정치)", [
        ("팩 에너지", f"{bat['pack_kWh']:.1f} kWh"),
        ("용량", f"{bat['Ah']:.0f} Ah"),
        ("LFP 질량", f"{bat['mass_LFP_kg']:.0f} kg"),
        ("NMC 질량", f"{bat['mass_NMC_kg']:.0f} kg"),
    ])
    mass = card("중량 (바텀업)", [
        ("프레임(Al)", f"{m['frame']:.0f} kg"),
        ("배터리", f"{m['battery']:.0f} kg"),
        ("휠×4 / 모터 / 구동", f"{m['wheels']:.0f} / {m['motor']:.0f} / {m['driveline']:.0f} kg"),
        ("서스·조향·제동", f"{m['susp_steer_brake']:.0f} kg"),
        ("공차 / 총(운전자+)", f"{m['curb']:.0f} / {total:.0f} kg"),
    ])

    powertrain_img = img_b64(f"{OUT}/powertrain_render.png")
    wheel_img = img_b64(f"{OUT}/wheel_render.png")
    diff_img = img_b64(f"{OUT}/differential_3d.png")

    def figure(src, cap):
        return f"<figure><img src='{src}' alt='{cap}'><figcaption>{cap}</figcaption></figure>" if src else ""

    html = f"""<!doctype html><html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>DIY 전기 마이크로카 설계 대시보드</title>
<style>
:root{{--bg:#0e1a2b;--panel:#15243a;--ink:#e8f0f8;--mut:#8aa0b6;--line:#263a55;--acc:#f5a623;}}
@media(prefers-color-scheme:light){{:root{{--bg:#eef1f5;--panel:#fff;--ink:#16283a;--mut:#5a6b7a;--line:#d3dde5;--acc:#c8791a;}}}}
*{{box-sizing:border-box}}body{{margin:0;background:var(--bg);color:var(--ink);
font-family:system-ui,"Malgun Gothic",sans-serif;line-height:1.5}}
.wrap{{max-width:1000px;margin:0 auto;padding:28px 18px 60px}}
h1{{font-size:26px;margin:0 0 2px}}.sub{{color:var(--mut);margin:0 0 20px}}
.grid{{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:14px}}
.card{{background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:14px 16px}}
.card h2{{font-size:14px;margin:0 0 8px;color:var(--acc);letter-spacing:.02em}}
table{{width:100%;border-collapse:collapse;font-size:14px}}
td{{padding:4px 0;border-bottom:1px solid var(--line)}}td.n{{text-align:right;font-variant-numeric:tabular-nums;font-weight:600}}
figure{{margin:0;background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:10px}}
figure img{{width:100%;height:auto;border-radius:6px}}figcaption{{color:var(--mut);font-size:13px;text-align:center;margin-top:6px}}
.figs{{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:14px;margin-top:14px}}
.note{{color:var(--mut);font-size:13px;margin-top:20px;border-top:1px solid var(--line);padding-top:14px}}
.mono{{font-family:ui-monospace,Consolas,monospace}}
</style></head><body><div class="wrap">
<h1>DIY 전기 마이크로카 — 설계 대시보드</h1>
<p class="sub">L{v.length_m}×W{v.width_m}m · {v.n_seat}인 · 목표 {v.top_kmh:.0f}km/h · 입력 모터 {motor_torque:.0f} N·m@{v.motor_rpm:.0f}rpm · <span class="mono">공식 산출</span></p>
<div class="grid">{powertrain}{drivetrain}{brakes}{steering}{battery}{mass}</div>
<div class="figs">{figure(powertrain_img,'스퍼 2단 e-액슬 파워트레인')}{figure(wheel_img,'벌집 비공기압 휠')}{figure(diff_img,'차동기어 원리')}</div>
<p class="note"><b>DEPRECATED</b>: 납품 산출물은 <code>car/src/ev/onepager.py</code> 가 만든다. 이 대시보드는 구세대 스냅샷(regen 파이프라인 미등록). <b>재료</b>: Al8080 프레임 제외 전부 PLA/TPU. <b>정직</b>: 프린트 기어·차동·CV는 실측 25~35% 강도(연속주행 한계) → 저속·단발 검증용, 구동토크는 컨트롤러 전류제한 권장.</p>
</div></body></html>"""
    os.makedirs(OUT, exist_ok=True)
    Path(f"{OUT}/ev_dashboard.html").write_text(html, encoding="utf-8")
    print(f"generated {OUT}/ev_dashboard.html")


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--motor-torque", type=float, default=20.0)
    ap.add_argument("--motor-rpm", type=float, default=3000.0)
    a = ap.parse_args()
    build(a.motor_torque, a.motor_rpm)
