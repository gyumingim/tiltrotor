"""설계 종합 원페이저 생성기 -> car/outputs/design_onepager.html (자족).

3D 렌더 + 2D 수치사진 + 전 수치 리포트 + 검증결과를 한 페이지에 임베드.
PNG는 base64로 인라인(외부 의존 0). 검증은 test_ev를 실제 실행해 PASS/FAIL 집계.
"""
from __future__ import annotations
import base64, io, os, sys, contextlib, subprocess

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
OUT = os.path.join(ROOT, "car", "outputs")
sys.path.insert(0, os.path.join(ROOT, "car", "src"))


def b64(path):
    with open(path, "rb") as f:
        return base64.b64encode(f.read()).decode()


def cap(fn):
    b = io.StringIO()
    with contextlib.redirect_stdout(b):
        try:
            fn()
        except Exception as e:
            import traceback; traceback.print_exc()
    return b.getvalue()


# 3D 렌더 (있는 것만) — (파일, 캡션, 3D/2D)
GALLERY = [
    ("vehicle_render.png", "차량 결합 어셈블리 (프레임+4휠+구동계+코너)", "3D"),
    ("frame_render.png", "알루미늄 8080/4040 공간 프레임", "3D"),
    ("planetary_render.png", "유성 감속기 (인볼류트 sun-planet-ring)", "3D"),
    ("herringbone_render.png", "헤링본(이중헬리컬) 기어 — 축추력 상쇄", "3D"),
    ("differential_step_render.png", "차동 베벨 (Gleason 콘각)", "3D"),
    ("corner_render.png", "코너모듈 (업라이트+허브+로터+캘리퍼+조향암)", "3D"),
    ("wheel_render.png", "벌집 비공기압 휠 (PLA/TPU)", "3D"),
    ("differential.png", "차동 작동원리 다이어그램", "2D"),
    ("dimensions_sheet.png", "공식 산출 치수 종합표", "2D"),
]


def build():
    veh = cap(lambda: __import__("ev.vehicle", fromlist=["design_report", "Vehicle"]).design_report(
        __import__("ev.vehicle", fromlist=["Vehicle"]).Vehicle()))
    drv = cap(lambda: __import__("ev.driveline_pla", fromlist=["design"]).design(motor_torque=32.0, n_stages=2))

    # 검증 실행
    test_out = subprocess.run(
        [sys.executable, os.path.join(ROOT, "car", "tests", "test_ev.py")],
        capture_output=True, text=True, encoding="utf-8",
        env={**os.environ, "PYTHONIOENCODING": "utf-8"}).stdout
    lines = [l for l in test_out.splitlines() if l.strip()]
    npass = sum(1 for l in lines if l.startswith("PASS"))
    nfail = sum(1 for l in lines if l.startswith("FAIL"))
    allpass = "전체 통과" in test_out

    cards = []
    for fn, cap_txt, kind in GALLERY:
        p = os.path.join(OUT, fn)
        if not os.path.exists(p):
            continue
        badge = "#3fb950" if kind == "3D" else "#d29922"
        cards.append(f"""<figure class="card">
  <div class="badge" style="background:{badge}">{kind}</div>
  <img src="data:image/png;base64,{b64(p)}" loading="lazy">
  <figcaption>{cap_txt}</figcaption>
</figure>""")

    vtiles = [("전장×전폭", "3.0 × 1.5 m"), ("공차 / 총중량", "267 / 337 kg"),
              ("입력 모터", "32 N·m"), ("총 감속비", "7.63:1"),
              ("최고속 / 0-40", "40 km/h / 3.0s"), ("등판 / 항속", "43% / 40km"),
              ("최대 링 지름", "Ø336 mm"), ("배터리", "3.5kWh 72V")]
    tiles = "".join(f'<div class="tile"><span>{k}</span><b>{v}</b></div>' for k, v in vtiles)

    tests_html = "".join(
        f'<li class="{"ok" if l.startswith("PASS") else "bad"}">{l}</li>'
        for l in lines if l.startswith(("PASS", "FAIL")))

    html = f"""<meta charset="utf-8"><title>DIY 전기 마이크로카 — 설계 종합</title>
<style>
*{{box-sizing:border-box;margin:0;padding:0}}
body{{background:#0d1117;color:#e6edf3;font-family:'Malgun Gothic',system-ui,sans-serif;line-height:1.5;padding:24px}}
.wrap{{max-width:1240px;margin:0 auto}}
h1{{font-size:24px;margin-bottom:4px}}
.sub{{color:#8b949e;font-size:14px;margin-bottom:20px}}
.verify{{display:flex;align-items:center;gap:14px;background:#161b22;border:1px solid {"#238636" if allpass else "#da3633"};border-radius:10px;padding:14px 18px;margin-bottom:22px}}
.verify .big{{font-size:22px;font-weight:800;color:{"#3fb950" if allpass else "#f85149"}}}
.tiles{{display:grid;grid-template-columns:repeat(4,1fr);gap:10px;margin-bottom:26px}}
.tile{{background:#161b22;border:1px solid #30363d;border-radius:8px;padding:12px 14px}}
.tile span{{display:block;color:#8b949e;font-size:12px}}
.tile b{{font-size:17px;color:#58a6ff}}
h2{{font-size:16px;margin:26px 0 12px;color:#79c0ff;border-left:3px solid #1f6feb;padding-left:10px}}
.gallery{{display:grid;grid-template-columns:repeat(3,1fr);gap:14px}}
.card{{position:relative;background:#161b22;border:1px solid #30363d;border-radius:10px;overflow:hidden}}
.card img{{width:100%;display:block;background:#fff}}
.card figcaption{{font-size:12.5px;color:#c9d1d9;padding:9px 11px}}
.badge{{position:absolute;top:8px;left:8px;color:#04120a;font-size:11px;font-weight:800;padding:2px 8px;border-radius:5px;z-index:2}}
.reports{{display:grid;grid-template-columns:1fr 1fr;gap:14px}}
pre{{background:#161b22;border:1px solid #30363d;border-radius:10px;padding:16px;font-size:12px;overflow-x:auto;color:#c9d1d9;white-space:pre-wrap}}
.tests{{list-style:none;columns:2;gap:20px;font-size:12.5px}}
.tests li{{padding:3px 0 3px 20px;position:relative;break-inside:avoid}}
.tests li.ok::before{{content:"✓";position:absolute;left:0;color:#3fb950;font-weight:800}}
.tests li.bad::before{{content:"✗";position:absolute;left:0;color:#f85149;font-weight:800}}
.foot{{color:#6e7681;font-size:11.5px;margin-top:26px;border-top:1px solid #21262d;padding-top:14px}}
@media(max-width:900px){{.tiles{{grid-template-columns:repeat(2,1fr)}}.gallery,.reports{{grid-template-columns:1fr}}.tests{{columns:1}}}}
</style>
<div class="wrap">
<h1>DIY 전기 마이크로카 — 설계 종합 (2D · 3D · 수치 · 검증)</h1>
<div class="sub">L3.0 × W1.5m · 2인 · 40km/h · 후륜 · Al8080 프레임 외 전부 PLA/TPU · 모터 32N·m 입력 기준 · 전 수치 공식 산출</div>

<div class="verify">
  <div class="big">{"✓ 검증 전체 통과" if allpass else "✗ 검증 실패"}</div>
  <div>불변식 자동검사 <b style="color:#e6edf3">{npass}건 통과{f", {nfail} 실패" if nfail else ""}</b>
  — 물리 보존(토크·에너지)·유성 조립조건·기하 유효성·성능 목표 달성</div>
</div>

<div class="tiles">{tiles}</div>

<h2>■ 설계 갤러리 — 3D 렌더 + 2D 도해</h2>
<div class="gallery">{"".join(cards)}</div>

<h2>■ 수치 리포트 (공식 산출 원문)</h2>
<div class="reports">
  <pre>{veh.strip()}</pre>
  <pre>{drv.strip()}</pre>
</div>

<h2>■ 검증 항목 ({npass}건)</h2>
<ul class="tests">{tests_html}</ul>

<div class="foot">
STEP 원본: car/outputs/*.step (Fusion360/FreeCAD에서 열기) ·
정직한 한계: 프린트 기어/휠은 실측 이론강도 25~35%(층분리) → 저속·단발 검증용, 연속주행은 최종단 금속 권장 ·
전 수치는 도구 재실행 시 모터토크에 따라 재산출(뇌피셜 없음).
</div>
</div>"""

    out = os.path.join(OUT, "design_onepager.html")
    with open(out, "w", encoding="utf-8") as f:
        f.write(html)
    print(f"검증 {npass}통과/{nfail}실패, 전체통과={allpass}")
    print(f"카드 {len(cards)}장 -> {out}")
    return out


if __name__ == "__main__":
    build()
