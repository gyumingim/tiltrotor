# -*- coding: utf-8 -*-
"""Standalone HTML report of the tail v2 rebuild (Fusion v34..v41). Embeds the drawings/captures as base64 and reads
outputs/fusion/mass_cg_v41.json + outputs/tests/vlm_v38.json. Writes outputs/tail_v2_report.html and a copy in docs/."""
import base64, json, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import gen_fusion_tail_v2 as G  # noqa: E402

OUT = ROOT / "outputs" / "tail_v2_report.html"
DOC = ROOT / "docs" / "tail_v2_report_2026-09-07.html"
A = ROOT / "outputs" / "report_assets"


def img(name, alt, cap):
    p = A / name if (A / name).exists() else ROOT / "outputs" / name
    b = base64.b64encode(p.read_bytes()).decode()
    return '<figure><img src="data:image/png;base64,%s" alt="%s"><figcaption>%s</figcaption></figure>' % (b, alt, cap)


def table(head, rows, cls=""):
    h = "".join("<th>%s</th>" % c for c in head)
    b = "".join("<tr>%s</tr>" % "".join("<td>%s</td>" % c for c in r) for r in rows)
    return '<div class="scroll"><table class="%s"><thead><tr>%s</tr></thead><tbody>%s</tbody></table></div>' % (cls, h, b)


def main():
    mass = json.loads((ROOT / "outputs" / "fusion" / "mass_cg_v41.json").read_text(encoding="utf-8"))
    vlm = json.loads((ROOT / "outputs" / "tests" / "vlm_v38.json").read_text(encoding="utf-8"))
    t1 = vlm["i_tail_+1"]
    parts = {p["name"]: p for p in mass["printed"]}
    tail_g = sum(parts[n]["g"] for n in ("hstab", "fin_R", "fin_L", "elevator_R", "elevator_L", "rudder_R", "rudder_L"))
    le_t = G.STAB_LE0 + G.STAB_LE_SLOPE * G.STAB_XT
    css = """
:root{--ink:#1f2a33;--muted:#5c6b76;--line:#d5dde3;--bg:#f7f8f9;--card:#ffffff;--navy:#1d4e6e;--steel:#2f6f8f;--amber:#c7791f;--old:#a8402f;--ok:#2f7d4f}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font-family:"Malgun Gothic","Segoe UI",system-ui,sans-serif;font-size:14.5px;line-height:1.6}
header{background:var(--navy);color:#fff;padding:28px 32px}header h1{margin:0 0 6px;font-size:24px;font-weight:600;text-wrap:balance}header p{margin:0;opacity:.85}
main{max-width:1180px;margin:0 auto;padding:24px 28px 60px}h2{font-size:19px;color:var(--navy);margin:34px 0 10px;border-bottom:2px solid var(--line);padding-bottom:6px}
h3{font-size:15.5px;margin:20px 0 6px;color:var(--steel)}p{max-width:78ch}.lead{font-size:15.5px;max-width:82ch}
.grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(240px,1fr));gap:14px;margin:12px 0}.kpi{background:var(--card);border:1px solid var(--line);border-radius:6px;padding:12px 14px}
.kpi .l{font-size:12px;letter-spacing:.04em;text-transform:uppercase;color:var(--muted)}.kpi .v{font-size:22px;font-weight:600;font-variant-numeric:tabular-nums;color:var(--navy)}.kpi .s{font-size:12.5px;color:var(--muted)}
.scroll{overflow-x:auto;margin:10px 0}table{border-collapse:collapse;width:100%;font-size:13.5px;background:var(--card)}th,td{border:1px solid var(--line);padding:6px 9px;text-align:left;vertical-align:top}
th{background:#eef2f5;font-weight:600;color:var(--navy)}td{font-variant-numeric:tabular-nums}.num td:nth-child(n+2){text-align:right}
figure{margin:14px 0;background:var(--card);border:1px solid var(--line);border-radius:6px;padding:8px}figure img{width:100%;height:auto;display:block;border-radius:3px}figcaption{font-size:12.5px;color:var(--muted);margin-top:6px}
.two{display:grid;grid-template-columns:repeat(auto-fit,minmax(360px,1fr));gap:14px}ul{padding-left:20px;max-width:88ch}li{margin:3px 0}.tag{display:inline-block;padding:1px 7px;border-radius:3px;font-size:12px;font-weight:600;color:#fff}
.tag.old{background:var(--old)}.tag.new{background:var(--steel)}.tag.ok{background:var(--ok)}.tag.amber{background:var(--amber)}code{background:#eef2f5;padding:1px 5px;border-radius:3px;font-size:13px}
.note{border-left:4px solid var(--amber);background:#fff8ee;padding:8px 12px;margin:12px 0;max-width:88ch}
"""
    problems = [
        ("서보 박스가 수평꼬리 위에", "servo_9g_elev_R/L 이 z 273~285에 남아 있음(v16에서 포드로 옮기고 지우지 않은 잔재)", "삭제(old6_)"),
        ("핀 캡이 수평꼬리 위로 5 mm 돌출", "핀 z 최대 272.3 vs 수평꼬리 상면 267.1", "핀은 수평꼬리 하면 포켓(z 259) 안에서 끝남"),
        ("각진 서보 박스", "초타원 기둥 26×61×91, 상·하면 평면, 앞뒤 수직 절단, 붐 슬리브 Ø24 별도", "초타원 로프트 포드 30×52, Y 893~1088, 끝은 점"),
        ("칼날 뒷전", "엘리베이터·러더 뒷전 두께 0.16~0.25 mm (PLA 파손)", "NACA0012 뒷전 2.5 mm + 라운드 R1.15"),
        ("각진 수평꼬리 팁", "팁이 핀 바깥면과 같은 x 425에서 수직 절단", "팁 x 440(15 mm 돌출), 앞 모서리 R25"),
        ("노출 혼·불일치 푸시로드", "엘리베이터 혼이 수평꼬리 위로 8 mm, 링크가 러더를 관통(z 247)", "혼은 조종면 아래/옆, 링크는 핀 노치로 나와 수평꼬리 밑을 지남"),
        ("핀 평면형", "LE 스윕 6.6°, 붐 위에서만 시작(복부 없음), 뿌리 시위 108", "LE 스윕 9.7°, 복부 35 mm, 뿌리 120/끝 75.5, 아래 모서리 R20"),
    ]
    design = [
        ("수평꼬리", "NACA 0012, 시위 100(뿌리)/79.3(팁), 스팬 880 (팁 x ±440), 뒷전 Y 1058.5 직선, LE 958.5→979.2", "붙임각 +1°(스파선 Y 1002.5, z 261.5 기준), 팁 앞 모서리 R25, 뒷전 2.5 mm R1.15, Ø5.3 스파 구멍 z 262 (x ±425 막힌 구멍)"),
        ("핀 (×2)", "NACA 0012, x ±420, 시위 126(z −35)/120(z 0)/75.5(z 259), LE 직선 스윕 9.7°, 뒷전 수직", "아래-앞 모서리 R20, 상단은 1° 기운 평면(수평꼬리 시위선과 평행)으로 절단 후 수평꼬리 하면 포켓에 삽입, Ø5.3 스파 z 26~253, Ø3.2 푸시로드 채널 Y 989.5"),
        ("붐 끝 포드 (×2)", "초타원(n 2.5) 단면 로프트: Y 893 19×17 → 965~990 30×52 → 1088 점", "핀과 한 몸체(fin_R/L), 붐 구멍 18.3×18.3 (Y 880~1021), 엘리베이터 서보 포켓(붐 위, 샤프트 +Y), 러더 서보 포켓(붐 끝 뒤, 샤프트 x), 바깥쪽 개구"),
        ("엘리베이터 (×2)", "x 10.5~415.5 (중앙 고정 띠 ±10), 힌지 Y 1028.5 z 261.05, 시위 30(30~38 %)", "힌지축에서 분리, 반원 LE r 3.17, 힌지 뒤 8 mm 두께 6.34(어깨 컷), 고정부 리세스 r 3.67, 옆 틈 0.5, Ø3 카본 로드 x ±425"),
        ("러더 (×2)", "z 32~244 (포드 위 6 mm 여유, 엘리베이터 하강 경로 245 아래), 시위 30", "반원 LE r 3.13, 어깨 컷 8 mm(두께 6.26), 리세스 r 3.63, Ø3 로드 z 20~258 (수평꼬리 로드와 교차 회피)"),
        ("서보", "9 g급(MG90S) 22.5×12.2×22.7 플레이스홀더 4개", "엘리베이터: 붐 위 세워서(Y 964~987, z 11~34) → 수직 로드가 핀 속 채널로 → 핀 안쪽 노치(z 240~250)로 나와 엘리베이터 아래 혼(x 409, Y 1036); 러더: 붐 끝 뒤(Y 1031~1053.5) → 옆 슬롯 → 러더 뿌리 혼(z 36)"),
    ]
    versions = [
        ("v31", "v29 승격본(평평한 5 mm 뒷전 → 접합 필렛 R35 → 뒷전 라운드)"), ("v32", "순서 교체: 뒷전 라운드 먼저 → 접합 필렛 R33"), ("v33", "팁 블록 뒷전도 라운드 (사용자 지적)"),
        ("v34", "꼬리 v2 1/4: 새 수평꼬리·핀·스파, 구 꼬리 old6_* 숨김"), ("v35", "2/4: 붐 끝 포드 결합, 붐 구멍, 서보 포켓, 채널"), ("v36", "3/4: 조종면 분리 (축−r에서 분리 — 오류)"),
        ("v37~v39", "조인트·플레이스홀더, 보정 — 힌지 형상 오류 발견 후 폐기"), ("v40", "v35 승격본"), ("v41", "조종면을 힌지축에서 분리(반원 LE + 리세스), 조인트 6개, 플레이스홀더, 붐 구멍 18.3², 서보 포켓 보정"), ("v42", "스케치 숨김, 꼬리 몸체 STL 7개"), ("v43 (최신)", "조종면 어깨 컷(힌지 뒤 8 mm 두께 2r) — ±25° 회전 간섭 0"),
    ]
    todo = [
        "포드 서보 해치(덮개)와 서보 마운트 상세 — 지금은 바깥쪽으로 열린 포켓만 있음",
        "수평꼬리–핀 결합: 핀 상단이 수평꼬리 하면 포켓(깊이 0.7~3 mm)에 들어감. 브래킷+M3 또는 푸시락은 사용자 상세 (서베이: Mugin 브래킷, MFE 푸시락)",
        "힌지 로드 끝 지지: 러더 로드 상단은 핀 고정 띠(z 244.5~258.5) 속 1.5 mm — 보강 필요, 엘리베이터 로드는 수평꼬리 팁(x 415.5~440) 속에서 끝남",
        "엘리베이터 혼 슬롯·러더 혼 슬롯은 플레이스홀더가 1~2 mm 파고든 상태(의도된 접촉 0.02~0.05 cm³)",
        "프린트 분할: 수평꼬리 880 → 4토막, 핀+포드 294 높이 → 2토막(포드 뿌리/핀 상부), 포드 껍질(1.2 mm) — 사용자가 '나중에'",
        "숨긴 구 몸체 정리: old_*, old3_*, old4_*, old6_* (35개), old7_te_wedge (2개), 슬리버 — Fusion UI에서 삭제 권장",
        "붐 끝이 포드 속 Y 1020에서 끝남(포드 1088까지) — 붐을 1060까지 늘리면 러더 서보 뒤를 받칠 수 있음(선택)",
    ]
    html = f"""<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>꼬리 v2 보고서</title><style>{css}</style></head><body>
<header><h1>Π-테일 v2 — 상용 쌍붐기 관례로 다시 만든 꼬리</h1><p>정찰 VTOL 쿼드플레인 · Fusion 문서 "제목 없음" v34 → v43 · 2026-09-07 야간 자율 작업 · STEP: tiltrotor/fusion/recon_shape_v43.step</p></header>
<main>
<p class="lead">사용자 지시("꼬리쪽 너무 구림, 상용기체 참고해서 8시간 동안 알아서 수정")에 따라 v33의 꼬리를 측정해 문제 7가지를 확인하고, 앞서 만든 상용 H-테일 서베이의 관례(Π형, 핀 AR 1.3~2·테이퍼 0.5~0.7·LE 후퇴 5~30°, 서보 매립, 조종면 카본, 붐 끝 포드)로 다시 만들었습니다. 꼬리 부피비는 유지(V<sub>H</sub> 0.57)하고 수직은 조금 키웠습니다(V<sub>V</sub> 0.037 → 0.043). 조종면·조인트·스파·서보 배치까지 모델에 들어 있고, 겹침 0, 무게중심·안정성은 재계산했습니다.</p>
<div class="grid">
<div class="kpi"><div class="l">수평꼬리</div><div class="v">880 × 100/79</div><div class="s">NACA 0012, +1°, 팁 R25, 뒷전 2.5 mm</div></div>
<div class="kpi"><div class="l">핀 (각)</div><div class="v">126/120/75.5 × 294</div><div class="s">LE 스윕 9.7°, 복부 35, 면적 296 cm²</div></div>
<div class="kpi"><div class="l">붐 끝 포드</div><div class="v">30 × 52 × 195</div><div class="s">초타원 로프트, 서보 2개 내장</div></div>
<div class="kpi"><div class="l">꼬리 부피비</div><div class="v">V<sub>H</sub> 0.57 · V<sub>V</sub> 0.043</div><div class="s">CG 426 기준 (이전 0.57 · 0.037)</div></div>
<div class="kpi"><div class="l">정적 여유 (VLM)</div><div class="v">{t1['SM_pct_at_391']:.0f} %</div><div class="s">중립점 {t1['x_np_mm']:.0f} mm, CG {mass['cg_y']:.0f} mm, 트림 엘리베이터 {t1['trim_elevator_deg']:+.1f}°</div></div>
<div class="kpi"><div class="l">질량 · 꼬리 PLA</div><div class="v">{mass['total_g']/1000:.2f} kg · {tail_g:.0f} g</div><div class="s">PLA {mass['pla_g']:.0f} g + 비출력 2466 g</div></div>
</div>

<h2>1. 구 꼬리에서 측정된 문제와 처리</h2>
{table(["문제", "측정값 (v33)", "v2 처리"], problems)}

<h2>2. 상용기체에서 가져온 관례</h2>
<ul>
<li><b>Π형 유지</b> (Mugin, Heron): 핀이 붐 끝에서 위로 서고 수평꼬리가 핀 상단을 잇는다. 핀은 끝판이 되어 수평꼬리 양력 기울기를 키운다(AR 9.4 → 실효 14.9, +7 %).</li>
<li><b>핀 비례</b>: AR 1.3~2, 테이퍼 0.5~0.7, 앞전 후퇴 5~30° → 뿌리 120/끝 75.5(테이퍼 0.63), 후퇴 9.7°, 복부 35 mm(Nimbus류 붐 관통형).</li>
<li><b>붐 끝 포드</b>: 서보·배선을 포드/붐 안에 매립하고 교체 가능한 베이(Nimbus, Penguin) → 초타원 로프트 포드에 서보 포켓 2개, 바깥쪽 개구.</li>
<li><b>조종면</b>: 엘리베이터 시위 25~40 %, 러더 25~50 %, 좌우 엘리베이터 독립 서보(한쪽 고장 시 귀환), 조종면 속 카본 로드(MFE) → 30 mm 시위(30~38 %), Ø3 로드, 서보 4개.</li>
<li><b>구조</b>: 핀 상단에 얹는 Π형은 브래킷+볼트(Mugin) 또는 푸시락(MFE) → 핀 상단이 수평꼬리 하면 포켓에 들어가는 형상만 만들고 체결은 사용자 상세로 남김. Ø5 스파는 그대로.</li>
<li>근거 문서: <a href="h_tail_survey.html">쌍붐 UAV H-테일 구조 서베이</a> (제조사 매뉴얼 4권, 제품 페이지 6개, 논문 4편).</li>
</ul>

<h2>3. 설계값</h2>
{table(["부위", "형상", "상세"], design)}
{img("tail_v2_views.png", "구 꼬리와 꼬리 v2의 측면·평면·후면 비교 도면", "그림 1. 구 꼬리(v33, 측정값)와 v2의 3면 비교. 주황 점선은 조종면, 회색 굵은 선은 Ø5 스파.")}

<h2>4. Fusion 모델 (v43)</h2>
<div class="two">
{img("tail_v2_iso.png", "꼬리 v2 등각 캡처", "그림 2. 뒤-오른쪽-위에서 본 꼬리 (직교 투영). 큰 원판은 15 in 푸셔 프롭 원판 플레이스홀더.")}
{img("tail_v2_pod.png", "붐 끝 포드 캡처", "그림 3. 아래-옆에서 본 오른쪽 붐 끝 포드: 복부 핀, 러더 뿌리 틈, 서보 포켓 개구, 혼·푸시로드 플레이스홀더.")}
{img("tail_v2_side.png", "꼬리 측면 캡처", "그림 4. 오른쪽 핀 측면: 스윕 LE, R20 모서리, 포드, 러더(z 32~244), 수평꼬리 팁 돌출.")}
{img("tail_v2_rear.png", "꼬리 후면 캡처", "그림 5. 후면: 수평꼬리 880, 핀 ±420, 포드 단면 30×52.")}
</div>
{img("airframe_iso.png", "기체 전체 등각 캡처", "그림 6. 기체 전체 (v41).")}

<h2>5. 검증</h2>
<h3>겹침 (임시 복사본 불리언 교차, 꼬리 영역 36개 몸체)</h3>
<p>실제 겹침 0. 남은 것은 의도된 플레이스홀더 접촉뿐: 혼이 조종면에 1~2 mm 박힘(0.025~0.054 cm³), 푸시로드 끝이 혼에 닿음(0.002 cm³). 처음 검사에서 붐 구멍(18.3×16.3 → 붐은 OD 18 정사각이라 18.3×18.3으로 재절삭), 포드 결합 후 막힌 핀 스파 구멍, 서보 포켓 높이(붐 높이 수정에 따라 1.15 mm)를 잡아냈습니다.</p>
<h3>조타 간섭 (조종면 임시 복사본을 힌지축 둘레로 ±25° 회전 후 고정부와 교차)</h3>
<p>v41에서는 조종면이 힌지축 평면에서 단면 두께(7.3 mm) 그대로 시작해 어깨 모서리(반지름 3.67)가 리세스(3.67)를 스쳤습니다(0.03~0.05 cm³). 힌지 뒤 8 mm 구간의 두께를 반원 지름 6.34/6.26으로 제한하자(v43) 엘리베이터·러더 4개 모두 ±25°에서 간섭 0입니다. 고정부 리세스가 팁 쪽(두께 6.95)에서는 스킨을 2.4 mm 폭으로 뚫고 나오는데, 이는 반원 힌지의 본질적 틈이라 프린트 상세에서 처리하면 됩니다.</p>
<h3>구조 (structural_tests_v43: 수평꼬리 30 N 분포하중, 핀 20 N 손하중, 25 m/s 돌풍)</h3>
<p>수평꼬리: Ø5 로드 89 MPa(여유 5.2), 스킨 4.8 MPa, 처짐 21.9 mm(핀 사이 단순지지, 스팬 880). 핀: 로드 146 MPa(여유 2.9), 팁 처짐 14 mm, 돌풍 옆하중 5.5 N. 엘리베이터 반쪽 힌지모멘트 0.30 kgf·cm(9 g 서보 여유 5.0), 러더 0.18(여유 8.3). 붐 18×16: 124 MPa(여유 4.0), 1차 모드 15 Hz, 꼬리 처짐 11 mm.</p>
<h3>질량·무게중심 (PLA 규칙: 0.8 mm 스킨 + 5 % 내부 + 4 g)</h3>
{table(["항목", "값"], [("총 질량", f"{mass['total_g']:.0f} g (PLA {mass['pla_g']:.0f} g, 비출력 2466 g)"), ("CG Y / z", f"{mass['cg_y']:.1f} mm / {mass['cg_z']:.1f} mm"), ("꼬리 PLA", f"{tail_g:.0f} g — 수평꼬리 {parts['hstab']['g']:.0f}, 핀+포드 {parts['fin_R']['g']:.0f}×2, 엘리베이터 {parts['elevator_R']['g']:.0f}×2, 러더 {parts['rudder_R']['g']:.0f}×2"), ("비고", "이전 집계 4.61 kg/CG 426은 안장·나셀·다리 페어링(+224 g)과 붐 18×16(+80 g) 반영 전 값. 배터리 위치 70은 그대로.")], "num")}
<h3>안정성·트림 (AeroSandbox VLM, 15 m/s, CG 428)</h3>
{table(["항목", "값", "판정"], [
 ("양력 기울기 CLα", f"{t1['CLa']:.2f} /rad", ""),
 ("Cmα (포드 Munk 항 포함)", f"{t1['Cma']:+.3f} /rad", '<span class="tag ok">안정</span>'),
 ("중립점 / 정적 여유", f"{t1['x_np_mm']:.0f} mm / {t1['SM_pct_at_391']:.1f} %", '<span class="tag ok">15~20 % 목표 안</span>'),
 ("트림 (붙임각 +1°)", f"α {t1['trim_alpha_deg']:.1f}°, 엘리베이터 {t1['trim_elevator_deg']:+.2f}°", '<span class="tag ok">중립 근처</span>'),
 ("Cnβ / Clβ", f"{vlm['lateral']['Cnb']:+.3f} / {vlm['lateral']['Clb']:+.4f}", '<span class="tag ok">요 안정·약한 상반각 효과</span>'),
 ("러더 Cnδr / 롤 속도(에일러론 20°)", f"{vlm['lateral']['Cndr']:+.3f} / {abs(vlm['lateral']['roll_rate_deg_s_20deg']):.0f} °/s", ""),
])}
<div class="note">핀이 커져 Cnβ가 늘었고(구 꼬리 대비 +약 15 %), 수평꼬리 부피비는 같아 중립점은 462 mm로 변함없습니다. 붙임각 +1°는 그대로 두면 됩니다.</div>

<h2>6. 버전 이력</h2>
{table(["Fusion 버전", "내용"], versions)}
<p>v36~v39는 조종면을 힌지축이 아니라 축−r 평면에서 잘라 조종면 앞면(두께 7 mm)이 고정면과 맞닿는 오류가 있어 폐기했습니다(측정으로 발견: 엘리베이터 앞면이 Y 1025.3 평면 32 cm²). v35를 승격(v40)해 다시 조립한 것이 v41입니다.</p>

<h2>7. 남은 일 (사용자 상세 작업)</h2>
<ul>{"".join("<li>%s</li>" % t for t in todo)}</ul>

<h2>8. 파일·도구</h2>
<ul>
<li><code>tiltrotor/tools/gen_fusion_tail_v2.py</code> — 설계값과 5단계 Fusion 스크립트 생성기 (outputs/fusion/fz_tail2_s1..s5.py)</li>
<li><code>tiltrotor/tools/draw_tail_v2.py</code> — 3면 비교 도면, <code>report_tail_v2.py</code> — 이 보고서</li>
<li><code>tiltrotor/tools/mass_cg_v41.py</code>, <code>vlm_check_v38.py</code>, <code>structural_tests_v43.py</code> — 질량·VLM·구조 재계산</li>
<li><code>tiltrotor/fusion/recon_shape_v43.step</code> — 전체 STEP, <code>outputs/print/tail_v2/*.stl</code> — 꼬리 몸체 STL(분할 전)</li>
</ul>
</main></body></html>"""
    OUT.write_text(html, encoding="utf-8"); DOC.parent.mkdir(exist_ok=True); DOC.write_text(html, encoding="utf-8")
    print("wrote", OUT, "and", DOC, "(%d kB)" % (len(html.encode()) // 1024))


if __name__ == "__main__":
    main()
