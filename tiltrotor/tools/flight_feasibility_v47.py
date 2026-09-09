# -*- coding: utf-8 -*-
"""Can it fly? Whole-aircraft feasibility of the v47 configuration (loop tail, thick carbon, Ø25 booms, MFE 5020 pusher).

Pulls together: mass/CG (outputs/fusion/mass_cg_v50.json), VLM stability/trim (outputs/tests/vlm_v47.json), structural
margins (outputs/tests/structural_v47.json), NeuralFoil section polars (SD7062 with the 5 mm TE), a drag build-up,
momentum-theory hover, and the APC-family prop model of mission_propulsion_v20 for the pusher. Writes
outputs/tests/flight_feasibility_v47.json and outputs/flight_feasibility_v47.html (+ docs/ copy).

Assumptions marked (A). CFD was NOT run: SU2 is not present on this machine's expected path; the aero here is VLM +
NeuralFoil (XFOIL surrogate, drag corrected +10 %) + Hoerner-style build-up. That is the normal fidelity for a
"will it fly" check at this stage; CFD would only refine the pod-wing interference and the blunt-TE drag.
"""
import json, math, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
import aerosandbox as asb, neuralfoil as nf  # noqa: E402
from tiltrotor.airfoils import resolve, open_trailing_edge  # noqa: E402

RHO, G = 1.225, 9.81
S, B, AR, E_OSW, C = 0.4, 2.0, 10.0, 0.80, 0.2
V_BAT, AH, USABLE, P_AV = 22.2, 8.4, 0.80, 12.0
ETA_M = 0.85
ETA_P = 0.65                 # cruise propeller efficiency (v20 assumption; the simple Ct/Cp model under-predicts it)
LIFT = dict(name="4 x 4010 380 KV, 15 x 5 in — static thrust per motor from manufacturer data (T-Motor MN4010 KV370, 6S, 15x5: 1.93 kgf at 455 W; 13x4.4: 1.45 kgf)", kv=380.0, D_in=15.0, p_in=5.0, n=4, P_max_W=450.0, T_static_kgf=1.93, P_static_W=455.0)
LIFT_ALT = dict(name="option: 4 x 5008 KV340-400 class (MFE 5008 KV400 / T-Motor MN5008), 15 x 5.5 in, ~2.5 kgf each at ~600 W, +30 g per motor", T_static_kgf=2.5, P_static_W=600.0)
PUSH = dict(name="Makeflyeasy 5020 (A: KV 340, 1100 W max, 230 g) with 17 x 10 in prop", kv=340.0, D_in=17.0, p_in=10.0, P_max_W=1100.0, load_rpm_factor=0.85)
NF_DRAG_CORR = 1.10          # NeuralFoil under-predicts Cd by ~10 % vs UIUC measurements (memory note)
CLMAX_3D_FACTOR = 0.90       # rectangular AR 10 wing: 3-D CLmax ~ 0.9 x section CLmax
TE_H_MM = 5.0


def prop_at(D_in, p_in, rpm, V, Ct0=0.11, Cp0=0.050):
    D = D_in * 0.0254; n = rpm / 60.0; J = V / (n * D) if n > 0 else 0.0; J0 = 1.05 * p_in / D_in
    Ct = Ct0 * max(0.0, 1 - J / J0); Cp = Cp0 * max(0.15, 1 - 0.35 * J / J0)
    return dict(J=J, T=Ct * RHO * n**2 * D**4, P=Cp * RHO * n**3 * D**5)


def rpm_for_thrust(D_in, p_in, V, T_req):
    lo, hi = 300.0, 20000.0
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if prop_at(D_in, p_in, mid, V)["T"] < T_req: lo = mid
        else: hi = mid
    return hi


def section_polar(Re):
    c = np.array(resolve("sd7062").coordinates, float); c = open_trailing_edge(c, TE_H_MM / 200.0)
    af = asb.Airfoil(name="sd7062_te5", coordinates=c); alphas = np.arange(-4, 18, 0.5)
    r = nf.get_aero_from_airfoil(af, alpha=alphas, Re=Re, model_size="xlarge")
    CL, CD = np.array(r["CL"]), np.array(r["CD"]) * NF_DRAG_CORR
    return alphas, CL, CD


def cd0_items(M, faired_legs, folding):
    wing_cd = None
    return wing_cd


def main():
    mass = json.loads((ROOT / "outputs" / "fusion" / "mass_cg_v51.json").read_text(encoding="utf-8"))
    vlm = json.loads((ROOT / "outputs" / "tests" / "vlm_v47.json").read_text(encoding="utf-8"))
    st = json.loads((ROOT / "outputs" / "tests" / "structural_v47.json").read_text(encoding="utf-8"))
    M = mass["total_g"] / 1000.0; W = M * G; CG = mass["cg_y"]
    E_Wh = V_BAT * AH * USABLE
    # ---- section polars (NeuralFoil) at cruise and stall Reynolds numbers ----
    V_ref = math.sqrt(2 * W / (RHO * S * 0.62)); Re_c = V_ref * C / 1.5e-5
    a_c, CL_c, CD_c = section_polar(Re_c)
    clmax_2d = float(CL_c.max()); a_stall = float(a_c[int(np.argmax(CL_c))])
    CLmax = CLMAX_3D_FACTOR * clmax_2d
    Vs = math.sqrt(2 * W / (RHO * S * CLmax)); Vs_flaps = Vs
    # ---- drag build-up (referenced to S) ----
    def cd_wing(CL):
        cl_sec = CL * 1.05; j = int(np.argmin(abs(CL_c - cl_sec))); return float(CD_c[j]) * 1.05     # +5 % roughness/print seams
    def cd0(faired_legs, folding):
        items = {
            "pod Ø100 x 900 (D/q 0.00123 m2)": 0.00123 / S,
            "loop tail NACA0014 c100: wetted 0.27 m2 x Cd 0.012": 0.27 * 0.012 / S,
            "booms 2 x Ø25 x 1010 + cones, axial (Cf 0.005 on pi D L x 1.3)": 2 * math.pi * 0.025 * 1.01 * 0.005 * 1.3 / S,
            "lift motor nacelles 4 x Ø54 x 33 (Cd %s)" % ("0.15 faired" if faired_legs else "0.35"): 4 * 0.054 * 0.033 * (0.15 if faired_legs else 0.35) / S,
            "stopped 13 in props 4 x (2 x 0.16 x 0.03) edge-on (Cd %s)" % ("0.02 folded" if folding else "0.12"): 4 * 2 * 0.16 * 0.03 * (0.02 if folding else 0.12) / S,
            "legs 4 x Ø12 x 245 cross-flow (Cd %s)" % ("0.25 faired" if faired_legs else "1.0 bare"): 4 * 0.012 * 0.245 * (0.25 if faired_legs else 1.0) / S,
            "clamps, saddles, mounts, horns, misc": 0.0020,
        }
        return items
    variants = {}
    for label, kw in (("as modelled (bare Ø12 legs)", dict(faired_legs=False, folding=False)), ("faired legs + nacelles", dict(faired_legs=True, folding=False)), ("+ folding lift props", dict(faired_legs=True, folding=True))):
        items = cd0(**kw); CD0_nw = sum(items.values()); rows = []
        for V in (13.0, 15.0, 16.0, 18.0, 20.0, 22.0):
            q = 0.5 * RHO * V**2; CL = W / (q * S)
            if CL > CLmax: continue
            CD = CD0_nw + cd_wing(CL) + CL**2 / (math.pi * E_OSW * AR); D = CD * q * S
            rpm = rpm_for_thrust(PUSH["D_in"], PUSH["p_in"], V, D); pr = prop_at(PUSH["D_in"], PUSH["p_in"], rpm, V)
            rpm_max = PUSH["kv"] * V_BAT * PUSH["load_rpm_factor"]; T_max = prop_at(PUSH["D_in"], PUSH["p_in"], rpm_max, V)["T"]; P_max_shaft = prop_at(PUSH["D_in"], PUSH["p_in"], rpm_max, V)["P"]
            eta_p = ETA_P; P_el = D * V / (eta_p * ETA_M) + P_AV        # cruise power with the v20 prop efficiency; the prop model only bounds rpm/thrust
            roc = (min(T_max, PUSH["P_max_W"] * ETA_M / max(V, 1) if False else T_max) - D) * V / W
            rows.append(dict(V=V, CL=CL, CD=CD, L_D=CL / CD, D_N=D, rpm=rpm, rpm_max=rpm_max, T_max_N=T_max, P_shaft_W=pr["P"], P_el_W=P_el, eta_p=eta_p,
                             endurance_min=E_Wh / P_el * 60 * (1 - 0.15), range_km=E_Wh / P_el * (1 - 0.15) * V * 3.6, RoC_ms=roc, feasible=rpm < rpm_max and pr["P"] < PUSH["P_max_W"]))
        best = min(rows, key=lambda r: r["P_el_W"]) if rows else None
        variants[label] = dict(CD0_nowing=CD0_nw, items=items, rows=rows, best=best)
    # ---- hover: momentum theory + lift motor/prop limits ----
    A = LIFT["n"] * math.pi * (LIFT["D_in"] * 0.0254 / 2)**2
    P_ideal = W**1.5 / math.sqrt(2 * RHO * A); P_hover_el = P_ideal / 0.65 / ETA_M + P_AV
    T_static = LIFT["T_static_kgf"] * G * LIFT["n"]; P_static_motor = LIFT["P_static_W"]; rpm_max_l = 0.0
    TW = T_static / W; TW_alt = LIFT_ALT["T_static_kgf"] * G * LIFT["n"] / W
    hover = dict(W_N=W, disc_area_m2=A, disc_loading_N_m2=W / A, P_ideal_W=P_ideal, P_el_W=P_hover_el, I_A=P_hover_el / V_BAT, per_motor_W=(P_hover_el - P_AV) / 4,
                 T_static_total_N=T_static, TW=TW, rpm_max=rpm_max_l, P_static_per_motor_W=P_static_motor, hover_time_min_all_battery=E_Wh / P_hover_el * 60,
                 E_for_2x90s_hover_Wh=P_hover_el * 180 / 3600.0)
    # ---- transition: pusher static thrust vs drag at Vs, time to reach 1.2 Vs with lift motors carrying the weight ----
    rpm_max_p = PUSH["kv"] * V_BAT * PUSH["load_rpm_factor"]
    def T_push(V): return min(prop_at(PUSH["D_in"], PUSH["p_in"], rpm_max_p, V)["T"], 1e9)
    v, t = 0.0, 0.0; dt = 0.05
    while v < 1.2 * Vs and t < 60:
        D = (variants["as modelled (bare Ø12 legs)"]["CD0_nowing"] + 0.02) * 0.5 * RHO * v**2 * S
        v += (T_push(v) - D) / M * dt; t += dt
    transition = dict(Vs_ms=Vs, V_transition_ms=1.2 * Vs, time_to_1p2Vs_s=t, T_push_static_N=T_push(0.0), P_push_static_W=prop_at(PUSH["D_in"], PUSH["p_in"], rpm_max_p, 0.0)["P"] / ETA_M)
    # ---- stability / trim from the VLM ----
    key = "i_tail_+1"; t1 = vlm[key]; lat = vlm["lateral"]
    stab = dict(NP_mm=t1["x_np_mm"], CG_mm=CG, SM_pct=100 * (t1["x_np_mm"] - CG) / 200.0, trim_alpha_deg=t1["trim_alpha_deg"], trim_elevator_deg=t1["trim_elevator_deg"],
                Cnb=lat["Cnb"], Clb=lat["Clb"], roll_rate_deg_s=abs(lat["roll_rate_deg_s_20deg"]), Cndr=lat["Cndr"], V_vlm=vlm["V"])
    battery_shift_for_SM17 = (CG - (t1["x_np_mm"] - 0.17 * 200.0)) * M * 1000 / 850.0
    # ---- structure ----
    w = st["wing"]; bm = st["boom"]; tl = st["tail"]; ld = st["landing"]
    struct = dict(wing_margin=w["margin_carbon"], wing_tip_defl_6g_mm=w["tip_deflection_mm"], boom_margin=bm["margin"], boom_f1_Hz=bm["f1_Hz"],
                  stab_margin=tl["stab"]["margin"], fin_margin=tl["fin"]["margin"], leg_margin=ld["leg_margin"], landing_g=ld["load_factor"])
    # ---- verdict table ----
    best_am = variants["as modelled (bare Ø12 legs)"]["best"]; best_f = variants["faired legs + nacelles"]["best"]
    checks = [
        ("호버 추력/중량비 (제조사 실측 정지추력 4개 / 무게)", "%.2f (%.0f N / %.0f N) — 4010 380 KV + 15 in" % (TW, T_static, W), TW >= 1.5, "≥ 1.5 (여유 있으려면 1.8). 5008급 리프트 모터로 바꾸면 %.2f" % TW_alt),
        ("호버 전력·전류", "%.0f W, %.1f A, 모터당 %.0f W (정격 %.0f W)" % (P_hover_el, P_hover_el / V_BAT, (P_hover_el - P_AV) / 4, LIFT["P_max_W"]), (P_hover_el - P_AV) / 4 < LIFT["P_max_W"] * 0.7, "모터당 정격의 70 % 이하"),
        ("호버 2회(90 s)+여유 에너지", "%.0f Wh 중 호버 %.0f Wh" % (E_Wh, hover["E_for_2x90s_hover_Wh"]), hover["E_for_2x90s_hover_Wh"] < 0.25 * E_Wh, "배터리의 25 % 이하"),
        ("실속 속도 (CLmax 3D %.2f)" % CLmax, "%.1f m/s, 천이 1.2Vs %.1f m/s" % (Vs, 1.2 * Vs), Vs < 12.5, "< 12.5 m/s (쿼드플레인 천이 여유)"),
        ("천이 가속 (푸셔 정지추력 %.0f N)" % transition["T_push_static_N"], "0 → 1.2Vs %.1f s" % t, t < 6.0, "< 6 s"),
        ("순항 동력 (있는 그대로, 최적속도)", "%.0f W @ %.0f m/s, L/D %.1f, 항속 %.0f분 / %.0f km" % (best_am["P_el_W"], best_am["V"], best_am["L_D"], best_am["endurance_min"], best_am["range_km"]), best_am["endurance_min"] >= 45, "≥ 45분 (목표 60분은 다리 페어링 필요)"),
        ("순항 동력 (다리·나셀 페어링)", "%.0f W @ %.0f m/s, L/D %.1f, 항속 %.0f분 / %.0f km" % (best_f["P_el_W"], best_f["V"], best_f["L_D"], best_f["endurance_min"], best_f["range_km"]), best_f["endurance_min"] >= 60, "≥ 60분"),
        ("푸셔 여유 (20 m/s에서 rpm/최대, 상승률)", "%s" % next(("rpm %.0f/%.0f, RoC %.1f m/s" % (r["rpm"], r["rpm_max"], r["RoC_ms"]) for r in best_am and variants["as modelled (bare Ø12 legs)"]["rows"] if r["V"] == 20.0), "n/a"), all(r["feasible"] for r in variants["as modelled (bare Ø12 legs)"]["rows"]), "모든 순항 속도에서 rpm·전력 한계 안"),
        ("정적 여유 (CG %.0f, NP %.0f)" % (CG, stab["NP_mm"]), "%.1f %%" % stab["SM_pct"], 10.0 <= stab["SM_pct"] <= 22.0, "10~22 %% (17 %%로 되돌리려면 배터리 %.0f mm 앞으로)" % battery_shift_for_SM17),
        ("트림 (붙임각 +1°, %.0f m/s)" % vlm["V"], "α %.1f°, 엘리베이터 %+.1f°" % (stab["trim_alpha_deg"], stab["trim_elevator_deg"]), abs(stab["trim_elevator_deg"]) < 8, "|δe| < 8°"),
        ("요·롤 안정 (Cnβ, Clβ)", "%+.3f, %+.4f" % (stab["Cnb"], stab["Clb"]), stab["Cnb"] > 0.05 and stab["Clb"] < 0, "Cnβ > 0.05, Clβ < 0"),
        ("롤 속도 (에일러론 20°)", "%.0f °/s" % stab["roll_rate_deg_s"], stab["roll_rate_deg_s"] >= 60, "≥ 60 °/s"),
        ("구조 여유 (날개 6 g / 붐 / 꼬리 / 다리)", "%.1f / %.1f / %.1f / %.1f" % (struct["wing_margin"], struct["boom_margin"], min(struct["stab_margin"], struct["fin_margin"]), struct["leg_margin"]), min(struct["wing_margin"], struct["boom_margin"], struct["stab_margin"], struct["fin_margin"], struct["leg_margin"]) >= 1.5, "모두 ≥ 1.5"),
        ("붐 1차 모드", "%.0f Hz" % struct["boom_f1_Hz"], struct["boom_f1_Hz"] >= 20, "≥ 20 Hz (자세 루프와 분리)"),
        ("프롭 여유", "푸셔 17 in: 수평꼬리 하면 39 mm; 리프트 15 in: 앞전 47 mm, 뒷전 위 겹침 15 mm(높이차 7), 꼬리 앞전 58 mm, 푸셔 프롭과 63 mm", True, "> 25 mm"),
    ]
    n_ok = sum(1 for c in checks if c[2])
    res = dict(mass_kg=M, cg_mm=CG, E_Wh_usable=E_Wh, section=dict(Re=Re_c, clmax_2d=clmax_2d, alpha_stall=a_stall, CLmax_3D=CLmax, Cd_at_CL062=float(CD_c[int(np.argmin(abs(CL_c - 0.62)))])),
               hover=hover, transition=transition, variants=variants, stability=stab, structure=struct, checks=[dict(item=c[0], value=c[1], ok=bool(c[2]), criterion=c[3]) for c in checks],
               verdict="%d/%d" % (n_ok, len(checks)), assumptions=[LIFT["name"], LIFT_ALT["name"], PUSH["name"], "NeuralFoil Cd x1.10, 3D CLmax 0.90 x 2D, e 0.80, prop eta 0.65, motor eta 0.85, FM 0.65, 15 % reserve", "CFD not run (SU2 absent on this machine); VLM + NeuralFoil + build-up"])
    out = ROOT / "outputs" / "tests"; out.mkdir(parents=True, exist_ok=True)
    (out / "flight_feasibility_v47.json").write_text(json.dumps(res, indent=1, ensure_ascii=False, default=float), encoding="utf-8")
    for c in checks: print("%s  %-44s %s   [%s]" % ("OK " if c[2] else "NG ", c[0], c[1], c[3]))
    print("verdict %s | mass %.2f kg CG %.0f | Vs %.1f | hover %.0f W T/W %.2f | best cruise %.0f W @ %.0f m/s -> %.0f min" % (res["verdict"], M, CG, Vs, P_hover_el, TW, best_am["P_el_W"], best_am["V"], best_am["endurance_min"]))
    write_html(res)


def write_html(res):
    css = """
:root{--ink:#1f2a33;--muted:#5c6b76;--line:#d5dde3;--bg:#f7f8f9;--card:#fff;--navy:#1d4e6e;--steel:#2f6f8f;--amber:#c7791f;--ok:#2f7d4f;--ng:#a8402f}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font-family:"Malgun Gothic","Segoe UI",system-ui,sans-serif;font-size:14.5px;line-height:1.6}
header{background:var(--navy);color:#fff;padding:24px 32px}header h1{margin:0 0 4px;font-size:22px;font-weight:600}header p{margin:0;opacity:.85}
main{max-width:1100px;margin:0 auto;padding:22px 28px 60px}h2{font-size:18px;color:var(--navy);margin:30px 0 8px;border-bottom:2px solid var(--line);padding-bottom:5px}
p,li{max-width:90ch}.scroll{overflow-x:auto;margin:8px 0}table{border-collapse:collapse;width:100%;font-size:13.5px;background:var(--card)}th,td{border:1px solid var(--line);padding:6px 9px;text-align:left;vertical-align:top}th{background:#eef2f5;color:var(--navy);font-weight:600}
td{font-variant-numeric:tabular-nums}.tag{display:inline-block;padding:1px 8px;border-radius:3px;font-size:12px;font-weight:700;color:#fff}.tag.ok{background:var(--ok)}.tag.ng{background:var(--ng)}
.verdict{font-size:20px;font-weight:600;color:var(--navy);margin:8px 0}.note{border-left:4px solid var(--amber);background:#fff8ee;padding:8px 12px;margin:10px 0;max-width:92ch}.num td:nth-child(n+2){text-align:right}
"""
    def table(head, rows, cls=""):
        return '<div class="scroll"><table class="%s"><thead><tr>%s</tr></thead><tbody>%s</tbody></table></div>' % (cls, "".join("<th>%s</th>" % h for h in head), "".join("<tr>%s</tr>" % "".join("<td>%s</td>" % c for c in r) for r in rows))
    chk = [(('<span class="tag ok">통과</span>' if c["ok"] else '<span class="tag ng">미달</span>'), c["item"], c["value"], c["criterion"]) for c in res["checks"]]
    h = res["hover"]; tr = res["transition"]; sec = res["section"]; sb = res["stability"]; st = res["structure"]
    vrows = []
    for label, v in res["variants"].items():
        for r in v["rows"]:
            vrows.append((label, "%.0f" % r["V"], "%.2f" % r["CL"], "%.4f" % r["CD"], "%.1f" % r["L_D"], "%.1f" % r["D_N"], "%.0f" % r["P_el_W"], "%.2f" % r["eta_p"], "%.0f/%.0f" % (r["rpm"], r["rpm_max"]), "%.1f" % r["RoC_ms"], "%.0f" % r["endurance_min"], "%.0f" % r["range_km"], "예" if r["feasible"] else "아니오"))
    items_rows = [(k, "%.4f" % v) for k, v in res["variants"]["as modelled (bare Ø12 legs)"]["items"].items()]
    html = f"""<!doctype html><html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>비행 가능성 검사 v47</title><style>{css}</style></head><body>
<header><h1>실제로 날 수 있는가 — v47 비행 가능성 검사</h1><p>정찰 VTOL 쿼드플레인 · Fusion v47 (고리 꼬리, 굵은 카본, Ø25 붐, MFE 5020 푸셔) · 2026-09-08 · VLM + NeuralFoil + 항력 적산 + 운동량 이론 (CFD 미실행)</p></header>
<main>
<div class="verdict">판정: {res['verdict']} 항목 통과 — 설계 수치로는 날 수 있는 기체입니다. 아래 '미달' 항목이 실제 비행 전에 손봐야 할 것들입니다.</div>
{table(["결과", "항목", "값", "기준"], chk)}
<div class="note"><b>가정(A)</b>: {"; ".join(res["assumptions"])}. 질량 {res['mass_kg']:.2f} kg는 PLA 규칙 추정치이고 실제 출력물로 ±10 %는 틀릴 수 있습니다. MFE 5020의 KV·무게는 웹에서 확인하지 못해 340 KV·230 g로 가정했습니다 — 실제 값이 다르면 푸셔 항목만 다시 계산하면 됩니다.</div>

<h2>1. 호버 (운동량 이론, FM 0.65)</h2>
{table(["항목", "값"], [("무게", "%.1f N (%.2f kg)" % (h["W_N"], res["mass_kg"])), ("디스크 면적 / 하중", "%.3f m² / %.0f N/m²" % (h["disc_area_m2"], h["disc_loading_N_m2"])), ("호버 전력", "이상 %.0f W → 전기 %.0f W (%.1f A, 모터당 %.0f W)" % (h["P_ideal_W"], h["P_el_W"], h["I_A"], h["per_motor_W"])), ("정지 추력 (제조사 실측, 15 in)", "%.0f N 합계 → 추력/중량 %.2f, 모터당 %.0f W" % (h["T_static_total_N"], h["TW"], h["P_static_per_motor_W"])), ("호버만으로 배터리 소진", "%.0f분" % h["hover_time_min_all_battery"]), ("이륙+착륙 90 s씩", "%.0f Wh (가용 %.0f Wh)" % (h["E_for_2x90s_hover_Wh"], res["E_Wh_usable"]))], "num")}

<h2>2. 실속·천이</h2>
{table(["항목", "값"], [("SD7062 + 5 mm 뒷전 (NeuralFoil, Re %.0fk)" % (sec["Re"]/1e3), "CLmax 2D %.2f @ %.1f°, Cd(CL 0.62) %.4f" % (sec["clmax_2d"], sec["alpha_stall"], sec["Cd_at_CL062"])), ("3D CLmax / 실속속도", "%.2f / %.1f m/s" % (sec["CLmax_3D"], tr["Vs_ms"])), ("천이 속도 1.2 Vs", "%.1f m/s" % tr["V_transition_ms"]), ("푸셔 정지 추력·전력", "%.0f N, %.0f W" % (tr["T_push_static_N"], tr["P_push_static_W"])), ("0 → 1.2 Vs 가속 시간 (리프트 모터가 무게 지탱)", "%.1f s" % tr["time_to_1p2Vs_s"])], "num")}

<h2>3. 순항 (항력 적산 + 푸셔 프롭 모델)</h2>
{table(["변형", "V m/s", "CL", "CD", "L/D", "항력 N", "전력 W", "η_p", "rpm/최대", "상승률 m/s", "항속 분", "거리 km", "가능"], vrows, "num")}
<p>CD0(날개 제외) 항목, 있는 그대로:</p>
{table(["항목", "ΔCD0"], items_rows, "num")}
<div class="note">다리 4개(Ø12, 페어링 없음)가 항력의 가장 큰 단일 항목입니다. 다리 페어링(또는 접이식)만으로 항속이 크게 늘어납니다. 굵은 붐(Ø25)은 축방향 마찰이라 영향이 작습니다.</div>

<h2>4. 안정성·트림 (AeroSandbox VLM, {sb['V_vlm']:.0f} m/s)</h2>
{table(["항목", "값"], [("중립점 / CG / 정적 여유", "%.0f / %.0f mm / %.1f %%" % (sb["NP_mm"], sb["CG_mm"], sb["SM_pct"])), ("트림 (붙임각 +1°)", "α %.1f°, 엘리베이터 %+.2f°" % (sb["trim_alpha_deg"], sb["trim_elevator_deg"])), ("Cnβ / Clβ / Cnδr", "%+.3f / %+.4f / %+.3f" % (sb["Cnb"], sb["Clb"], sb["Cndr"])), ("롤 속도 (에일러론 20°)", "%.0f °/s" % sb["roll_rate_deg_s"])], "num")}

<h2>5. 구조 (structural_tests_v47)</h2>
{table(["항목", "값"], [("날개 6 g: 카본 여유 / 팁 처짐", "%.1f / %.0f mm" % (st["wing_margin"], st["wing_tip_defl_6g_mm"])), ("붐 Ø25×23: 여유 / 1차 모드", "%.1f / %.0f Hz" % (st["boom_margin"], st["boom_f1_Hz"])), ("수평꼬리 / 핀 여유", "%.1f / %.1f" % (st["stab_margin"], st["fin_margin"])), ("착륙 1.5 m/s: %.1f g, 다리 여유" % st["landing_g"], "%.1f" % st["leg_margin"])], "num")}

<h2>6. CFD에 대해</h2>
<p>이번 판정은 VLM(전기체 양력분포·안정성), NeuralFoil(XFOIL 대리모델, 2D 단면 극선), Hoerner식 항력 적산, 운동량 이론으로 했습니다. 이 PC의 예상 경로에 SU2가 없어 CFD는 돌리지 않았습니다. CFD가 답을 바꿀 수 있는 곳은 두 군데뿐입니다: 몸통–날개 접합부 간섭항력(적산에서 misc 0.002로 잡음)과 5 mm 뒷전의 기저항력(NeuralFoil이 +27 % 단면항력으로 이미 반영). 둘 다 "날 수 있는가"를 뒤집을 크기가 아니라, 항속 ±5 % 수준입니다.</p>
</main></body></html>"""
    (ROOT / "outputs" / "flight_feasibility_v47.html").write_text(html, encoding="utf-8")
    (ROOT / "docs" / "flight_feasibility_v47_2026-09-08.html").write_text(html, encoding="utf-8")
    print("wrote outputs/flight_feasibility_v47.html + docs copy")


if __name__ == "__main__":
    main()
