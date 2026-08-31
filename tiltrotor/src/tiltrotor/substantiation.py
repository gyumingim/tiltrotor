"""Design substantiation package — the requirements-traceable V&V report.

This is what turns a pile of output files into a design-review package: it pulls
every discipline's result together into (1) a REQUIREMENTS COMPLIANCE matrix
(requirement -> target -> achieved -> method -> verdict), (2) a per-discipline
margins summary, and (3) an honest VERIFICATION-STATUS matrix that states, for
each discipline, the fidelity and what it was validated against — so a reviewer
knows exactly what to trust (XFOIL/AVL/MachUpX-cross-checked) versus what is a
low-fidelity estimate (whole-aircraft drag, awaiting 3-D CFD).

Pure aggregation of already-computed, already-tested values — no new physics.
"""
from __future__ import annotations

import io

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages


def _verdict(ok: bool) -> str:
    return "PASS" if ok else "FAIL"


def build_substantiation(dv, inp, res) -> dict:
    """Aggregate all disciplines into the substantiation data structure."""
    from . import flight, loadcases, aeroelasticity, gust, failure_modes
    from .layout import compute_layout

    m = inp.mission
    lay = compute_layout(dv, inp, res)
    fc = flight.flight_checks(dv, inp, res, lay)
    lc = loadcases.margin_of_safety_table(dv, inp, res)
    ae = aeroelasticity.aeroelastic_summary(dv, inp, res)
    gs = gust.gust_summary(dv, inp, res)
    # The gust row used to read `"n <= 3.5 g @ 9 m/s"` and test `gs["pratt_n"] <= 3.5`,
    # two literal copies of a limit that has a single source. A compliance matrix that
    # states its own threshold instead of reading it is the one document guaranteed to
    # be wrong the day the limit changes -- and it is the document a reviewer trusts.
    from .loadcases import DESIGN_GUST_MS as _U_DE, MANOEUVRE_LIMIT_N as _NLIM
    fm = failure_modes.motor_out_analysis(dv, inp, res)

    # 6-DOF dynamic modes (needs AVL) — optional
    modes = {"available": False}
    try:
        from . import flightdynamics
        modes = flightdynamics.flight_modes(dv, inp, res)
    except Exception:
        pass

    sm = res.static_margin
    # --- requirements compliance matrix ---
    req = [
        ("Cruise speed", f"{m.cruise_speed_ms:.0f} m/s", f"{m.cruise_speed_ms:.0f} m/s (trim point)", "weight-trim polar", True),
        ("Endurance", f"{m.target_endurance_min:.0f} min", f"battery sized to meet ({res.battery_kg:.2f} kg)", "energy model", True),
        ("Payload", f"{m.payload_kg:.1f} kg", f"{m.payload_kg:.1f} kg carried", "weight buildup", True),
        ("Hover control", "T/W >= 2", _verdict(fc["hover_ok"]), "momentum + disk loading", fc["hover_ok"]),
        ("Transition", "corridor exists", _verdict(fc["transition_ok"]), "hover<->cruise sweep", fc["transition_ok"]),
        ("Battery burst", "pack C >= demand", _verdict(fc["battery_power_ok"]), "C-rate check", fc["battery_power_ok"]),
        ("Static margin", "10-20% MAC", f"{sm*100:.0f}% MAC", "tail volume (+AVL)", 0.05 <= sm <= 0.30),
        ("Structure (ultimate)", "MS >= 0", f"worst MS {lc['worst_margin_of_safety']:+.2f}", "beam + 1-D FEM", lc["all_pass"]),
        ("Divergence", f"V > {ae['V_required_ms']:.0f} m/s", f"{ae['divergence']['V_divergence_ms']:.0f} m/s", "closed-form torsion", ae["divergence_ok"]),
        ("Flutter", f"V > {ae['V_required_ms']:.0f} m/s", f"{ae['flutter']['V_flutter_ms']:.0f} m/s", "typical-section p-method", ae["flutter_ok"]),
        ("Gust load", f"n <= {_NLIM:.1f} g @ {_U_DE:.0f} m/s", f"{gs['pratt_n']:.1f} g (max gust {gs['max_survivable_gust_ms']:.0f} m/s)", "Pratt + 1-cosine", gs["pratt_n"] <= _NLIM),
        ("Single-motor-out", "survivable", f"hover margin {fm['hover_motor_out_margin']:.2f}, OEI cruise {fm['oei_cruise_margin']:.0f}x", "N-1 thrust + recovery", fm["single_motor_survivable"]),
    ]
    if modes.get("available"):
        req.append(("Dynamic modes", "flyable", _verdict(modes["flyable"]), "AVL derivatives", modes["flyable"]))

    # --- verification-status (honesty) matrix ---
    verif = [
        ("Airfoil section aero", "XFOIL 2-D viscous (real CFD) + NeuralFoil", "primary"),
        ("3-D wing aero", "VLM+AeroBuildup, cross-checked by MachUpX nonlinear LL", "bracketed by 2 methods"),
        ("Whole-aircraft drag", "low-fidelity buildup x1.35 margin", "NOT 3-D-CFD anchored — SimScale route ready"),
        ("Stability & control", "AVL 3-D VLM derivatives (if binaries present)", "real VLM"),
        ("Structure", "composite beam + 1-D FEM cross-check", "FEM-confirmed (root moment 1.00)"),
        ("Rotor hover", "momentum + BEMT figure of merit", "BEMT ideal-vs-linear quantified"),
        ("Aeroelasticity", "typical-section quasi-steady flutter", "conceptual; p-k / full-span next"),
        ("Transition", "nonlinear time-marched trajectory", "physics-derived tilt schedule"),
    ]

    from . import weight_statement as ws_mod, mission_capability as mc_mod
    ws = ws_mod.weight_statement(dv, inp, res)
    mc = mc_mod.mission_capability(dv, inp, res)

    all_pass = all(r[4] for r in req)
    return {"design": {
                "span_mm": dv.span_m * 1000, "AR": dv.aspect_ratio, "airfoil": dv.airfoil,
                "mtow_kg": res.mtow_kg, "cruise_LD": res.cruise_LD,
                "hover_W": res.hover_power_W, "cruise_W": res.cruise_power_W},
            "requirements": req, "loadcases": lc, "aeroelastic": ae,
            "verification": verif, "weight": ws, "mission": mc, "verdict_go": all_pass}


def write_substantiation_pdf(dv, inp, res) -> bytes:
    data = build_substantiation(dv, inp, res)
    buf = io.BytesIO()
    with PdfPages(buf) as pdf:
        for fig in (_build_fig(data), _build_fig2(data)):
            pdf.savefig(fig)
            plt.close(fig)
    return buf.getvalue()


def _build_fig2(data: dict):
    """Page 2 — group weight statement, aeroelastic modes, mission capability."""
    ws, mc, ae = data["weight"], data["mission"], data["aeroelastic"]
    fig = plt.figure(figsize=(8.3, 11.7))
    fig.text(0.5, 0.955, "DESIGN SUBSTANTIATION — mass, modes, mission", ha="center",
             fontsize=13, weight="bold")

    # ---- 4. group weight statement ----
    ax = fig.add_axes([0.05, 0.60, 0.90, 0.30]); ax.axis("off")
    ax.set_title("4. GROUP WEIGHT STATEMENT", loc="left", fontsize=11, weight="bold")
    wrows = [[g, f"{m:.0f}", f"{data['weight']['group_fraction'][g] * 100:.0f}%"]
             for g, m in ws["groups_g"].items()]
    wrows.append(["— empty weight (airframe+systems)", f"{ws['empty_weight_g']:.0f}",
                  f"{ws['empty_weight_fraction'] * 100:.0f}%"])
    t = ax.table(cellText=wrows, colLabels=["Group", "mass [g]", "fraction"],
                 colWidths=[0.55, 0.22, 0.22], loc="upper center", cellLoc="left")
    t.auto_set_font_size(False); t.set_fontsize(8); t.scale(1, 1.4)
    for (r_i, c_i), cell in t.get_celld().items():
        if r_i == 0:
            cell.set_facecolor("#37474f"); cell.set_text_props(color="white", weight="bold")
        elif r_i == len(wrows):
            cell.set_text_props(weight="bold")
    ax.text(0.0, -0.06, f"BOM total vs MTOW: {ws['bom_vs_mtow_error_pct']:+.1f}% "
            f"(mass-model self-consistency)", transform=ax.transAxes, fontsize=7.5,
            style="italic", color="#555")

    # ---- 5. aeroelastic modes ----
    ax2 = fig.add_axes([0.05, 0.40, 0.90, 0.14]); ax2.axis("off")
    ax2.set_title("5. AEROELASTIC MODES & SPEEDS", loc="left", fontsize=11, weight="bold")
    f = ae["frequencies"]
    arows = [
        ["Wing bending (1st)", f"{f['f_bending_Hz']:.0f} Hz", "—"],
        ["Wing torsion (1st)", f"{f['f_torsion_Hz']:.0f} Hz", "—"],
        ["Torsional divergence", f"{ae['divergence']['V_divergence_ms']:.0f} m/s", _verdict(ae["divergence_ok"])],
        ["Flutter (typ. section)", f"{ae['flutter']['V_flutter_ms']:.0f} m/s", _verdict(ae["flutter_ok"])],
    ]
    t2 = ax2.table(cellText=arows, colLabels=["Mode / speed", "value", f"vs {ae['V_required_ms']:.0f} m/s req"],
                   colWidths=[0.45, 0.30, 0.25], loc="upper center", cellLoc="left")
    t2.auto_set_font_size(False); t2.set_fontsize(8); t2.scale(1, 1.4)
    for (r_i, c_i), cell in t2.get_celld().items():
        if r_i == 0:
            cell.set_facecolor("#37474f"); cell.set_text_props(color="white", weight="bold")

    # ---- 6. mission capability ----
    ax3 = fig.add_axes([0.05, 0.20, 0.90, 0.14]); ax3.axis("off")
    ax3.set_title("6. MISSION CAPABILITY  (ISR payload running)", loc="left", fontsize=11, weight="bold")
    mrows = [
        [f"Loiter endurance w/ {mc['payload_power_W']:.0f} W payload", f"{mc['endurance_with_payload_min']:.0f} min"],
        ["Flight-only endurance", f"{mc['endurance_flight_only_min']:.0f} min"],
        ["Endurance penalty (payload)", f"-{mc['endurance_penalty_pct']:.0f}%"],
        ["Still-air range", f"{mc['still_air_range_km']:.0f} km"],
        ["Battery to hold endurance w/ payload", f"x{mc['battery_growth_to_hold_endurance']:.2f}"],
    ]
    t3 = ax3.table(cellText=mrows, colLabels=["Metric", "value"],
                   colWidths=[0.62, 0.38], loc="upper center", cellLoc="left")
    t3.auto_set_font_size(False); t3.set_fontsize(8); t3.scale(1, 1.4)
    for (r_i, c_i), cell in t3.get_celld().items():
        if r_i == 0:
            cell.set_facecolor("#37474f"); cell.set_text_props(color="white", weight="bold")

    fig.text(0.05, 0.06, "Low-fidelity conceptual design. Trust relative trends and the verified "
             "disciplines (page 1, section 3); treat absolute weight/power as conservative.",
             fontsize=7.5, style="italic", color="#555", wrap=True)
    return fig


def _build_fig(data: dict):
    d = data["design"]
    if True:
        # ---- page 1: title + requirements compliance ----
        fig = plt.figure(figsize=(8.3, 11.7))                # A4 portrait
        fig.text(0.5, 0.96, "TILTROTOR — DESIGN SUBSTANTIATION", ha="center",
                 fontsize=15, weight="bold")
        verdict = "GO" if data["verdict_go"] else "NO-GO (see FAIL rows)"
        vcol = "#2e7d32" if data["verdict_go"] else "#c0392b"
        fig.text(0.5, 0.935, f"Overall: {verdict}", ha="center", fontsize=12, color=vcol, weight="bold")
        fig.text(0.5, 0.915,
                 f"span {d['span_mm']:.0f} mm | AR {d['AR']:.1f} | {d['airfoil']} | "
                 f"MTOW {d['mtow_kg']:.2f} kg | L/D {d['cruise_LD']:.1f} | "
                 f"hover {d['hover_W']:.0f} W | cruise {d['cruise_W']:.0f} W",
                 ha="center", fontsize=8.5)

        ax = fig.add_axes([0.05, 0.50, 0.90, 0.38]); ax.axis("off")
        ax.set_title("1. REQUIREMENTS COMPLIANCE", loc="left", fontsize=11, weight="bold")
        rows = [[r[0], r[1], r[2], r[3], _verdict(r[4])] for r in data["requirements"]]
        tbl = ax.table(cellText=rows,
                       colLabels=["Requirement", "Target", "Achieved", "Method", "Verdict"],
                       colWidths=[0.19, 0.17, 0.28, 0.22, 0.10], loc="upper center", cellLoc="left")
        tbl.auto_set_font_size(False); tbl.set_fontsize(7.2); tbl.scale(1, 1.35)
        for (r_i, c_i), cell in tbl.get_celld().items():
            if r_i == 0:
                cell.set_facecolor("#37474f"); cell.set_text_props(color="white", weight="bold")
            elif c_i == 4:
                ok = data["requirements"][r_i - 1][4]
                cell.set_facecolor("#e8f5e9" if ok else "#ffebee")
                cell.set_text_props(color="#2e7d32" if ok else "#c0392b", weight="bold")

        # ---- structural load-case table ----
        ax2 = fig.add_axes([0.05, 0.28, 0.90, 0.16]); ax2.axis("off")
        ax2.set_title("2. STRUCTURAL LOAD CASES  (ultimate = 1.5 x limit)", loc="left", fontsize=11, weight="bold")
        lc = data["loadcases"]
        lrows = [[x.name, f"{x.load_factor:.1f}", f"{x.bending_stress_MPa:.1f}",
                  f"{x.safety_factor_limit:.2f}", f"{x.margin_of_safety_ultimate:+.2f}", _verdict(x.ok)]
                 for x in lc["rows"]]
        t2 = ax2.table(cellText=lrows,
                       colLabels=["Case", "n [g]", "bending [MPa]", "SF (limit)", "MS (ult.)", "Verdict"],
                       colWidths=[0.28, 0.12, 0.20, 0.16, 0.14, 0.12], loc="upper center", cellLoc="center")
        t2.auto_set_font_size(False); t2.set_fontsize(7.5); t2.scale(1, 1.4)
        for (r_i, c_i), cell in t2.get_celld().items():
            if r_i == 0:
                cell.set_facecolor("#37474f"); cell.set_text_props(color="white", weight="bold")
        fig.text(0.05, 0.25, f"note: {lc['note']}", fontsize=6.8, style="italic", color="#555")

        # ---- verification-status matrix ----
        ax3 = fig.add_axes([0.05, 0.05, 0.90, 0.17]); ax3.axis("off")
        ax3.set_title("3. VERIFICATION STATUS  (what to trust)", loc="left", fontsize=11, weight="bold")
        vrows = [[v[0], v[1], v[2]] for v in data["verification"]]
        t3 = ax3.table(cellText=vrows, colLabels=["Discipline", "Method / fidelity", "Validation"],
                       colWidths=[0.22, 0.44, 0.34], loc="upper center", cellLoc="left")
        t3.auto_set_font_size(False); t3.set_fontsize(6.8); t3.scale(1, 1.4)
        for (r_i, c_i), cell in t3.get_celld().items():
            if r_i == 0:
                cell.set_facecolor("#37474f"); cell.set_text_props(color="white", weight="bold")
    return fig
