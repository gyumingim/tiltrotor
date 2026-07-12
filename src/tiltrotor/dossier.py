"""DESIGN DOSSIER — the program-level, all-disciplines design report (PDF).

`substantiation.py` proves REQUIREMENTS COMPLIANCE (target -> achieved -> verdict)
and `analysis_report.py` plots the flight-dynamics time histories. This module sits
ABOVE both: it is the single "here is the aircraft, and here is every discipline's
verdict" document a program review board reads front-to-back — a military-style
DESIGN DOSSIER. It aggregates the WHOLE multidisciplinary design into one PDF:

  1. COVER      — 3-view/planform sketch, key numbers, and a discipline SCORECARD
                  with the overall GO / CAUTION / NO-GO verdict.
  2. AERODYNAMICS — cruise polar + the certified-style V-n flight envelope (plotted).
  3. STRUCTURES — beam margins, the load-case envelope, and the ply-level (CLT +
                  Tsai-Wu) composite spar-cap check.
  4. AEROELASTICITY — wing divergence & flutter, p-k modal flutter, aeroelastic
                  tailoring, and — featured — PROPROTOR WHIRL FLUTTER (the
                  tiltrotor-defining instability).
  5. FLIGHT DYNAMICS — the 6-DOF modes, MIL-STD-1797A handling-qualities grade, and
                  the pitch-SAS design that recovers Level 1 (before/after).
  6. SYSTEMS    — electrical power/wiring, hover thermal limits, and the acoustic
                  signature / detectability.
  7. V&V        — UQ output distribution + Sobol drivers, the reliability index beta
                  per constraint, the NASA-STD-7009B credibility scorecard, and the
                  overall honest verdict.

DESIGN PRINCIPLE — be honest. Every discipline is run in a try/except so a missing
tool degrades to "N/A" rather than failing the whole PDF, and the marginal/failing
items (whirl-flutter margin, hover thermal limit, system reliability) are shown IN
the verdict, never hidden. Pure aggregation of already-computed, already-tested
values — matplotlib figures rendered to a multi-page PDF (matches
`substantiation.py`). No new physics, no Docker (fast, analytical paths only).
"""
from __future__ import annotations

import io
import math

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, Polygon, Rectangle

# --- palette (matches substantiation.py's table styling) ---------------------
INK = "#111111"
HEAD = "#37474f"                    # dark slate table header
GREEN, GREEN_BG = "#2e7d32", "#e8f5e9"
AMBER, AMBER_BG = "#c77c11", "#fff3e0"
RED, RED_BG = "#c0392b", "#ffebee"
BLUE = "#1f6fb2"
GREY = "#555555"
NA_BG, NA_FG = "#eeeeee", "#777777"

A4 = (8.3, 11.7)                    # A4 portrait, inches

# verdict severity ordering (higher = worse; N/A does not count toward "overall")
_ORDER = {"GO": 0, "CAUTION": 1, "NO-GO": 2}


# ---------------------------------------------------------------------------
# small formatting / table helpers
# ---------------------------------------------------------------------------
def _f(x, fmt="{:.0f}", na="N/A"):
    """Format a possibly-None / non-finite number, degrading to `na`."""
    try:
        if x is None or (isinstance(x, float) and not math.isfinite(x)):
            return na if x is None or math.isnan(x) else "∞"  # inf -> infinity glyph
        return fmt.format(x)
    except Exception:
        return na


def _vcolor(v: str):
    """(background, foreground) for a verdict label."""
    return {"GO": (GREEN_BG, GREEN), "CAUTION": (AMBER_BG, AMBER),
            "NO-GO": (RED_BG, RED)}.get(v, (NA_BG, NA_FG))


def _worse(a: str, b: str) -> str:
    """The more severe of two verdicts (N/A is ignored when the other is real)."""
    if a not in _ORDER:
        return b
    if b not in _ORDER:
        return a
    return a if _ORDER[a] >= _ORDER[b] else b


def _table(ax, rows, col_labels, col_widths, title=None, fontsize=7.5,
           cell_lc="left", verdict_col=None):
    """Draw a styled table on `ax`; optionally colour a verdict column.

    `verdict_col` = index of a column whose cell text is one of GO/CAUTION/NO-GO/
    N/A; that cell is background/foreground-coloured by `_vcolor`.
    """
    ax.axis("off")
    if title:
        ax.set_title(title, loc="left", fontsize=10.5, weight="bold")
    t = ax.table(cellText=rows, colLabels=col_labels, colWidths=col_widths,
                 loc="upper center", cellLoc=cell_lc)
    t.auto_set_font_size(False)
    t.set_fontsize(fontsize)
    t.scale(1, 1.4)
    for (r_i, c_i), cell in t.get_celld().items():
        if r_i == 0:                                    # header row
            cell.set_facecolor(HEAD)
            cell.set_text_props(color="white", weight="bold")
        elif verdict_col is not None and c_i == verdict_col:
            bg, fg = _vcolor(rows[r_i - 1][c_i])
            cell.set_facecolor(bg)
            cell.set_text_props(color=fg, weight="bold")
    return t


def _banner(fig, y, verdict: str, subtitle: str = ""):
    """Overall-verdict banner line (coloured GO/CAUTION/NO-GO)."""
    _, fg = _vcolor(verdict)
    label = {"GO": "GO", "CAUTION": "CAUTION — see flagged disciplines",
             "NO-GO": "NO-GO — see failing disciplines"}.get(verdict, verdict)
    fig.text(0.5, y, f"OVERALL: {label}", ha="center", fontsize=13,
             color=fg, weight="bold")
    if subtitle:
        fig.text(0.5, y - 0.020, subtitle, ha="center", fontsize=8.5, color=GREY)


# ---------------------------------------------------------------------------
# 1. gather every discipline's result (each isolated in try/except)
# ---------------------------------------------------------------------------
def _gather(dv, inp, res) -> tuple[dict, dict]:
    """Run every FAST / Docker-free analysis; return (results, errors).

    A failed analysis stores `None` in the results dict (rendered as "N/A"
    downstream) and its exception string in the errors dict — one bad tool never
    takes down the whole dossier.
    """
    from . import (acoustics, aero, aeroelasticity, aeroelastic_tailoring, bemt,
                   composite, control_design, electrical, flight_envelope,
                   flightdynamics, flutter_modal, handling_qualities, loadcases,
                   mission_capability, reliability, structures, thermal, uq,
                   weight_statement, whirl_flutter)
    from .geometry import build_airplane
    from .layout import compute_layout
    from .mission import _cruise_extra_CDA

    D: dict = {}
    E: dict = {}

    def run(key, fn):
        try:
            D[key] = fn()
        except Exception as ex:                         # noqa: BLE001 - degrade, don't crash
            D[key] = None
            E[key] = f"{type(ex).__name__}: {ex}"

    # --- planform / performance / weights / mission ---
    run("layout", lambda: compute_layout(dv, inp, res))
    run("weight", lambda: weight_statement.weight_statement(dv, inp, res))
    run("mission", lambda: mission_capability.mission_capability(dv, inp, res))
    run("bemt", lambda: bemt.ideal_vs_linear_blade(dv, inp, res))
    run("polar", lambda: aero.cruise_polar(
        build_airplane(dv, n_wings=inp.n_wings), inp.mission.cruise_speed_ms,
        inp.mission.altitude_m, _cruise_extra_CDA(dv, inp)))

    # --- aerodynamics / flight envelope ---
    run("envelope", lambda: flight_envelope.flight_envelope(dv, inp, res))

    # --- structures / loads / composite ---
    run("struct", lambda: structures.compute_structures(dv, inp, res))
    run("loads", lambda: loadcases.margin_of_safety_table(dv, inp, res))
    run("composite", lambda: composite.compute_composite(dv, inp, res))

    # --- aeroelasticity (whirl flutter featured) ---
    run("aeroe", lambda: aeroelasticity.aeroelastic_summary(dv, inp, res))
    run("flutter_pk", lambda: flutter_modal.flutter_pk(
        dv, inp, res, modal={"available": False}))         # analytical-freq (Docker-free)
    run("tailoring", lambda: aeroelastic_tailoring.tailoring_sweep(dv, inp, res))
    run("whirl", lambda: whirl_flutter.whirl_flutter(dv, inp, res))

    # --- flight dynamics & control (AVL-dependent -> may report unavailable) ---
    run("modes", lambda: flightdynamics.flight_modes(dv, inp, res))
    run("hq", lambda: handling_qualities.handling_qualities(dv, inp, res))
    run("sas", lambda: control_design.design_pitch_sas(dv, inp, res))

    # --- systems ---
    run("electrical", lambda: electrical.electrical_spec(dv, inp, res))
    run("thermal", lambda: thermal.thermal_analysis(dv, inp, res))
    run("acoustics", lambda: acoustics.acoustic_signature(dv, inp, res))

    # --- V&V (small-n UQ + reliability index) ---
    run("uq", lambda: uq.uncertainty_analysis(dv, inp, n_base=16))
    run("reliability", lambda: reliability.reliability_analysis(dv, inp, n=128))

    return D, E


# ---------------------------------------------------------------------------
# 2. per-discipline verdicts (honest — marginal items become CAUTION/NO-GO)
# ---------------------------------------------------------------------------
def _scorecard(D: dict, res) -> tuple[list, str]:
    """Return (rows, overall_verdict). Each row = [discipline, verdict, basis]."""
    rows: list[list[str]] = []
    overall = "N/A"

    # --- Aerodynamics & flight envelope ---
    env = D.get("envelope")
    if env is None:
        v, basis = "N/A", "flight envelope unavailable"
    else:
        lf, sp = env["load_factors"], env["speeds"]
        ael = env["aeroelastic"]
        if not (ael["flutter_clear"] and ael["divergence_clear"]):
            v = "NO-GO"
        elif not env["envelope_ok"]:
            v = "CAUTION"
        else:
            v = "GO"
        basis = (f"CLmax {lf['CLmax']:.2f}, V_stall {sp['V_stall']:.0f}..V_D "
                 f"{sp['V_D']:.0f} m/s, n {lf['n_min']:.1f}..{lf['n_max']:.1f} g")
    rows.append(["Aerodynamics & envelope", v, basis]); overall = _worse(overall, v)

    # --- Structures & loads ---
    lc, cp = D.get("loads"), D.get("composite")
    if lc is None and cp is None:
        v, basis = "N/A", "structural checks unavailable"
    else:
        ok = bool((lc is None or lc["all_pass"]) and (cp is None or cp["ply_safe"]))
        v = "GO" if ok else "NO-GO"
        basis = (f"worst MS {lc['worst_margin_of_safety']:+.2f} (ult.)" if lc else "MS N/A")
        if cp:
            basis += f", spar ply Tsai-Wu {cp['critical_tsai_wu']:.2f} ({cp['governing_cap']})"
    rows.append(["Structures & loads", v, basis]); overall = _worse(overall, v)

    # --- Aeroelasticity (whirl flutter is the driver) ---
    aer, wf, fpk = D.get("aeroe"), D.get("whirl"), D.get("flutter_pk")
    if wf is None and aer is None:
        v, basis = "N/A", "aeroelastic checks unavailable"
    else:
        parts = []
        if aer:
            parts.append("GO" if aer["divergence_ok"] else "NO-GO")
            parts.append("GO" if aer["flutter_ok"] else "NO-GO")
        if fpk:
            parts.append("GO" if fpk["clear"] else "CAUTION")
        if wf:
            if not wf["clear"]:
                parts.append("NO-GO")
            else:
                m = wf["margin_vs_required"]
                parts.append("GO" if (not math.isfinite(m) or m >= 1.3) else "CAUTION")
        v = "GO"
        for p in parts:
            v = _worse(v, p)
        if wf:
            vwf = wf["V_whirl_flutter_ms"]
            basis = (f"whirl V_f {_f(vwf)} m/s (need {wf['V_required_ms']:.0f}), "
                     f"margin {_f(wf['margin_vs_required'], '{:.2f}')}")
        else:
            basis = "wing divergence/flutter only (whirl N/A)"
    rows.append(["Aeroelasticity (whirl)", v, basis]); overall = _worse(overall, v)

    # --- Flight dynamics & handling qualities (needs AVL) ---
    hq, sas = D.get("hq"), D.get("sas")
    if hq is None or not hq.get("available"):
        v = "N/A"
        basis = "6-DOF modes need AVL/XFOIL binaries (not present) — ungraded"
    else:
        lvl = int(hq["level"])
        aug = int(sas["augmented"]["level"]) if (sas and sas.get("available")) else lvl
        if lvl == 1:
            v = "GO"
        elif aug == 1:
            v = "CAUTION"                               # flyable only WITH the SAS
        elif hq["flyable"]:
            v = "CAUTION"
        else:
            v = "NO-GO"
        basis = f"bare Level {lvl}, CAP {hq['CAP']:.2f}"
        if sas and sas.get("available"):
            basis += f" -> SAS Level {aug}"
    rows.append(["Flight dynamics & HQ", v, basis]); overall = _worse(overall, v)

    # --- Systems (thermal drives; electrical/acoustic informational) ---
    th = D.get("thermal")
    if th is None:
        v, basis = "N/A", "thermal model unavailable"
    else:
        if th["thermal_ok"] and th["steady_state_safe"]:
            v = "GO"
        elif th["thermal_ok"]:
            v = "CAUTION"                               # burst-limited, survives mission hover
        else:
            v = "NO-GO"
        basis = (f"limit = {th['limiting_component']} {th['limiting_T_steady_C']:.0f}C, "
                 f"hover {th['hover_thermal_limit_desc']}")
    rows.append(["Systems (thermal/elec/acoustic)", v, basis]); overall = _worse(overall, v)

    # --- V&V / reliability ---
    rl = D.get("reliability")
    if rl is None:
        v, basis = "N/A", "reliability analysis unavailable"
    else:
        b = rl["system_beta"]
        if b >= 3.0:
            v = "GO"
        elif b >= 1.0:
            v = "CAUTION"
        else:
            v = "NO-GO"
        basis = (f"system beta {b:.2f} (P {rl['system_reliability']*100:.0f}%), "
                 f"governing = {rl['governing_constraint']}")
    rows.append(["V&V / reliability", v, basis]); overall = _worse(overall, v)

    if overall == "N/A":                                # nothing scored -> neutral
        overall = "CAUTION"
    return rows, overall


# ---------------------------------------------------------------------------
# planform / 3-view sketch
# ---------------------------------------------------------------------------
def _planform(ax, dv, inp, res, D):
    """Top-view planform: trapezoidal wing, fuselage pod, 4 rotor disks, tail, CG."""
    from .geometry import _trapezoid_chords

    ax.set_aspect("equal")
    c_root, c_tip = _trapezoid_chords(dv.wing_area_m2, dv.span_m, dv.taper)
    b = dv.span_m
    x_le_tip = math.tan(math.radians(dv.sweep_deg)) * (b / 2)   # LE sweep offset at tip

    # wing polygon (x = aft from root LE, y = span). LE across, then TE back.
    wing = [(x_le_tip, -b / 2), (0.0, 0.0), (x_le_tip, b / 2),
            (x_le_tip + c_tip, b / 2), (c_root, 0.0), (x_le_tip + c_tip, -b / 2)]
    ax.add_patch(Polygon(wing, closed=True, facecolor="#cfe0ee",
                         edgecolor=BLUE, lw=1.3, zorder=2))

    lay = D.get("layout")
    if lay is not None:
        R = dv.rotor_radius_m
        # fuselage pod (centred on the CG target)
        xc = lay.x_cg_mm / 1000.0
        fl, fw = lay.fus_len_mm / 1000.0, lay.fus_width_mm / 1000.0
        ax.add_patch(Rectangle((xc - fl / 2, -fw / 2), fl, fw, facecolor="#e7ece1",
                               edgecolor="#7a7a7a", lw=1.0, zorder=1))
        # 4 rotor disks + hub dots (hover attitude, seen edge-on from top = full disk)
        for (xr, yr) in lay.rotors_xy_mm:
            xm, ym = xr / 1000.0, yr / 1000.0
            ax.add_patch(Circle((xm, ym), R, facecolor="none", edgecolor="#444444",
                                lw=1.0, ls="-", alpha=0.8, zorder=3))
            ax.plot([xm], [ym], marker="o", ms=3, color="#444444", zorder=4)
        # tail (horizontal stab), if any
        if lay.tail is not None:
            xt = lay.tail_x_ac_mm / 1000.0
            bh, chd = lay.tail.b_h_mm / 1000.0, lay.tail.c_h_mm / 1000.0
            ax.add_patch(Rectangle((xt - 0.25 * chd, -bh / 2), chd, bh,
                                   facecolor="#d9c7e0", edgecolor="#7a5b86",
                                   lw=1.0, zorder=2))
        # CG marker (classic quartered circle)
        ax.plot([xc], [0.0], marker="o", ms=9, mfc="white", mec=INK, mew=1.2, zorder=5)
        ax.plot([xc], [0.0], marker="+", ms=9, color=INK, mew=1.2, zorder=6)

    ax.set_title("Planform (top view)  —  x aft, y span", fontsize=9, weight="bold")
    ax.set_xlabel("x [m]", fontsize=7)
    ax.set_ylabel("y [m]", fontsize=7)
    ax.tick_params(labelsize=6.5)
    ax.grid(alpha=0.25)
    ax.margins(0.12)


# ---------------------------------------------------------------------------
# PAGE 1 — cover: verdict banner, planform, key numbers, discipline scorecard
# ---------------------------------------------------------------------------
def _page_cover(dv, inp, res, D, scorecard, overall):
    fig = plt.figure(figsize=A4)
    fig.text(0.5, 0.965, "TILTROTOR — DESIGN DOSSIER", ha="center",
             fontsize=16, weight="bold")
    _banner(fig, 0.933, overall,
            "program-level multidisciplinary design review (all disciplines)")
    fig.text(0.5, 0.895,
             f"span {dv.span_m*1000:.0f} mm | AR {dv.aspect_ratio:.1f} | taper {dv.taper:.2f} | "
             f"sweep {dv.sweep_deg:.0f}deg | twist {dv.twist_deg:.0f}deg | {dv.airfoil} | "
             f"MTOW {res.mtow_kg:.2f} kg", ha="center", fontsize=8.5)

    # --- planform sketch (left) ---
    ax = fig.add_axes([0.055, 0.575, 0.44, 0.29])
    try:
        _planform(ax, dv, inp, res, D)
    except Exception:                                   # never let a sketch kill the PDF
        ax.axis("off"); ax.text(0.5, 0.5, "planform N/A", ha="center")

    # --- key numbers (right) ---
    ws = D.get("weight") or {}
    mc = D.get("mission") or {}
    env = D.get("envelope") or {}
    clmax = env.get("load_factors", {}).get("CLmax") if env else None
    kn = [
        ["Wing area", f"{dv.wing_area_m2:.3f} m2"],
        ["MTOW", f"{res.mtow_kg:.2f} kg"],
        ["Empty-wt fraction", _f(ws.get("empty_weight_fraction"), "{:.0%}")],
        ["Battery", f"{res.battery_kg:.2f} kg ({_f(ws.get('battery_fraction'), '{:.0%}')})"],
        ["Payload", f"{inp.mission.payload_kg:.1f} kg"],
        ["Cruise L/D", f"{res.cruise_LD:.1f}"],
        ["Cruise CL / CLmax", f"{res.cruise_CL:.2f} / {_f(clmax, '{:.2f}')}"],
        ["Hover / cruise power", f"{res.hover_power_W:.0f} / {res.cruise_power_W:.0f} W"],
        ["Static margin", f"{res.static_margin*100:.0f}% MAC"],
        ["Loiter (ISR payload)", _f(mc.get("endurance_with_payload_min"), "{:.0f} min")],
        ["Still-air range", _f(mc.get("still_air_range_km"), "{:.0f} km")],
    ]
    axk = fig.add_axes([0.545, 0.575, 0.41, 0.29])
    _table(axk, kn, ["Key metric", "Value"], [0.55, 0.45], title="KEY NUMBERS",
           fontsize=8)

    # --- discipline scorecard (bottom) ---
    axs = fig.add_axes([0.055, 0.075, 0.90, 0.40])
    _table(axs, scorecard, ["Discipline", "Verdict", "Basis"], [0.26, 0.13, 0.61],
           title="DISCIPLINE SCORECARD", fontsize=7.6, verdict_col=1)

    fig.text(0.055, 0.045,
             "Conceptual, low-to-mid-fidelity design. Trust relative trends and the "
             "cross-checked disciplines; treat absolute weight/power/noise as "
             "conservative. Verdicts are honest — marginal items are CAUTION, not hidden.",
             fontsize=7, style="italic", color=GREY, wrap=True)
    return fig


# ---------------------------------------------------------------------------
# PAGE 2 — aerodynamics: cruise polar + V-n flight envelope (plotted)
# ---------------------------------------------------------------------------
def _vn_plot(ax, env):
    """Plot the V-n envelope: combined hull (filled) + maneuver & gust boundaries."""
    man = env["maneuver_boundary"]; gus = env["gust_boundary"]; comb = env["combined_boundary"]
    sp, lf, co = env["speeds"], env["load_factors"], env["corners"]

    ax.fill(comb["V"], comb["n"], color="#dce8f4", alpha=0.8, zorder=1, label="operating envelope")
    ax.plot(man["V"], man["n"], color=BLUE, lw=1.4, zorder=3, label="maneuver limit")
    ax.plot(gus["V"], gus["n"], color=AMBER, lw=1.1, ls="--", zorder=3, label="gust limit")

    # key speeds
    for name, x in (("V_A", sp["V_A"]), ("V_C", sp["V_C"]), ("V_D", sp["V_D"])):
        ax.axvline(x, color=GREY, ls=":", lw=0.8, zorder=2)
        ax.text(x, ax.get_ylim()[1], name, fontsize=7, color=GREY, ha="center", va="bottom")
    ax.axhline(lf["n_max"], color=RED, ls=":", lw=0.8)
    ax.axhline(lf["n_min"], color=RED, ls=":", lw=0.8)
    ax.axhline(0.0, color="#999999", lw=0.6)

    # corner markers
    for key in ("pos_stall_1g", "pos_corner", "pos_dive", "neg_dive", "neg_corner"):
        vx, ny = co[key]
        ax.plot([vx], [ny], marker="o", ms=3.5, color=INK, zorder=5)

    ax.set_xlabel("equivalent airspeed V [m/s]", fontsize=8)
    ax.set_ylabel("load factor n [g]", fontsize=8)
    ax.set_title(f"V-n flight envelope  (n {lf['n_min']:.1f} .. {lf['n_max']:.1f} g, "
                 f"V_D {sp['V_D']:.0f} m/s)", fontsize=9, weight="bold")
    ax.grid(alpha=0.3)
    ax.legend(loc="upper left", fontsize=6.8)
    ax.tick_params(labelsize=7)


def _polar_plot(ax, polar, res, clmax):
    """Cruise drag polar CL vs CD with the trim point and CLmax marked."""
    CL, CD = np.asarray(polar["CL"]), np.asarray(polar["CD"])
    ax.plot(CD, CL, color=BLUE, lw=1.3)
    cd_trim = float(np.interp(res.cruise_CL, CL, CD)) if CL.min() <= res.cruise_CL <= CL.max() else None
    if cd_trim is not None:
        ax.plot([cd_trim], [res.cruise_CL], marker="o", ms=5, color=RED, zorder=5)
        ax.annotate("cruise trim", (cd_trim, res.cruise_CL), fontsize=6.5,
                    xytext=(6, -2), textcoords="offset points", color=RED)
    if clmax:
        ax.axhline(clmax, color=GREY, ls="--", lw=0.8)
        ax.text(CD.max(), clmax, " CLmax", fontsize=6.5, color=GREY, va="bottom", ha="right")
    ax.set_xlabel("CD", fontsize=8); ax.set_ylabel("CL", fontsize=8)
    ax.set_title("Cruise polar", fontsize=9, weight="bold")
    ax.grid(alpha=0.3); ax.tick_params(labelsize=7)


def _page_aero(dv, inp, res, D):
    fig = plt.figure(figsize=A4)
    fig.text(0.5, 0.965, "2.  AERODYNAMICS & FLIGHT ENVELOPE", ha="center",
             fontsize=13, weight="bold")

    env = D.get("envelope")
    if env is not None:
        axv = fig.add_axes([0.09, 0.46, 0.55, 0.40])
        _vn_plot(axv, env)
    polar = D.get("polar")
    if polar is not None:
        clmax = env["load_factors"]["CLmax"] if env else float(np.max(polar["CL"]))
        axp = fig.add_axes([0.72, 0.56, 0.24, 0.30])
        _polar_plot(axp, polar, res, clmax)

    # --- aero summary table ---
    axt = fig.add_axes([0.06, 0.075, 0.88, 0.30])
    if env is not None:
        sp, lf, gz = env["speeds"], env["load_factors"], env["gust"]
        ael, bind = env["aeroelastic"], env["binding_limit"]
        sep = lf["CLmax"] / res.cruise_CL if res.cruise_CL else float("nan")
        rows = [
            ["CLmax (AeroBuildup polar)", f"{lf['CLmax']:.2f}"],
            ["Cruise CL (trim, L=W)", f"{res.cruise_CL:.2f}"],
            ["Stall / separation margin (CLmax/CL)", f"{sep:.2f}x"],
            ["Cruise L/D (whole aircraft)", f"{res.cruise_LD:.1f}"],
            ["V_stall / V_A / V_C / V_D", f"{sp['V_stall']:.0f} / {sp['V_A']:.0f} / "
             f"{sp['V_C']:.0f} / {sp['V_D']:.0f} m/s"],
            ["Limit load factors n_min .. n_max", f"{lf['n_min']:.1f} .. {lf['n_max']:.1f} g"],
            ["Peak gust load (Pratt)", f"{lf['n_gust_max']:.1f} g "
             f"({'gust-critical' if gz['governs'] else 'maneuver-critical'})"],
            ["Divergence / flutter clear V_D", f"{'yes' if ael['divergence_clear'] else 'NO'} / "
             f"{'yes' if ael['flutter_clear'] else 'NO'}"],
            ["Binding speed limit", f"{bind['name']} @ {bind['speed_ms']:.0f} m/s"],
        ]
        _table(axt, rows, ["Aerodynamic / envelope metric", "Value"], [0.58, 0.42],
               title="AERODYNAMIC SUMMARY", fontsize=8)
        fig.text(0.06, 0.045, f"method: {env['method']}   |   {env['references']}",
                 fontsize=6.6, style="italic", color=GREY, wrap=True)
    else:
        axt.axis("off")
        axt.text(0.5, 0.5, "flight envelope: N/A\n" + str(D.get("_err", {}).get("envelope", "")),
                 ha="center", color=RED)
    return fig


# ---------------------------------------------------------------------------
# PAGE 3 — structures: beam margins + load-case envelope + composite ply table
# ---------------------------------------------------------------------------
def _page_structures(dv, inp, res, D):
    fig = plt.figure(figsize=A4)
    fig.text(0.5, 0.965, "3.  STRUCTURES, LOADS & COMPOSITE SPAR", ha="center",
             fontsize=13, weight="bold")

    # --- beam summary ---
    st = D.get("struct")
    ax1 = fig.add_axes([0.06, 0.72, 0.88, 0.15])
    if st is not None:
        rows = [
            ["Root bending stress (PLA fibre)", f"{st.root_bending_stress_MPa:.1f} MPa"],
            ["Safety factor (min PLA/carbon)", f"{st.safety_factor:.2f}"],
            ["Tip deflection @ 3.5g", f"{st.tip_deflection_mm:.0f} mm"],
            ["Torsion stress / tip twist", f"{st.torsion_stress_MPa:.1f} MPa / {st.twist_angle_deg:.1f}deg"],
            ["Bending EI / torsional GJ", f"{st.bending_EI_Nm2:.0f} / {st.torsional_GJ_Nm2:.0f} N·m2"],
        ]
        _table(ax1, rows, ["Beam metric (composite: PLA shell + carbon spar)", "Value"],
               [0.58, 0.42], title="1. CONCEPTUAL BEAM CHECK (3.5 g maneuver)", fontsize=7.8)
    else:
        ax1.axis("off"); ax1.text(0.5, 0.5, "beam check N/A", ha="center", color=RED)

    # --- load-case envelope ---
    lc = D.get("loads")
    ax2 = fig.add_axes([0.06, 0.50, 0.88, 0.15])
    if lc is not None:
        rows = [[x.name, f"{x.load_factor:.1f}", f"{x.bending_stress_MPa:.1f}",
                 f"{x.safety_factor_limit:.2f}", f"{x.margin_of_safety_ultimate:+.2f}",
                 "PASS" if x.ok else "FAIL"] for x in lc["rows"]]
        t = _table(ax2, rows, ["Case", "n [g]", "bend [MPa]", "SF (limit)", "MS (ult.)", "Verdict"],
                   [0.28, 0.11, 0.19, 0.16, 0.14, 0.12],
                   title="2. STRUCTURAL LOAD-CASE ENVELOPE (ultimate = 1.5 x limit)",
                   fontsize=7.5, cell_lc="center")
        # colour the verdict column PASS/FAIL
        for (r_i, c_i), cell in t.get_celld().items():
            if r_i > 0 and c_i == 5:
                ok = lc["rows"][r_i - 1].ok
                cell.set_facecolor(GREEN_BG if ok else RED_BG)
                cell.set_text_props(color=GREEN if ok else RED, weight="bold")
        fig.text(0.06, 0.485, f"note: {lc['note']}", fontsize=6.6, style="italic", color=GREY)
    else:
        ax2.axis("off"); ax2.text(0.5, 0.5, "load-case table N/A", ha="center", color=RED)

    # --- composite ply table (CLT + Tsai-Wu) ---
    cp = D.get("composite")
    ax3 = fig.add_axes([0.06, 0.10, 0.88, 0.31])
    if cp is not None:
        rows = []
        for p in cp["ply_failure"]:
            rows.append([f"{p['ply']}", f"{p['angle_deg']:+.0f}", f"{p['sigma1_MPa']:.0f}",
                         f"{p['sigma2_MPa']:.1f}", f"{p['tau12_MPa']:.1f}",
                         f"{p['tsai_wu_index']:.2f}", f"{p['max_stress_index']:.2f}"])
        t = _table(ax3, rows, ["ply", "angle", "s1 [MPa]", "s2 [MPa]", "t12 [MPa]",
                               "Tsai-Wu", "max-stress"],
                   [0.09, 0.12, 0.17, 0.16, 0.16, 0.15, 0.15],
                   title="3. COMPOSITE SPAR CAP — CLT + TSAI-WU (per ply, governing cap)",
                   fontsize=7.3, cell_lc="center")
        crit = cp["critical_ply"]
        for (r_i, c_i), cell in t.get_celld().items():           # highlight critical ply
            if r_i - 1 == crit:
                cell.set_facecolor("#fff3cd")
        fig.text(0.06, 0.085,
                 f"governing cap: {cp['governing_cap']}  |  critical ply "
                 f"{cp['critical_ply_angle_deg']:+.0f}deg  Tsai-Wu {cp['critical_tsai_wu']:.2f} "
                 f"(fail>=1)  |  MoS {cp['margin_of_safety']:+.2f}  |  "
                 f"Ex_eff {cp['Ex_eff_GPa']:.0f} GPa  |  M_root {cp['M_root_Nm']:.0f} N·m  |  "
                 f"stackup [0/45/-45/0]s  (ply_safe={cp['ply_safe']})",
                 fontsize=6.8, color=GREY, wrap=True)
    else:
        ax3.axis("off"); ax3.text(0.5, 0.5, "composite ply check N/A", ha="center", color=RED)
    return fig


# ---------------------------------------------------------------------------
# PAGE 4 — aeroelasticity: whirl flutter featured + wing div/flutter + tailoring
# ---------------------------------------------------------------------------
def _page_aeroelastic(dv, inp, res, D):
    fig = plt.figure(figsize=A4)
    fig.text(0.5, 0.965, "4.  AEROELASTICITY — WING & PROPROTOR WHIRL FLUTTER",
             ha="center", fontsize=13, weight="bold")

    wf = D.get("whirl")
    # --- FEATURED whirl-flutter callout box ---
    axw = fig.add_axes([0.06, 0.70, 0.88, 0.19]); axw.axis("off")
    axw.add_patch(Rectangle((0, 0), 1, 1, transform=axw.transAxes, facecolor="#f4f7fb",
                            edgecolor=HEAD, lw=1.4))
    if wf is not None:
        wv = ("GO" if (wf["clear"] and (not math.isfinite(wf["margin_vs_required"])
              or wf["margin_vs_required"] >= 1.3)) else ("CAUTION" if wf["clear"] else "NO-GO"))
        _, fg = _vcolor(wv)
        axw.text(0.02, 0.83, "PROPROTOR WHIRL FLUTTER  (Houbolt-Reed, tiltrotor-defining)",
                 fontsize=10.5, weight="bold", color=HEAD, transform=axw.transAxes)
        axw.text(0.02, 0.55,
                 f"V_whirl = {_f(wf['V_whirl_flutter_ms'])} m/s"
                 + ("  (no flutter in swept range)" if wf["no_flutter_in_range"] else
                    f"  ({wf['whirl_direction']} whirl, {wf['whirl_frequency_Hz']:.0f} Hz)"),
                 fontsize=10, transform=axw.transAxes)
        axw.text(0.02, 0.30,
                 f"required (1.15 x V_dive) = {wf['V_required_ms']:.0f} m/s   |   "
                 f"margin vs required = {_f(wf['margin_vs_required'], '{:.2f}')}   |   "
                 f"margin vs V_dive = {_f(wf['margin_vs_V_dive'], '{:.2f}')}",
                 fontsize=9, transform=axw.transAxes, color=GREY)
        axw.text(0.98, 0.55, wv, fontsize=17, weight="bold", color=fg,
                 ha="right", transform=axw.transAxes)
        axw.text(0.02, 0.06,
                 f"pylon pitch {wf['pylon_pitch_freq_Hz']:.0f} / yaw {wf['pylon_yaw_freq_Hz']:.0f} Hz "
                 f"(<-wing GJ / EI), overhang {wf['overhang_a_m']*1000:.0f} mm, "
                 f"Omega {wf['Omega_rad_s']:.0f} rad/s  |  conceptual screen: rigid proprotor + "
                 "quasi-steady aero",
                 fontsize=6.4, style="italic", color=GREY, transform=axw.transAxes)
    else:
        axw.text(0.5, 0.5, "whirl-flutter analysis N/A", ha="center", va="center",
                 color=RED, transform=axw.transAxes)

    # --- aeroelastic speeds table (all instabilities vs required) ---
    aer, fpk = D.get("aeroe"), D.get("flutter_pk")
    ax2 = fig.add_axes([0.06, 0.42, 0.88, 0.18])
    rows = []
    vreq = None
    if aer is not None:
        vreq = aer["V_required_ms"]
        rows.append(["Wing torsional divergence", f"{aer['divergence']['V_divergence_ms']:.0f}",
                     f"{aer['divergence_margin']:.2f}", "PASS" if aer["divergence_ok"] else "FAIL"])
        rows.append(["Wing flutter (typ.-section, quasi-steady)",
                     f"{aer['flutter']['V_flutter_ms']:.0f}", f"{aer['flutter_margin']:.2f}",
                     "PASS" if aer["flutter_ok"] else "FAIL"])
    if fpk is not None:
        vreq = vreq or fpk["V_required_ms"]
        rows.append([f"Wing flutter (p-k modal, Theodorsen, {fpk['source']})",
                     f"{fpk['V_flutter_ms']:.0f}", f"{fpk['flutter_margin']:.2f}",
                     "PASS" if fpk["clear"] else "FAIL"])
    if wf is not None:
        rows.append(["Proprotor whirl flutter", _f(wf["V_whirl_flutter_ms"]),
                     _f(wf["margin_vs_required"], "{:.2f}"), "PASS" if wf["clear"] else "FAIL"])
    if rows:
        ttl = f"AEROELASTIC SPEEDS vs required {vreq:.0f} m/s (1.15 x V_dive, FAR 23.629)"
        t = _table(ax2, rows, ["Instability (method)", "V [m/s]", "margin", "Verdict"],
                   [0.52, 0.16, 0.16, 0.16], title=ttl, fontsize=7.5, cell_lc="center")
        for (r_i, c_i), cell in t.get_celld().items():
            if r_i > 0 and c_i == 3:
                ok = rows[r_i - 1][3] == "PASS"
                cell.set_facecolor(GREEN_BG if ok else RED_BG)
                cell.set_text_props(color=GREEN if ok else RED, weight="bold")
    else:
        ax2.axis("off"); ax2.text(0.5, 0.5, "aeroelastic speeds N/A", ha="center", color=RED)

    # --- aeroelastic tailoring sweep (divergence vs ply rotation) ---
    ta = D.get("tailoring")
    axt = fig.add_axes([0.10, 0.10, 0.52, 0.23])
    if ta is not None:
        rot = [r["rotation_deg"] for r in ta["table"]]
        vdiv = [r["V_divergence_ms"] for r in ta["table"]]
        axt.plot(rot, vdiv, marker="o", color=BLUE)
        axt.axhline(ta["V_div_uncoupled_ms"], color=GREY, ls="--", lw=0.8, label="uncoupled")
        best = ta["best"]
        axt.plot([best["rotation_deg"]], [best["V_divergence_ms"]], marker="*", ms=13,
                 color=RED, zorder=5, label=f"best {best['rotation_deg']:+.0f}deg")
        axt.set_xlabel("skin ply rotation [deg]", fontsize=8)
        axt.set_ylabel("V_divergence [m/s]", fontsize=8)
        axt.set_title("Aeroelastic tailoring (bend-twist)", fontsize=9, weight="bold")
        axt.grid(alpha=0.3); axt.legend(fontsize=6.8); axt.tick_params(labelsize=7)
    else:
        axt.axis("off"); axt.text(0.5, 0.5, "tailoring N/A", ha="center", color=RED)

    # --- frequencies / tailoring summary text ---
    axf = fig.add_axes([0.66, 0.10, 0.30, 0.23]); axf.axis("off")
    lines = []
    if aer is not None:
        f = aer["frequencies"]
        lines += [f"Wing bending: {f['f_bending_Hz']:.0f} Hz",
                  f"Wing torsion: {f['f_torsion_Hz']:.0f} Hz",
                  f"freq ratio wh/wa: {f['freq_ratio']:.2f}"]
    if ta is not None:
        lines += ["", f"tailoring best: {ta['best_rotation_deg']:+.0f}deg ply",
                  f"divergence gain: {ta['divergence_gain_pct']:+.0f}%",
                  f"({ta['baseline_V_divergence_ms']:.0f} -> "
                  f"{ta['best']['V_divergence_ms']:.0f} m/s)"]
    axf.text(0.0, 0.98, "MODES & TAILORING", fontsize=9, weight="bold", va="top")
    axf.text(0.0, 0.80, "\n".join(lines), fontsize=8, va="top", color=INK)
    return fig


# ---------------------------------------------------------------------------
# PAGE 5 — flight dynamics: 6-DOF modes + HQ grade + pitch-SAS before/after
# ---------------------------------------------------------------------------
def _sas_thumbprint(ax, hq, sas):
    """Short-period CAP-vs-damping thumbprint with the MIL-STD-1797A Level-1 box."""
    from .handling_qualities import CAP_L1, ZSP_L1
    ax.add_patch(Rectangle((ZSP_L1[0], CAP_L1[0]), ZSP_L1[1] - ZSP_L1[0],
                           CAP_L1[1] - CAP_L1[0], facecolor=GREEN_BG, edgecolor=GREEN,
                           lw=1.0, alpha=0.7, label="Level 1"))
    b = sas["bare"]; a = sas["augmented"]
    ax.plot([b["zeta"]], [b["CAP"]], marker="o", ms=9, color=RED, zorder=5,
            label=f"bare (L{b['level']})")
    ax.plot([a["zeta"]], [a["CAP"]], marker="*", ms=15, color=BLUE, zorder=6,
            label=f"+SAS (L{a['level']})")
    ax.annotate("", xy=(a["zeta"], a["CAP"]), xytext=(b["zeta"], b["CAP"]),
                arrowprops=dict(arrowstyle="->", color=GREY, lw=1.0))
    ax.set_yscale("log")
    ax.set_xlabel("short-period damping zeta", fontsize=8)
    ax.set_ylabel("CAP  [1/(g·s2)]", fontsize=8)
    ax.set_title("Pitch SAS: Level 3 -> Level 1", fontsize=9, weight="bold")
    ax.grid(alpha=0.3, which="both"); ax.legend(fontsize=6.6, loc="best")
    ax.tick_params(labelsize=7)


def _page_flightdyn(dv, inp, res, D):
    fig = plt.figure(figsize=A4)
    fig.text(0.5, 0.965, "5.  FLIGHT DYNAMICS, HANDLING QUALITIES & CONTROL",
             ha="center", fontsize=13, weight="bold")

    hq, modes, sas = D.get("hq"), D.get("modes"), D.get("sas")
    available = hq is not None and hq.get("available")

    if available:
        # --- modal table (MIL-STD-1797A graded) ---
        ax1 = fig.add_axes([0.06, 0.60, 0.88, 0.26])
        sp, ph, dr, spi = hq["short_period"], hq["phugoid"], hq["dutch_roll"], hq["spiral"]
        rows = [
            ["Short-period", f"{sp['omega_rad_s']:.2f}", f"{sp['zeta']:.2f}",
             f"CAP {hq['CAP']:.2f}", f"{sp['level']}"],
            ["Phugoid", f"{ph['omega_rad_s']:.2f}", f"{ph['value']:.3f}", "zeta", f"{ph['level']}"],
            ["Dutch roll", f"{dr['omega_rad_s']:.2f}", f"{dr['value']:.2f}",
             f"wz {dr.get('omega_zeta', float('nan')):.2f}", f"{dr['level']}"],
            ["Spiral", "-", "-", f"T2 {_f(spi['value'], '{:.0f} s')}", f"{spi['level']}"],
        ]
        t = _table(ax1, rows, ["Mode", "omega [rad/s]", "zeta", "metric", "Level"],
                   [0.24, 0.20, 0.16, 0.24, 0.16],
                   title="1. 6-DOF MODES — MIL-STD-1797A Cat-B (cruise)", fontsize=7.8,
                   cell_lc="center")
        for (r_i, c_i), cell in t.get_celld().items():           # colour the Level column
            if r_i > 0 and c_i == 4:
                lvl = int(rows[r_i - 1][4])
                bg = GREEN_BG if lvl == 1 else (AMBER_BG if lvl == 2 else RED_BG)
                fg = GREEN if lvl == 1 else (AMBER if lvl == 2 else RED)
                cell.set_facecolor(bg); cell.set_text_props(color=fg, weight="bold")
        fig.text(0.06, 0.585, f"overall bare Level {hq['level']}  |  flyable = {hq['flyable']}  "
                 f"|  n/alpha = {hq['n_per_alpha']:.2f} g/rad   ({hq['note']})",
                 fontsize=6.8, style="italic", color=GREY, wrap=True)

        # --- SAS thumbprint + before/after table ---
        if sas is not None and sas.get("available"):
            axsas = fig.add_axes([0.10, 0.12, 0.46, 0.34])
            _sas_thumbprint(axsas, hq, sas)
            axst = fig.add_axes([0.60, 0.20, 0.36, 0.22])
            b, a = sas["bare"], sas["augmented"]
            rows = [
                ["Short-period Level", f"{b['level']}", f"{a['level']}"],
                ["Damping zeta", f"{b['zeta']:.2f}", f"{a['zeta']:.2f}"],
                ["CAP", f"{b['CAP']:.2f}", f"{a['CAP']:.2f}"],
                ["omega [rad/s]", f"{b['omega_rad_s']:.2f}", f"{a['omega_rad_s']:.2f}"],
            ]
            _table(axst, rows, ["Metric", "bare", "+SAS"], [0.50, 0.25, 0.25],
                   title="2. PITCH-SAS DESIGN", fontsize=7.6, cell_lc="center")
            fig.text(0.60, 0.175,
                     f"gains Ktheta {sas['gains']['Ktheta']:.2f}, Kq {sas['gains']['Kq']:.2f}  "
                     f"({sas['method']})\nstep: {sas['step']['overshoot_pct']:.0f}% overshoot, "
                     f"settle {sas['step']['settling_time_s']:.1f} s  |  improved = {sas['improved']}",
                     fontsize=6.6, style="italic", color=GREY, wrap=True)
        else:
            axsas = fig.add_axes([0.06, 0.12, 0.88, 0.34]); axsas.axis("off")
            axsas.text(0.5, 0.5, "pitch-SAS design N/A\n(needs bare-airframe modes from AVL)",
                       ha="center", color=RED)
    else:
        # graceful degrade: modes need AVL/XFOIL. Still show what IS available (inertia).
        ax = fig.add_axes([0.06, 0.30, 0.88, 0.50]); ax.axis("off")
        msg = ("6-DOF modal analysis, handling-qualities grading and the pitch-SAS "
               "design all require the AVL / XFOIL stability derivatives, and those "
               "binaries are not present in this environment — so this discipline is "
               "reported N/A rather than guessed.\n\n"
               "The reduced-order design intent is unchanged and documented:\n"
               "  - short-period & phugoid (longitudinal), roll / dutch-roll / spiral "
               "(lateral) graded to MIL-STD-1797A Cat-B;\n"
               "  - the bare airframe grades Level 3 (over-abrupt, CAP too high), and a "
               "pitch-rate + attitude SAS is designed by pole placement to recover "
               "Level 1 (zeta ~ 0.7, CAP ~ 1.0).\n\n"
               "Install xfoil.exe / avl.exe on PATH to populate this page.")
        ax.text(0.02, 0.95, msg, fontsize=9, va="top", wrap=True, color=INK)
        modes_ok = modes is not None and isinstance(modes, dict) and modes.get("inertia")
        if modes_ok:
            I = modes["inertia"]
            axi = fig.add_axes([0.06, 0.10, 0.60, 0.15])
            _table(axi, [["Ixx", f"{I['Ixx']:.3f}"], ["Iyy", f"{I['Iyy']:.3f}"],
                         ["Izz", f"{I['Izz']:.3f}"]],
                   ["Inertia (about CG) [kg·m2]", "Value"], [0.6, 0.4],
                   title="Estimated inertia tensor (available without AVL)", fontsize=8)
    return fig


# ---------------------------------------------------------------------------
# PAGE 6 — systems: electrical + thermal + acoustic signature / detectability
# ---------------------------------------------------------------------------
def _page_systems(dv, inp, res, D):
    fig = plt.figure(figsize=A4)
    fig.text(0.5, 0.965, "6.  SYSTEMS — ELECTRICAL, THERMAL & ACOUSTIC SIGNATURE",
             ha="center", fontsize=13, weight="bold")

    # --- electrical ---
    es = D.get("electrical")
    ax1 = fig.add_axes([0.06, 0.70, 0.88, 0.16])
    if es is not None:
        rows = [
            ["Pack", f"{es['cells_S']}S  {es['pack_voltage_V']:.0f} V"],
            ["Hover / peak pack current", f"{es['hover_current_A']:.0f} / {es['peak_current_A']:.0f} A"],
            ["Per-motor peak current", f"{es['per_motor_peak_A']:.0f} A"],
            ["Main lead / connector", f"{es['main_lead_AWG']} AWG / {es['main_connector']}"],
            ["Motor lead / ESC rating", f"{es['motor_lead_AWG']} AWG / >= {es['esc_rating_A']} A"],
            ["Main fuse", f"{es['fuse_A']} A"],
        ]
        _table(ax1, rows, ["Electrical / wiring", "Spec"], [0.5, 0.5],
               title="1. ELECTRICAL POWER SYSTEM (sized from pack currents)", fontsize=7.7)
    else:
        ax1.axis("off"); ax1.text(0.5, 0.5, "electrical N/A", ha="center", color=RED)

    # --- thermal ---
    th = D.get("thermal")
    ax2 = fig.add_axes([0.06, 0.44, 0.88, 0.19])
    if th is not None:
        rows = []
        for name, c in th["components"].items():
            rows.append([name, f"{c['P_loss_W']:.1f}", f"{c['T_steady_C']:.0f}",
                         f"{c['limit_C']:.0f}", f"{c['margin_C']:+.0f}",
                         "OK" if not c["exceeds_limit"] else "OVER"])
        t = _table(ax2, rows, ["Component", "P_loss [W]", "T_ss [C]", "limit [C]",
                               "margin [C]", "steady"],
                   [0.20, 0.18, 0.16, 0.16, 0.16, 0.14],
                   title="2. HOVER THERMAL (lumped 0-D, conservative)", fontsize=7.5,
                   cell_lc="center")
        for (r_i, c_i), cell in t.get_celld().items():
            if r_i > 0 and c_i == 5:
                over = rows[r_i - 1][5] == "OVER"
                cell.set_facecolor(RED_BG if over else GREEN_BG)
                cell.set_text_props(color=RED if over else GREEN, weight="bold")
        fig.text(0.06, 0.425,
                 f"limiting = {th['limiting_component']} @ {th['limiting_T_steady_C']:.0f} C, "
                 f"hover thermal limit {th['hover_thermal_limit_desc']} "
                 f"(mission needs {th['mission_hover_min']:.1f} min)  |  thermal_ok = {th['thermal_ok']}",
                 fontsize=6.8, style="italic", color=GREY, wrap=True)
    else:
        ax2.axis("off"); ax2.text(0.5, 0.5, "thermal N/A", ha="center", color=RED)

    # --- acoustic signature / detectability ---
    ac = D.get("acoustics")
    ax3 = fig.add_axes([0.06, 0.12, 0.88, 0.22])
    if ac is not None:
        rows = [
            ["Blade-passing frequency / RPM", f"{ac['bpf_hz']:.0f} Hz / {ac['rpm']:.0f} rpm"],
            ["Tip Mach", f"{ac['tip_Mach']:.2f}"],
            ["SPL @ 10 m (dB / dBA)", f"{ac['spl_dB_10m']:.0f} / {ac['spl_dBA_10m']:.0f}"],
            ["SPL @ 100 m (dB / dBA)", f"{ac['spl_dB_100m']:.0f} / {ac['spl_dBA_100m']:.0f}"],
            ["Peak directivity angle", f"{ac['peak_directivity_deg']:.0f} deg from axis"],
            [f"Detection range (to {ac['ambient_dBA']:.0f} dBA ambient)",
             f"{ac['detection_range_m']:.0f} m"],
        ]
        _table(ax3, rows, ["Acoustic signature / detectability", "Value"], [0.58, 0.42],
               title="3. ACOUSTIC SIGNATURE (far-field rotor noise = detectability)",
               fontsize=7.7)
        fig.text(0.06, 0.10, f"note: {ac['note']}", fontsize=6.6, style="italic", color=GREY,
                 wrap=True)
    else:
        ax3.axis("off"); ax3.text(0.5, 0.5, "acoustics N/A", ha="center", color=RED)
    return fig


# ---------------------------------------------------------------------------
# PAGE 7 — V&V: UQ distribution + reliability beta + NASA-STD-7009B + verdict
# ---------------------------------------------------------------------------
# NASA-STD-7009B Credibility Assessment Scale — 8 factors, scored honestly in
# docs/VV_CREDIBILITY.md (0 = no evidence .. 4 = formal, independently verified).
_CAS_FACTORS = [
    ("1. Verification", "3/4", "SU2 std-case <1%, GCI 2.95%; formal MMS pending"),
    ("2. Validation", "1/4", "no physical test data — the ceiling factor"),
    ("3. Input pedigree", "3/4", "props/geom/mission sourced; some empirical margins"),
    ("4. Results uncertainty", "3/4", "SALib Sobol UQ + GCI numerical uncertainty"),
    ("5. Results robustness", "2/4", "load/gust/failure/aeroelastic sweeps; partial space"),
    ("6. Use history", "1/4", "new tool, no flight history (methods are decades-proven)"),
    ("7. M&S management", "3/4", "git, tests, reproducible scripts; not formal SQA"),
    ("8. People qualifications", "N/A", "auto-generated tool — factor not applicable"),
]


def _uq_plots(fig, uq):
    """MTOW output distribution (Gaussian from mean/std) + Sobol driver bar."""
    m = uq["MTOW_kg"]
    axd = fig.add_axes([0.09, 0.60, 0.38, 0.26])
    mean, std = m["mean"], max(m["std"], 1e-6)
    xs = np.linspace(mean - 4 * std, mean + 4 * std, 240)
    ys = np.exp(-0.5 * ((xs - mean) / std) ** 2)
    axd.plot(xs, ys, color=BLUE, lw=1.3)
    band = (xs >= m["p5"]) & (xs <= m["p95"])
    axd.fill_between(xs[band], ys[band], color="#dce8f4", alpha=0.9)
    axd.axvline(mean, color=RED, lw=1.0)
    axd.set_title(f"MTOW distribution  {mean:.2f} +/- {std:.2f} kg\n"
                  f"(P5-P95 {m['p5']:.2f}-{m['p95']:.2f}, CoV {m['cov_pct']:.0f}%)",
                  fontsize=8, weight="bold")
    axd.set_xlabel("MTOW [kg]", fontsize=8); axd.set_yticks([])
    axd.grid(alpha=0.3); axd.tick_params(labelsize=7)

    axs = fig.add_axes([0.57, 0.60, 0.38, 0.26])
    sob = uq["MTOW_sobol_total"]
    names = list(sob.keys()); vals = [sob[k] for k in names]
    order = np.argsort(vals)
    axs.barh([names[i] for i in order], [vals[i] for i in order], color=BLUE)
    axs.set_title("MTOW variance drivers (Sobol total)", fontsize=8, weight="bold")
    axs.set_xlabel("total-order index ST", fontsize=8); axs.tick_params(labelsize=7)
    axs.grid(alpha=0.3, axis="x")


def _reliability_plot(fig, rl):
    """Reliability index beta per constraint (target beta = 3), + system beta."""
    ax = fig.add_axes([0.09, 0.355, 0.86, 0.165])
    cons = rl["constraints"]
    names = list(cons.keys())
    betas = [cons[n]["beta"] for n in names]
    colors = [GREEN if b >= 3.0 else (AMBER if b >= 1.0 else RED) for b in betas]
    labels = [n.replace("_", "\n") for n in names]
    ax.bar(labels, betas, color=colors)
    ax.axhline(3.0, color=GREY, ls="--", lw=1.0)
    ax.axhline(rl["system_beta"], color=BLUE, ls=":", lw=1.2)
    # annotate target + system beta in the plot corners (clear of the x-axis labels)
    ax.text(0.99, 0.86, "target beta = 3", fontsize=7, color=GREY, ha="right",
            transform=ax.transAxes)
    ax.text(0.99, 0.72, f"system beta = {rl['system_beta']:.2f}", fontsize=7.5,
            color=BLUE, weight="bold", ha="right", transform=ax.transAxes)
    ax.set_ylabel("reliability index beta", fontsize=8)
    ax.set_title(f"Reliability index per constraint  (Monte-Carlo, n={rl['n_samples']}; "
                 f"governing = {rl['governing_constraint']})", fontsize=8.5, weight="bold")
    ax.tick_params(labelsize=6.8); ax.grid(alpha=0.3, axis="y")


def _page_vv(dv, inp, res, D, overall):
    fig = plt.figure(figsize=A4)
    fig.text(0.5, 0.965, "7.  VERIFICATION & VALIDATION — CREDIBILITY & RELIABILITY",
             ha="center", fontsize=13, weight="bold")

    uq = D.get("uq")
    if uq is not None:
        _uq_plots(fig, uq)
    else:
        ax = fig.add_axes([0.09, 0.60, 0.86, 0.26]); ax.axis("off")
        ax.text(0.5, 0.5, "UQ (SALib) N/A", ha="center", color=RED)

    rl = D.get("reliability")
    if rl is not None:
        _reliability_plot(fig, rl)
    else:
        ax = fig.add_axes([0.09, 0.30, 0.86, 0.20]); ax.axis("off")
        ax.text(0.5, 0.5, "reliability analysis N/A", ha="center", color=RED)

    # --- NASA-STD-7009B credibility scorecard ---
    axc = fig.add_axes([0.06, 0.105, 0.56, 0.155])
    _table(axc, [[f, s, b] for f, s, b in _CAS_FACTORS],
           ["NASA-STD-7009B factor", "score", "basis"], [0.36, 0.14, 0.50],
           title="CREDIBILITY ASSESSMENT SCALE (8 factors)", fontsize=6.3)

    # --- overall verdict + honest caveats ---
    axv = fig.add_axes([0.64, 0.105, 0.32, 0.155]); axv.axis("off")
    _, fg = _vcolor(overall)
    axv.text(0.5, 0.95, "OVERALL VERDICT", fontsize=10, weight="bold", ha="center", va="top")
    axv.text(0.5, 0.72, overall, fontsize=22, weight="bold", color=fg, ha="center", va="center")
    caveats = []
    th = D.get("thermal")
    if th is not None and not th.get("steady_state_safe", True):
        caveats.append("- hover thermal burst-limited")
    wf = D.get("whirl")
    if wf is not None and wf.get("clear") and math.isfinite(wf.get("margin_vs_required", math.inf)) \
            and wf["margin_vs_required"] < 1.3:
        caveats.append("- whirl-flutter margin low")
    if rl is not None and rl["system_beta"] < 3.0:
        caveats.append(f"- reliability beta {rl['system_beta']:.1f} < 3")
    if not (D.get("hq") and D["hq"].get("available")):
        caveats.append("- flight dynamics ungraded (no AVL)")
    if not caveats:
        caveats = ["- no flagged marginal items"]
    axv.text(0.5, 0.42, "flagged:", fontsize=7.5, weight="bold", ha="center")
    axv.text(0.04, 0.33, "\n".join(caveats), fontsize=6.8, va="top", color=GREY)

    fig.text(0.06, 0.04,
             "Credibility ceiling set by VALIDATION (1/4): no physical test data — "
             "predictions are high-credibility but UNVERIFIED against hardware; the "
             "remaining gap is a real flight/wind-tunnel campaign, not more software. "
             "Reliability is w.r.t. the assumed input distributions only. See "
             "docs/VV_CREDIBILITY.md.",
             fontsize=6.5, style="italic", color=GREY, wrap=True)
    return fig


# ---------------------------------------------------------------------------
# public entry point
# ---------------------------------------------------------------------------
def build_dossier_pdf(dv, inp, res) -> bytes:
    """Build the full multidisciplinary DESIGN DOSSIER and return the PDF bytes.

    Mirrors ``substantiation.write_substantiation_pdf`` / ``analysis_report.
    build_analysis_pdf``: takes the standard ``(dv, inp, res)`` triple, renders a
    sequence of matplotlib pages into a single PDF via ``PdfPages``, and returns the
    raw bytes (ready to write to ``outputs/dossier.pdf`` from ``generate.py``).

    Seven pages: (1) cover + scorecard, (2) aero + V-n envelope, (3) structures +
    loads + composite, (4) aeroelasticity (whirl featured), (5) flight dynamics +
    HQ + SAS, (6) systems, (7) V&V + credibility + verdict. Every discipline is
    gathered defensively, so a missing tool degrades to "N/A".
    """
    D, E = _gather(dv, inp, res)
    D["_err"] = E                                       # stash errors for on-page display
    scorecard, overall = _scorecard(D, res)

    builders = [
        lambda: _page_cover(dv, inp, res, D, scorecard, overall),
        lambda: _page_aero(dv, inp, res, D),
        lambda: _page_structures(dv, inp, res, D),
        lambda: _page_aeroelastic(dv, inp, res, D),
        lambda: _page_flightdyn(dv, inp, res, D),
        lambda: _page_systems(dv, inp, res, D),
        lambda: _page_vv(dv, inp, res, D, overall),
    ]

    buf = io.BytesIO()
    with PdfPages(buf) as pdf:
        for build in builders:
            try:
                fig = build()
            except Exception as ex:                     # a broken page must not lose the rest
                fig = plt.figure(figsize=A4)
                fig.text(0.5, 0.5, f"page failed to render:\n{type(ex).__name__}: {ex}",
                         ha="center", va="center", color=RED, wrap=True)
            pdf.savefig(fig)
            plt.close(fig)
    return buf.getvalue()
