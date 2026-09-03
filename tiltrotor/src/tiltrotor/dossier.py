"""DESIGN DOSSIER — the program-level, all-disciplines design report (PDF).

`substantiation.py` proves REQUIREMENTS COMPLIANCE (target -> achieved -> verdict)
and `analysis_report.py` plots the flight-dynamics time histories. This module sits
ABOVE both: it is the single "here is the aircraft, and here is every discipline's
verdict" document a program review board reads front-to-back — a military-style
DESIGN DOSSIER. It aggregates the WHOLE multidisciplinary design into one PDF:

  1. COVER      — planform sketch, key numbers, a discipline SCORECARD with the overall
                  GO / CAUTION / NO-GO verdict, and the TOP RECOMMENDATIONS.
  2. AERODYNAMICS — cruise polar + the certified-style V-n flight envelope (plotted).
  3. STRUCTURES — beam margins, the load-case envelope, the ply-level (CLT + Tsai-Wu)
                  composite spar-cap check, and the Docker-guarded shell-FEM status.
  4. WHIRL FLUTTER — the DEFINITIVE proprotor whirl-flutter result: the rigid
                  (false-pass) -> flap + real-blade-nu -> +delta3 progression and the
                  honest verdict (bare marginal, clears with the standard delta3), plus
                  the BLADE structural dynamics that ground it.
  5. WING AEROELASTICITY & CONVERSION CORRIDOR — wing divergence/flutter/p-k, aeroelastic
                  tailoring, and the plotted tiltrotor CONVERSION CORRIDOR.
  6. FLIGHT DYNAMICS — the 6-DOF modes, MIL-STD-1797A handling-qualities grade, the
                  pitch-SAS (before/after), and the gain-SCHEDULED SAS across the envelope.
  7. MISSION PERFORMANCE — the plotted PAYLOAD-RANGE diagram and the mission-energy /
                  state-of-charge trace vs the installed battery.
  8. SYSTEMS    — electrical power/wiring, hover thermal limits, and the acoustic
                  signature / detectability.
  9. V&V        — UQ output distribution + Sobol drivers, the reliability index beta
                  per constraint, the NASA-STD-7009B credibility scorecard, and the
                  overall honest verdict.

DESIGN PRINCIPLE — be honest. Every discipline is run in a try/except so a missing
tool degrades to "N/A" rather than failing the whole PDF, and the marginal/failing
items (whirl-flutter margin, conversion-corridor width, hover thermal limit, system
reliability, mission-reserve bite) are shown IN the verdict, never hidden. Pure
aggregation of already-computed, already-tested values — matplotlib figures rendered
to a multi-page PDF (matches `substantiation.py`). No new physics; Docker-dependent
items (shell FEM) are guarded and degrade to their Docker-free fallback.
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
        build_airplane(dv, n_wings=inp.n_wings, material=inp.material),
        inp.mission.cruise_speed_ms,
        inp.mission.altitude_m, _cruise_extra_CDA(dv, inp)))

    # --- aerodynamics / flight envelope ---
    run("envelope", lambda: flight_envelope.flight_envelope(dv, inp, res))

    # --- structures / loads / composite ---
    run("struct", lambda: structures.compute_structures(dv, inp, res))
    run("loads", lambda: loadcases.margin_of_safety_table(dv, inp, res))
    run("skin_buckling", lambda: structures.skin_buckling_margin(dv, inp, res))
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

    # --- NEWER analyses (added since the dossier was first written) -----------
    # Imported lazily inside each runner so one broken module degrades to "N/A"
    # rather than taking the whole gather down at import time.
    def _whirl_assess():
        from . import whirl_assessment
        return whirl_assessment.whirl_assessment(dv, inp, res)
    run("whirl_assess", _whirl_assess)          # the DEFINITIVE whirl-flutter verdict

    def _blade():
        from . import blade_structure
        return blade_structure.blade_dynamics(dv, inp, res)
    run("blade", _blade)                        # proprotor blade structural dynamics

    def _corridor():
        from . import conversion_corridor
        return conversion_corridor.conversion_corridor(dv, inp, res)
    run("corridor", _corridor)                  # the tiltrotor conversion corridor

    def _gain_sched():
        from . import control_schedule
        return control_schedule.gain_schedule(dv, inp, res)
    run("gain_sched", _gain_sched)              # gain-scheduled pitch SAS (all-envelope)

    def _mprofile():
        from . import performance
        from .mission_capability import ISR_PAYLOAD_POWER_W
        return performance.mission_profile(dv, inp, res, isr_payload_W=ISR_PAYLOAD_POWER_W)
    run("mprofile", _mprofile)                  # mission energy vs battery (ISR sensor on)

    def _payrange():
        from . import performance
        return performance.payload_range(dv, inp, res)
    run("payrange", _payrange)                  # payload-range / payload-endurance sweep

    def _shell_fem():
        from . import fem_shell
        return fem_shell.wing_fem_shell(dv, inp, res)   # needs Docker -> {available:False}
    run("shell_fem", _shell_fem)                # composite shell FEM (Docker-guarded)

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

    # --- Aeroelasticity: proprotor WHIRL FLUTTER (the definitive, honest result) ---
    # Prefer the composed whirl_assessment (rigid -> flap+real-blade-nu -> +delta3);
    # fall back to the rigid-only whirl_flutter screen if it is unavailable.
    wa = D.get("whirl_assess")
    aer, wf, fpk = D.get("aeroe"), D.get("whirl"), D.get("flutter_pk")
    if wa is None and wf is None and aer is None:
        v, basis = "N/A", "aeroelastic checks unavailable"
    else:
        v = "GO"
        if aer:                                          # wing div/flutter still gate hard
            v = _worse(v, "GO" if aer["divergence_ok"] else "NO-GO")
            v = _worse(v, "GO" if aer["flutter_ok"] else "NO-GO")
        if fpk:
            v = _worse(v, "GO" if fpk["clear"] else "CAUTION")
        if wa is not None:                               # the definitive proprotor result
            if wa["clears_bare_design"]:
                v = _worse(v, "GO")
            elif wa["clears_with_realistic_delta3"]:
                v = _worse(v, "CAUTION")                 # marginal-but-curable (standard delta-3)
            else:
                v = _worse(v, "NO-GO")
            basis = (f"bare(real nu {wa['blade_flap_nu_computed']:.2f}) "
                     f"{wa['V_whirl_flap_real_nu_ms']:.1f}<{wa['V_required_ms']:.0f} m/s; "
                     f"+d3-15deg->{wa['V_whirl_flap_real_nu_delta3_realistic_ms']:.1f} "
                     f"{'clears' if wa['clears_with_realistic_delta3'] else 'short'}")
        elif wf:
            if not wf["clear"]:
                v = _worse(v, "NO-GO")
            else:
                m = wf["margin_vs_required"]
                v = _worse(v, "GO" if (not math.isfinite(m) or m >= 1.3) else "CAUTION")
            basis = (f"whirl V_f {_f(wf['V_whirl_flutter_ms'])} m/s (need "
                     f"{wf['V_required_ms']:.0f}), margin "
                     f"{_f(wf['margin_vs_required'], '{:.2f}')}")
        else:
            basis = "wing divergence/flutter only (whirl N/A)"
    rows.append(["Aeroelasticity (whirl flutter)", v, basis]); overall = _worse(overall, v)

    # --- Conversion corridor (the tiltrotor-defining flight-envelope deliverable) ---
    cc = D.get("corridor")
    if cc is None:
        v, basis = "N/A", "conversion corridor unavailable"
    else:
        nb = cc["narrowest"]
        whirl0, vdive = cc["V_whirl_flutter_ms"], cc["V_dive_ms"]
        whirl_thin = math.isfinite(whirl0) and whirl0 < 1.15 * vdive
        if not cc["corridor_exists"]:
            v = "NO-GO"
        elif nb["binding_limit"] == "whirl" or whirl_thin:
            v = "CAUTION"                                # exists, but whirl-adjacent fast side
        else:
            v = "GO"
        basis = (f"{'EXISTS' if cc['corridor_exists'] else 'CLOSED'}; narrowest "
                 f"{nb['width_ms']:.0f} m/s @ {nb['tilt_deg']:.0f}deg "
                 f"(fast side: {nb['binding_limit']}; whirl onset {_f(whirl0)} m/s)")
    rows.append(["Conversion corridor", v, basis]); overall = _worse(overall, v)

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
        gsc = D.get("gain_sched")
        if gsc and gsc.get("available"):
            basis += f"; sched SAS L{gsc['worst_aug_level']} all-envelope"
    rows.append(["Flight dynamics & control", v, basis]); overall = _worse(overall, v)

    # --- Mission performance (payload-range / mission energy vs battery) ---
    mp, pr = D.get("mprofile"), D.get("payrange")
    if mp is None and pr is None:
        v, basis = "N/A", "mission performance unavailable"
    elif mp is not None:
        if mp["fits_battery"]:
            v = "GO"
        elif mp["fits_usable"]:
            v = "CAUTION"                                # closes, but eats into the reserve
        else:
            v = "NO-GO"
        basis = (f"{mp['total_energy_Wh']:.0f}/{mp['usable_energy_Wh']:.0f} Wh (ISR on), "
                 f"ends {mp['soc_end']*100:.0f}%<{mp['reserve_fraction']*100:.0f}% reserve")
        if pr is not None:
            basis += f"; ferry {pr['max_range_point']['range_km']:.0f} km"
    else:
        v = "GO" if pr is not None else "N/A"
        mr = pr["max_range_point"]
        basis = f"ferry range {mr['range_km']:.0f} km, endurance {mr['endurance_min']:.0f} min"
    rows.append(["Mission performance", v, basis]); overall = _worse(overall, v)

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
        _se = rl.get("system_reliability_stderr")
        _pm = f"+/-{_se*100:.1f}" if _se is not None else ""
        basis = (f"system beta {b:.2f} (P {rl['system_reliability']*100:.1f}{_pm}%, "
                 f"n={rl.get('n_samples', '?')}), "
                 f"governing = {rl['governing_constraint']}")
    rows.append(["V&V / reliability", v, basis]); overall = _worse(overall, v)

    if overall == "N/A":                                # nothing scored -> neutral
        overall = "CAUTION"
    return rows, overall


def _recommendations(D: dict, dv=None, inp=None, res=None) -> list[str]:
    """Top program-level recommendations, generated from the flagged/marginal items.

    Honest and specific: names the fix (delta-3, robust mode, thermal-limited hover),
    not a vague "improve X". Empty-list-safe (returns a positive closure note).
    """
    recs: list[str] = []

    # --- fixed-pitch proprotor: where this design sits in its flyable window --------
    # A fixed-pitch proprotor is bounded BELOW by blade stall in hover and ABOVE by
    # windmilling in cruise. Being inside is not the same as being safely inside: the
    # weights that fly at all span only about +/-13% of MTOW, which ordinary build and
    # mission variation can cross.
    pi = getattr(res, "prop_info", None) or {} if res is not None else {}
    tm, hm = pi.get("hover_thrust_margin"), pi.get("cruise_rpm_headroom")
    if tm is not None and tm < 0.15:
        recs.append(
            f"Rotor sits near the HOVER-STALL edge of its flyable window (static thrust "
            f"only {tm * 100:.0f}% above the hover requirement). A heavier build or a "
            f"bigger payload pushes it out entirely — grow the rotor, raise the blade "
            f"solidity, or hold the build weight.")
    if hm is not None and hm < 0.15:
        recs.append(
            f"Rotor sits near the CRUISE-WINDMILL edge (only {hm * 100:.0f}% of rotor-"
            f"speed headroom left in cruise). The hover-trimmed blade angle is close to "
            f"the cruise inflow angle — shrink the rotor or raise the tip speed.")

    # --- architecture conditionals this design depends on ---------------------------
    if inp is not None:
        from .config import TiltConfig
        if getattr(inp, "tilt", None) == TiltConfig.FRONT2:
            recs.append(
                "FRONT2 requires FOLDING props or an ESC that parks the stopped blades "
                "streamwise: a fixed-pitch prop cannot feather, and the architecture's "
                "advantage over ALL4 reverses once the stopped-blade drag coefficient "
                "passes ~0.4-0.8 (blades halted at an arbitrary azimuth).")
        if getattr(inp, "tilt", None) == TiltConfig.LIFT_CRUISE:
            recs.append(
                "LIFT_CRUISE requires the four lift props to be TWO-BLADED and the "
                "ESCs to PARK them blade-along-stream in cruise: measured on a "
                "QuadPlane, four props parked parallel add f=2.9e-3 m^2 of drag area "
                "against 22.3e-3 m^2 perpendicular (7.7x, comparable to the whole "
                "airframe). GL-10 flight experience: brake power had to be raised "
                "before props would even fold/park. This is a firmware requirement, "
                "not a default.")
            # ...and what it costs when it does not work. Measured 2026-09-02 on this
            # design by sweeping `stopped_blade_cd`: the aircraft tolerates a parked
            # coefficient up to 0.190, 1.3x the 0.15 it is designed to. A sloppy park
            # (blades ~45 deg off, Cd ~0.40) puts it 2.4 over penalty and 6.47 kg; an
            # UNPARKED rotor (Cd ~1.16, the measured 7.7x) does not close at all --
            # the mass spiral runs until the blade cannot hover the thrust.
            recs.append(
                "PARKING IS A SINGLE POINT OF FAILURE, not a nicety: this design "
                "tolerates a stopped-blade drag coefficient of only 0.190 against the "
                "0.15 it assumes (1.3x). At 0.40 (blades ~45 deg off) it is over its "
                "limits; unparked it does not close at all. Verify ESC blade-parking "
                "on the bench before first cruise, and treat a parking failure as a "
                "land-immediately condition.")
            try:
                from .flight import lift_cruise_transition_time
                _tt = lift_cruise_transition_time(dv, inp, res)
                if _tt.get("applicable"):
                    recs.append(
                        "TRANSITION TIME rests on the nose prop's STATIC thrust, which "
                        "is not measured. The cruise propeller is sized for cruise DRAG "
                        f"({_tt['thrust_cruise_N']:.1f} N) but must accelerate the "
                        f"aircraft to {_tt['airspeed_min_ms']:.1f} m/s alone. Ideal disk "
                        f"power gives {_tt['thrust_static_ideal_N']:.1f} N static "
                        f"({_tt['static_over_cruise']:.1f}x) and "
                        f"{_tt['t_optimistic_s']:.0f} s; at cruise thrust alone it is "
                        f"{_tt['t_pessimistic_s']:.0f} s. ArduPilot aborts the "
                        "transition at Q_TRANS_FAIL (parameter range 0-20 s) into "
                        "QLand/QRTL, so the pessimistic end does NOT fit. A bench "
                        "thrust test at V=0 collapses the band and is the single most "
                        "useful measurement before first flight.")
            except Exception:
                pass
        if getattr(inp, "hub_faired", True) is False:
            recs.append(
                "Fit printed spinners over the four rotor hubs: bare hubs cost about "
                "14% of the whole airframe drag area, at essentially no mass.")

    wa = D.get("whirl_assess")
    if wa is not None:
        if not wa["clears_bare_design"] and wa["clears_with_realistic_delta3"]:
            md = wa.get("min_abs_delta3_that_clears_deg")
            md_s = f", min |delta3| ~ {md:.0f}deg" if md is not None else ""
            recs.append(
                f"Add pitch-flap delta-3 >= {abs(wa['delta3_realistic_deg']):.0f}deg "
                f"(XV-15/V-22 standard{md_s}): the bare gimbal whirl speed is marginal "
                f"({wa['V_whirl_flap_real_nu_ms']:.1f} < {wa['V_required_ms']:.0f} m/s) "
                f"and delta-3 lifts it clear "
                f"({wa['V_whirl_flap_real_nu_delta3_realistic_ms']:.1f} m/s).")
        elif not wa["design_clears_whirl_flutter"]:
            recs.append(
                "Reduce proprotor tip speed and/or stiffen the pylon: whirl flutter is "
                "NOT cleared even with a realistic delta-3 — a design change is required.")
    rl = D.get("reliability")
    if rl is not None and rl["system_beta"] < 3.0:
        recs.append(
            f"Run the robust / RBDO design mode: system reliability beta = "
            f"{rl['system_beta']:.1f} < 3 target (governing constraint: "
            f"{rl['governing_constraint']}).")
    th = D.get("thermal")
    if th is not None and not th.get("steady_state_safe", True):
        recs.append(
            f"Treat hover as THERMAL-LIMITED ({th['limiting_component']} @ "
            f"{th['limiting_T_steady_C']:.0f}C steady): cap sustained hover to the burst "
            f"budget or add cooling.")
    cc = D.get("corridor")
    if cc is not None and cc.get("corridor_exists"):
        nb, whirl0, vdive = cc["narrowest"], cc["V_whirl_flutter_ms"], cc["V_dive_ms"]
        if nb["binding_limit"] == "whirl" or (math.isfinite(whirl0) and whirl0 < 1.15 * vdive):
            recs.append(
                f"Widen the conversion corridor near airplane mode (narrowest "
                f"{nb['width_ms']:.0f} m/s @ {nb['tilt_deg']:.0f}deg): the same delta-3 / "
                f"reduced tip speed that cures whirl also pushes the fast side out.")
    mp = D.get("mprofile")
    if mp is not None and not mp["fits_battery"] and mp["fits_usable"]:
        recs.append(
            "ISR sensor draw eats into the battery reserve on the full mission — add "
            "pack capacity or trim the loiter budget to hold the reserve.")
    if not (D.get("hq") and D["hq"].get("available")):
        recs.append(
            "Install AVL/XFOIL on PATH to grade flight dynamics & handling qualities "
            "(6-DOF modes, SAS and the gain schedule are currently ungraded).")
    if not recs:
        recs = ["No blocking actions — every discipline closes with margin."]
    return recs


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
def _page_cover(dv, inp, res, D, scorecard, overall, recs):
    fig = plt.figure(figsize=A4)
    fig.text(0.5, 0.972, "TILTROTOR — DESIGN DOSSIER", ha="center",
             fontsize=16, weight="bold")
    _banner(fig, 0.943, overall,
            "program-level multidisciplinary design review (all disciplines)")
    fig.text(0.5, 0.906,
             f"span {dv.span_m*1000:.0f} mm | AR {dv.aspect_ratio:.1f} | taper {dv.taper:.2f} | "
             f"sweep {dv.sweep_deg:.0f}deg | twist {dv.twist_deg:.0f}deg | {dv.airfoil} | "
             f"MTOW {res.mtow_kg:.2f} kg", ha="center", fontsize=8.5)

    # --- planform sketch (left) ---
    ax = fig.add_axes([0.055, 0.615, 0.44, 0.27])
    try:
        _planform(ax, dv, inp, res, D)
    except Exception:                                   # never let a sketch kill the PDF
        ax.axis("off"); ax.text(0.5, 0.5, "planform N/A", ha="center")

    # --- key numbers (right) ---
    ws = D.get("weight") or {}
    mc = D.get("mission") or {}
    env = D.get("envelope") or {}
    pr = D.get("payrange")
    wa = D.get("whirl_assess")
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
    ]
    if pr is not None:
        cp = pr["corner_point"]; mr = pr["max_range_point"]
        kn.append(["Range: corner / ferry",
                   f"{cp['range_km']:.0f} / {mr['range_km']:.0f} km"])
    else:
        kn.append(["Still-air range", _f(mc.get("still_air_range_km"), "{:.0f} km")])
    if wa is not None:
        kn.append(["Whirl V_f  real nu (+d3)",
                   f"{wa['V_whirl_flap_real_nu_ms']:.0f}->"
                   f"{wa['V_whirl_flap_real_nu_delta3_realistic_ms']:.0f} "
                   f"(req {wa['V_required_ms']:.0f}) m/s"])
    axk = fig.add_axes([0.545, 0.605, 0.41, 0.285])
    _table(axk, kn, ["Key metric", "Value"], [0.52, 0.48], title="KEY NUMBERS",
           fontsize=7.6)

    # --- discipline scorecard (middle) ---
    axs = fig.add_axes([0.055, 0.315, 0.90, 0.255])
    _table(axs, scorecard, ["Discipline", "Verdict", "Basis"], [0.24, 0.14, 0.62],
           title="DISCIPLINE SCORECARD", fontsize=7.3, verdict_col=1)

    # --- top recommendations (bottom, boxed) ---
    import textwrap
    axr = fig.add_axes([0.055, 0.075, 0.90, 0.175]); axr.axis("off")
    axr.add_patch(Rectangle((0, 0), 1, 1, transform=axr.transAxes, facecolor="#fbf7f0",
                            edgecolor=AMBER, lw=1.2))
    axr.text(0.012, 0.90, "TOP RECOMMENDATIONS", fontsize=9.5, weight="bold",
             color=HEAD, transform=axr.transAxes, va="top")
    lines = []
    for i, r in enumerate(recs[:5], 1):
        wrapped = textwrap.fill(r, width=118, subsequent_indent="   ")
        lines.append(f"{i}. {wrapped}")
    axr.text(0.012, 0.74, "\n".join(lines), fontsize=6.9, transform=axr.transAxes,
             va="top", color=INK)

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

    # --- composite SHELL FEM status (needs Docker) -> falls back to the ply check ---
    sf = D.get("shell_fem")
    if isinstance(sf, dict) and sf.get("available"):
        sb = sf.get("solid_baseline") if isinstance(sf.get("solid_baseline"), dict) else {}
        ratio = sf.get("shell_over_solid_tip_ratio")
        fig.text(0.06, 0.052,
                 f"shell FEM (CalculiX S6, {sf.get('n_nodes','?')} nodes): thin-wall tip "
                 f"defl {sf['tip_deflection_mm']:.1f} mm, max skin {sf['max_vm_MPa']:.0f} MPa"
                 + (f" (~{ratio:.0f}x the solid-PLA {_f((sb or {}).get('tip_deflection_mm'), '{:.1f}')} mm)"
                    if ratio else "")
                 + " — the realistic thin-walled result.",
                 fontsize=6.4, color=GREY, wrap=True)
    else:
        reason = sf.get("reason", "unavailable") if isinstance(sf, dict) else "unavailable"
        fig.text(0.06, 0.052,
                 f"composite SHELL FEM (CalculiX S6, needs Docker): {reason} — the "
                 f"Docker-free CLT + Tsai-Wu ply check above stands in (same 30%-chord spar cap).",
                 fontsize=6.4, style="italic", color=GREY, wrap=True)
    return fig


# ---------------------------------------------------------------------------
# PAGE 4 — PROPROTOR WHIRL FLUTTER (the definitive progression) + BLADE DYNAMICS
# ---------------------------------------------------------------------------
def _whirl_progression_plot(ax, wa):
    """Bar chart of V_whirl across the five fidelity rungs vs the required speed.

    rigid (false pass) -> flap+assumed nu -> flap+REAL nu (governing) -> +delta3.
    Bars are green if they clear the FAR-23.629 required speed, red if they do not;
    the governing bare case is outlined; the required speed is a dashed line.
    """
    keys = ["rigid", "flap_assumed_nu", "flap_real_nu",
            "flap_real_nu_delta3_realistic", "flap_real_nu_delta3_best"]
    short = ["rigid\n(false pass)", "flap\nassumed nu", "flap\nREAL nu*",
             "+d3 -15deg", "+d3 best"]
    cases = wa["cases"]
    vals = [cases[k]["V_whirl_ms"] for k in keys]
    clears = [cases[k]["clear"] for k in keys]
    vreq = wa["V_required_ms"]
    xs = list(range(len(keys)))
    colors = [GREEN if c else RED for c in clears]
    bars = ax.bar(xs, vals, color=colors, alpha=0.85, zorder=2)
    bars[2].set_edgecolor(INK); bars[2].set_linewidth(2.0)     # governing case outline
    ax.axhline(vreq, color=INK, ls="--", lw=1.2, zorder=3)
    ax.text(len(keys) - 0.5, vreq, f" required {vreq:.0f}", fontsize=6.8, color=INK,
            va="bottom", ha="right")
    for x, v in zip(xs, vals):
        ax.text(x, v, f"{v:.0f}", fontsize=6.6, ha="center", va="bottom", color=INK)
    ax.set_xticks(xs); ax.set_xticklabels(short, fontsize=6.4)
    ax.set_ylabel("V_whirl [m/s]", fontsize=8)
    ax.set_title("Whirl-flutter progression (bar >= dashed = clears)", fontsize=9,
                 weight="bold")
    ax.set_ylim(0, max(vals + [vreq]) * 1.18)
    ax.grid(alpha=0.3, axis="y"); ax.tick_params(labelsize=7)


def _page_whirl(dv, inp, res, D):
    fig = plt.figure(figsize=A4)
    fig.text(0.5, 0.965,
             "4.  AEROELASTICITY — PROPROTOR WHIRL FLUTTER (DEFINITIVE) & BLADE DYNAMICS",
             ha="center", fontsize=11.5, weight="bold")

    wa = D.get("whirl_assess")
    wf = D.get("whirl")
    # --- FEATURED definitive whirl-flutter callout box ---
    axw = fig.add_axes([0.06, 0.72, 0.88, 0.185]); axw.axis("off")
    axw.add_patch(Rectangle((0, 0), 1, 1, transform=axw.transAxes, facecolor="#f4f7fb",
                            edgecolor=HEAD, lw=1.4))
    if wa is not None:
        # honest verdict: bare marginal-but-curable -> CAUTION; clears bare -> GO; else NO-GO
        if wa["clears_bare_design"]:
            wv = "GO"
        elif wa["clears_with_realistic_delta3"]:
            wv = "CAUTION"
        else:
            wv = "NO-GO"
        _, fg = _vcolor(wv)
        axw.text(0.02, 0.87, "PROPROTOR WHIRL FLUTTER (tiltrotor-defining)",
                 fontsize=10.5, weight="bold", color=HEAD, transform=axw.transAxes)
        axw.text(0.02, 0.62,
                 f"GOVERNING (flap, real nu={wa['blade_flap_nu_computed']:.2f}):  V_f = "
                 f"{wa['V_whirl_flap_real_nu_ms']:.1f} "
                 f"{'>=' if wa['clears_bare_design'] else '<'} req "
                 f"{wa['V_required_ms']:.1f} m/s",
                 fontsize=9.5, transform=axw.transAxes)
        axw.text(0.02, 0.40,
                 f"rigid {wa['V_whirl_rigid_ms']:.0f} (false pass)  ->  "
                 f"assumed nu=1.1 {wa['V_whirl_flap_assumed_nu_ms']:.0f} (falsely fails)  ->  "
                 f"REAL nu {wa['V_whirl_flap_real_nu_ms']:.0f} (+{wa['nu_speed_shift_ms']:.0f} m/s)",
                 fontsize=8, transform=axw.transAxes, color=GREY)
        md = wa.get("min_abs_delta3_that_clears_deg")
        d3line = (f"+ realistic delta3 = {wa['delta3_realistic_deg']:.0f}deg -> "
                  f"{wa['V_whirl_flap_real_nu_delta3_realistic_ms']:.1f} m/s "
                  f"({'CLEARS' if wa['clears_with_realistic_delta3'] else 'still short'})"
                  + (f"; min |delta3| ~ {md:.0f}deg" if md is not None else ""))
        axw.text(0.02, 0.20, d3line, fontsize=8.5, transform=axw.transAxes, color=INK)
        axw.text(0.985, 0.86, wv, fontsize=16, weight="bold", color=fg,
                 ha="right", va="top", transform=axw.transAxes)
        axw.text(0.02, 0.03,
                 "honest verdict: bare gimballed proprotor is MARGINAL (fails by a hair on "
                 "the real blade stiffness); the standard XV-15/V-22 delta-3 clears it.",
                 fontsize=6.3, style="italic", color=GREY, transform=axw.transAxes)
    elif wf is not None:                                 # fallback: rigid-only screen
        wv = ("GO" if (wf["clear"] and (not math.isfinite(wf["margin_vs_required"])
              or wf["margin_vs_required"] >= 1.3)) else ("CAUTION" if wf["clear"] else "NO-GO"))
        _, fg = _vcolor(wv)
        axw.text(0.02, 0.75, "PROPROTOR WHIRL FLUTTER (rigid Houbolt-Reed screen)",
                 fontsize=10.5, weight="bold", color=HEAD, transform=axw.transAxes)
        axw.text(0.02, 0.42, f"V_whirl = {_f(wf['V_whirl_flutter_ms'])} m/s (need "
                 f"{wf['V_required_ms']:.0f}); the composed whirl_assessment is N/A.",
                 fontsize=9, transform=axw.transAxes)
        axw.text(0.98, 0.55, wv, fontsize=17, weight="bold", color=fg, ha="right",
                 transform=axw.transAxes)
    else:
        axw.text(0.5, 0.5, "whirl-flutter analysis N/A", ha="center", va="center",
                 color=RED, transform=axw.transAxes)

    # --- whirl progression bar chart (left) ---
    if wa is not None:
        axb = fig.add_axes([0.085, 0.40, 0.50, 0.26])
        try:
            _whirl_progression_plot(axb, wa)
        except Exception:
            axb.axis("off"); axb.text(0.5, 0.5, "progression plot N/A", ha="center", color=RED)

    # --- blade structural dynamics table (right) ---
    bd = D.get("blade")
    axbd = fig.add_axes([0.60, 0.395, 0.36, 0.275])
    if bd is not None:
        safe = bd["blade_safe"]
        rows = [
            ["Flap nu (= om_flap/Om)", f"{bd['flap_freq_per_rev']:.2f} /rev"],
            ["Lag / torsion freq", f"{bd['lag_freq_per_rev']:.1f} / {bd['torsion_freq_per_rev']:.1f} /rev"],
            ["Root CF tension", f"{bd['root_tension_N']:.0f} N"],
            ["Root CF / combined stress", f"{bd['root_cf_stress_MPa']:.1f} / {bd['combined_root_stress_MPa']:.1f} MPa"],
            ["Blade MoS (ult.)", f"{bd['margin_of_safety']:+.2f}"],
            ["Tip deflection (rotating)", f"{bd['tip_deflection_mm']:.1f} mm"],
            ["Resonance margin", f"{bd['resonance_margin_per_rev']:.2f} /rev "
             f"({'NEAR' if bd['near_resonance'] else 'clear'})"],
            ["RPM (Omega)", f"{bd['rpm']:.0f} rpm"],
        ]
        _table(axbd, rows, [f"Blade dynamics [{'safe' if safe else 'CHECK'}]", "Value"],
               [0.56, 0.44], title="BLADE STRUCTURAL DYNAMICS", fontsize=7.2)
    else:
        axbd.axis("off"); axbd.text(0.5, 0.5, "blade dynamics N/A", ha="center", color=RED)

    # --- five-case progression table (bottom) ---
    axp = fig.add_axes([0.06, 0.085, 0.88, 0.22])
    if wa is not None:
        keys = ["rigid", "flap_assumed_nu", "flap_real_nu",
                "flap_real_nu_delta3_realistic", "flap_real_nu_delta3_best"]
        cases = wa["cases"]
        rows = [[cases[k]["label"], f"{cases[k]['V_whirl_ms']:.1f}",
                 "PASS" if cases[k]["clear"] else "FAIL"] for k in keys]
        t = _table(axp, rows, ["Whirl-flutter case (rung of the fidelity ladder)",
                               "V_f [m/s]", "vs req"],
                   [0.66, 0.17, 0.17],
                   title=f"WHIRL-FLUTTER CASES vs required {wa['V_required_ms']:.0f} m/s "
                         f"(1.15 x V_dive, FAR/CS-23.629)", fontsize=7.2, cell_lc="left")
        for (r_i, c_i), cell in t.get_celld().items():
            if r_i > 0 and c_i == 2:
                ok = rows[r_i - 1][2] == "PASS"
                cell.set_facecolor(GREEN_BG if ok else RED_BG)
                cell.set_text_props(color=GREEN if ok else RED, weight="bold")
            if r_i - 1 == 2 and c_i == 0:               # highlight the governing case
                cell.set_facecolor("#fff3cd")
        fig.text(0.06, 0.062,
                 "GOVERNING = flap + REAL nu (gimballed proprotor as specified, ideal "
                 "gimbal, no delta-3). The key fidelity gain is feeding the gimbal-whirl "
                 "model the blade's OWN computed flap nu instead of the hand-picked 1.1.",
                 fontsize=6.5, style="italic", color=GREY, wrap=True)
    else:
        axp.axis("off"); axp.text(0.5, 0.5, "whirl-flutter cases N/A", ha="center", color=RED)
    return fig


# ---------------------------------------------------------------------------
# PAGE 5 — WING aeroelasticity (divergence/flutter/tailoring) + CONVERSION CORRIDOR
# ---------------------------------------------------------------------------
def _corridor_plot(ax, cc):
    """Conversion corridor: safe airspeed band (V_low..V_high) vs nacelle tilt angle,
    with the whirl / structural / power high-edge candidates overlaid and the
    narrowest point marked. Nacelle 90deg = helicopter, 0deg = airplane."""
    t = np.asarray(cc["tilts_deg"]); lo = np.asarray(cc["V_low_ms"])
    hi = np.asarray(cc["V_high_ms"])
    ax.fill_between(t, lo, hi, where=(hi > lo), color="#dce8f4", alpha=0.85,
                    zorder=1, label="conversion corridor")
    ax.plot(t, lo, color=BLUE, lw=1.4, zorder=3, label="V_low (stall/handover)")
    ax.plot(t, hi, color=INK, lw=1.4, zorder=3, label="V_high (safe max)")
    # high-edge candidate boundaries (clipped for readability)
    ymax = float(np.nanmax(hi)) * 1.25
    for arr, c, lbl in ((cc["V_whirl_ms"], RED, "whirl flutter"),
                        (cc["V_struct_ms"], AMBER, "structural V_D"),
                        (cc["V_power_ms"], GREEN, "power/thrust")):
        a = np.asarray(arr, dtype=float)
        a = np.where(np.isfinite(a), a, np.nan)
        ax.plot(t, np.clip(a, 0, ymax), color=c, lw=0.9, ls="--", alpha=0.8, zorder=2,
                label=lbl)
    nb = cc["narrowest"]
    ax.plot([nb["tilt_deg"]], [0.5 * (nb["V_low_ms"] + nb["V_high_ms"])], marker="*",
            ms=14, color="#8e44ad", zorder=6,
            label=f"narrowest {nb['width_ms']:.0f} m/s")
    ax.set_xlim(max(t), min(t))                          # 90deg (heli) on left -> 0deg (airplane)
    ax.set_ylim(0, ymax)
    ax.set_xlabel("nacelle tilt [deg]  (90 = helicopter, 0 = airplane)", fontsize=8)
    ax.set_ylabel("airspeed V [m/s]", fontsize=8)
    ax.set_title(f"Conversion corridor  ({'EXISTS' if cc['corridor_exists'] else 'CLOSED'})",
                 fontsize=9.5, weight="bold")
    ax.grid(alpha=0.3); ax.legend(fontsize=6.2, loc="upper right", ncol=2)
    ax.tick_params(labelsize=7)


def _page_wing_corridor(dv, inp, res, D):
    fig = plt.figure(figsize=A4)
    fig.text(0.5, 0.965, "5.  WING AEROELASTICITY & THE CONVERSION CORRIDOR",
             ha="center", fontsize=12.5, weight="bold")

    # --- CONVERSION CORRIDOR plot (featured, top) ---
    cc = D.get("corridor")
    axc = fig.add_axes([0.09, 0.52, 0.60, 0.37])
    if cc is not None:
        try:
            _corridor_plot(axc, cc)
        except Exception as ex:
            axc.axis("off"); axc.text(0.5, 0.5, f"corridor plot N/A\n{ex}", ha="center",
                                      color=RED, fontsize=7)
    else:
        axc.axis("off"); axc.text(0.5, 0.5, "conversion corridor N/A", ha="center", color=RED)

    # --- corridor summary (top-right) ---
    axcs = fig.add_axes([0.72, 0.52, 0.24, 0.37]); axcs.axis("off")
    if cc is not None:
        nb = cc["narrowest"]
        lines = [
            f"corridor exists: {cc['corridor_exists']}",
            "",
            "narrowest point:",
            f"  tilt {nb['tilt_deg']:.0f}deg",
            f"  width {nb['width_ms']:.0f} m/s",
            f"  V {nb['V_low_ms']:.0f}..{nb['V_high_ms']:.0f} m/s",
            f"  fast side: {nb['binding_limit']}",
            "",
            f"V_stall(ap) {cc['V_stall_airplane_ms']:.0f} m/s",
            f"V_cruise {cc['V_cruise_ms']:.0f} m/s",
            f"V_dive {cc['V_dive_ms']:.0f} m/s",
            f"whirl onset {_f(cc['V_whirl_flutter_ms'])} m/s",
        ]
        axcs.text(0.0, 0.98, "CORRIDOR", fontsize=9, weight="bold", va="top")
        axcs.text(0.0, 0.86, "\n".join(lines), fontsize=7.2, va="top", color=INK)

    # --- wing aeroelastic speeds table (divergence / flutter / p-k) ---
    aer, fpk, wf = D.get("aeroe"), D.get("flutter_pk"), D.get("whirl")
    ax2 = fig.add_axes([0.06, 0.28, 0.88, 0.16])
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
        rows.append(["Proprotor whirl flutter (rigid screen, see p.4)",
                     _f(wf["V_whirl_flutter_ms"]),
                     _f(wf["margin_vs_required"], "{:.2f}"), "PASS" if wf["clear"] else "FAIL"])
    if rows:
        ttl = f"WING AEROELASTIC SPEEDS vs required {vreq:.0f} m/s (1.15 x V_dive, FAR 23.629)"
        t = _table(ax2, rows, ["Instability (method)", "V [m/s]", "margin", "Verdict"],
                   [0.52, 0.16, 0.16, 0.16], title=ttl, fontsize=7.4, cell_lc="center")
        for (r_i, c_i), cell in t.get_celld().items():
            if r_i > 0 and c_i == 3:
                ok = rows[r_i - 1][3] == "PASS"
                cell.set_facecolor(GREEN_BG if ok else RED_BG)
                cell.set_text_props(color=GREEN if ok else RED, weight="bold")
    else:
        ax2.axis("off"); ax2.text(0.5, 0.5, "wing aeroelastic speeds N/A", ha="center", color=RED)

    # --- aeroelastic tailoring sweep (divergence vs ply rotation) ---
    ta = D.get("tailoring")
    axt = fig.add_axes([0.10, 0.075, 0.52, 0.16])
    if ta is not None:
        rot = [r["rotation_deg"] for r in ta["table"]]
        vdiv = [r["V_divergence_ms"] for r in ta["table"]]
        axt.plot(rot, vdiv, marker="o", color=BLUE)
        axt.axhline(ta["V_div_uncoupled_ms"], color=GREY, ls="--", lw=0.8, label="uncoupled")
        best = ta["best"]
        axt.plot([best["rotation_deg"]], [best["V_divergence_ms"]], marker="*", ms=13,
                 color=RED, zorder=5, label=f"best {best['rotation_deg']:+.0f}deg")
        axt.set_xlabel("skin ply rotation [deg]", fontsize=8)
        axt.set_ylabel("V_div [m/s]", fontsize=8)
        axt.set_title("Aeroelastic tailoring (bend-twist)", fontsize=9, weight="bold")
        axt.grid(alpha=0.3); axt.legend(fontsize=6.6); axt.tick_params(labelsize=7)
    else:
        axt.axis("off"); axt.text(0.5, 0.5, "tailoring N/A", ha="center", color=RED)

    # --- frequencies / tailoring summary text ---
    axf = fig.add_axes([0.66, 0.075, 0.30, 0.16]); axf.axis("off")
    lines = []
    if aer is not None:
        f = aer["frequencies"]
        lines += [f"Wing bending: {f['f_bending_Hz']:.0f} Hz",
                  f"Wing torsion: {f['f_torsion_Hz']:.0f} Hz",
                  f"freq ratio wh/wa: {f['freq_ratio']:.2f}"]
    if ta is not None:
        lines += ["", f"tailoring best: {ta['best_rotation_deg']:+.0f}deg ply",
                  f"divergence gain: {ta['divergence_gain_pct']:+.0f}%"]
    axf.text(0.0, 0.98, "WING MODES & TAILORING", fontsize=8.5, weight="bold", va="top")
    axf.text(0.0, 0.78, "\n".join(lines), fontsize=7.6, va="top", color=INK)
    return fig


# ---------------------------------------------------------------------------
# PAGE 6 — flight dynamics: 6-DOF modes + HQ + pitch-SAS + gain-scheduled SAS
# ---------------------------------------------------------------------------
def _gain_schedule_plot(ax, gs):
    """Handling level vs airspeed: bare (Level 3) vs the scheduled SAS (Level 1 all
    the way), with the fixed cruise-gain levels at the stall & dive ends overlaid to
    show WHY scheduling is needed. Y-axis inverted so Level 1 is at the top."""
    sched = gs["schedule"]
    V = [r["V_ms"] for r in sched]
    bare = [r["bare_level"] for r in sched]
    aug = [r["aug_level"] for r in sched]
    ax.plot(V, bare, marker="s", color=GREY, ls="--", lw=1.0, label="bare airframe")
    ax.plot(V, aug, marker="o", color=BLUE, lw=1.6, label="scheduled SAS")
    fp = gs.get("fixed_gain_comparison", {}).get("points", [])
    if fp:
        ax.plot([p["V_ms"] for p in fp], [p["fixed_level"] for p in fp], marker="x",
                ms=9, mew=2, ls="none", color=RED, label="cruise gains (fixed)")
    ax.set_ylim(3.5, 0.5)                                # Level 1 (best) at the top
    ax.set_yticks([1, 2, 3])
    ax.set_xlabel("airspeed V [m/s]  (V_stall .. V_D)", fontsize=8)
    ax.set_ylabel("MIL-STD-1797A level", fontsize=8)
    ax.set_title("Gain-scheduled pitch SAS across the envelope", fontsize=9, weight="bold")
    ax.grid(alpha=0.3); ax.legend(fontsize=6.4, loc="center right")
    ax.tick_params(labelsize=7)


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
    fig.text(0.5, 0.965, "6.  FLIGHT DYNAMICS, HANDLING QUALITIES & CONTROL",
             ha="center", fontsize=13, weight="bold")

    hq, modes, sas = D.get("hq"), D.get("modes"), D.get("sas")
    gs = D.get("gain_sched")
    available = hq is not None and hq.get("available")

    if available:
        # --- modal table (MIL-STD-1797A graded) ---
        ax1 = fig.add_axes([0.06, 0.66, 0.88, 0.21])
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
                   title="1. 6-DOF MODES — MIL-STD-1797A Cat-B (cruise)", fontsize=7.6,
                   cell_lc="center")
        for (r_i, c_i), cell in t.get_celld().items():           # colour the Level column
            if r_i > 0 and c_i == 4:
                lvl = int(rows[r_i - 1][4])
                bg = GREEN_BG if lvl == 1 else (AMBER_BG if lvl == 2 else RED_BG)
                fg = GREEN if lvl == 1 else (AMBER if lvl == 2 else RED)
                cell.set_facecolor(bg); cell.set_text_props(color=fg, weight="bold")
        fig.text(0.06, 0.645, f"overall bare Level {hq['level']}  |  flyable = {hq['flyable']}  "
                 f"|  n/alpha = {hq['n_per_alpha']:.2f} g/rad   ({hq['note']})",
                 fontsize=6.6, style="italic", color=GREY, wrap=True)

        # --- SAS thumbprint + before/after table (cruise point) ---
        if sas is not None and sas.get("available"):
            axsas = fig.add_axes([0.09, 0.375, 0.40, 0.235])
            _sas_thumbprint(axsas, hq, sas)
            axst = fig.add_axes([0.58, 0.435, 0.38, 0.16])
            b, a = sas["bare"], sas["augmented"]
            rows = [
                ["Short-period Level", f"{b['level']}", f"{a['level']}"],
                ["Damping zeta", f"{b['zeta']:.2f}", f"{a['zeta']:.2f}"],
                ["CAP", f"{b['CAP']:.2f}", f"{a['CAP']:.2f}"],
                ["omega [rad/s]", f"{b['omega_rad_s']:.2f}", f"{a['omega_rad_s']:.2f}"],
            ]
            _table(axst, rows, ["Metric (cruise)", "bare", "+SAS"], [0.50, 0.25, 0.25],
                   title="2. PITCH-SAS DESIGN (cruise pt)", fontsize=7.4, cell_lc="center")
            fig.text(0.58, 0.405,
                     f"gains Ktheta {sas['gains']['Ktheta']:.2f}, Kq {sas['gains']['Kq']:.2f}  "
                     f"({sas['method']})\nstep: {sas['step']['overshoot_pct']:.0f}% overshoot, "
                     f"settle {sas['step']['settling_time_s']:.1f} s  |  improved = {sas['improved']}",
                     fontsize=6.4, style="italic", color=GREY, wrap=True)
        else:
            axsas = fig.add_axes([0.06, 0.375, 0.88, 0.235]); axsas.axis("off")
            axsas.text(0.5, 0.5, "pitch-SAS design N/A\n(needs bare-airframe modes from AVL)",
                       ha="center", color=RED)

        # --- gain-scheduled SAS across the envelope (row 3) ---
        if gs is not None and gs.get("available"):
            axg = fig.add_axes([0.09, 0.085, 0.42, 0.22])
            try:
                _gain_schedule_plot(axg, gs)
            except Exception:
                axg.axis("off"); axg.text(0.5, 0.5, "gain schedule plot N/A", ha="center",
                                          color=RED)
            axgt = fig.add_axes([0.57, 0.085, 0.39, 0.22]); axgt.axis("off")
            fc = gs["fixed_gain_comparison"]
            lines = [
                f"scheduled SAS: worst Level {gs['worst_aug_level']} "
                f"(all Level 1 = {gs['all_level1']})",
                f"bare airframe: worst Level {gs['worst_bare_level']}",
                f"schedule smooth (no sign flips): {gs['schedule_smooth']}",
                f"grid: {len(gs['schedule'])} speeds "
                f"{gs['speeds_ms'][0]:.0f}..{gs['speeds_ms'][-1]:.0f} m/s",
                "",
                "cruise gains held FIXED at the ends:",
                f"  worst fixed Level {fc['worst_fixed_level']} "
                f"vs scheduled Level {fc['worst_scheduled_level']}",
                f"  max |zeta-{fc.get('zeta_target', 0.70):.2f}|: "
                f"fixed {fc.get('max_fixed_zeta_err', 0):.2f} -> "
                f"sched {fc.get('max_scheduled_zeta_err', 0):.2f}",
                f"  scheduling helps: {fc['scheduling_helps']} "
                f"(tightens damping: {fc.get('scheduling_tightens_damping', False)}, "
                f"rescues level: {fc.get('scheduling_improves_level', False)})",
            ]
            axgt.text(0.0, 0.98, "3. GAIN-SCHEDULED SAS (full envelope)", fontsize=8.5,
                      weight="bold", va="top")
            lines.append("")
            lines.append("scaling: omega_sp~V, n/alpha~V^2,")
            lines.append("  M_de~V^2, zeta_sp~1/V (quasi-steady)")
            axgt.text(0.0, 0.80, "\n".join(lines), fontsize=7.2, va="top", color=INK)
        else:
            axg = fig.add_axes([0.06, 0.085, 0.88, 0.22]); axg.axis("off")
            axg.text(0.5, 0.5, "gain-scheduled SAS N/A", ha="center", color=RED)
    else:
        # graceful degrade: modes need AVL/XFOIL. Still show what IS available (inertia).
        ax = fig.add_axes([0.06, 0.30, 0.88, 0.50]); ax.axis("off")
        msg = ("6-DOF modal analysis, handling-qualities grading, the pitch-SAS design "
               "and the gain-SCHEDULED SAS all require the AVL / XFOIL stability "
               "derivatives, and those binaries are not present in this environment — so "
               "this discipline is reported N/A rather than guessed.\n\n"
               "The reduced-order design intent is unchanged and documented:\n"
               "  - short-period & phugoid (longitudinal), roll / dutch-roll / spiral "
               "(lateral) graded to MIL-STD-1797A Cat-B;\n"
               "  - the bare airframe grades Level 3 (over-abrupt, CAP too high), and a "
               "pitch-rate + attitude SAS is designed by pole placement to recover "
               "Level 1 (zeta ~ 0.7, CAP ~ 1.0), then gain-SCHEDULED to hold Level 1 "
               "from V_stall to V_D.\n\n"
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
# PAGE 7 — mission performance: payload-range diagram + mission energy / SOC
# ---------------------------------------------------------------------------
def _payload_range_plot(ax, pr):
    """Payload-range curve with the corner (max payload w/ full battery) and the
    ferry (max-range) point marked; a twin axis overlays payload-endurance."""
    pay = np.asarray(pr["payloads_kg"]); rng = np.asarray(pr["range_km"])
    end = np.asarray(pr["endurance_min"])
    ax.plot(rng, pay, color=BLUE, lw=1.6, zorder=3, label="range")
    ax.set_xlabel("range [km]  /  endurance [min]", fontsize=8)
    ax.set_ylabel("payload [kg]", fontsize=8)
    # endurance curve on the same axes (min shares an x-scale close to km here)
    ax.plot(end, pay, color=AMBER, lw=1.2, ls="--", zorder=2, label="endurance")
    cp, mr = pr["corner_point"], pr["max_range_point"]
    ax.plot([cp["range_km"]], [cp["payload_kg"]], marker="o", ms=8, color=RED, zorder=5)
    ax.annotate("corner\n(full battery)", (cp["range_km"], cp["payload_kg"]),
                fontsize=6.4, color=RED, xytext=(4, 4), textcoords="offset points")
    ax.plot([mr["range_km"]], [mr["payload_kg"]], marker="*", ms=13, color="#8e44ad",
            zorder=5)
    ax.annotate("ferry", (mr["range_km"], mr["payload_kg"]), fontsize=6.6,
                color="#8e44ad", xytext=(4, -2), textcoords="offset points")
    ax.set_title("Payload-range / payload-endurance", fontsize=9.5, weight="bold")
    ax.grid(alpha=0.3); ax.legend(fontsize=6.6, loc="upper right")
    ax.tick_params(labelsize=7)


def _soc_plot(ax, mp):
    """State-of-charge trace across the mission segments, with the reserve floor."""
    soc = np.asarray(mp["soc_trace"]) * 100.0
    x = list(range(len(soc)))
    ax.plot(x, soc, marker="o", color=BLUE, lw=1.5, zorder=3)
    ax.fill_between(x, 0, mp["reserve_fraction"] * 100.0, color=RED_BG, zorder=1)
    ax.axhline(mp["reserve_fraction"] * 100.0, color=RED, ls="--", lw=1.0,
               label=f"reserve {mp['reserve_fraction']*100:.0f}%")
    names = ["start"] + [r["segment"] for r in mp["segments"]]
    short = [n.replace(" (", "\n(").split("\n")[0][:10] for n in names]
    ax.set_xticks(x); ax.set_xticklabels(short, fontsize=5.4, rotation=45, ha="right")
    ax.set_ylabel("state of charge [%]", fontsize=8)
    ax.set_ylim(0, 105)
    ok = mp["fits_battery"]
    ax.set_title(f"Mission SOC trace (ends {mp['soc_end']*100:.0f}%, "
                 f"{'holds' if ok else 'EATS'} reserve)", fontsize=9, weight="bold")
    ax.grid(alpha=0.3); ax.legend(fontsize=6.4, loc="upper right"); ax.tick_params(labelsize=7)


def _page_performance(dv, inp, res, D):
    fig = plt.figure(figsize=A4)
    fig.text(0.5, 0.965, "7.  MISSION PERFORMANCE — PAYLOAD-RANGE & ENERGY",
             ha="center", fontsize=12.5, weight="bold")

    pr = D.get("payrange")
    axp = fig.add_axes([0.085, 0.615, 0.40, 0.28])
    if pr is not None:
        try:
            _payload_range_plot(axp, pr)
        except Exception as ex:
            axp.axis("off"); axp.text(0.5, 0.5, f"payload-range N/A\n{ex}", ha="center",
                                      color=RED, fontsize=7)
    else:
        axp.axis("off"); axp.text(0.5, 0.5, "payload-range N/A", ha="center", color=RED)

    mp = D.get("mprofile")
    axs = fig.add_axes([0.58, 0.625, 0.38, 0.26])
    if mp is not None:
        try:
            _soc_plot(axs, mp)
        except Exception as ex:
            axs.axis("off"); axs.text(0.5, 0.5, f"SOC N/A\n{ex}", ha="center", color=RED,
                                      fontsize=7)
    else:
        axs.axis("off"); axs.text(0.5, 0.5, "mission profile N/A", ha="center", color=RED)

    # --- payload-range key points table ---
    axpt = fig.add_axes([0.06, 0.45, 0.88, 0.085])
    if pr is not None:
        def _r(pt, tag):
            return [tag, f"{pt['payload_kg']:.2f}", f"{pt['battery_kg']:.2f}",
                    f"{pt['range_km']:.0f}", f"{pt['endurance_min']:.0f}",
                    f"{pt['cruise_power_W']:.0f}"]
        rows = [_r(pr["max_range_point"], "ferry (max range, 0 payload)"),
                _r(pr["corner_point"], "corner (design payload, full battery)"),
                _r(pr["max_payload_point"], "max payload (battery -> 0)")]
        _table(axpt, rows, ["Payload-range point", "payload kg", "batt kg", "range km",
                            "endur min", "cruise W"], [0.34, 0.14, 0.12, 0.13, 0.13, 0.14],
               title="1. PAYLOAD-RANGE POINTS (electric Breguet t=E/P, R=Vt; Raymer ch.3)",
               fontsize=7.2, cell_lc="center")
    else:
        axpt.axis("off"); axpt.text(0.5, 0.5, "payload-range points N/A", ha="center", color=RED)

    # --- mission energy segment table ---
    axmt = fig.add_axes([0.06, 0.155, 0.88, 0.14])
    if mp is not None:
        rows = [[r["segment"], f"{r['power_W']:.0f}", f"{r['duration_min']:.1f}",
                 f"{r['energy_Wh']:.1f}", f"{r['soc_end']*100:.0f}"] for r in mp["segments"]]
        rows.append(["TOTAL (ISR sensor on)", "-", f"{mp['total_time_min']:.1f}",
                     f"{mp['total_energy_Wh']:.1f}", f"{mp['soc_end']*100:.0f}"])
        t = _table(axmt, rows, ["Segment", "power W", "dur min", "energy Wh", "SOC end %"],
                   [0.36, 0.16, 0.16, 0.16, 0.16],
                   title=f"2. MISSION ENERGY vs BATTERY  (usable {mp['usable_energy_Wh']:.0f} Wh, "
                         f"reserve {mp['reserve_fraction']*100:.0f}%, "
                         f"fits w/ reserve = {mp['fits_battery']})",
                   fontsize=6.8, cell_lc="center")
        for (r_i, c_i), cell in t.get_celld().items():           # bold the TOTAL row
            if r_i == len(rows):
                cell.set_text_props(weight="bold")
        fig.text(0.06, 0.065,
                 "isr_payload = 40 W (EO/IR + datalink) layered on the sized mission; with "
                 "the sensor OFF the profile reproduces the sizing energy exactly. Loiter "
                 "flown at cruise power (conservative). Still air.",
                 fontsize=6.4, style="italic", color=GREY, wrap=True)
    else:
        axmt.axis("off"); axmt.text(0.5, 0.5, "mission energy N/A", ha="center", color=RED)
    return fig


# ---------------------------------------------------------------------------
# PAGE 8 — systems: electrical + thermal + acoustic signature / detectability
# ---------------------------------------------------------------------------
def _page_systems(dv, inp, res, D):
    fig = plt.figure(figsize=A4)
    fig.text(0.5, 0.965, "8.  SYSTEMS — ELECTRICAL, THERMAL & ACOUSTIC SIGNATURE",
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
# PAGE 9 — V&V: UQ distribution + reliability beta + NASA-STD-7009B + verdict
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
    colors = [GREEN if b >= 3.0 else (AMBER if b >= 1.0 else RED) for b in betas]
    # Mark which bars are PHYSICS and which are our own margin. A constraint gated above
    # what code requires (structural_sf demands SF 1.6 against a 1.5 certification
    # ultimate factor) fails partly because we asked for more, and relaxing it raises
    # its beta by definition. Hatching those bars stops the reader treating "we were
    # cautious" and "the aircraft does not close its V-n diagram" as the same news.
    # See reliability._G_KIND.
    kinds = [cons[n].get("kind", "physical") for n in names]
    labels = [n.replace("_", "\n") + ("\n(our margin)" if k == "margin" else "")
              for n, k in zip(names, kinds)]
    bars = ax.bar(labels, betas, color=colors)
    for _bar, _kind in zip(bars, kinds):
        if _kind == "margin":
            _bar.set_hatch("//")
            _bar.set_edgecolor(GREY)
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
    fig.text(0.5, 0.965, "9.  VERIFICATION & VALIDATION — CREDIBILITY & RELIABILITY",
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
    wa = D.get("whirl_assess")
    wf = D.get("whirl")
    if wa is not None and not wa["clears_bare_design"] and wa["clears_with_realistic_delta3"]:
        caveats.append("- whirl marginal (bare); needs delta3")
    elif wa is not None and not wa["design_clears_whirl_flutter"]:
        caveats.append("- whirl NOT cleared even w/ delta3")
    elif wf is not None and wf.get("clear") and math.isfinite(wf.get("margin_vs_required", math.inf)) \
            and wf["margin_vs_required"] < 1.3:
        caveats.append("- whirl-flutter margin low")
    cc = D.get("corridor")
    if cc is not None and cc.get("corridor_exists") and math.isfinite(cc.get("V_whirl_flutter_ms", math.inf)) \
            and cc["V_whirl_flutter_ms"] < 1.15 * cc["V_dive_ms"]:
        caveats.append("- corridor whirl-adjacent (airplane mode)")
    if rl is not None and rl["system_beta"] < 3.0:
        caveats.append(f"- reliability beta {rl['system_beta']:.1f} < 3")
    mp = D.get("mprofile")
    if mp is not None and not mp["fits_battery"] and mp["fits_usable"]:
        caveats.append("- ISR draw eats battery reserve")
    if not (D.get("hq") and D["hq"].get("available")):
        caveats.append("- flight dynamics ungraded (no AVL)")
    # MODEL STANDING — places the tool is outside its own evidence, or where two of its
    # models are describing different parts. These were computed but reached nothing
    # until 2026-08-28; a verdict page that hides them is not an honest verdict page.
    try:
        from .flight_envelope import corner_speed_closure
        from .prop_forward import blade_ar_standing, fixed_pitch_fallback
        from .blade_structure import blade_material_consistent
        from .flightdynamics import inertia_tensor
        # A tandem IS stability-sized now (`stability_buildup.tandem_neutral_point`,
        # added the same day the gap was found), but on assumptions a reader has to see.
        if int(getattr(inp, "n_wings", 1)) == 2:
            caveats.append("- TANDEM: sized on an EVEN front/rear lift split and a "
                           "rear-wing efficiency of 0.95; a real tandem carries more on "
                           "the front wing, so the rear panel's true CL is lower")
            caveats.append("  and NO pitch or yaw control surface is sized for it "
                           "(they belong on the rear wing and a fin); the BOM has no "
                           "elevator or rudder servo as a result")
            # The fin is not merely unsized -- it is absent from the geometry, so the
            # aircraft has no directional stability to speak of. Measured 2026-08-29 with
            # AVL: Cn_beta +0.00103 against +0.0605 for the monoplane, CY_beta ~0, yaw
            # damping Cn_r -0.0066, Dutch-roll omega 0.569 rad/s against 4.00. The modes
            # still come back "stable" because that check reads eigenvalue signs, which
            # is why this has to be said in words.
            caveats.append("  fin sized on an aft boom (same V_V as the monoplane's), "
                           "station chosen by minimising fin+boom mass; mass and drag "
                           "are charged. Cn_beta 0.129 vs 0.060 for the monoplane")

        # Variable pitch carries four collective mechanisms the mass model does not
        # charge for. Said at the point where the architecture is being judged.
        _pi = getattr(res, "prop_info", None) or {}
        if _pi.get("architecture") == "variable pitch":
            caveats.append("- variable pitch: 4 collective mechanisms are NOT in the "
                           "mass model, so its mass advantage is optimistic by 4x that "
                           "unknown")
            _col = _pi.get("cruise_collective_deg")
            _rat = _pi.get("rpm_ratio_vs_flown")
            if _col is not None and _rat is not None:
                caveats.append(f"  cruise optimum needs {_col:.0f}deg collective at "
                               f"{_rat:.0%} of the flown rpm ratio; no collective TRAVEL "
                               "limit is modelled")

        # AVL control effectiveness. `verify.control_effectiveness` computes elevator
        # power, rudder power and the cruise trim deflection with AVL -- an independent,
        # higher-fidelity check than the strip estimates -- and its three verdicts were
        # reaching NOTHING: the only caller, `model_form`, reads the XFOIL drag out of
        # the same module and drops the rest. Measured 2026-08-29 they all pass, but
        # `rudder_ok` passes by about 2x (Cn_dr 0.0010 against a 0.0005 floor) on an
        # aircraft that loses yaw entirely with one rotor out, so it is the last verdict
        # that should have been silent. 4 s with the binaries present; skipped without.
        try:
            from .verify import binaries_available, control_effectiveness
            if binaries_available():
                _ce = control_effectiveness(dv, inp, res)
                if _ce.get("available"):
                    for _k, _msg in (("elevator_ok", "elevator power"),
                                     ("rudder_ok", "rudder power"),
                                     ("trim_ok", "cruise elevator trim")):
                        if _k in _ce and not _ce[_k]:
                            caveats.append(f"- AVL says {_msg} is INADEQUATE ({_k})")
                    _cn = _ce.get("Cn_dr")
                    if _cn is not None and abs(_cn) < 0.0010:
                        caveats.append(f"- rudder power Cn_dr {_cn:+.5f}/deg is within 2x "
                                       "of the floor; yaw is this quad's weak axis")
        except Exception:
            pass          # AVL is optional; its absence is reported elsewhere

        # Regulatory take-off mass. Printed on the summary page since forever, never
        # compared to the limit the whole project is built around -- and the 2026-08-28
        # default run came back at 7.23 kg without one word of objection anywhere.
        _lim = inp.mtow_limit_kg
        if _lim:
            _over = res.mtow_kg / _lim - 1.0
            if _over > 0:
                caveats.append(f"- MTOW {res.mtow_kg:.2f} kg is OVER the {_lim:.0f} kg "
                               f"limit by {_over:+.1%} — not flyable in this class")
            elif _over > -0.05:
                caveats.append(f"- MTOW {res.mtow_kg:.2f} kg sits within 5% of the "
                               f"{_lim:.0f} kg limit ({-_over:.1%} margin)")

        _cl = corner_speed_closure(dv, inp, res)
        if not _cl["closes"]:
            caveats.append(f"- V-n envelope does NOT close (needs cruise "
                           f"{_cl['cruise_speed_required_ms']:.1f} m/s)")
        elif _cl["V_D"] / _cl["V_A"] - 1.0 < 0.02:
            caveats.append("- V-n envelope closes by <2%")
            # and the cheap way out, at the point where it bites: the wing is sized by
            # the design gust, so the manoeuvre limit is nearly free to lower
            _nreq = _cl.get("manoeuvre_limit_for_5pct_slack")
            if _nreq and _nreq < _cl.get("manoeuvre_limit_used", 99.0):
                caveats.append(f"  (manoeuvre limit {_nreq:.1f} would give 5% slack)")
        _ar = blade_ar_standing(inp)
        if _ar["standing"] == "extrapolated":
            caveats.append(f"- blade AR {_ar['blade_aspect_ratio']:.1f} outside "
                           "validated band (extrapolation)")
        _mc = blade_material_consistent(inp)
        if not _mc["ok"]:
            caveats.append(f"- blade structure ({_mc['blade_material']}) and surface "
                           f"({_mc['surface_finish']}) describe different parts")
        _fb = fixed_pitch_fallback(dv, inp, res)
        if _fb["applicable"] and not _fb["ok"]:
            caveats.append("- variable pitch has NO fixed-pitch fallback here")
        _lay = D.get("layout")
        if _lay is not None:
            _I = inertia_tensor(dv, inp, res, _lay)
            _b = [k for k, v in _I["floor_binding"].items() if v]
            if _b:
                caveats.append(f"- inertia {'/'.join(_b)} set by floor, not by mass model")
    except Exception:                                  # pragma: no cover - defensive
        caveats.append("- model-standing checks unavailable")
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

    Nine pages: (1) cover + scorecard + top recommendations, (2) aero + V-n envelope,
    (3) structures + loads + composite + shell FEM, (4) PROPROTOR WHIRL FLUTTER
    (definitive rigid->flap+real-nu->+delta3 progression) + blade structural dynamics,
    (5) wing aeroelasticity + the CONVERSION CORRIDOR, (6) flight dynamics + HQ + SAS +
    gain-scheduled SAS, (7) mission performance (payload-range + energy/SOC), (8)
    systems, (9) V&V + credibility + verdict. Every discipline is gathered defensively,
    so a missing tool degrades to "N/A".
    """
    D, E = _gather(dv, inp, res)
    D["_err"] = E                                       # stash errors for on-page display
    scorecard, overall = _scorecard(D, res)
    recs = _recommendations(D, dv, inp, res)

    builders = [
        lambda: _page_cover(dv, inp, res, D, scorecard, overall, recs),
        lambda: _page_aero(dv, inp, res, D),
        lambda: _page_structures(dv, inp, res, D),
        lambda: _page_whirl(dv, inp, res, D),
        lambda: _page_wing_corridor(dv, inp, res, D),
        lambda: _page_flightdyn(dv, inp, res, D),
        lambda: _page_performance(dv, inp, res, D),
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
