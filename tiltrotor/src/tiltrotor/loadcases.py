"""Structural load-case envelope + margin-of-safety table (military substantiation).

structures.py sizes the wing at a single maneuver load factor. A real structural
substantiation checks EVERY critical case and reports the margin of safety at
ULTIMATE load (1.5x limit, the standard airframe factor) with PASS/FAIL. This
assembles that table from the SAME verified beam model — the certification cases
that actually size a small tiltrotor wing:

  * +3.5g symmetric maneuver (limit)
  * gust load factor at the design gust (from gust.py, Pratt)
  * -1.5g negative maneuver

Margin of safety at ultimate:  MS = SF_limit / 1.5 - 1   (PASS if >= 0, i.e. the
part does not yield below 1.5x the limit load). The gust case is often the second
driver; showing all of them (not just 3.5g) is the substantiation.
"""
from __future__ import annotations

from dataclasses import dataclass

ULTIMATE_FACTOR = 1.5          # ultimate = 1.5 x limit (standard airframe)

# MANOEUVRE LIMIT LOAD FACTOR. This was the literal 3.5 inside the case list below,
# with no source, and it turned out to be doing two very different jobs:
#
#   * structurally it does almost nothing on this aircraft. The wing is sized to the
#     WORST of manoeuvre and gust, and the design gust already gives n = 3.44 -- so
#     dropping the manoeuvre limit to 3.0 changes the sized wing by a fraction of a
#     percent. This aircraft is GUST-critical, not manoeuvre-critical.
#   * for the V-n diagram it is decisive: the manoeuvre corner is V_A = V_stall*sqrt(n),
#     so it sets whether the envelope closes inside the dive speed at all.
#
# For reference, the certification values it sits between: FAR/CS-23 Normal category is
# 3.8, Utility 4.4, Aerobatic 6.0. None of those apply to an uninhabited 7 kg aircraft;
# a UAV's manoeuvre limit is a design choice about how hard it will ever be flown, and
# it should be chosen knowing it prices the V-n envelope.
MANOEUVRE_LIMIT_N = 3.5        # +n symmetric manoeuvre (limit)
MANOEUVRE_LIMIT_NEG_N = 1.5    # -n symmetric manoeuvre (limit, magnitude)

# DESIGN DISCRETE GUST. This lives here, beside the manoeuvre limit, because the two
# are the SAME decision: the wing is sized to the worst of them, and on this aircraft
# the gust wins (n = 3.42 against a 3.5 manoeuvre limit -- see the note above).
#
# It was a bare 9.0 in eight places -- two `gust` function defaults, three arithmetic
# sites in `optimize` (`/ 9.0`), two calls in `analysis_report`, and a private
# `_DESIGN_GUST_MS` in `reliability` that nothing else could see. Changing the design
# gust meant finding all eight, and the gust margin that `_robust_penalty` charges is
# computed as `max_survivable_gust / 9.0 - 1`, so a missed site would have silently
# priced robustness against the wrong gust.
DESIGN_GUST_MS = 9.0           # U_de, discrete design gust at cruise (Pratt-Walker)


@dataclass
class LoadCaseRow:
    name: str
    load_factor: float
    bending_stress_MPa: float
    torsion_stress_MPa: float
    tip_deflection_mm: float
    safety_factor_limit: float
    margin_of_safety_ultimate: float
    ok: bool


def margin_of_safety_table(dv, inp, res) -> dict:
    from .structures import compute_structures
    from .gust import pratt_gust_load

    gust_n = pratt_gust_load(dv, inp, res)["n_total"]
    cases = [
        (f"maneuver +{MANOEUVRE_LIMIT_N:.1f}g", MANOEUVRE_LIMIT_N),
        (f"gust {gust_n:.1f}g", gust_n),
        (f"maneuver -{MANOEUVRE_LIMIT_NEG_N:.1f}g", MANOEUVRE_LIMIT_NEG_N),
    ]
    rows = []
    worst_ms = float("inf")
    for name, n in cases:
        st = compute_structures(dv, inp, res, load_factor=n)
        sf = st.safety_factor                              # at this limit load
        ms = sf / ULTIMATE_FACTOR - 1.0                    # margin at ultimate
        worst_ms = min(worst_ms, ms)
        rows.append(LoadCaseRow(
            name=name, load_factor=n,
            bending_stress_MPa=st.root_bending_stress_MPa,
            torsion_stress_MPa=st.torsion_stress_MPa,
            tip_deflection_mm=st.tip_deflection_mm,
            safety_factor_limit=sf,
            margin_of_safety_ultimate=ms,
            ok=ms >= -1e-6,                                # MS=0 (reaches allowable) is PASS
        ))
    # the sizing case (highest +g) drives the design; the optimizer holds it at the
    # target SF, so its ultimate margin is set by MIN_SAFETY_FACTOR/1.5 - 1.
    from .optimize import MIN_SAFETY_FACTOR
    sf_note = (f"sizing case (max +g) held at SF {MIN_SAFETY_FACTOR:.2f} by the optimizer "
               f"-> ultimate margin {MIN_SAFETY_FACTOR / ULTIMATE_FACTOR - 1:+.2f} "
               f"(military positive margin)")
    return {"rows": rows, "worst_margin_of_safety": worst_ms,
            "ultimate_factor": ULTIMATE_FACTOR, "all_pass": worst_ms >= -1e-6,
            "note": sf_note}
