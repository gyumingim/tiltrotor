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
        ("maneuver +3.5g", 3.5),
        (f"gust {gust_n:.1f}g", gust_n),
        ("maneuver -1.5g", 1.5),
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
