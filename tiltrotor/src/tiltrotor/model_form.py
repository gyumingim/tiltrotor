"""Model-form (epistemic) uncertainty — how wrong could the MODELS be, as distinct
from how much the INPUTS vary?

`uq.py` (Sobol) and `mfmc_uq.py` quantify PARAMETRIC/aleatory uncertainty: push input
spreads through one model. NASA-STD-7009B's "Results Uncertainty" factor also asks
for MODEL-FORM (epistemic) uncertainty — the error of the model itself. That cannot
be measured from inside one model; the two available evidence sources are:

  1. METHOD-vs-METHOD discrepancy: where the tool computes the SAME quantity by two
     independent methods (analytic beam vs 3-D FEM; NeuralFoil vs XFOIL; typical-
     section vs modal p-k flutter), the relative disagreement d = |a-b| / mean(a,b)
     is a lower-bound sample of the model-form error (standard multi-fidelity
     practice; Oberkampf & Roy, *Verification and Validation in Scientific
     Computing*, Cambridge 2010, ch. 12-13).
  2. EXTERNAL validation anchors: the XV-15 literature comparison
     (docs/VALIDATION_XV15.md) gives measured relative errors for the quantities the
     methods could be checked against (hover FM 2-3%, disk loading ~1.5%).

HONEST LIMITS (stated, not hidden): method agreement is a LOWER bound — two methods
can share an assumption and be wrong TOGETHER (this repo has a live example: fully-
turbulent RANS agreeing across two codes while both miss transition). n is small.
So each discipline's model-form fraction is max(observed d, FLOOR) with FLOOR = 2%
(no model here has demonstrated better-than-2% absolute fidelity), and the output is
a MULTIPLICATIVE UNCERTAINTY BAND to carry alongside predictions — a p-box-style
"the model itself is good to ~X%" statement, NOT a guarantee.

References: Oberkampf & Roy (2010) ch. 12-13 (validation metrics, model-form);
NASA-STD-7009B (results-uncertainty factor); docs/VALIDATION_XV15.md (anchors).
"""
from __future__ import annotations

import math

from .config import DesignInputs, DesignVars
from .mission import Result

MODEL_FORM_FLOOR = 0.02   # no discipline claims better than 2% absolute model fidelity

# External validation anchors (relative errors from docs/VALIDATION_XV15.md — cited
# published-vs-tool comparisons, kept as data, not recomputed here).
XV15_ANCHORS = {
    "rotor_hover_FM": 0.06,       # WIDENED by curve-level validation (validate_hover_curve.py):
    #                               single-point check gave 2-3%, but the full FM-vs-CT/sigma
    #                               sweep vs XV-15 NFAC shows a systematic +0.06 optimistic
    #                               bias (and no stall rolloff at high CT/sigma). TRAM 1/4-scale
    #                               (closest to our size) agrees to 0.03. Band = full-scale
    #                               worst case, per the holdout protocol (no constant tuning).
    "disk_loading": 0.015,        # disk loading ~1.5%
    "prop_cruise_eta": 0.10,      # UIUC J-sweep campaign (validate_uiuc_jsweep.py): measured
    #                               peak eta 0.66-0.72 vs the assumed 0.75 -> ~10% band on
    #                               cruise propulsive efficiency (evidence-widened, not tuned)
}


def _rel(a: float, b: float) -> float:
    m = 0.5 * (abs(a) + abs(b))
    return abs(a - b) / m if m > 1e-12 else 0.0


def model_form_uncertainty(dv: DesignVars, inp: DesignInputs, res: Result) -> dict:
    """Collect the available method-vs-method pairs, fold in the external anchors,
    and report a per-discipline model-form uncertainty band (fraction of value)."""
    pairs = []          # (discipline, quantity, method_a, val_a, method_b, val_b)

    # --- structures: analytic composite beam vs 3-D CalculiX-style FEM beam --------
    try:
        from . import fem, structures
        st = structures.compute_structures(dv, inp, res)
        fm = fem.fem_beam(dv, inp, res)
        pairs.append(("structures", "tip_deflection", "analytic_beam",
                      st.tip_deflection_mm, "fem_beam", fm.tip_deflection_mm))
        pairs.append(("structures", "safety_factor", "analytic_beam",
                      st.safety_factor, "fem_beam", fm.safety_factor))
    except Exception:
        pass

    # --- airfoil drag: NeuralFoil surrogate vs真 XFOIL (needs the binary) ----------
    try:
        from . import verify
        if verify.binaries_available():
            v = verify.verify_against_avl_xfoil(dv, inp, res)
            if v.get("available"):
                cd_x = float(v["xfoil"]["CD_at_cruiseCL"])
                cruise_cd = res.cruise_CL / res.cruise_LD if res.cruise_LD > 0 else 0.0
                if cd_x > 0 and cruise_cd > 0:
                    # compare section-level drag pictures (same CL), an aero pair
                    pairs.append(("aero_section", "cd_at_cruiseCL", "polar_chain",
                                  cruise_cd, "xfoil", cd_x))
    except Exception:
        pass

    # --- aeroelastics: typical-section flutter vs modal p-k (if modal available) ---
    try:
        from . import aeroelasticity as ae, flutter_modal
        v_ts = float(ae.flutter_speed(dv, inp, res)["V_flutter_ms"])
        v_pk = float(flutter_modal.flutter_pk(dv, inp, res)["V_flutter_ms"])
        if math.isfinite(v_ts) and math.isfinite(v_pk):
            pairs.append(("aeroelastic", "V_flutter", "typical_section",
                          v_ts, "modal_pk", v_pk))
    except Exception:
        pass

    # --- per-discipline bands -----------------------------------------------------
    disc: dict[str, list] = {}
    rows = []
    for d, q, ma, a, mb, b in pairs:
        r = _rel(a, b)
        rows.append({"discipline": d, "quantity": q, "method_a": ma, "value_a": a,
                     "method_b": mb, "value_b": b, "rel_discrepancy": r})
        disc.setdefault(d, []).append(r)
    for name, err in XV15_ANCHORS.items():
        rows.append({"discipline": "rotor", "quantity": name,
                     "method_a": "tool", "value_a": None,
                     "method_b": "XV-15 published", "value_b": None,
                     "rel_discrepancy": err})
        disc.setdefault("rotor", []).append(err)

    bands = {d: max(max(v), MODEL_FORM_FLOOR) for d, v in disc.items()}
    worst = max(bands.values()) if bands else MODEL_FORM_FLOOR
    return {
        "pairs": rows,
        "bands": bands,                    # per-discipline model-form fraction
        "worst_band": worst,
        "floor": MODEL_FORM_FLOOR,
        "n_evidence": len(rows),
        "caveats": ("method-vs-method agreement is a LOWER bound on model-form error — "
                    "methods sharing an assumption can be wrong together (this repo's "
                    "fully-turbulent RANS pair is a live example); n is small; bands are "
                    "multiplicative uncertainty to CARRY with predictions, not guarantees"),
        "method": ("epistemic/model-form uncertainty from method-vs-method relative "
                   "discrepancy + XV-15 external anchors, per-discipline "
                   "max(observed, 2% floor) (Oberkampf-Roy ch.12-13)"),
        "references": ("Oberkampf & Roy 2010; NASA-STD-7009B results-uncertainty; "
                       "docs/VALIDATION_XV15.md"),
    }


if __name__ == "__main__":   # pragma: no cover
    from .mission import evaluate
    dv = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                    twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")
    inp = DesignInputs()
    m = model_form_uncertainty(dv, inp, evaluate(dv, inp))
    print(f"model-form bands ({m['n_evidence']} evidence rows):")
    for d, b in m["bands"].items():
        print(f"  {d:12s} +/-{b*100:.1f}%")
    for r in m["pairs"]:
        if r["value_a"] is not None:
            print(f"  {r['discipline']}/{r['quantity']}: {r['method_a']}={r['value_a']:.3g} "
                  f"vs {r['method_b']}={r['value_b']:.3g} -> d={r['rel_discrepancy']*100:.1f}%")
