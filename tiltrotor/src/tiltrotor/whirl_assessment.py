"""THE definitive proprotor whirl-flutter verdict — the analyses tied into ONE answer.

The whirl-flutter story in this tool is spread across four modules, each a step up
in fidelity, and — crucially — one of them is fed by a *guessed* number that another
module actually *computes*:

* :mod:`tiltrotor.whirl_flutter`      — rigid-proprotor Houbolt-Reed baseline.
* :mod:`tiltrotor.whirl_flutter_flap` — adds gimbal/flap dynamics, but ASSUMES the
  flap frequency ratio ``nu = omega_flap/Omega`` (hand-picked ~1.1).
* :mod:`tiltrotor.blade_structure`    — COMPUTES that same ``nu`` from the real blade
  (a rotating-beam / Southwell estimate): ``nu ~ 1.29`` for this design, i.e. the
  blade is markedly STIFFER in flap than the assumed 1.1.
* :mod:`tiltrotor.whirl_delta3`       — adds the XV-15/V-22 delta-3 pitch-flap cure.

The single most consequential fidelity gain available is to stop guessing ``nu`` and
feed the flap whirl-flutter model the ``nu`` the blade structure actually produces.
Doing so moves the flap whirl-flutter speed from ~17-23 m/s (assumed, soft blade) to
~31 m/s (real, stiff blade) — from "fails badly" to "fails by a hair, right at the
clearance line". This module performs exactly that coupling and then composes ALL
of the screens into one honest go/no-go, including whether a realistic delta-3
finishes the job.

THE CHAIN (blade Southwell nu -> gimbal whirl -> delta-3)
--------------------------------------------------------
1. ``blade_structure.blade_dynamics`` -> ``gimbal_freq_ratio_computed`` (the real
   blade flap ``nu`` from ``omega_flap^2 = omega_nr^2 + K*Omega^2``).
2. ``whirl_flutter_flap`` run TWICE: once with the ASSUMED ratio
   (``config.GIMBAL_FREQ_RATIO_ASSUMED``)
   and once with the REAL computed ``nu`` — the shift is the headline result. Its
   embedded ``rigid_baseline`` supplies the rigid Houbolt-Reed speed for free.
3. ``whirl_delta3`` run with the REAL ``nu``: a realistic ``delta3=-15 deg`` (what
   the XV-15 and V-22 actually use) and a full ``delta3_sweep`` to find the best
   delta-3 and the MINIMUM ``|delta3|`` that clears the required speed.

FIVE CASES, ONE VERDICT
-----------------------
The returned ``cases`` reports ``V_whirl`` + a ``clear`` bool for each rung of the
ladder:

======================  =====================================================
key                     what it is
======================  =====================================================
``rigid``               rigid proprotor (no flap) — Houbolt-Reed baseline
``flap_assumed_nu``     +gimbal flap, the assumed ratio (the old, soft number)
``flap_real_nu``        +gimbal flap, REAL computed ``nu`` (the key fidelity gain)
``flap_real_nu_delta3_realistic``  +real ``nu`` + realistic ``delta3=-15 deg``
``flap_real_nu_delta3_best``       +real ``nu`` + the best delta-3 in the sweep
======================  =====================================================

The GOVERNING case is ``flap_real_nu``: it is the most physically-faithful screen of
the design *as specified* (a gimballed proprotor with an ideal gimbal, no delta-3
cure applied) using the blade's OWN computed stiffness. The rigid case ignores flap
(over-optimistic — a false pass here); the assumed-``nu`` case uses a hand-picked
number the blade model supersedes; the delta-3 cases add a design CURE not present in
the bare spec. The honest verdict therefore turns on ``flap_real_nu`` — and on how
much delta-3 it takes to lift it over the line.

HONEST SCOPE
------------
This is a COMPOSITION of the existing conceptual screens, not a new physics model —
every idealization of :mod:`whirl_flutter`, :mod:`whirl_flutter_flap`,
:mod:`whirl_delta3` and :mod:`blade_structure` is inherited (linear cyclic-flap
gimbal representation, quasi-steady windmilling strip-theory aero, uniform inflow,
ideal gimbal, pylon springs from wing GJ/EI, smeared blade section, a single flight
condition; still not CAMRAD/RCAS). The DELIVERABLE is the honest, coupled answer:
the real blade ``nu`` -> gimbal-whirl coupling is the key fidelity gain, and the five
cases show exactly where the design stands and what it needs. Nothing here is a
comprehensive elastic-blade rotor-dynamics analysis.

References
----------
* Johnson, W., "Rotorcraft Aeromechanics," Cambridge Univ. Press (2013) — proprotor
  whirl flutter, gimballed/flapping rotor dynamics, delta-3, rotating-beam frequencies.
* Gaffey, T.M., "The Effect of Positive Pitch-Flap Coupling (Negative delta-3)...,"
  J. Am. Helicopter Soc. 14(2), 1969 — the tiltrotor delta-3 sign.
* Kvaternik, R.G. & Kohn, J.S., "An Experimental and Analytical Investigation of
  Proprotor Whirl Flutter," NASA TP-1047 / TN D-7677 (1977).
* Houbolt, J.C. & Reed, W.H., "Propeller-Nacelle Whirl Flutter," NACA TR R-19 (1962).
"""
from __future__ import annotations

import math

from .blade_structure import GIMBAL_FREQ_RATIO_ASSUMED, blade_dynamics
from .whirl_delta3 import delta3_sweep, whirl_flutter_delta3
from .whirl_flutter_flap import whirl_flutter_flap

# The realistic tiltrotor delta-3 the XV-15 and V-22 actually fly (Gaffey 1969).
DELTA3_REALISTIC_DEG = -15.0


def _finite(x) -> bool:
    return isinstance(x, (int, float)) and math.isfinite(x)


def whirl_assessment(dv, inp, res) -> dict:
    """The definitive whirl-flutter verdict for the design, chaining every screen.

    Computes the real blade flap ``nu`` and drives the gimbal whirl-flutter model
    with it (instead of the hand-picked 1.1), composes the rigid / flap-assumed /
    flap-real / +delta-3 screens into five directly-comparable cases, sizes the
    delta-3 the design needs, and returns a single honest go/no-go.

    Parameters
    ----------
    dv  : DesignVars    (rotor geometry, wing planform)
    inp : DesignInputs  (rotor operating point, mission)
    res : mission Result

    Returns
    -------
    dict with, among others:
      * ``blade_flap_nu_computed`` / ``gimbal_freq_ratio_assumed`` / ``nu_shift``
      * ``cases`` — {rigid, flap_assumed_nu, flap_real_nu,
        flap_real_nu_delta3_realistic, flap_real_nu_delta3_best}, each
        ``{V_whirl_ms, clear, label}``; plus flat ``V_whirl_*_ms`` / ``clears_*``.
      * ``nu_speed_shift_ms`` — how much the REAL nu moves the flap whirl speed.
      * delta-3 sizing: ``best_delta3_deg``, ``min_abs_delta3_that_clears_deg``,
        ``delta3_required_to_clear``.
      * ``governing_case``, ``design_clears_whirl_flutter``,
        ``clears_bare_design``, ``clears_with_realistic_delta3``, ``verdict``.
    """
    # === 1) the real blade flap nu (the key fidelity input) ===================
    bd = blade_dynamics(dv, inp, res)
    nu_real = float(bd["gimbal_freq_ratio_computed"])
    nu_assumed = float(GIMBAL_FREQ_RATIO_ASSUMED)

    # === 2) gimbal whirl flutter: ASSUMED nu vs REAL nu =======================
    # (each call embeds the rigid Houbolt-Reed baseline, so the rigid speed is free)
    flap_assumed = whirl_flutter_flap(dv, inp, res, gimbal_freq_ratio=nu_assumed)
    flap_real = whirl_flutter_flap(dv, inp, res, gimbal_freq_ratio=nu_real)

    v_flap_assumed = float(flap_assumed["V_whirl_flutter_flap_ms"])
    v_flap_real = float(flap_real["V_whirl_flutter_flap_ms"])
    clear_flap_assumed = bool(flap_assumed["clear"])
    clear_flap_real = bool(flap_real["clear"])

    # === 3) rigid baseline (from the embedded whirl_flutter result) ===========
    rigid = flap_real["rigid_baseline"]
    v_rigid = float(rigid["V_whirl_flutter_ms"])
    clear_rigid = bool(rigid["clear"])

    # required clearance speed — the SAME FAR-23.629 rule every screen uses
    v_cruise = float(flap_real["V_cruise_ms"])
    v_dive = float(flap_real["V_dive_ms"])
    v_req = float(flap_real["V_required_ms"])

    # === 4) delta-3 with the REAL nu: realistic -15 deg + best-in-sweep + sizing
    d3_realistic = whirl_flutter_delta3(dv, inp, res, delta3_deg=DELTA3_REALISTIC_DEG,
                                        gimbal_freq_ratio=nu_real)
    v_d3_realistic = float(d3_realistic["V_whirl_flutter_delta3_ms"])
    clear_d3_realistic = bool(d3_realistic["clear"])

    sweep = delta3_sweep(dv, inp, res, gimbal_freq_ratio=nu_real)
    best_delta3 = float(sweep["best_delta3_deg"])
    v_d3_best = float(sweep["best_V_whirl_ms"])
    clear_d3_best = bool(sweep["best_clears"])
    min_abs_delta3_clear = sweep["min_abs_delta3_that_clears_deg"]      # None if none clears
    delta3_required = (not clear_flap_real)                            # bare design needs it?

    # === 5) synthesise the single honest verdict ==============================
    cases = {
        "rigid": {
            "V_whirl_ms": v_rigid, "clear": clear_rigid,
            "label": "rigid proprotor (no flap) — Houbolt-Reed baseline",
        },
        "flap_assumed_nu": {
            "V_whirl_ms": v_flap_assumed, "clear": clear_flap_assumed,
            "label": f"+gimbal flap, ASSUMED nu={nu_assumed:.2f} (hand-picked)",
        },
        "flap_real_nu": {
            "V_whirl_ms": v_flap_real, "clear": clear_flap_real,
            "label": f"+gimbal flap, REAL computed nu={nu_real:.3f} (governing)",
        },
        "flap_real_nu_delta3_realistic": {
            "V_whirl_ms": v_d3_realistic, "clear": clear_d3_realistic,
            "label": f"+real nu + realistic delta3={DELTA3_REALISTIC_DEG:.0f} deg (XV-15/V-22)",
        },
        "flap_real_nu_delta3_best": {
            "V_whirl_ms": v_d3_best, "clear": clear_d3_best,
            "label": f"+real nu + best delta3={best_delta3:.0f} deg in sweep",
        },
    }

    governing_case = "flap_real_nu"          # most faithful screen of the bare design
    clears_bare_design = clear_flap_real
    clears_with_realistic_delta3 = clear_d3_realistic
    # honest final answer: the design (a real gimballed tiltrotor uses delta-3) clears
    # iff the realistic delta-3 case clears.
    design_clears = bool(clears_with_realistic_delta3)

    nu_speed_shift = (v_flap_real - v_flap_assumed
                      if _finite(v_flap_real) and _finite(v_flap_assumed) else float("nan"))

    # one-line honest conclusion, assembled from the computed numbers ----------
    if clears_bare_design:
        assumed_clause = (f"the assumed nu={nu_assumed:.2f} falsely failed at "
                          f"{v_flap_assumed:.1f}"
                          if v_flap_assumed < v_req else
                          f"the assumed nu={nu_assumed:.2f} gave {v_flap_assumed:.1f}")
        verdict = (
            f"CLEARS on the real blade stiffness alone: with the COMPUTED flap "
            f"nu={nu_real:.2f} the gimbal whirl speed is {v_flap_real:.1f} m/s "
            f">= required {v_req:.1f} m/s ({assumed_clause}); delta-3 adds margin."
        )
    elif min_abs_delta3_clear is not None:
        # only claim the realistic -15 deg "suffices" if it ACTUALLY clears (min |d3| <= 15)
        realistic_clause = (
            f"the realistic -15 deg (XV-15/V-22) suffices ({v_d3_realistic:.1f} m/s)"
            if clears_with_realistic_delta3 else
            f"but the realistic -15 deg only reaches {v_d3_realistic:.1f} m/s (still short of "
            f"{v_req:.1f}) -> needs |delta-3| >= {min_abs_delta3_clear:.0f} deg, or lower tip "
            f"speed / a stiffer pylon mount"
        )
        verdict = (
            f"Does NOT clear bare: even with the REAL blade nu={nu_real:.2f} the "
            f"gimbal whirl speed is {v_flap_real:.1f} m/s < required {v_req:.1f} m/s. "
            f"Clears with the real blade stiffness AND delta-3 <= -{min_abs_delta3_clear:.1f} deg; "
            f"{realistic_clause}. The rigid baseline ({v_rigid:.1f} m/s) is a false pass "
            f"(it ignores blade flap)."
        )
    else:
        verdict = (
            f"Does NOT clear: real blade nu={nu_real:.2f} gives {v_flap_real:.1f} m/s "
            f"< required {v_req:.1f} m/s, and NO delta-3 in the -45..0 deg range "
            f"clears it (best {v_d3_best:.1f} m/s at {best_delta3:.0f} deg). Needs "
            f"reduced tip speed / stiffer pylon on top of delta-3. The rigid baseline "
            f"({v_rigid:.1f} m/s) is a false pass."
        )

    return {
        # --- the key fidelity input ------------------------------------------
        "blade_flap_nu_computed": nu_real,
        "gimbal_freq_ratio_assumed": nu_assumed,
        "nu_shift": nu_real - nu_assumed,
        "flap_freq_per_rev": float(bd["flap_freq_per_rev"]),
        "southwell_stiffened": bool(bd["southwell_stiffened"]),

        # --- the five cases (V_whirl + clears) -------------------------------
        "cases": cases,
        "V_whirl_rigid_ms": v_rigid,
        "V_whirl_flap_assumed_nu_ms": v_flap_assumed,
        "V_whirl_flap_real_nu_ms": v_flap_real,
        "V_whirl_flap_real_nu_delta3_realistic_ms": v_d3_realistic,
        "V_whirl_flap_real_nu_delta3_best_ms": v_d3_best,
        "clears_rigid": clear_rigid,
        "clears_flap_assumed_nu": clear_flap_assumed,
        "clears_flap_real_nu": clear_flap_real,
        "clears_flap_real_nu_delta3_realistic": clear_d3_realistic,
        "clears_flap_real_nu_delta3_best": clear_d3_best,

        # --- the headline: what the REAL nu does -----------------------------
        "nu_speed_shift_ms": nu_speed_shift,

        # --- delta-3 sizing --------------------------------------------------
        "delta3_realistic_deg": DELTA3_REALISTIC_DEG,
        "best_delta3_deg": best_delta3,
        "best_delta3_V_whirl_ms": v_d3_best,
        "min_abs_delta3_that_clears_deg": min_abs_delta3_clear,
        "min_clear_delta3_deg": sweep["min_clear_delta3_deg"],
        "delta3_required_to_clear": bool(delta3_required),
        "any_delta3_clears": bool(sweep["any_delta3_clears"]),
        "delta3_sweep_points": sweep["points"],

        # --- flight envelope -------------------------------------------------
        "V_cruise_ms": v_cruise,
        "V_dive_ms": v_dive,
        "V_required_ms": v_req,

        # --- THE verdict -----------------------------------------------------
        "governing_case": governing_case,
        "governing_V_whirl_ms": v_flap_real,
        "governing_rationale": (
            "flap_real_nu is the highest-fidelity screen of the design AS SPECIFIED "
            "(gimballed proprotor, ideal gimbal, no delta-3): it models blade flap "
            "(unlike rigid, which over-predicts and false-passes) and uses the blade's "
            "OWN computed nu (superseding the hand-picked 1.1). The delta-3 cases add a "
            "design cure, not part of the bare spec."
        ),
        "clears_bare_design": bool(clears_bare_design),
        "clears_with_realistic_delta3": bool(clears_with_realistic_delta3),
        "design_clears_whirl_flutter": design_clears,
        "verdict": verdict,

        # --- provenance ------------------------------------------------------
        "analysis_chain": [
            "blade_structure.blade_dynamics -> real flap nu (Southwell rotating beam)",
            "whirl_flutter_flap(nu=1.1) vs whirl_flutter_flap(nu=real) -> nu shift",
            "whirl_flutter (rigid Houbolt-Reed) baseline via flap.rigid_baseline",
            "whirl_delta3: realistic -15 deg + delta3_sweep(min |delta3| to clear)",
        ],
        "method": ("Composition of the whirl-flutter screens with the blade's COMPUTED "
                   "flap nu driving the gimbal-whirl model (key fidelity gain), plus "
                   "delta-3 sizing; single honest go/no-go across five cases"),
        "idealizations": [
            "COMPOSITION of existing conceptual screens — inherits every idealization "
            "of whirl_flutter / whirl_flutter_flap / whirl_delta3 / blade_structure",
            "linear cyclic-flap (gimbal) whirl model; quasi-steady windmilling "
            "strip-theory hub loads; uniform inflow; ideal gimbal (+delta-3 as a "
            "first-order aero flap-stiffness increment)",
            "blade nu from a smeared-section rotating-beam (Southwell) estimate — "
            "sensitive to the effective blade modulus / section fill",
            "pylon springs reused from wing GJ/EI; single flight condition; the real-nu "
            "-> gimbal-whirl coupling is the fidelity gain, NOT a CAMRAD/RCAS analysis",
        ],
        "references": [
            "Johnson, Rotorcraft Aeromechanics (2013); Helicopter Theory (1980)",
            "Gaffey, J. Am. Helicopter Soc. 14(2), 1969 (negative delta-3)",
            "Kvaternik & Kohn, NASA TP-1047 / TN D-7677 (1977)",
            "Houbolt & Reed, NACA TR R-19 (1962)",
        ],
        # --- full sub-results for drill-down ---------------------------------
        "detail": {
            "blade_dynamics": bd,
            "rigid": rigid,
            "flap_assumed_nu": flap_assumed,
            "flap_real_nu": flap_real,
            "delta3_realistic": d3_realistic,
            "delta3_sweep": sweep,
        },
    }
