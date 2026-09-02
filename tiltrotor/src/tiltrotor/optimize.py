"""Multi-objective optimization of the continuous planform + rotor size.

Pipeline (global -> local -> verify, the standard MDO shape):
  1. GLOBAL: scipy `differential_evolution` (gradient-free, avoids local optima)
     over the 6 continuous variables, once per candidate airfoil (categorical
     outer loop). The local gradient refinement (`polish`) is OFF -- measured
     2026-08-30, it cost 2-6x the entire global search and bought 0.0016% of
     objective, because this objective is a cliff field (see step 2: +2.0 for
     disk loading, +3.0 for flutter, 1000.0 for infeasible) and L-BFGS-B's
     finite-difference gradients are meaningless across a cliff. See the note
     at the `differential_evolution` call.
  2. Objective = weighted sum of normalized hover power / cruise power / MTOW
     (UI weights set priority), MINUS a penalty for anything that makes the
     design un-buildable or un-flyable — so the winner is optimal AND flyable:
       structure (SF>=1.6 at the worst of maneuver & gust load), CG balance,
       hover control margin, battery current, a feasible hover<->cruise TRANSITION
       corridor, and AEROELASTIC clearance (torsional divergence + flutter above
       the flight envelope). All cheap (no AVL; flutter uses one eigenvalue, not
       the full speed scan).
  3. VERIFY (outside this loop): XFOIL/AVL high-fidelity re-check, 6-DOF flight
     modes, adjoint aero cross-check, full p-method flutter — confirm at higher fidelity.

Because these checks live in the objective, the winning design variables (and
therefore the exported 3D model) are the mission-optimal ones that also actually
fly AND clear flutter/divergence. NB: for a small stiff carbon-spar UAV wing the
aeroelastic/gust constraints are essentially never BINDING (flutter ~80 m/s >>
envelope; gust n < 3.5 g maneuver), so they confirm airworthiness rather than
reshape the planform — verified by an A/B run (constraint on vs off -> identical
design). They actively carve only if the design moves into flutter-prone territory
(much larger / thinner / heavier wing).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, replace

import numpy as np
from scipy.optimize import differential_evolution

from .config import Bounds, DesignInputs, DesignVars, validate_inputs
from .mission import Result, evaluate

# Normalization scales (small-UAV nominal). Weights are relative, so these only
# set how a 1% change in each metric trades against the others.
HOVER_P_NOM = 500.0    # W
CRUISE_P_NOM = 150.0   # W
MTOW_NOM = 5.0         # kg
INFEASIBLE_PENALTY = 1e3

# Optimization effort presets -> (popsize, maxiter).
BUDGETS = {"fast": (8, 15), "normal": (12, 30), "thorough": (18, 60)}


@dataclass
class OptResult:
    design: DesignVars
    result: Result
    score: float
    history: list  # per-combination best: (airfoil, score), or (airfoil, sigma, score)
                   # when the solidity outer loop is on
    # The winning blade solidity. It is an INPUT, not a DesignVar, so a caller holding
    # only `design` cannot reconstruct the aircraft without it.
    rotor_solidity: float = 0.10
    rotor_tip_speed_ms: float = 110.0


PIN_EPS = 1e-9      # width given to a PINNED (lo == hi) bound so DE stays well-posed


def _bounds_vector(b: Bounds) -> list[tuple[float, float]]:
    """Search box for differential evolution, with pinned variables kept legal.

    A caller pins a variable by giving it a zero-width range -- `Bounds(span_m=(2.0,
    2.0))` for an airframe whose span is fixed. `differential_evolution` needs lb < ub
    strictly, so a pin is widened by PIN_EPS: 1e-9 m of span is nine orders of magnitude
    below anything the mission model resolves, so the variable is fixed in every sense
    that matters while the sampler stays well-posed.
    """
    # DIHEDRAL and INCIDENCE joined the vector on 2026-09-02. They were absent from
    # DesignVars entirely, so the optimiser could only ever produce a flat wing at zero
    # incidence -- and nothing in the suite could catch it, because a missing variable
    # has no wrong value to assert on. Adding them here is what makes them searchable
    # rather than merely settable; a variable in the dataclass that the search never
    # moves is the same kind of dead input as the motor shear stress the prop cache was
    # swallowing. Pin either with a zero-width bound to reproduce the old aircraft.
    raw = [b.span_m, b.aspect_ratio, b.taper, b.sweep_deg, b.twist_deg, b.rotor_radius_m,
           b.dihedral_deg, b.incidence_deg]
    return [(lo, hi if hi > lo else lo + PIN_EPS) for lo, hi in raw]


def _vector_to_dv(x, airfoil: str) -> DesignVars:
    return DesignVars(
        span_m=x[0], aspect_ratio=x[1], taper=x[2], sweep_deg=x[3],
        twist_deg=x[4], rotor_radius_m=x[5], airfoil=airfoil,
        dihedral_deg=x[6] if len(x) > 6 else 0.0,
        incidence_deg=x[7] if len(x) > 7 else 0.0,
    )


def _score(dv: DesignVars, res: Result, inp: DesignInputs,
           robust: bool = False) -> float:
    if not res.feasible:
        return INFEASIBLE_PENALTY
    w = inp.weights
    total_w = w.hover + w.cruise + w.weight
    obj = (
        w.hover * (res.hover_power_W / HOVER_P_NOM)
        + w.cruise * (res.cruise_power_W / CRUISE_P_NOM)
        + w.weight * (res.mtow_kg / MTOW_NOM)
    ) / total_w
    return obj + _constraint_penalty(dv, inp, res, robust=robust)


MIN_SAFETY_FACTOR = 1.6     # wing survives maneuver with POSITIVE ultimate margin
# (1.5 = bare ultimate factor -> zero margin; 1.6 gives ~+7% for a military airframe)


from .config import DIVE_FACTOR, FLUTTER_MARGIN   # single source in config.py
# Local 3-D RANS (OpenFOAM, cfd/CFD_RESULTS.md sec.5) found the wing SEPARATES above
# CL ~0.8 (L/D collapses 13->9). The low-fi polar can't see that stall, so we cap the
# cruise CL below separation with margin -> the optimizer sizes the wing to cruise
# attached. This is a CFD-derived constraint that actively carves the planform.
CRUISE_CL_SEPARATION_LIMIT = 0.75


# --- ROBUST (RBDO-lite) DESIGN BUFFERS ----------------------------------------------
# Applied ONLY when optimize(..., robust=True). Closing the loop from the new
# analyses: reliability.py showed the deterministic optimum is only ~7-20% reliable,
# GOVERNED (least-reliable constraint) by the HOVER THERMAL limit, then the structural
# SAFETY FACTOR, then the GUST LOAD — every one sitting right on its deterministic
# gate, so any input perturbation tips it. whirl_flutter.py adds the RIGID proprotor
# instability the deterministic loop never checked, and whirl_flutter_flap.py adds the
# higher-fidelity GIMBALLED / FLAPPING-proprotor whirl flutter — the flap-regressing
# mode that is the REAL tiltrotor design driver (XV-15 / V-22 class) and binds far
# lower than the rigid model predicts. The buffers below raise the margin the optimizer
# must meet on exactly those governing constraints (RBDO-lite: buy probabilistic
# reliability with deterministic headroom) and add BOTH whirl-flutter clearance floors.
# They push toward a stiffer/beefier wing and a cooler (bigger) rotor — a genuinely
# more reliable, whirl-safer design at some MTOW/L-D cost. The default (robust=False)
# path is byte-for-byte unchanged.
ROBUST_SF_BUFFER = 0.20            # require SF >= MIN_SAFETY_FACTOR + this (1.6 -> 1.8)
# Headroom on the FLYABLE-ROTOR WINDOW. A fixed-pitch proprotor is bounded below by
# blade stall in hover and above by windmilling in cruise, and the deterministic loop
# only asks whether a design is inside. Monte-Carlo showed ~29% of perturbed samples
# falling OUT of the window on a design that sits near an edge, which no other robust
# term addresses -- the reliability-governing failure mode had moved and the buffers
# had not followed it.
# V-n ENVELOPE headroom. The deterministic term below is a GRADED penalty, which is
# what lets the optimiser find its way in -- but a graded penalty on a compliance-type
# constraint means the optimum lands ON it, and sometimes a hair past: measured
# 2026-08-28, the fast-budget runs came back with closure slack of +0.6%, +0.1% and
# -0.0%. A V-n diagram that closes by nothing is not a closed V-n diagram once the
# payload or the drag margin moves, and `uq.UNCERTAIN` already spreads cruise speed over
# 18-22 m/s, which alone can open it. So robust mode asks for real slack.
ROBUST_ENVELOPE_HEADROOM = 0.05       # V_D must clear V_A by this fraction
# CRUISE SEPARATION headroom. The deterministic term below only penalises cruise CL once
# it is already past the 3-D-RANS separation limit, so the optimum sits on it -- and
# measured 2026-08-28 the constraint then fails in 37% of perturbed samples, the third
# worst in the set after the V-n envelope and the (self-imposed) structural gate. It was
# also missing from `reliability` entirely until the same day. Robust mode asks for real
# distance from the separation knee, the way it does for gust and hover thrust.
ROBUST_CL_HEADROOM = 0.06             # cruise CL kept this far below the separation cap
# Static thrust available beyond the hover need. RE-MEASURED 2026-08-29 against the
# corrected quantity: the provenance audit flagged this constant because its original
# Monte-Carlo calibration was done when `hover_thrust_margin` was read at a fixed +25 deg
# collective rather than at the MAXIMUM of the thrust-vs-collective curve, so the number
# it was calibrated against no longer existed. Redone on the FRONT2 re-optimised design,
# 300 draws of `uq.UNCERTAIN` (204 feasible): margin mean 0.0777, sd 0.0449, p5 0.0064.
# Holding that spread and moving the deterministic design margin:
#
#   design margin   0.02    0.05    0.08    0.10    0.15
#   P(above stall)  0.603   0.858   0.971   1.000   1.000
#   P(>5% left)     0.235   0.461   0.706   0.858   1.000
#
# 0.10 is enough to not stall; 0.15 is where the design still HAS margin after the
# uncertainty is spent, which is what a robust design is for. Value unchanged, evidence
# replaced.
ROBUST_HOVER_THRUST_HEADROOM = 0.15
ROBUST_CRUISE_RPM_HEADROOM = 0.15     # cruise rpm kept this far below its own limit
# CONTINUOUS turbulence (Dryden) is deliberately NOT a design constraint here, and the
# reason is worth keeping because it is not obvious. It IS the tighter of the two gust
# cases: this airframe clears 3-sigma loads only to sigma_w ~2.4 m/s on the conservative
# quasi-steady branch, against ~3.0 m/s for "moderate" turbulence. But:
#   * as a HARD constraint it is unachievable -- clearing 3.0 m/s on that branch needs a
#     wing loading near 25 kg/m^2 (aspect ratio ~17), outside the design bounds -- so it
#     would make every design infeasible and say nothing;
#   * as a ROBUST BUFFER it was tried (2026-08-28) and MEASURED TO HURT: gust tolerance
#     wants high wing loading while the structural buffer wants low, and the reliability
#     metric does not include continuous turbulence at all, so the buffer traded away
#     something measured for something unmeasured. System reliability went from
#     0.604 -> 0.604 (robust no longer beat the baseline). Reverted.
# The honest treatment is an OPERATING RESTRICTION, not a design constraint: the limit is
# computed and reported in SUMMARY.txt and STATUS.md ("light turbulence yes, moderate only
# if the plunge alleviation is real, severe no").
ROBUST_GUST_DESIGN_MS = 11.0       # size the wing to an 11 m/s design gust (vs 9 m/s deterministic)
ROBUST_GUST_HEADROOM = 0.15        # require max_survivable_gust >= (1+this) * 9 m/s design gust
ROBUST_THERMAL_HOVER_FACTOR = 1.5  # stay hover-thermally safe for 1.5x the hover-time budget
# Mass headroom against the regulatory ceiling, MEASURED rather than picked. Sampling
# `uq.UNCERTAIN` (payload 1.8-2.2 kg, structure_calibration 0.9-1.2, drag_margin
# 1.20-1.50, cruise 18-22 m/s) 400 times on the FRONT2 re-optimised design gives
# MTOW mean 6.855 kg, sd 0.307 (4.5%), p95 7.320 -- so a design sitting 2.9% under the
# 7 kg line clears it on only 64% of feasible samples. Holding that distribution shape
# and moving the design mass:
#     2.9% headroom -> P 0.689     5.7% -> P 0.889     8.6% -> P 1.000
# 0.08 sits at the knee. Deterministic mode keeps the bare ceiling; only robust mode
# buys the margin, because the margin costs payload or endurance.
ROBUST_MTOW_HEADROOM = 0.08        # robust: MTOW <= (1 - this) * mtow_limit_kg
WHIRL_MARGIN_TARGET = 1.25         # robust: RIGID V_whirl >= this * V_required (FAR-23.629 x buffer)
WHIRL_PENALTY_WEIGHT = 6.0         # penalty weight on the rigid-whirl-margin shortfall
# FLAP (gimballed-proprotor) whirl flutter is the BINDING tiltrotor driver — the
# flap-regressing mode couples to the pylon whirl and goes unstable well below the
# rigid prediction. It is folded in here as the primary whirl floor. HONEST FINDING
# (A/B sweep of the whole design box, see tests/test_whirl_rbdo.py): for EVERY feasible
# design the flap-regressing mode caps V_flutter at ~17-18 m/s (margin ~0.53-0.56 << 1),
# i.e. the current design box CANNOT clear flap whirl flutter — pylon stiffening (wing
# EI/GJ) and a smaller rotor raise it only marginally (ceiling ~0.56) at a steep MTOW/L-D
# cost. So the flap floor is a GRADED penalty that drives toward the achievable frontier
# (stiffer low-AR wing, smallest feasible rotor) rather than a satisfiable hard gate;
# outright clearance needs a dedicated stiff pylon mount / a gimbal-spring (delta-3)
# design / a lower cruise speed — all outside the current design variables. The flap
# evaluation is analytic (~6 ms) so it runs every objective evaluation.
FLAP_WHIRL_MARGIN_TARGET = 1.15    # robust: FLAP V_whirl >= this * V_required (the real driver)
FLAP_WHIRL_PENALTY_WEIGHT = 8.0    # penalty weight on the flap-whirl-margin shortfall


def robust_shortfall(dv: DesignVars, inp: DesignInputs, res: Result) -> dict:
    """Which robust buffers this design does NOT meet, and by how much.

    Robust mode adds margin targets on top of the deterministic gates. Nothing checked
    whether they are jointly REACHABLE, and at span 2.0 m they are not: measured
    2026-08-29 over the design box, the lowest total robust penalty is 9.41 at
    MTOW 7.437 kg -- over the 7 kg class limit, and still far from zero, so the buffers
    are unmet there too. The penalty rises as the aircraft gets LIGHTER (13.0 at 6.30 kg
    against 9.4 at 7.44) because a smaller wing and rotor cannot carry the structural,
    envelope, whirl and thrust margins, so the optimiser is pushed heavier until the
    mass ceiling stops it. It then returns the least-bad compromise, and with the
    regulatory ceiling now a counted limit state that design scores P_sys = 0.

    A compromise is a fine thing to return. Returning it as if it satisfied the request
    is not, so this says what was not met.
    """
    from .flight_envelope import corner_speed_closure, wing_cruise_CL
    from .gust import pratt_gust_load
    from .loadcases import MANOEUVRE_LIMIT_N as _NLIM
    from .structures import compute_structures
    from .thermal import thermal_analysis

    out: dict[str, float] = {}
    gust = pratt_gust_load(dv, inp, res, U_de_ms=ROBUST_GUST_DESIGN_MS)
    worst_n = max(_NLIM, gust["n_total"])
    sf = compute_structures(dv, inp, res, load_factor=worst_n).safety_factor
    if sf < MIN_SAFETY_FACTOR + ROBUST_SF_BUFFER:
        out["structural_sf"] = MIN_SAFETY_FACTOR + ROBUST_SF_BUFFER - sf

    from .loadcases import DESIGN_GUST_MS as _U_DE
    gm = gust["max_survivable_gust_ms"] / _U_DE - 1.0
    if gm < ROBUST_GUST_HEADROOM:
        out["gust_headroom"] = ROBUST_GUST_HEADROOM - gm

    info = getattr(res, "prop_info", None) or {}
    tm = info.get("hover_thrust_margin")
    if tm is not None and tm < ROBUST_HOVER_THRUST_HEADROOM:
        out["hover_thrust_headroom"] = ROBUST_HOVER_THRUST_HEADROOM - tm

    cl = corner_speed_closure(dv, inp, res)
    slack = cl["V_D"] / cl["V_A"] - 1.0 if cl["V_A"] > 0 else -1.0
    if slack < ROBUST_ENVELOPE_HEADROOM:
        out["envelope_headroom"] = ROBUST_ENVELOPE_HEADROOM - slack

    room = (CRUISE_CL_SEPARATION_LIMIT - wing_cruise_CL(inp, res)) / CRUISE_CL_SEPARATION_LIMIT
    if room < ROBUST_CL_HEADROOM:
        out["cruise_cl_headroom"] = ROBUST_CL_HEADROOM - room

    if inp.mtow_limit_kg:
        cap = (1.0 - ROBUST_MTOW_HEADROOM) * inp.mtow_limit_kg
        if res.mtow_kg > cap:
            out["mtow_headroom_kg"] = res.mtow_kg - cap
        if res.mtow_kg > inp.mtow_limit_kg:
            out["mtow_limit_kg"] = res.mtow_kg - inp.mtow_limit_kg

    hm = info.get("cruise_rpm_headroom")
    if hm is not None and hm < ROBUST_CRUISE_RPM_HEADROOM:
        out["cruise_rpm_headroom"] = ROBUST_CRUISE_RPM_HEADROOM - hm

    th = thermal_analysis(dv, inp, res)
    req = ROBUST_THERMAL_HOVER_FACTOR * inp.mission.hover_time_min
    lim = th["hover_thermal_limit_min"]
    if math.isfinite(lim) and lim < req:
        out["hover_thermal_min"] = req - lim

    # Whirl flutter, both floors. Leaving these out would have made this report the very
    # thing it exists to prevent -- a summary of what was missed that itself misses some.
    from .whirl_flutter_flap import whirl_flutter_flap
    # SKIN BUCKLING -- reported, deliberately NOT charged. `structures.skin_buckling_
    # margin` prices what the gyroid infill is carried for, and at the 5% default it
    # clears by 8% while 27 of 64 designs in the searched box do not. Charging it would
    # re-carve the optimum (it pushes hard toward low aspect ratio, because a thinner
    # chord raises skin stress against a fixed gyroid cell) on the strength of a model
    # that has been calibrated against nothing. It is reported here so no design is
    # judged without it, and a coupon buckling test or a shell FEA is what would justify
    # promoting it to a constraint. See STATUS.md.
    try:
        from .structures import skin_buckling_margin
        _sb = skin_buckling_margin(dv, inp, res)
        if not _sb["ok"]:
            out["skin_buckling_margin"] = 1.0 - _sb["margin"]
            out["skin_buckling_note"] = (
                f"margin {_sb['margin']:.3f} simply-supported, "
                f"{_sb['margin_clamped']:.3f} clamped -- REPORTED, not charged")
    except Exception:
        pass

    # the SAME gimbal ratio `_robust_penalty` enforces (the assumed one -- see the note
    # there on why the computed value is not used). A report that names a shortfall the
    # optimiser is not charging, or misses one it is, is the reported-vs-enforced split
    # this function exists to prevent.
    # LIFT_CRUISE: whirl flutter is a TILTROTOR failure mode -- a proprotor spinning
    # in axial flow on a flexible wing-tip pylon at cruise speed (Reed/Houbolt). This
    # configuration has no such thing: the four lift rotors are STOPPED and parked
    # blade-along-stream in cruise, and the nose prop sits on the fuselage nose,
    # far stiffer than the boom pylons the model describes. Charging the tiltrotor's
    # binding constraint against the aircraft that removed the mechanism would erase
    # the configuration's actual advantage.
    from .config import TiltConfig as _TC
    if inp.tilt != _TC.LIFT_CRUISE:
        wff = whirl_flutter_flap(dv, inp, res)
        m_flap = wff["margin_vs_required"]
        m_rigid = wff["rigid_baseline"]["margin_vs_required"]
        if math.isfinite(m_rigid) and m_rigid < WHIRL_MARGIN_TARGET:
            out["whirl_rigid_margin"] = WHIRL_MARGIN_TARGET - m_rigid
        if math.isfinite(m_flap) and m_flap < FLAP_WHIRL_MARGIN_TARGET:
            out["whirl_flap_margin"] = FLAP_WHIRL_MARGIN_TARGET - m_flap

    from .prop_forward import fixed_pitch_fallback
    fb = fixed_pitch_fallback(dv, inp, res)
    if fb["applicable"] and not fb["ok"]:
        out["fixed_pitch_fallback"] = 1.0        # binary: there is no fallback at all

    return {
        "unmet": out,
        "all_met": not out,
        "note": ("robust buffers this design does not reach. Non-empty means the "
                 "returned design is the least-bad compromise, not a satisfied "
                 "requirement -- at span 2.0 m the set is not jointly reachable under "
                 "the 7 kg class limit."),
    }


def _robust_penalty(dv: DesignVars, inp: DesignInputs, res: Result, gust: dict) -> float:
    """RBDO-lite headroom on the reliability-GOVERNING constraints (gust load, hover
    thermal) plus the proprotor WHIRL-FLUTTER clearance the deterministic loop omits —
    now covering BOTH the rigid and the higher-fidelity gimballed/flapping model.

    Each term mirrors the corresponding limit-state in reliability.py /
    whirl_flutter{,_flap}.py (single source, no re-derivation) but demands an extra
    buffer, so the probabilistic system reliability rises. ``gust`` is the
    pratt_gust_load dict already computed by the caller (max_survivable_gust is
    independent of the design-gust speed used)."""
    from .thermal import thermal_analysis
    from .whirl_flutter_flap import whirl_flutter_flap
    pen = 0.0
    # (1) GUST-LOAD headroom: the largest survivable gust must clear the 9 m/s design
    #     gust by a buffer (mirrors reliability.gust_load's g = u_surv/9 - 1, +margin).
    from .loadcases import DESIGN_GUST_MS as _U_DE
    gust_margin = gust["max_survivable_gust_ms"] / _U_DE - 1.0
    if gust_margin < ROBUST_GUST_HEADROOM:
        pen += 4.0 * (ROBUST_GUST_HEADROOM - gust_margin)
    # (1b) FLYABLE-WINDOW headroom, on both edges (see the constants above).
    info = getattr(res, "prop_info", None) or {}
    tm = info.get("hover_thrust_margin")
    if tm is not None and tm < ROBUST_HOVER_THRUST_HEADROOM:
        pen += 6.0 * (ROBUST_HOVER_THRUST_HEADROOM - tm)
    hm = info.get("cruise_rpm_headroom")
    if hm is not None and hm < ROBUST_CRUISE_RPM_HEADROOM:
        pen += 6.0 * (ROBUST_CRUISE_RPM_HEADROOM - hm)

    # (2) HOVER-THERMAL headroom (the least-reliable / governing constraint): stay
    #     thermally safe for a BUFFERED hover time (mirrors reliability.thermal_ok).
    th = thermal_analysis(dv, inp, res)
    req_min = ROBUST_THERMAL_HOVER_FACTOR * inp.mission.hover_time_min
    limit_min = th["hover_thermal_limit_min"]      # +inf if steady-state safe
    if math.isfinite(limit_min) and limit_min < req_min:
        pen += 2.0 * (req_min - limit_min) / req_min          # graded shortfall (0..2)
    # (3) PROPROTOR WHIRL FLUTTER — RIGID **and** FLAP.  A single whirl_flutter_flap
    #     call yields BOTH the higher-fidelity flap-regressing (gimbal) margin AND the
    #     rigid Houbolt-Reed baseline (it runs the rigid model internally), so we get
    #     both clearance floors for the price of one ~6 ms analytic eval.
    #       - RIGID floor: keep the original optimistic screen (>= WHIRL_MARGIN_TARGET).
    #       - FLAP floor (the BINDING tiltrotor driver): the flap-regressing mode must
    #         clear FLAP_WHIRL_MARGIN_TARGET * V_required.
    #
    # WHICH gimbal ratio? Not settled, and NOT settled in the optimiser's favour.
    #
    # `whirl_assessment` says the blade's COMPUTED nu supersedes the assumed one and that
    # the assumed value "falsely failed" -- and on the searched optimum the difference is
    # a flap-whirl speed of 17.98 m/s (assumed 1.05) against 54.55 m/s (computed 1.294),
    # i.e. an unclearable constraint against one that clears with 49% margin. That is a
    # large relaxation to take on trust, so it was checked before taking it, and it does
    # not survive the check:
    #
    #   `blade_structure` computes nu from CANTILEVER_B1L2 -- the first cantilever
    #   bending mode of a blade rigidly attached at the root. That is a HINGELESS rotor's
    #   flap frequency. A GIMBALLED proprotor's nu is set by the gimbal spring and sits
    #   near 1.0-1.1 by construction, which is where the assumed value comes from. The
    #   tool calls this rotor gimballed (`whirl_assessment`'s own rationale says
    #   "gimballed proprotor, ideal gimbal") and computes nu as if it were not.
    #
    # The two numbers are for two different hubs, so preferring the higher one would
    # relax a whirl-flutter constraint on the strength of hardware this design may not
    # have. Whirl flutter is destructive and the hub type is a BUILD decision nobody has
    # recorded, so the constraint stays on the conservative (assumed, gimballed) ratio
    # until that decision is made. See the user-decision list in STATUS.md.
    # LIFT_CRUISE: whirl flutter is a TILTROTOR failure mode -- a proprotor spinning
    # in axial flow on a flexible wing-tip pylon at cruise speed (Reed/Houbolt). This
    # configuration has no such thing: the four lift rotors are STOPPED and parked
    # blade-along-stream in cruise, and the nose prop sits on the fuselage nose,
    # far stiffer than the boom pylons the model describes. Charging the tiltrotor's
    # binding constraint against the aircraft that removed the mechanism would erase
    # the configuration's actual advantage.
    from .config import TiltConfig as _TC
    if inp.tilt != _TC.LIFT_CRUISE:
        wff = whirl_flutter_flap(dv, inp, res)
        m_flap = wff["margin_vs_required"]
        m_rigid = wff["rigid_baseline"]["margin_vs_required"]
        if math.isfinite(m_rigid) and m_rigid < WHIRL_MARGIN_TARGET:
            pen += WHIRL_PENALTY_WEIGHT * (WHIRL_MARGIN_TARGET - m_rigid)
        if math.isfinite(m_flap) and m_flap < FLAP_WHIRL_MARGIN_TARGET:
            pen += FLAP_WHIRL_PENALTY_WEIGHT * (FLAP_WHIRL_MARGIN_TARGET - m_flap)
    return pen


def _constraint_penalty(dv: DesignVars, inp: DesignInputs, res: Result,
                        robust: bool = False) -> float:
    """Fold the CHEAP flight-worthiness + AEROELASTIC set (no AVL) into the objective
    so the optimum is not just aero/weight-optimal but actually buildable AND flyable
    AND flutter/divergence-clear: structure (at the worst of maneuver & gust load),
    CG balance, hover control margin, hover/takeoff current, hover<->cruise transition
    corridor, and torsional divergence + flutter clearance. These actively CARVE the
    planform — a design that can't clear flutter is pushed to a stiffer wing.
    (Only the single-speed flutter eigenvalue is used here, not the full scan; the
    detailed p-method + XFOIL/AVL stay as a final high-fidelity verify.)

    When ``robust=True`` (RBDO-lite) the reliability-GOVERNING constraints are met with
    an extra buffer (structural SF and design-gust here, hover-thermal + gust-headroom +
    whirl-flutter in ``_robust_penalty``) so the deterministic optimum becomes
    probabilistically reliable AND whirl-safe. ``robust=False`` is the original path."""
    from .structures import compute_structures
    from .layout import compute_layout
    from .flight import (battery_power_check, hover_thrust_check,
                         transition_corridor)
    from .gust import pratt_gust_load
    from .aeroelasticity import is_aeroelastically_clear
    pen = 0.0
    # structure sized to the WORST of the +3.5g maneuver and the design gust load.
    # robust: size to a STRONGER design gust so the wing carries gust headroom.
    from .loadcases import DESIGN_GUST_MS
    design_gust_ms = ROBUST_GUST_DESIGN_MS if robust else DESIGN_GUST_MS
    gust = pratt_gust_load(dv, inp, res, U_de_ms=design_gust_ms)
    # MANOEUVRE_LIMIT_N, not a literal 3.5. The constant was given a name and a
    # provenance entry this session precisely because it is a DESIGN CHOICE under review
    # (3.5 vs 3.0 is the first item on the user-decision list); a copy of its value here
    # would not follow that decision.
    from .loadcases import MANOEUVRE_LIMIT_N as _NLIM_DET
    worst_n = max(_NLIM_DET, gust["n_total"])
    sf = compute_structures(dv, inp, res, load_factor=worst_n).safety_factor
    sf_target = MIN_SAFETY_FACTOR + (ROBUST_SF_BUFFER if robust else 0.0)
    if sf < sf_target:
        pen += 5.0 * (sf_target - sf)                  # structural failure margin (buffered if robust)
    # Regulatory take-off mass ceiling (Korean class-3, <=7 kg). Graded, so the search
    # is pushed back under the line rather than seeing a cliff. Nothing enforced this
    # before 2026-08-28 and the default run came back at 7.23 kg.
    if inp.mtow_limit_kg and res.mtow_kg > inp.mtow_limit_kg:
        pen += 5.0 * (res.mtow_kg / inp.mtow_limit_kg - 1.0)
    if inp.enforce_balance and not compute_layout(dv, inp, res).balance_ok:
        pen += 2.0                                     # cannot trim CG with battery
    if not hover_thrust_check(dv, inp, res)["ok"]:
        pen += 2.0                                     # disk loading impractical
    if not battery_power_check(inp, res)["ok"]:
        pen += 1.0                                     # pack cannot deliver the current
    if not transition_corridor(dv, inp, res)["corridor_exists"]:
        pen += 3.0                                     # cannot transition hover<->cruise
    # aeroelastic clearance: divergence + flutter must exceed 1.15 * V_dive
    v_req = FLUTTER_MARGIN * DIVE_FACTOR * inp.mission.cruise_speed_ms
    ae = is_aeroelastically_clear(dv, inp, res, v_req)
    if not ae["divergence_ok"]:
        pen += 3.0                                     # torsional divergence too low
    if not ae["flutter_ok"]:
        pen += 3.0                                     # flutter inside the flight envelope
    # V-n ENVELOPE CLOSURE. This was computed and reported for a long time while
    # NOTHING read it, so the optimiser chased cruise L/D by raising aspect ratio --
    # which at fixed span shrinks the wing, raises wing loading, and pushes the
    # manoeuvre corner V_A past the dive speed V_D. The design it converged on (AR 13)
    # sat 5.9% outside its own envelope and no term in this function could see it.
    # Graded, because the shortfall is a smooth speed ratio, not a cliff.
    from .flight_envelope import corner_speed_closure, wing_cruise_CL
    _cl = corner_speed_closure(dv, inp, res)
    if not _cl["closes"]:
        pen += 6.0 * (_cl["closure_ratio"] - 1.0)
    _wing_cl = wing_cruise_CL(inp, res)      # per WING; see the helper for why
    if _wing_cl > CRUISE_CL_SEPARATION_LIMIT:
        pen += 4.0 * (_wing_cl - CRUISE_CL_SEPARATION_LIMIT)       # 3-D CFD: cruise stalls
    # HOVER THERMAL. `thermal.thermal_analysis` returns `thermal_ok` -- can the motors
    # hold the mission's hover time before the limiting component reaches its limit --
    # and until 2026-08-30 NOTHING deterministic read it. It appeared only in
    # `_robust_penalty`, at 1.5x the hover budget, so the plain optimiser was free to
    # return an aircraft whose motors burn out before the hover it is sized for. That is
    # the same shape of hole the V-n closure was in: computed, reported, unread.
    #
    # Measured on the four zero-violation designs the search returns at span 2.0 m, the
    # motor limits hover to 2.008-2.152 min against a 2.0 min requirement -- every one of
    # them inside 8% of burnout, three inside 5%. The box is thermally saturated, so this
    # gate does not move today's optimum; it stops the search from walking off the edge
    # it is already standing on. `thermal_analysis` costs 0.0003 s against this
    # function's 0.018 s, so it is 1.7% of the inner loop.
    #
    # Graded on the time ratio, like the V-n term, so the search is pushed back rather
    # than seeing a cliff. Robust mode keeps its own stiffer 1.5x buffer on top.
    from .thermal import thermal_analysis
    _th = thermal_analysis(dv, inp, res)
    _t_lim, _t_req = _th["hover_thermal_limit_min"], float(inp.mission.hover_time_min)
    if math.isfinite(_t_lim) and _t_req > 0 and _t_lim < _t_req:
        pen += 4.0 * (_t_req / _t_lim - 1.0)       # motors overheat inside the hover
    if robust:
        pen += _robust_penalty(dv, inp, res, gust)     # RBDO buffers + whirl-flutter
        # FAIL-OPERATIONAL PITCH. A variable-pitch design here keeps four independent
        # motors, so a jammed collective degrades the rotor to fixed pitch rather than
        # losing it -- but only if the aircraft is also inside the FIXED-pitch flyable
        # window. Measured, the variable-pitch optimum already sits on that window's
        # lower edge in three of four configurations (both architectures share the
        # hover-stall floor), so this is usually free. Robust-only: it buys reliability
        # with deterministic headroom, which is what robust mode is for.
        from .prop_forward import fixed_pitch_fallback
        fb = fixed_pitch_fallback(dv, inp, res)
        if fb["applicable"] and not fb["ok"]:
            pen += 3.0
        # Regulatory mass with real headroom, not just compliance: the deterministic
        # gate stops at the line, and at the line the aircraft busts it on a third of
        # the uncertainty samples (see ROBUST_MTOW_HEADROOM for the measurement).
        if inp.mtow_limit_kg:
            _cap = (1.0 - ROBUST_MTOW_HEADROOM) * inp.mtow_limit_kg
            if res.mtow_kg > _cap:
                pen += 5.0 * (res.mtow_kg / _cap - 1.0)

        # V-n closure with real slack, not just closure (see ROBUST_ENVELOPE_HEADROOM)
        _slack = _cl["V_D"] / _cl["V_A"] - 1.0 if _cl["V_A"] > 0 else -1.0
        if _slack < ROBUST_ENVELOPE_HEADROOM:
            pen += 6.0 * (ROBUST_ENVELOPE_HEADROOM - _slack)
        # and real distance from the cruise separation knee, not just the near side of it
        _cl_room = ((CRUISE_CL_SEPARATION_LIMIT - wing_cruise_CL(inp, res))
                    / CRUISE_CL_SEPARATION_LIMIT)
        if _cl_room < ROBUST_CL_HEADROOM:
            pen += 4.0 * (ROBUST_CL_HEADROOM - _cl_room)
    return pen


def optimize(inp: DesignInputs, budget: str = "normal", seed: int = 0,
             progress=None, robust: bool = False) -> OptResult:
    """Search every candidate airfoil; return the best design overall.

    `progress`, if given, is called as progress(fraction, message) for the UI.

    `robust=True` turns on the RBDO-lite buffers (see ``_robust_penalty`` and the
    ROBUST_* constants): the reliability-governing constraints (hover thermal,
    structural SF, gust load) must be met with extra margin and the proprotor
    whirl-flutter clearance is enforced, so the winner is probabilistically reliable
    and whirl-safe rather than merely deterministically feasible. Default False keeps
    the original behaviour for existing callers/tests.
    """
    problems = validate_inputs(inp)
    if problems:
        raise ValueError("입력 오류: " + " / ".join(problems))
    popsize, maxiter = BUDGETS[budget]
    bounds = _bounds_vector(inp.bounds)
    best: OptResult | None = None
    history = []
    # Blade solidity rides the same OUTER loop as the airfoil. It is not in `DesignVars`
    # -- it changes the blade, not the planform -- but it is the lever that sets the
    # reliability ceiling (see `DesignInputs.rotor_solidity_candidates`), and a tool that
    # cannot vary it cannot find that. `None` keeps the single value and the old runtime.
    solidities = tuple(inp.rotor_solidity_candidates or (inp.rotor_solidity,))
    tip_speeds = tuple(inp.rotor_tip_speed_candidates or (inp.rotor_tip_speed_ms,))
    combos = [(af, sol, vt) for af in inp.airfoils
              for sol in solidities for vt in tip_speeds]
    n_combo = len(combos)

    for i, (airfoil, solidity, tip_speed) in enumerate(combos):
        changes = {}
        if solidity != inp.rotor_solidity:
            changes["rotor_solidity"] = solidity
        if tip_speed != inp.rotor_tip_speed_ms:
            changes["rotor_tip_speed_ms"] = tip_speed
        inp_i = replace(inp, **changes) if changes else inp

        def objective(x, airfoil=airfoil, inp_i=inp_i):
            dv = _vector_to_dv(x, airfoil)
            return _score(dv, evaluate(dv, inp_i), inp_i, robust=robust)

        out = differential_evolution(
            objective, bounds, popsize=popsize, maxiter=maxiter,
            seed=seed, tol=1e-3, mutation=(0.5, 1.0), recombination=0.7,
            # polish=False. `polish=True` appends an L-BFGS-B refinement from the DE
            # winner, and on THIS objective it is waste: measured 2026-08-30 on the
            # FRONT2 reference problem at popsize=5/maxiter=6, the global search took
            # 224 evaluations and the polish took a further 455 -- twice the whole
            # search -- to improve the objective by 0.0016% and move MTOW by 0.1 g.
            # It did not even converge: it stopped on "TOTAL NO. OF F,G EVALUATIONS
            # EXCEEDS LIMIT" with nit=6.
            #
            # The reason is structural, not a tuning problem. `_score` adds DISCRETE
            # penalties (+2.0 disk loading, +2.0 CG balance, +3.0 transition, +3.0
            # divergence, +3.0 flutter, 1000.0 infeasible), so the objective is a
            # field of cliffs. A finite-difference gradient taken across a cliff is
            # not a gradient of anything, so the line search thrashes.
            #
            # Turning it off makes the optimiser 3-6x cheaper per combination, which
            # is what lets the categorical outer loop (airfoil x solidity x tip speed)
            # actually be swept instead of timing out. If the penalties are ever made
            # smooth, re-measure before turning this back on.
            polish=False, init="sobol",
        )
        dv = _vector_to_dv(out.x, airfoil)
        res = evaluate(dv, inp_i)
        history.append((airfoil, out.fun) if n_combo == len(inp.airfoils)
                       else (airfoil, solidity, tip_speed, out.fun))
        if best is None or out.fun < best.score:
            best = OptResult(design=dv, result=res, score=out.fun, history=history,
                             rotor_solidity=solidity, rotor_tip_speed_ms=tip_speed)
        if progress:
            progress((i + 1) / n_combo, f"airfoil {airfoil} sigma {solidity:.3f} "
                                        f"v_tip {tip_speed:.0f}: score={out.fun:.4f}")

    best.history = history
    return best


def compare_designs(inp: DesignInputs, budget: str = "fast", n_rel: int = 256,
                    seed: int = 0, verbose: bool = True) -> dict:
    """CLOSE-THE-LOOP before/after: baseline ``optimize(inp)`` vs robust
    ``optimize(inp, robust=True)``. For EACH design it runs BOTH proprotor whirl-flutter
    screens (rigid Houbolt-Reed AND the higher-fidelity gimballed/flapping model) and
    the Monte-Carlo reliability analysis, and (verbose) prints a comparison table —
    MTOW, L/D, rigid vs FLAP whirl margin, system reliability, governing constraint — so
    the reliability/whirl-flutter feedback into the optimizer is quantified. The FLAP
    row is the binding tiltrotor driver; the rigid row is the optimistic legacy screen.
    Returns the raw numbers as a dict {"baseline": {...}, "robust": {...}}."""
    from .whirl_flutter_flap import whirl_flutter_flap
    from .reliability import reliability_analysis

    def _assess(tag: str, robust: bool) -> dict:
        opt = optimize(inp, budget=budget, seed=seed, robust=robust)
        dv, r = opt.design, opt.result
        wff = whirl_flutter_flap(dv, inp, r)          # flap model (runs rigid internally)
        wf = wff["rigid_baseline"]
        rel = reliability_analysis(dv, inp, n=n_rel, seed=seed)
        return {
            "tag": tag, "design": dv, "result": r,
            "mtow_kg": r.mtow_kg, "cruise_LD": r.cruise_LD,
            "rotor_radius_m": dv.rotor_radius_m, "span_m": dv.span_m,
            "aspect_ratio": dv.aspect_ratio, "airfoil": dv.airfoil,
            "whirl_V_ms": wf["V_whirl_flutter_ms"],
            "whirl_margin": wf["margin_vs_required"], "whirl_clear": wf["clear"],
            "flap_whirl_V_ms": wff["V_whirl_flutter_flap_ms"],
            "flap_whirl_margin": wff["margin_vs_required"],
            "flap_whirl_clear": wff["clear"],
            "system_reliability": rel["system_reliability"],
            "system_beta": rel["system_beta"],
            "governing": rel["governing_constraint"],
            "governing_P": rel["governing_P"],
        }

    base = _assess("baseline", False)
    rob = _assess("robust", True)

    if verbose:
        print("\n  RBDO BEFORE/AFTER  (budget=%s, reliability n=%d)" % (budget, n_rel))
        print("  %-26s %13s %13s" % ("metric", "baseline", "robust"))
        print("  " + "-" * 54)
        for label, fmt, key in [
            ("MTOW (kg)",              "%.3f", "mtow_kg"),
            ("cruise L/D",             "%.2f", "cruise_LD"),
            ("rotor radius (m)",       "%.3f", "rotor_radius_m"),
            ("RIGID whirl V (m/s)",    "%.1f", "whirl_V_ms"),
            ("RIGID whirl margin",     "%.3f", "whirl_margin"),
            ("FLAP whirl V (m/s)",     "%.1f", "flap_whirl_V_ms"),
            ("FLAP whirl margin",      "%.3f", "flap_whirl_margin"),
            ("system reliability",     "%.3f", "system_reliability"),
            ("system beta",            "%.2f", "system_beta"),
        ]:
            print("  %-26s %13s %13s" % (label, fmt % base[key], fmt % rob[key]))
        print("  %-26s %13s %13s" % ("RIGID whirl clears?", base["whirl_clear"],
                                     rob["whirl_clear"]))
        print("  %-26s %13s %13s" % ("FLAP whirl clears?", base["flap_whirl_clear"],
                                     rob["flap_whirl_clear"]))
        print("  %-26s %13s %13s" % ("governing constraint", base["governing"],
                                     rob["governing"]))
    return {"baseline": base, "robust": rob}
