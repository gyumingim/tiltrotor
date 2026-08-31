"""Reliability-based margin assessment — turn the deterministic pass/fail
constraints into PROBABILISTIC ones under input uncertainty.

WHY THIS MATTERS
----------------
A single deterministic run reports a *point* margin: "safety factor 1.66 > 1.6,
PASS". But every input is uncertain (the drag margin is a guess, the payload
varies, the printed-wing weight model is calibrated, the cruise speed drifts —
see ``uq.UNCERTAIN``). A margin of "+0.06" that evaporates the moment the payload
is 0.2 kg heavy is not the same design as a margin of "+0.06" that holds across
the whole input box. This module answers the military-reliability question the
deterministic checks cannot: *under the assumed input uncertainty, what is the
PROBABILITY each constraint is met, and how many standard deviations of margin
(the reliability index beta) does the design carry?*

WHAT IT DOES
------------
Monte-Carlo the SAME uncertain inputs as ``uq.py`` (Latin-hypercube over the
``UNCERTAIN`` ranges), re-``evaluate`` the design at each sample, and evaluate a
set of CONSTRAINT MARGINS ``g`` (limit-state functions), each defined so that
``g > 0`` = the constraint is satisfied. For each constraint we report:

* ``P``     = P(g > 0), the probability of satisfaction (fraction of samples),
* ``beta``  = the reliability index, beta = Phi^-1(P) (inverse standard-normal
              CDF, ``scipy.stats.norm.ppf``), clamped to a finite range,
* ``mean_g`` / ``std_g`` = the margin distribution.

We then report the GOVERNING (least-reliable, smallest-beta) constraint and the
overall SYSTEM RELIABILITY = P(all constraints satisfied simultaneously),
computed from the joint samples (so it is always <= every individual P — a
sample that clears every limit is, by construction, in each single-limit pass
set).

RELIABILITY INDEX (the beta = Phi^-1(P) framing)
------------------------------------------------
In first-order reliability (FORM), the reliability index beta is the distance,
in standard-normal space, from the origin to the limit-state surface g = 0; the
probability of success is P_s = Phi(beta), hence beta = Phi^-1(P_s). We do not
run a FORM search here — instead we estimate P_s directly by Monte-Carlo
(sample fraction) and *map* it to an equivalent beta through the same
normal-quantile relation. This is the standard "generalized reliability index"
(Ditlevsen). beta ~ 3 corresponds to P_s ~ 0.9987 (~1 failure in 740); beta ~ 4
to P_s ~ 0.99997 — the sort of targets a military airframe is held to.

Reference: A. Haldar & S. Mahadevan, *Probability, Reliability and Statistical
Methods in Engineering Design* (Wiley, 2000), ch. 7 (the reliability index and
FORM); O. Ditlevsen, "Generalized Second Moment Reliability Index," *J. Struct.
Mech.* 7(4), 1979 (beta = Phi^-1(P_s)).

HONEST SCOPE
------------
* This is reliability w.r.t. the ASSUMED INPUT DISTRIBUTIONS ONLY — the uniform
  ranges declared in ``uq.UNCERTAIN``. MODEL-FORM uncertainty (the low-fidelity
  aero/structural models themselves being wrong) is NOT included; a real
  certification reliability would fold that in as an extra dispersion.
* beta is obtained from the SAMPLE-FRACTION normal approximation, not a true
  FORM design-point search. With ``n`` samples the smallest resolvable failure
  probability is ~1/n, so a "0 failures" constraint reports beta at the clamp
  ceiling (a LOWER bound on beta, flagged ``beta_is_bound``), not literally
  infinite reliability.
* Constraint definitions mirror the deterministic gates in ``optimize.py``
  (``MIN_SAFETY_FACTOR`` = 1.6, flutter clearance 1.15*V_dive, hover disk
  loading, gust load limit, hover thermal) — single source, no re-derivation.

Pure Python + numpy + scipy.stats + SALib. No Docker (the flutter margin uses
``flutter_pk`` with the analytical modal fallback, ``modal={"available": False}``).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from scipy.stats import norm

from .config import DesignInputs, DesignVars
from .mission import evaluate
from .uq import UNCERTAIN, _perturbed_inputs

# beta = Phi^-1(P) diverges at P = 0 or 1; clamp to a finite, honest range. A
# design with zero observed failures in n samples cannot be distinguished from
# P slightly below 1, so its beta is reported at this ceiling and flagged as a
# lower bound. +/-8 corresponds to P ~ 1e-15 / 1 - 1e-15 (well beyond any n we run).
BETA_CLAMP = 8.0
_P_EPS = float(norm.cdf(-BETA_CLAMP))     # P floor/ceiling matching the beta clamp

# Design values the constraints are checked against (mirror optimize.py gates).
from .loadcases import DESIGN_GUST_MS as _DESIGN_GUST_MS   # the ONE design gust


@dataclass
class ConstraintReliability:
    name: str
    g_definition: str        # human-readable limit-state definition (g > 0 = pass)
    kind: str                # "physical" (the aircraft stops working), "margin" (a gate
                             # WE set above what physics or code requires) or
                             # "regulatory" (an external requirement: the class-3 7 kg
                             # take-off mass ceiling). See _G_KIND. Relaxing a self-set
                             # gate raises P by definition, so the three must not be
                             # read the same way; only "physical" enters
                             # system_reliability_physical.
    P: float                 # probability of satisfaction, P(g > 0)
    beta: float              # reliability index beta = Phi^-1(P), clamped
    beta_is_bound: bool      # True if beta hit the clamp (0 failures or 0 successes)
    mean_g: float            # mean margin over feasible samples
    std_g: float             # std of the margin over feasible samples
    n_fail: int              # samples with g <= 0 (infeasible samples counted as fail)


def _constraint_margins(dv: DesignVars, inp: DesignInputs, res) -> dict:
    """Evaluate every constraint's limit-state margin g (g > 0 = satisfied) for
    one (perturbed) design point. All checks reuse the verified analysis modules
    and mirror the deterministic gates the optimizer enforces.

    Raises are caught by the caller and treated as an infeasible (failed) sample.
    """
    from .structures import compute_structures
    from .flight import hover_thrust_check, MAX_DISK_LOADING
    from .gust import pratt_gust_load
    from .optimize import MIN_SAFETY_FACTOR
    from .thermal import thermal_analysis
    from .flutter_modal import flutter_pk

    # --- Structural safety factor (sized to the WORST of maneuver & gust load,
    #     exactly as optimize._constraint_penalty). g = SF - 1.6.
    from .loadcases import MANOEUVRE_LIMIT_N
    gust = pratt_gust_load(dv, inp, res)
    # MANOEUVRE_LIMIT_N, not a literal 3.5. `optimize._constraint_penalty` sizes against
    # this constant and says in a comment why a copy of its value must not exist; this
    # was that copy, so picking 3.0 would have moved the constraint the optimiser
    # enforces without moving the limit state reliability scores it against.
    worst_n = max(MANOEUVRE_LIMIT_N, gust["n_total"])
    sf = compute_structures(dv, inp, res, load_factor=worst_n).safety_factor
    g_struct = sf - MIN_SAFETY_FACTOR

    # --- Gust load stays inside the structural envelope. The largest survivable
    #     gust vs the design gust; g = U_survivable/U_design - 1 (equivalently the
    #     gust load factor stays <= the 3.5 g limit the wing is sized to).
    u_surv = gust["max_survivable_gust_ms"]
    g_gust = u_surv / _DESIGN_GUST_MS - 1.0

    # --- Flutter clearance. flutter_margin = V_flutter / (1.15 * V_dive); g = margin - 1.
    #     modal={"available": False} forces the analytical cantilever-frequency
    #     fallback (no CalculiX / Docker) so it is cheap per sample.
    #
    #     KNOWN OPTIMISM, stated rather than fudged: this is the stiff solid-wing
    #     model. `flutter_shell.py` runs the same p-k on the REAL thin-walled shell and
    #     measured V_flutter 130 -> 71 m/s (margin 4.0 -> 2.2x) -- the closed airfoil
    #     keeps bending stiffness while the single-cell torsion box softens, so the two
    #     modes coalesce. It still cleared, which is why this constraint is not the
    #     governing one either way; but the P reported here belongs to a wing stiffer
    #     than the one that gets printed. Applying a knockdown from a single measurement
    #     on a different design would manufacture precision, so it is reported instead.
    fl = flutter_pk(dv, inp, res, modal={"available": False})
    fm = fl["flutter_margin"]
    g_flutter = (fm - 1.0) if math.isfinite(fm) else BETA_CLAMP   # inf margin => strongly satisfied

    # --- Hover thermal limit. Binary gate: g = +1 if thermal_ok else -1.
    th = thermal_analysis(dv, inp, res)
    g_thermal = 1.0 if th["thermal_ok"] else -1.0

    # --- Hover thrust / disk-loading practicality. Margin = MAX_DISK_LOADING /
    #     disk_loading; g = margin - 1 (> 0 iff disk loading is below the limit,
    #     matching hover_thrust_check["ok"]).
    tw = hover_thrust_check(dv, inp, res)
    dl = tw["disk_loading_Nm2"]
    g_hover = (MAX_DISK_LOADING / dl - 1.0) if dl > 0 else -1.0

    # --- V-n ENVELOPE CLOSURE. The manoeuvre corner V_A = V_stall*sqrt(n_max) must
    #     stay inside the dive speed V_D = 1.4*V_C; g = V_D/V_A - 1.
    #
    #     This was missing, and it was not a small omission. `uq.UNCERTAIN` already
    #     spreads cruise speed over 18-22 m/s while closure needs about 21 m/s at this
    #     wing loading, so a sample can open the envelope with nothing else wrong.
    #     Measured 2026-08-28 over 240 uniform samples: the envelope opened in 38.8% of
    #     them on the re-optimised design and 85.0% on the AR-13 point -- against 27.9%
    #     and 1.2% for the flyable-window check that WAS being counted. The reported
    #     system reliability was therefore computed with the constraint that fails most
    #     often left out of the set.
    from .flight_envelope import corner_speed_closure
    _cl = corner_speed_closure(dv, inp, res)
    g_envelope = (_cl["V_D"] / _cl["V_A"] - 1.0) if _cl["V_A"] > 0 else -1.0

    # --- CRUISE WING SEPARATION. Local 3-D RANS found this wing separating above
    #     CL ~ 0.8 (L/D collapses 13 -> 9); the low-fidelity polar cannot see that, so
    #     the optimiser caps cruise CL below it. g = LIMIT/CL - 1.
    #
    #     Also missing, and also binding: it fails in 37% of perturbed samples, second
    #     only to the V-n envelope. Found by comparing the gates `optimize` enforces
    #     against the ones counted here -- the same comparison that turned up
    #     `vn_envelope`, which is why it was worth doing twice. The other four
    #     optimiser gates (CG balance, battery current, transition corridor, torsional
    #     divergence) were checked the same way and fail in 0% of samples, so they are
    #     not carried here: they cost analysis time and would report P = 1.
    from .flight_envelope import wing_cruise_CL
    from .optimize import CRUISE_CL_SEPARATION_LIMIT
    # PER WING. `res.cruise_CL` is on AeroSandbox's s_ref, which for n_wings=2 is half
    # the planform, so the raw value carries the whole aircraft on one wing's area.
    _cl_cruise = wing_cruise_CL(inp, res)
    g_cl_sep = (CRUISE_CL_SEPARATION_LIMIT / _cl_cruise - 1.0) if _cl_cruise > 0 else 1.0

    # --- Regulatory take-off mass ceiling. g = limit/MTOW - 1, so g > 0 iff the
    #     aircraft is under the line. Not physics and not our own caution: an external
    #     requirement the whole design premise rests on, which nothing enforced until
    #     2026-08-28. Under `uq.UNCERTAIN` (payload 1.8-2.2 kg, structure_calibration
    #     0.9-1.2) MTOW moves a long way, so the probability of busting it is real and
    #     was simply not being counted.
    lim = inp.mtow_limit_kg          # read the field; do not re-default it
    g_mtow = (lim / res.mtow_kg - 1.0) if (lim and res.mtow_kg > 0) else BETA_CLAMP

    return {
        "structural_sf": g_struct,
        "gust_load": g_gust,
        "flutter": g_flutter,
        "thermal": g_thermal,
        "hover_thrust": g_hover,
        "vn_envelope": g_envelope,
        "cruise_cl_separation": g_cl_sep,
        "mtow_ceiling": g_mtow,
    }


def _g_defs() -> dict:
    """Human-readable limit-state definitions (documented in the return dict).

    A FUNCTION, not a module-level dict, because the first two definitions quote the
    manoeuvre limit, the design gust and the safety-factor floor -- and those are read
    at call time everywhere else in this repo (`loadcases.MANOEUVRE_LIMIT_N`,
    `loadcases.DESIGN_GUST_MS`, `optimize.MIN_SAFETY_FACTOR`). They used to be spelled
    out here as the literals "3.5g", "9.0 m/s" and "1.6", so a reliability report run
    at a different manoeuvre limit described the constraint it was NOT evaluating.
    Building them at call time keeps the description and the arithmetic on one source.
    """
    from .loadcases import DESIGN_GUST_MS, MANOEUVRE_LIMIT_N
    from .optimize import MIN_SAFETY_FACTOR
    return {
    "structural_sf": (f"g = safety_factor(worst of {MANOEUVRE_LIMIT_N:.1f}g maneuver & "
                      f"gust) - {MIN_SAFETY_FACTOR:.1f}"),
    "gust_load": (f"g = max_survivable_gust / {DESIGN_GUST_MS:.0f} m/s - 1  "
                  f"(gust load factor <= {MANOEUVRE_LIMIT_N:.1f}g limit)"),
    "flutter": "g = flutter_margin - 1,  flutter_margin = V_flutter / (1.15 * V_dive) "
               "-- on the SOLID-wing modal model; the realistic thin-walled shell wing "
               "flutters about 45% lower (measured 130 -> 71 m/s, margin 4.0 -> 2.2x, "
               "flutter_shell.py) because its torsion mode softens and coalesces with "
               "bending. It still cleared there, so this P is optimistic but the "
               "constraint does not change hands. The shell model needs CalculiX and "
               "cannot sit in the sampling loop.",
    "thermal": "g = +1 if hover thermal_ok else -1 (binary)",
    "vn_envelope": "g = V_D/V_A - 1,  V_A = V_stall*sqrt(n_max), V_D = 1.4*V_cruise",
    "hover_thrust": "g = MAX_DISK_LOADING / hover_disk_loading - 1",
    "cruise_cl_separation": "g = CRUISE_CL_SEPARATION_LIMIT / cruise_CL_per_wing - 1 "
                            "(3-D RANS: this wing separates above CL ~ 0.8)",
    "mtow_ceiling": "g = mtow_limit_kg / MTOW - 1  (regulatory: Korean class-3 <= 7 kg; "
                    "+inf when no limit is set)",
    }

# WHAT KIND OF LIMIT IS IT? Not every constraint here means the same thing, and a
# reliability number that averages them as if they did is misleading.
#
#   "physical"  the aircraft stops working: it flutters, it overheats, its V-n diagram
#               does not close, its rotor cannot lift it. Failing these is a fact about
#               the aircraft.
#   "regulatory" an external requirement: the Korean class-3 7 kg take-off mass
#               ceiling. Busting it does not break the aircraft, so it is kept out of
#               `system_reliability_physical` -- but it grounds the aircraft just as
#               surely, so it IS in the system figure. Added 2026-08-28, when a default
#               `generate.py` run came back at 7.23 kg and nothing had objected.
#   "margin"    a gate WE set above what physics or code requires. `structural_sf`
#               demands 1.6 where the certification ultimate factor is 1.5, so 6.7% of
#               it is our own conservatism. Failing it is partly a fact about our
#               caution, not only about the wing.
#
# The distinction matters because relaxing a self-set gate raises P(satisfied) BY
# DEFINITION -- that is circular, not an improvement. Measured 2026-08-28 on the
# re-optimised design: moving the safety-factor gate 1.6 -> 1.5 takes P(structural_sf)
# from 0.396 to 0.719 and system reliability from 0.021 to 0.073, having changed nothing
# about the aircraft. Reported so nobody buys weight to fix a number that is mostly our
# own margin. (The manoeuvre limit is the interesting middle case: lowering it does not
# change the built wing at all, because the design gust sizes it -- see
# loadcases.MANOEUVRE_LIMIT_N.)
_G_KIND = {
    "structural_sf": "margin",     # gate 1.6 vs the 1.5 certification ultimate factor
    "gust_load": "physical",
    "flutter": "physical",
    "thermal": "physical",
    "vn_envelope": "physical",
    "hover_thrust": "physical",
    "cruise_cl_separation": "physical",
    "mtow_ceiling": "regulatory",
}


def _beta_from_P(P: float) -> tuple[float, bool]:
    """Map a probability of satisfaction to the reliability index beta = Phi^-1(P),
    clamped to [-BETA_CLAMP, BETA_CLAMP]. Returns (beta, hit_clamp)."""
    P_c = min(max(P, _P_EPS), 1.0 - _P_EPS)
    beta = float(np.clip(norm.ppf(P_c), -BETA_CLAMP, BETA_CLAMP))
    hit = bool(P >= 1.0 - _P_EPS or P <= _P_EPS)
    return beta, hit


def reliability_analysis(dv: DesignVars, inp: DesignInputs, n: int = 512,
                         seed: int = 0) -> dict:
    """Reliability-based margin assessment via Monte-Carlo over the uncertain inputs.

    Latin-hypercube-samples the ``uq.UNCERTAIN`` input ranges (exactly ``n``
    samples), re-``evaluate``s the design at each, evaluates every constraint's
    limit-state margin ``g`` (``g > 0`` = satisfied), and reports per-constraint
    probability of satisfaction ``P``, reliability index ``beta = Phi^-1(P)`` and
    the margin mean/std, plus the governing (least-reliable) constraint and the
    overall system reliability ``P(all constraints satisfied)``.

    INFEASIBLE / NaN SAMPLES ARE COUNTED AS FAILURES of every constraint (a design
    that fails to converge does not meet its margins). The count is reported as
    ``n_infeasible``; the margin mean/std are taken over the FINITE samples only.

    Parameters
    ----------
    dv, inp : the baseline design and its inputs (uncertainty is applied on top).
    n       : number of Monte-Carlo (Latin-hypercube) samples.
    seed    : RNG seed for the Latin-hypercube sampler (reproducibility).
    """
    from SALib.sample import latin

    names = [u[0] for u in UNCERTAIN]
    problem = {"num_vars": len(UNCERTAIN), "names": names,
               "bounds": [[u[1], u[2]] for u in UNCERTAIN]}
    X = latin.sample(problem, n, seed=seed)     # exactly n rows (unlike the Sobol sampler)

    _gdefs = _g_defs()
    cons = list(_gdefs.keys())
    # g[name] holds one margin per sample (NaN for an infeasible/failed sample).
    g = {c: np.full(len(X), np.nan) for c in cons}
    n_infeasible = 0

    for i, row in enumerate(X):
        try:
            pin = _perturbed_inputs(inp, row)   # dv is unchanged; only the inputs are perturbed
            res = evaluate(dv, pin)
            if not res.feasible:
                n_infeasible += 1
                continue
            m = _constraint_margins(dv, pin, res)
            for c in cons:
                v = m[c]
                g[c][i] = v if np.isfinite(v) else np.nan
        except Exception:                       # noqa: BLE001 - any failure = infeasible sample
            n_infeasible += 1
            continue

    N = len(X)
    # A sample "passes" constraint c iff g > 0 AND finite. NaN (infeasible) = fail.
    pass_mask = {c: (g[c] > 0.0) & np.isfinite(g[c]) for c in cons}

    constraints: dict[str, dict] = {}
    for c in cons:
        finite = g[c][np.isfinite(g[c])]
        n_pass = int(pass_mask[c].sum())
        P = n_pass / N if N else 0.0
        beta, is_bound = _beta_from_P(P)
        constraints[c] = ConstraintReliability(
            name=c, g_definition=_gdefs[c], kind=_G_KIND.get(c, "physical"),
            P=P, beta=beta, beta_is_bound=is_bound,
            mean_g=float(finite.mean()) if finite.size else float("nan"),
            std_g=float(finite.std()) if finite.size else float("nan"),
            n_fail=N - n_pass,
        ).__dict__

    # Governing = least-reliable constraint (lowest P == lowest beta).
    governing = min(constraints, key=lambda c: constraints[c]["P"])

    # System reliability = P(ALL constraints satisfied simultaneously), from the
    # JOINT samples -> always <= every individual P (joint <= marginal).
    all_pass = np.ones(N, dtype=bool)
    for c in cons:
        all_pass &= pass_mask[c]
    n_all = int(all_pass.sum())
    P_sys = n_all / N if N else 0.0
    beta_sys, sys_bound = _beta_from_P(P_sys)

    # The same joint probability over the PHYSICAL constraints only. Two different
    # questions hide inside one number: "does the aircraft work" and "does it also meet
    # the extra margin we chose to ask for". `structural_sf` gates at a safety factor of
    # 1.6 where the certification ultimate factor is 1.5, so part of its failures are our
    # own caution -- and relaxing a self-set gate raises P by definition, which makes the
    # combined figure a poor thing to optimise against. Reporting both stops a reader
    # buying wing mass to move a number that is partly our conservatism.
    phys_pass = np.ones(N, dtype=bool)
    for c in cons:
        if _G_KIND.get(c, "physical") == "physical":
            phys_pass &= pass_mask[c]
    P_phys = int(phys_pass.sum()) / N if N else 0.0
    beta_phys, phys_bound = _beta_from_P(P_phys)

    return {
        "n_samples": N,
        "n_infeasible": n_infeasible,
        "infeasible_handling": "counted as failures of every constraint (see n_infeasible)",
        "inputs": names,
        "input_bounds": {u[0]: (u[1], u[2]) for u in UNCERTAIN},
        "constraints": constraints,
        "governing_constraint": governing,
        "governing_beta": constraints[governing]["beta"],
        "governing_P": constraints[governing]["P"],
        "system_reliability": P_sys,
        # Standard error of the estimate. A Monte-Carlo proportion reported without one
        # invites comparisons it cannot support: at P ~ 0.02 and n = 96 the standard
        # error is 0.014, so the same design measured on four seeds gave 0.021, 0.052,
        # 0.042 and 0.021 -- a 40% relative spread, and this repo has been quoting the
        # 0.021 as if it were the number. The RATIOS between designs survive that,
        # because `latin.sample` depends only on (problem, seed) and not on the design,
        # so two designs at the same seed see identical draws and the comparison is
        # PAIRED. The absolute value is what needs the error bar.
        "system_reliability_stderr": math.sqrt(max(0.0, P_sys * (1.0 - P_sys)) / n)
                                     if n > 0 else float("nan"),
        "system_beta": beta_sys,
        "system_beta_is_bound": sys_bound,
        # physical-only: excludes gates we set above what physics or code requires
        "system_reliability_physical": P_phys,
        "system_beta_physical": beta_phys,
        "system_beta_physical_is_bound": phys_bound,
        "margin_constraints": [c for c in cons if _G_KIND.get(c, "physical") == "margin"],
        "beta_clamp": BETA_CLAMP,
        "method": ("Monte-Carlo (Latin-hypercube, SALib) over the uq.UNCERTAIN input "
                   "ranges; per-constraint P(g>0) and reliability index beta=Phi^-1(P); "
                   "system reliability = P(all constraints satisfied) from joint samples."),
        "reference": ("Haldar & Mahadevan, 'Probability, Reliability and Statistical "
                      "Methods in Engineering Design' (Wiley, 2000), ch.7; "
                      "beta=Phi^-1(P_s) is Ditlevsen's generalized reliability index."),
        "scope_note": ("Reliability w.r.t. the ASSUMED input distributions (uniform "
                       "uq.UNCERTAIN ranges) only; model-form uncertainty NOT included. "
                       "beta via the sample-fraction normal approximation (not a FORM "
                       "design-point search); with n samples, failure probabilities below "
                       "~1/n are unresolved and beta is reported at the +/-{:.0f} clamp "
                       "(a bound, flagged beta_is_bound).").format(BETA_CLAMP),
    }
