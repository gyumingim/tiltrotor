"""Flight-envelope (V-n diagram) tests — run:
    .venv/Scripts/python.exe tests/test_envelope.py

No pytest dependency; plain asserts so it runs anywhere (mirrors test_smoke.py).
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import numpy as np

from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
from tiltrotor.mission import evaluate
from tiltrotor import loadcases
from tiltrotor.flight_envelope import flight_envelope

# R = 0.16, not 0.18. The flyable window for this configuration is about 0.16-0.18 and
# 0.18 is its TOP edge: on 2026-08-28 the blade-solidity fix made the design 3.9%
# heavier, which walked the manoeuvre corner V_A past the dive speed V_D and turned
# this whole file red. A fixture pinned to the edge of a moving window is the trap
# docs/HANDOFF_AI.md warns about; `test_fixture_radius_is_inside_the_window` below now
# says so in one clear message instead of letting six tests fail obscurely.
DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.16, airfoil="naca4412")


# The V-n envelope tests below need a design that CLOSES it. The old reference
# (AR 10.43, R 0.1507, clarky, sigma 0.10) stopped closing on 2026-08-29 when the mass
# accounting was corrected -- the unweighed carbon spar, a pod sized for the battery it
# carries, the fuselage-sized tail and the VLM-calibrated tail term together added about
# 350 g, and V_stall goes with the square root of weight. Searched over R 0.14-0.17,
# AR 7-11, taper 0.47/0.55, sigma 0.10-0.12 and both airfoils, this is the design that
# closes with margin (V_A 27.78 against V_D 28.0, +0.78%) and satisfies every other
# constraint: the ONLY term left in its penalty is the 7 kg ceiling, which it exceeds by
# 173 g. Span stays pinned at 2.0 m.
ENV_DV = DesignVars(span_m=2.0, aspect_ratio=10.0, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.150, airfoil="naca4412")
ENV_SIGMA = 0.11


def _env():
    # FRONT2 explicitly, not the ALL4 default this used to inherit. ALL4 powers all four
    # rotors in cruise and lands at 7.9-8.8 kg on every design searched, so it closes
    # nothing under the class ceiling; FRONT2 is the project's configuration and the one
    # STATUS reports. Making the tilt explicit is also what stops the envelope tests
    # silently covering a configuration nobody is building.
    import dataclasses
    inp = dataclasses.replace(DesignInputs(tilt=TiltConfig.FRONT2),
                              rotor_solidity=ENV_SIGMA)
    return flight_envelope(ENV_DV, inp, evaluate(ENV_DV, inp)), ENV_DV, inp


def test_speeds_ordered():
    """Corner speeds are physically ordered.

    NOTE: for this design the maneuver corner V_A (=V_stall*sqrt(n_max)) lands
    ABOVE cruise V_C — a legitimate slow-cruise / modest-CLmax result — so we
    assert the orderings that must hold (V_stall<V_A, V_stall<V_C<=V_D, V_A<=V_D)
    rather than the textbook V_A<V_C which does not hold here."""
    env, _, _ = _env()
    s = env["speeds"]
    assert s["V_stall"] < s["V_A"]
    assert s["V_stall"] < s["V_C"] <= s["V_D"]
    assert s["V_A"] <= s["V_D"]
    assert s["V_stall_neg"] > s["V_stall"]              # inverted stall is faster (less CLmax)


def test_load_factors_within_structural_limits():
    """n_max matches the loadcases positive limit (single source) and n_max>1>n_min."""
    env, dv, inp = _env()
    lf = env["load_factors"]
    rows = loadcases.margin_of_safety_table(dv, inp, evaluate(dv, inp))["rows"]
    n_pos_struct = max(r.load_factor for r in rows if r.name.startswith("maneuver +"))
    assert abs(lf["n_max"] - n_pos_struct) < 1e-6       # reused, no drift
    assert lf["n_max"] > 1.0
    assert lf["n_min"] < 0.0


def test_gust_lines_finite():
    """Three Pratt gust lines (V_B, V_C, V_D) with finite up/down load factors."""
    env, _, _ = _env()
    lines = env["gust"]["lines"]
    assert len(lines) == 3
    for l in lines:
        assert math.isfinite(l["n_up"]) and math.isfinite(l["n_dn"])
        assert l["n_up"] > 1.0 > l["n_dn"]              # gust adds/subtracts load
    assert env["gust"]["slope_per_msq"] > 0
    assert env["gust"]["Kg"] > 0


def test_maneuver_boundary_sane():
    """Sampled maneuver boundary is nonempty and stays inside the +/-n limits."""
    env, _, _ = _env()
    lf = env["load_factors"]
    V = np.asarray(env["maneuver_boundary"]["V"], dtype=float)
    n = np.asarray(env["maneuver_boundary"]["n"], dtype=float)
    assert V.size > 0 and V.size == n.size
    assert np.all(np.isfinite(V)) and np.all(np.isfinite(n))
    margin = 0.05
    assert n.min() >= lf["n_min"] - margin
    assert n.max() <= lf["n_max"] + margin
    assert n.max() > 1.0                                # boundary reaches beyond 1g


def test_aeroelastic_clearance_and_binding():
    """Divergence & flutter clear the dive speed, so V_D is the binding limit."""
    env, _, _ = _env()
    ae = env["aeroelastic"]
    s = env["speeds"]
    assert ae["V_flutter_ms"] > 0 and ae["V_divergence_ms"] > 0
    assert ae["V_flutter_ms"] > s["V_D"]                # flutter above dive
    assert ae["V_divergence_ms"] > s["V_D"]             # divergence above dive
    assert env["binding_limit"]["name"] == "V_D (dive)"


def test_envelope_ok_is_bool():
    """The overall verdict is a clean bool (and True for this cleared design)."""
    env, _, _ = _env()
    assert isinstance(env["envelope_ok"], bool)
    assert env["envelope_ok"] is True


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")


def test_fixture_radius_is_inside_the_window():
    """Fail LOUDLY and once if the flyable rotor window moves off this fixture.

    The window shifts with anything that changes MTOW, and every test in this file
    reads the same DV. Without this check, a window shift shows up as several
    unrelated-looking envelope failures.
    """
    _, dv, inp = _env()
    r = evaluate(dv, inp)
    assert r.feasible, (
        f"fixture R={dv.rotor_radius_m:.3f} is outside the flyable window "
        f"({r.reason}); rescan and move the fixture, do not relax the tests")


def test_the_vn_envelope_closes_and_that_is_a_constraint():
    """V_A = V_stall*sqrt(n_max) must stay inside V_D = 1.4*V_C, and the OPTIMISER
    must be the thing that enforces it.

    For a long time `envelope_ok` was computed, printed in the dossier, and read by
    nothing: `optimize` had no term for it. So the optimiser chased cruise L/D by
    raising aspect ratio, which at fixed SPAN shrinks the wing (S = b^2/AR), raises
    wing loading and walks V_A through V_D. Measured at 20 m/s cruise the envelope
    closed only to AR 10, while the converged design sat at AR 13 -- 5.9% outside its
    own envelope, with no term able to see it.
    """
    from tiltrotor.flight_envelope import corner_speed_closure
    from tiltrotor.optimize import _constraint_penalty

    env, dv, inp = _env()
    res = evaluate(dv, inp)
    cl = corner_speed_closure(dv, inp, res)

    # single source: the report and the constraint must read the same speeds
    assert abs(cl["V_A"] / env["speeds"]["V_A"] - 1.0) < 1e-3
    assert abs(cl["V_D"] - env["speeds"]["V_D"]) < 1e-9
    assert cl["closes"] and env["envelope_ok"]

    # and the closure must actually cost something in the objective when it fails
    thin = DesignVars(span_m=2.0, aspect_ratio=16.0, taper=0.7, sweep_deg=3.0,
                      twist_deg=-2.0, rotor_radius_m=0.16, airfoil="naca4412")
    r_thin = evaluate(thin, inp)
    if r_thin.feasible:
        c_thin = corner_speed_closure(thin, inp, r_thin)
        assert not c_thin["closes"], (
            "a much higher aspect ratio at fixed span must eventually break closure; "
            "if it no longer does, the wing-loading coupling has changed")
        assert _constraint_penalty(thin, inp, r_thin) > _constraint_penalty(dv, inp, res)
        assert c_thin["cruise_speed_required_ms"] > inp.mission.cruise_speed_ms, (
            "the tool must say HOW MUCH faster it would have to cruise to close")


def test_the_manoeuvre_limit_prices_the_envelope_but_not_the_wing():
    """`MANOEUVRE_LIMIT_N` was the literal 3.5 buried in a case list, with no source,
    doing two jobs of very unequal reality.

    Structurally it does almost nothing here: the wing is sized to the WORSE of
    manoeuvre and gust, and the design gust already gives n = 3.44, so this aircraft is
    GUST-critical. Measured, the wing safety factor is flat at 1.669 for every
    manoeuvre limit at or below 3.2 -- the gust case has taken over the sizing.

    For the V-n diagram it is decisive, because V_A = V_stall*sqrt(n_max):
        n 3.5 -> V_A 27.96, envelope closes by 0.1%
        n 3.0 -> V_A 25.89, envelope closes by 8.2%
    and that carries straight into system reliability (0.021 -> 0.219, with the
    governing constraint moving off the envelope).

    The test locks the SHAPE of that coupling, not the numbers: a lower manoeuvre limit
    must buy envelope slack, and the wing must follow whichever load case actually bites.

    WHICH case bites has changed. The Pratt gust increment goes as 1/(W/S), so a heavier
    aircraft sees a SMALLER gust load factor -- and the mass corrections of 2026-08-29
    (the unweighed carbon spar, a pod sized for the battery it carries, the real tail)
    took MTOW from 6.80 to 7.11 kg and the gust from n = 3.43 to 3.35. That is now BELOW
    the 3.5 manoeuvre limit, so the wing is manoeuvre-sized rather than gust-sized:
    dropping the limit to 3.0 moves worst_n from 3.500 to 3.353 and the safety factor
    from 1.570 to 1.639. The constant is no longer structurally inert, which is exactly
    the condition this test existed to detect.
    """
    import dataclasses as dc
    from tiltrotor import loadcases
    from tiltrotor.flight_envelope import corner_speed_closure
    from tiltrotor.gust import pratt_gust_load
    from tiltrotor.structures import compute_structures

    env, dv, inp = _env()
    res = evaluate(dv, inp)
    assert res.feasible
    gust_n = pratt_gust_load(dv, inp, res)["n_total"]

    base = loadcases.MANOEUVRE_LIMIT_N
    try:
        got = {}
        for n in (base, 3.0):
            loadcases.MANOEUVRE_LIMIT_N = n
            cl = corner_speed_closure(dv, inp, res)
            sf = compute_structures(dv, inp, res,
                                    load_factor=max(n, gust_n)).safety_factor
            got[n] = (cl["V_A"], cl["V_D"] / cl["V_A"] - 1.0, sf)
    finally:
        loadcases.MANOEUVRE_LIMIT_N = base

    hi, lo = got[base], got[3.0]
    assert lo[0] < hi[0], "a lower manoeuvre limit must lower the manoeuvre corner V_A"
    assert lo[1] > hi[1] + 0.02, (
        f"and must buy real envelope slack: {hi[1]:+.1%} -> {lo[1]:+.1%}")
    # the structural price must stay negligible while the gust case governs
    assert gust_n > 3.0, (
        f"the design gust is {gust_n:.2f} g; if it drops below the manoeuvre limit "
        "being tested, the wing IS manoeuvre-sized and this argument no longer holds")
    # The wing follows whichever case bites. While the gust governed (gust_n above the
    # manoeuvre limit) the limit was structurally inert; now that it does not, a lower
    # limit must RAISE the safety factor, and by the ratio of the two governing load
    # factors -- that is the whole mechanism, so check it rather than a tolerance.
    worst_hi, worst_lo = max(base, gust_n), max(3.0, gust_n)
    if worst_lo < worst_hi - 1e-9:
        assert lo[2] > hi[2], (
            f"the manoeuvre limit now governs the wing (gust n {gust_n:.3f} below "
            f"{base}), so 3.0 g must give MORE safety factor than {base} g: "
            f"{lo[2]:.4f} vs {hi[2]:.4f}")
        # stress is linear in load factor, so SF scales as worst_hi / worst_lo
        assert abs(lo[2] / hi[2] - worst_hi / worst_lo) < 0.02, (
            f"SF ratio {lo[2]/hi[2]:.4f} does not track the load-factor ratio "
            f"{worst_hi/worst_lo:.4f}; the beam has stopped being linear in n")
    else:
        assert abs(lo[2] - hi[2]) / hi[2] < 0.05, (
            f"wing safety factor moved {abs(lo[2]-hi[2])/hi[2]:.1%} while the GUST "
            f"case still governs (n {gust_n:.3f}) -- the manoeuvre limit is supposed "
            "to be structurally inert in that regime")


def test_reliability_says_which_limits_are_physics_and_which_are_our_own_caution():
    """A reliability number that averages "the aircraft flutters" with "we asked for
    more margin than the code does" is misleading, and this tool was doing that.

    `structural_sf` gates at a safety factor of 1.6 where the certification ultimate
    factor is 1.5 -- 6.7% of it is our own conservatism. Measured 2026-08-28, moving
    that gate to 1.5 takes P(structural_sf) from 0.396 to 0.719 and system reliability
    from 0.021 to 0.073 having changed NOTHING about the aircraft. That is circular:
    relaxing a self-set gate raises the probability of meeting it by definition.

    `vn_envelope`, by contrast, is a fact about the aeroplane -- its manoeuvre corner
    sits outside its dive speed, or it does not.

    So every constraint carries a `kind`, and the test locks the two things that matter:
    the classification exists, and the one gate that is OUR margin is labelled as such.
    Without it, someone reads P = 0.396 and buys wing mass to fix a number that is half
    our own caution.
    """
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.reliability import reliability_analysis

    inp = DesignInputs(tilt=TiltConfig.FRONT2)
    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    a = reliability_analysis(dv, inp, n=64, seed=0)

    kinds = {k: v["kind"] for k, v in a["constraints"].items()}
    # "regulatory" joined on 2026-08-28 with the class-3 7 kg ceiling: not physics
    # (busting it breaks no part) and not our own caution (we did not choose 7 kg), so
    # it is counted in the system figure and kept out of the physical one.
    assert set(kinds.values()) <= {"physical", "margin", "regulatory"}
    assert kinds["mtow_ceiling"] == "regulatory", (
        "the take-off mass ceiling has been reclassified. It is an EXTERNAL requirement: "
        "calling it 'physical' would put it in system_reliability_physical, which is "
        "supposed to answer 'does the aircraft break', and calling it 'margin' would "
        "imply we could relax it")
    assert kinds["structural_sf"] == "margin", (
        "the structural gate is 1.6 against a 1.5 certification ultimate factor, so it "
        "carries our own conservatism and must be labelled as a margin")
    for physical in ("vn_envelope", "flutter", "thermal", "hover_thrust", "gust_load"):
        assert kinds[physical] == "physical", (
            f"{physical} is a fact about the aircraft, not a gate we chose")

    # and the worst PHYSICAL constraint must be reported, because that is the one a
    # heavier wing cannot buy off
    worst_physical = min(v["P"] for v in a["constraints"].values()
                         if v["kind"] == "physical")
    assert 0.0 <= worst_physical <= 1.0


def test_the_clmax_cache_key_is_not_missing_anything():
    """A cache whose key omits an input it depends on returns a confidently wrong number.

    `_CLMAX_CACHE` was added this session to stop the optimiser re-running an
    AeroBuildup polar 51 times per evaluation. That is a real 51x, and it is also the
    classic way to introduce a silent wrong answer: every caller gets a value computed
    for someone else's inputs, and nothing raises.

    So the key is checked from the other side. For inputs that are NOT in the key, the
    uncached value must not move -- if it does, the key is missing a field. Payload is
    the interesting one: it sets the fuselage width, which sets the component drag that
    `_clmax` passes into the polar. Measured, CLmax is unchanged by it (the polar's CL
    sweep does not care about parasite area), so the omission is safe.

    Also measured: `hub_faired` and `model_component_drag` ARE in the key and change
    nothing either. That is over-specification, which costs hit rate and not
    correctness, and it is left alone -- if CLmax ever does start depending on the drag
    build-up, the key is already right.
    """
    import dataclasses

    from tiltrotor import flight_envelope as fe
    from tiltrotor.config import DesignInputs, DesignVars

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")

    def uncached(inp):
        fe._CLMAX_CACHE.clear()
        return fe._clmax(dv, inp)

    base = DesignInputs()
    ref = uncached(base)

    not_in_key = {
        "payload_kg 3.5": dataclasses.replace(
            base, mission=dataclasses.replace(base.mission, payload_kg=3.5)),
        "hover_time_min 12": dataclasses.replace(
            base, mission=dataclasses.replace(base.mission, hover_time_min=12.0)),
        "rotor_solidity 0.14": dataclasses.replace(base, rotor_solidity=0.14),
        "rotor_tip_speed 130": dataclasses.replace(base, rotor_tip_speed_ms=130.0),
    }
    for label, inp in not_in_key.items():
        got = uncached(inp)
        assert got == ref, (
            f"changing {label} moved CLmax {ref[0]:.6f} -> {got[0]:.6f} (s_ref "
            f"{ref[1]:.6f} -> {got[1]:.6f}), and it is NOT in the cache key. Every "
            "cached lookup after the first is now returning the wrong wing. Add it to "
            "the key in `flight_envelope._clmax`.")

    # the cache must also actually be used, or the 51x it exists for is gone
    fe._CLMAX_CACHE.clear()
    fe._clmax(dv, base)
    n_after_first = len(fe._CLMAX_CACHE)
    fe._clmax(dv, base)
    assert n_after_first == 1 and len(fe._CLMAX_CACHE) == 1, (
        "the second identical call did not hit the cache")


def test_the_tandem_configuration_is_normalised_consistently():
    """`n_wings=2` was supported, reachable, and named by no test. It had two bugs.

    `build_airplane` splits the SAME total planform into a front and a rear wing, so
    AeroSandbox reports s_ref as the first wing -- half the area -- and both CLmax and
    cruise CL come back on that basis, twice as large as on the geometric total.

      FLATTERING  `corner_speed_closure` divided the TOTAL-area wing loading by the
                  HALF-area CLmax, making V_stall a factor of sqrt(2) too low (10.15
                  against a consistent 14.35 m/s) and the V-n slack +47.5% instead of
                  +4.3%. The one quantity that governs this design, doubled, in the one
                  configuration nothing exercised.
      PENALISING  `cruise_cl_separation` compared the half-area CL (1.368) to a limit
                  that is a 3-D RANS result for ONE wing separating above ~0.8. Each
                  tandem wing actually works at 0.684, comfortably inside it.

    The two pointed opposite ways, so neither showed up as an obviously wrong answer.
    Fixed, the tandem is 255 g lighter than the single wing, has +4.3% envelope slack
    against +0.1%, and its system reliability is 0.125 against 0.021 -- and its governing
    constraint moves off `vn_envelope` entirely.

    What this locks is the NORMALISATION, not those numbers: one reference area per
    comparison, and a single-wing aircraft unchanged by any of it.
    """
    from tiltrotor import mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.flight_envelope import corner_speed_closure, wing_cruise_CL

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")

    # sigma 0.12, not the 0.10 default: once the hover wake is integrated against the
    # REAL tandem planform (`propulsion._wing_wake_overlap`, fixed 2026-08-29) the
    # tandem's download is 1.119 rather than 1.030 and its blades stall in hover at 0.10.
    # Comparing an infeasible design's numbers is how the growth factors went wrong
    # earlier this session, so both configurations are compared where both fly.
    import dataclasses
    out = {}
    for n_wings in (1, 2):
        inp = dataclasses.replace(
            DesignInputs(tilt=TiltConfig.FRONT2, n_wings=n_wings), rotor_solidity=0.12)
        res = mission.evaluate(dv, inp)
        assert res.feasible, f"n_wings={n_wings} stopped closing"
        out[n_wings] = (corner_speed_closure(dv, inp, res), res,
                        wing_cruise_CL(inp, res))

    one, two = out[1], out[2]

    # One wing: the reference area IS the total. Not bit-identical -- AeroSandbox
    # integrates the built sections while `wing_area_total_m2` is the analytic
    # span^2/AR trapezoid, and they differ by 5e-8 (1.4e-7 relative). V_stall now uses
    # the integrated one, which is if anything the more honest of the two.
    assert abs(one[0]["clmax_reference_area_m2"] / one[0]["wing_area_total_m2"] - 1.0) < 1e-6
    assert abs(one[2] - one[1].cruise_CL) < 1e-12, "a single wing has no split to make"

    # tandem: the two areas differ by exactly the wing count, and V_stall uses the one
    # CLmax is referenced to
    ratio = two[0]["wing_area_total_m2"] / two[0]["clmax_reference_area_m2"]
    assert abs(ratio - 2.0) < 1e-6, (
        f"the tandem reference area is {ratio:.3f}x the total, not 2x; the split in "
        "`build_airplane` has changed and every CL comparison needs re-deriving")
    # same density and g the module uses -- `corner_speed_closure` reads the MISSION
    # altitude's density rather than a literal 1.225, and a test that keeps its own copy
    # of either is testing its own arithmetic, not the module's.
    from tiltrotor import aero as _aero
    from tiltrotor.flight_envelope import G as _G
    _rho = float(_aero._atmosphere(DesignInputs(tilt=TiltConfig.FRONT2).mission.altitude_m)
                 .density())
    v_stall_consistent = math.sqrt(
        2.0 * two[1].mtow_kg * _G
        / (_rho * two[0]["clmax_reference_area_m2"] * two[0]["CLmax"]))
    assert abs(two[0]["V_stall"] - v_stall_consistent) < 1e-6, (
        f"tandem V_stall {two[0]['V_stall']:.3f} is not the consistent "
        f"{v_stall_consistent:.3f}; the total-area/half-area mix is back and the V-n "
        "envelope is being flattered by sqrt(2)")

    # and the per-wing CL is half the reported one, which is what the limit is about
    assert abs(two[2] - two[1].cruise_CL / 2.0) < 1e-12
    # The tandem now cruises AT the separation limit, not inside it: measured 0.7500
    # per wing against the 0.75 the local 3-D RANS put separation at. The mass
    # corrections of 2026-08-29 took the tandem from 6.92 to 7.18 kg, and per-wing CL
    # follows weight directly. This is a real result about the aircraft, not the
    # normalisation error this test was written for -- so it is allowed to touch the
    # limit and not to exceed it by anything that would matter.
    from tiltrotor.optimize import CRUISE_CL_SEPARATION_LIMIT
    assert two[2] < CRUISE_CL_SEPARATION_LIMIT * 1.02, (
        f"each tandem wing now cruises at CL {two[2]:.4f}, past the "
        f"{CRUISE_CL_SEPARATION_LIMIT} separation limit by more than 2%. Check the lift "
        "split and the weight before changing the limit")
    assert two[2] > 0.5 * one[1].cruise_CL - 0.05, (
        "the per-wing CL stopped tracking half the reported one, which is the "
        "normalisation this test exists for")


def test_the_tandem_says_which_analyses_do_not_run_for_it():
    """The tandem's advantage is real in the analyses that run, and some do not run.

    `layout.compute_layout` sizes the tail only `if inp.add_tail and inp.n_wings == 1`.
    For a tandem there is no tail, the CG is parked at the single-wing aerodynamic
    centre, and the rear wing's stabilising contribution never enters the static margin.
    The short-period frequency gives it away: 68.4 rad/s against 10.2 for the same
    aircraft with one wing -- not a stiffer aeroplane, an unset-up one.

    That is the same shape as the variable-pitch finding: a configuration looks good
    partly because a class of constraints is not being applied to it. Structure, drag,
    envelope and reliability ARE evaluated for a tandem; pitch stability is not. So the
    tool has to say so, and this checks that it does.
    """
    import inspect

    from tiltrotor import dossier, layout, mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    inp = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=2)
    lay = layout.compute_layout(dv, inp, mission.evaluate(dv, inp))

    assert lay.tail is None, "a tandem has no tail; the rear wing is the stabiliser"
    assert inp.add_tail is True, (
        "this test is about n_wings, not about the user turning the tail off")

    # The gap is CLOSED: the CG comes from the tandem neutral point, not from the
    # single-wing aerodynamic centre it used to fall through to.
    from tiltrotor.layout import X_AC_WING
    cg_mac = lay.x_cg_mm / (dv.mean_chord_m * 1000.0)
    assert cg_mac > X_AC_WING + 0.2, (
        f"the tandem CG is back at {cg_mac:.3f} MAC, essentially the single-wing "
        f"aerodynamic centre ({X_AC_WING}). That is not a static margin, it is the "
        "absence of one -- `tandem_neutral_point` has stopped reaching `compute_layout`")

    # ...and what it is sized ON must stay visible
    src = inspect.getsource(dossier)
    assert "TANDEM" in src and "lift split" in src, (
        "the dossier stopped saying the tandem is sized on an even lift split. It is a "
        "conceptual-design assumption and a reader cannot see it from the numbers")


def test_the_tandem_declares_that_it_has_no_fin():
    """The tandem's advantage was measured against an aircraft with no vertical surface.

    `build_airplane` gives a tandem two wings and nothing else. Measured with AVL on
    2026-08-29: Cn_beta +0.00103 against +0.0605 for the monoplane -- a sixtieth --
    CY_beta ~0, yaw damping Cn_r -0.0066, and a Dutch-roll frequency of 0.569 rad/s
    against 4.00. `flight_modes` still reports `flyable=True`, because that check reads
    the sign of each eigenvalue and a mode can be technically stable and nowhere near
    adequate.

    This matters to a recommendation, not just to a report: a fin at the rear-wing
    station has an arm of 0.22 m against the monoplane tail's 0.58 m, so it needs ~2.6x
    the area for the same Cn_beta -- about 281 g, which is MORE than the tandem's 255 g
    mass advantage, and it takes MTOW to 7.05 kg, over the class limit. The same pattern
    this session found twice in the tool (an unmodelled area making a configuration look
    good) turned up in the conclusion drawn FROM the tool.
    """
    import inspect

    from tiltrotor import dossier, geometry
    from tiltrotor.config import DesignVars

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    # RESOLVED the same day: the fin was sized, given to AVL, and charged. What this
    # now locks is that it stayed. `build_airplane` is still lifting surfaces only --
    # the fin is added in `verify._full_airplane`, exactly as the monoplane's tail is.
    from tiltrotor import mission, verify
    from tiltrotor.config import DesignInputs, TiltConfig

    lift_only = geometry.build_airplane(dv, n_wings=2)
    assert [w.name for w in lift_only.wings] == ["Front", "Rear"]

    inp = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=2)
    ap = verify._full_airplane(dv, inp, x_cg_mac=0.807)
    assert any(w.name == "Vtail" for w in ap.wings), (
        "the tandem lost its fin again. Without one AVL returns Cn_beta +0.001 against "
        "+0.060 for the monoplane -- an aircraft that cannot hold a heading, whose "
        "lateral modes still report 'stable' because that check reads eigenvalue signs")

    # and the fin has to be PAID for, not just drawn. At sigma 0.12, because the
    # tandem does not hover at the 0.10 default once the real wake overlap is charged --
    # and an infeasible design's MTOW is not a number you may subtract.
    import dataclasses
    from tiltrotor.layout import tandem_fin
    fin = tandem_fin(dv, inp)
    assert fin.fin_mass_kg + fin.boom_mass_kg > 0.05, "the fin weighs nothing"
    base = dataclasses.replace(DesignInputs(tilt=TiltConfig.FRONT2, n_wings=2),
                               rotor_solidity=0.12)
    no_fin = mission.evaluate(dv, dataclasses.replace(base, add_tail=False))
    with_fin = mission.evaluate(dv, base)
    assert no_fin.feasible and with_fin.feasible, (
        f"comparison needs two flyable designs: no_fin {no_fin.feasible}, "
        f"with_fin {with_fin.feasible}")
    assert with_fin.mtow_kg > no_fin.mtow_kg + 0.15, (
        f"the tandem's fin costs only {(with_fin.mtow_kg-no_fin.mtow_kg)*1000:.0f} g of "
        "MTOW; it was 334 g (166 g of hardware times the ~2x growth factor), and a "
        "cheaper fin means it stopped being charged somewhere")
    assert with_fin.cruise_LD < no_fin.cruise_LD, (
        "the fin and its boom must cost cruise L/D as well as mass")


def test_the_drawn_tandem_is_the_analysed_tandem():
    """The solid must be the aeroplane the numbers describe.

    The fin was added to the analysis first -- sized, given to AVL, charged mass and
    drag -- and `solid._tail` returns None whenever `lay.tail` is None, so for a while
    the CAD drew a tandem with no fin and no boom while the mass model was paying for
    both. A STEP file that is not the aircraft that was analysed is worse than no STEP
    file, because it looks like one.

    Checked by NUMBERS, not by looking: the boom must span exactly from the rear wing's
    trailing edge to the fin's leading edge, and the fin must stand where the sizing put
    it. Measured on the reference tandem: rear wing TE 456.6 mm, boom 456.6-686.6 mm,
    fin LE 686.6 mm with a 240 mm span.
    """
    from tiltrotor import layout, mission, solid
    from tiltrotor.config import (REAR_WING_X_LE_OVER_ROOT, DesignInputs, DesignVars,
                                  TiltConfig)
    from tiltrotor.geometry import _trapezoid_chords
    from tiltrotor.layout import compute_tandem_fin

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    inp = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=2)
    res = mission.evaluate(dv, inp)
    lay = layout.compute_layout(dv, inp, res)
    parts = solid.build_parts(dv, inp, res, lay)

    assert "fin" in parts and "tail_boom" in parts, (
        f"the tandem solid has {sorted(parts)}; the analysis sizes a fin and a boom and "
        "charges their mass, so the CAD has to build them or the STEP is a different "
        "aeroplane")

    c_root, _ = _trapezoid_chords(dv.wing_area_m2 / 2.0, dv.span_m, dv.taper)
    x_rear_te = (REAR_WING_X_LE_OVER_ROOT * c_root + c_root) * 1000.0
    fin = compute_tandem_fin(dv, lay.x_cg_mm / 1000.0, x_rear_te / 1000.0, inp.material)

    bb_boom = parts["tail_boom"].bounding_box()
    bb_fin = parts["fin"].bounding_box()
    assert abs(bb_boom.min.X - x_rear_te) < 1.0, (
        f"the boom starts at {bb_boom.min.X:.1f} mm, not at the rear wing's trailing "
        f"edge ({x_rear_te:.1f} mm)")
    assert abs(bb_boom.max.X - fin.x_le_mm) < 1.0, (
        f"the boom ends at {bb_boom.max.X:.1f} mm, not at the fin's leading edge "
        f"({fin.x_le_mm:.1f} mm) -- the drawn boom and the charged boom are different "
        "lengths")
    assert abs(bb_fin.min.X - fin.x_le_mm) < 1.0
    assert abs(bb_fin.max.Z - fin.b_v_mm) < 2.0, (
        f"the drawn fin is {bb_fin.max.Z:.0f} mm tall against {fin.b_v_mm:.0f} mm sized")

    # the monoplane must be untouched by any of it
    mono_inp = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=1)
    mono_res = mission.evaluate(dv, mono_inp)
    mono_parts = solid.build_parts(dv, mono_inp, mono_res,
                                   layout.compute_layout(dv, mono_inp, mono_res))
    assert "tail" in mono_parts and "fin" not in mono_parts


def test_tandem_fin_is_one_aeroplane():
    """Every consumer of the tandem fin must get the SAME fin.

    `compute_tandem_fin` takes a CG and a rear-wing trailing edge, and seven call sites
    -- mission, layout, solid, bom, flight, flightdynamics, verify -- were each working
    those out for themselves. They disagreed, because the fin's chosen station comes from
    a mass sweep whose optimum moves with the CG. Measured before `layout.tandem_fin`:

        mission (assumed CG 0.25 MAC = 47.9 mm)   fin LE 576.5 mm   142.4 g charged
        layout / solid / bom (real CG 154.7 mm)   fin LE 686.6 mm   165.8 g built

    So the sizing loop was 110 mm and 23.4 g off the part the CAD draws -- worth +35.7 g
    of MTOW once the battery follows (growth 1.53 on this perturbation), which took the
    7 kg headroom from 0.115 to 0.080 kg. A third of the remaining margin.

    The check is that the aircraft is ONE aircraft, so it compares consumers against each
    other rather than against a remembered number.
    """
    from tiltrotor import bom, flightdynamics, mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.layout import compute_layout, tandem_fin

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    inp = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=2)
    res = mission.evaluate(dv, inp)
    lay = compute_layout(dv, inp, res)
    fin = tandem_fin(dv, inp)          # the canonical call -- no caller passes its own

    rows = bom.compute_bom(dv, inp, res)
    rows = rows if isinstance(rows, list) else rows.get("rows", [])
    listed = {r.item: r.unit_mass_g for r in rows}
    assert abs(listed["Fin (printed)"] - fin.fin_mass_kg * 1000) < 1e-6
    assert abs(listed["Tail boom (carbon tube)"] - fin.boom_mass_kg * 1000) < 1e-6

    # the mass model's own tail charge, read back off the weight statement
    charged = res.mass_breakdown_kg.get("tail", 0.0) if hasattr(res, "mass_breakdown_kg") \
        else fin.fin_mass_kg + fin.boom_mass_kg
    assert charged > 0.0

    # and the CG the fin was placed against is the CG the aircraft balances to
    assert abs(lay.cg_target_mm - lay.cg_actual_mm) < 1.0, (
        f"target {lay.cg_target_mm:.1f} vs achieved {lay.cg_actual_mm:.1f} mm")

    # inertia sees the fin: removing it drops pitch inertia at the same lay/res.
    # (Not Iyy-vs-Ixx -- on a 2 m span with rotors far outboard Ixx is legitimately the
    # bigger one, 0.554 against 0.159, so that comparison says nothing about the fin.)
    import dataclasses
    it = flightdynamics.inertia_tensor(dv, inp, res, lay)
    it_bare = flightdynamics.inertia_tensor(dv, dataclasses.replace(inp, add_tail=False),
                                            res, lay)
    assert it["Iyy"] > it_bare["Iyy"], (
        f"the fin adds no pitch inertia: {it['Iyy']:.4f} vs {it_bare['Iyy']:.4f}")


def test_tandem_fin_does_not_move_with_the_battery():
    """The reason `mission` may size the fin before the battery has converged.

    The tandem CG comes from the neutral point, which depends on the battery only through
    the fuselage's Munk couple. Measured: 0.8 -> 3.2 kg of battery moves the CG 155.1 ->
    153.6 mm, 1.5 mm, against a 10 mm sweep grid -- so the chosen station does not move
    at all. If that ever stops being true, `mission` and `layout` start disagreeing again
    and this test is the warning.
    """
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.layout import tandem_cg_mac, tandem_fin

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    inp = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=2)
    stations, cgs, masses = set(), [], []
    for bk in (None, 0.8, 1.2, 1.6, 2.0, 2.6, 3.2):
        f = tandem_fin(dv, inp, bk)
        stations.add(round(f.x_le_mm, 3))
        cgs.append(tandem_cg_mac(dv, inp, bk) * dv.mean_chord_m * 1000)
        masses.append((f.fin_mass_kg + f.boom_mass_kg) * 1000)
    assert len(stations) == 1, f"fin station moved with the battery: {sorted(stations)}"
    assert max(cgs) - min(cgs) < 5.0, f"CG spread {max(cgs) - min(cgs):.1f} mm"
    assert max(masses) - min(masses) < 1.0, f"fin mass spread {max(masses)-min(masses):.2f} g"


def test_tail_is_one_tail():
    """`compute_tail`'s fuselage arguments are optional, and half the callers skipped them.

    Measured on the reference monoplane before `layout.main_tail` existed:

        without the fuselage (mission, bom, verify, jsbsim, slipstream)   S_h 321.3 cm2
        with it (compute_layout, and so solid and the drawings)           S_h 379.7 cm2

    18% of the primary stabiliser, and the small one is the one the sizing loop charged
    170.9 g and drag for, AVL was handed, jsbsim read Cmq off, and the BOM asked the
    builder to make -- while the CAD drew the big one. Charging the real tail costs
    +57.3 g of MTOW (6.805 -> 6.862 kg) and 0.066 of L/D, and takes the 7 kg headroom
    from 0.195 to 0.138 kg.

    The fuselage Munk couple is destabilising, so a tail sized without it is sized
    against the wrong opposing moment -- it is not a conservative simplification, it is a
    smaller tail than the aircraft needs.
    """
    from tiltrotor import bom, mission, weights
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.layout import compute_layout, main_tail

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    inp = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=1)
    res = mission.evaluate(dv, inp)
    lay = compute_layout(dv, inp, res)
    t = main_tail(dv, inp)

    assert lay.tail is not None
    assert abs(lay.tail.S_h_m2 - t.S_h_m2) < 1e-12, (
        f"layout builds {lay.tail.S_h_m2 * 1e4:.1f} cm2, everyone else sizes "
        f"{t.S_h_m2 * 1e4:.1f} cm2")
    rows = bom.compute_bom(dv, inp, res)
    rows = rows if isinstance(rows, list) else rows.get("rows", [])
    listed = {r.item: r.unit_mass_g for r in rows}
    assert abs(listed["Tail (printed)"]
               - weights.tail_mass_kg(t.S_h_m2 + t.S_v_m2) * 1000) < 1e-6

    # the tail must actually be sized against a fuselage -- that is the whole point
    from tiltrotor.layout import compute_tail
    bare = compute_tail(dv, inp.target_static_margin)
    assert t.S_h_m2 > bare.S_h_m2 * 1.05, (
        f"tail {t.S_h_m2 * 1e4:.1f} cm2 is no bigger than the no-fuselage "
        f"{bare.S_h_m2 * 1e4:.1f} cm2 -- the Munk couple went missing")

    # and a tandem has no main tail at all
    assert main_tail(dv, DesignInputs(tilt=TiltConfig.FRONT2, n_wings=2)) is None


def test_the_nominal_battery_does_not_decide_the_tail():
    """Why `main_tail` may size against a seed battery instead of the converged one.

    Tail area sets drag, drag sets power, power sets the battery, and the battery sets the
    fuselage the tail is sized against -- so something has to break the loop. Everyone
    breaking it the SAME way is what makes the aircraft one aircraft; this bounds the
    price of breaking it at all.
    """
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.layout import main_tail

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    inp = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=1)
    areas = [main_tail(dv, inp, bk).S_h_m2 for bk in (0.8, 1.2, 1.6, 2.0, 2.6, 3.2)]
    spread = (max(areas) - min(areas)) / min(areas)
    assert spread < 0.10, (
        f"tail area moves {spread:.1%} across a 4x battery range; the seed is no longer "
        "a harmless way to break the sizing loop and it has to be iterated instead")
    # the seed must sit inside that range, not at an edge
    seed = main_tail(dv, inp).S_h_m2
    assert min(areas) <= seed <= max(areas)


def test_the_hover_wake_is_integrated_against_the_planform_that_exists():
    """A tandem and a monoplane cannot have the same hover download. They did.

    `propulsion._wing_wake_overlap` built the wing strip from `_root_tip_chords(dv)` --
    the FULL area at x = 0 -- for both configurations, and took the rotor stations from
    `rotor_positions_m` without a CG, so they sat at the single-wing 0.25 MAC. On a
    tandem both are wrong together: the planform is two half-area panels, the CG is at
    0.806 MAC, and the rear rotors (x = +426 mm) sit directly over the rear wing
    (326-457 mm).

    Measured, and the two errors are separable: the monoplane planform alone gives
    171.7 cm2 of overlap, the real two-panel planform at the WRONG (0.25 MAC) rotor
    stations gives 567.3, and at the design CG 679.9 -- so the planform is the dominant
    term and the rotor station adds a further 20%. Download 1.0301 -> 1.1193. The
    consequence is
    not cosmetic. At the default solidity 0.10 the tandem stops hovering at all --
    "no blade pitch hovers this thrust before the blade stalls" -- and at every solidity
    that does hover it is over the 7 kg class-3 ceiling on this planform (7.238 kg at
    0.11, 7.174 at 0.12, 7.196 at 0.13) while the monoplane sits at 6.85-6.99.

    That reverses the configuration recommendation this planform supported, which is why
    it is pinned here rather than described.
    """
    import dataclasses
    from tiltrotor import mission, propulsion
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    mono = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=1)
    tand = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=2)

    d_mono = propulsion.hover_download_factor(dv, mono)
    d_tand = propulsion.hover_download_factor(dv, tand)
    assert d_tand > d_mono * 1.03, (
        f"tandem download {d_tand:.4f} against monoplane {d_mono:.4f}: a tandem whose "
        "rear rotors sit over its rear wing cannot have the monoplane's wake overlap")

    # the overlap must respond to the rotor stations, i.e. to the CG
    s_at_cg, _, _ = propulsion._wing_wake_overlap(dv, tand)
    from tiltrotor.layout import rotor_positions_m, nominal_fuselage_m
    _, fw, _, _, _ = nominal_fuselage_m(dv, tand)
    s_wrong_cg, _, _ = propulsion._wing_wake_overlap(
        dv, tand, rotors=rotor_positions_m(dv, fw))          # the old 0.25-MAC default
    assert s_at_cg > s_wrong_cg * 1.12, (
        f"overlap {s_at_cg*1e4:.1f} cm2 at the design CG vs {s_wrong_cg*1e4:.1f} at the "
        "single-wing default -- the rotor station stopped mattering")

    # and the consequence: the tandem needs more blade than the default to hover
    assert not mission.evaluate(dv, tand).feasible, (
        "the tandem hovers at sigma 0.10 again -- if that is a real improvement, "
        "re-derive it; if the download quietly fell back to the monoplane's, it is not")
    ok = mission.evaluate(dv, dataclasses.replace(tand, rotor_solidity=0.12))
    assert ok.feasible and ok.mtow_kg > 7.0, (
        f"tandem at sigma 0.12: feasible {ok.feasible}, MTOW {ok.mtow_kg:.3f} kg -- "
        "this planform put it over the class-3 ceiling")
    assert mission.evaluate(dv, mono).feasible


def test_the_design_gust_has_one_source_and_both_gust_methods_read_it():
    """The 9 m/s design gust was a bare literal in eight places.

    `gust.pratt_gust_load` and `gust.gust_response_1cosine` each defaulted to `9.0` in
    their signatures, `optimize` divided by a literal `9.0` in three places (including
    the robust gust margin, `max_survivable_gust / 9.0 - 1`), `analysis_report` passed
    `9.0` twice, and `reliability` kept a PRIVATE `_DESIGN_GUST_MS = 9.0` that nothing
    else could see. Changing the design gust meant finding all eight, and a missed
    arithmetic site would have priced robustness against a gust the aircraft was not
    being sized for -- silently, because every number still looked reasonable.

    It now lives once, in `loadcases.DESIGN_GUST_MS`, beside `MANOEUVRE_LIMIT_N`,
    because they are the same decision: the wing is sized to the worst of the two.

    The sharpest thing this guards is `gust_summary`, whose whole job is to CROSS-CHECK
    the Pratt formula against a 1-cosine time march. Two methods reading two different
    gusts would agree or disagree for a reason that has nothing to do with either model.
    """
    from tiltrotor import gust, reliability

    dv, inp = DV, DesignInputs(tilt=TiltConfig.FRONT2, n_wings=1)
    res = evaluate(dv, inp)
    assert res.feasible, res.reason

    orig_gust, orig_n = loadcases.DESIGN_GUST_MS, loadcases.MANOEUVRE_LIMIT_N
    try:
        loadcases.DESIGN_GUST_MS = 12.0
        loadcases.MANOEUVRE_LIMIT_N = 3.0

        pr = gust.pratt_gust_load(dv, inp, res)
        assert pr["U_de_ms"] == 12.0, (
            f"pratt_gust_load used U_de = {pr['U_de_ms']} after the design gust was set "
            "to 12; it is holding its own copy")
        assert pr["load_limit"] == 3.0

        # each entry point on its own: `gust_summary` resolves the gust before it calls
        # the time march, so testing only through the summary leaves the 1-cosine
        # function's OWN default unguarded -- which is where one of the eight literals
        # lived. (Checked: reverting that default alone left this test green until this
        # assertion was added.)
        sim_direct = gust.gust_response_1cosine(dv, inp, res)
        assert sim_direct["U_gust_ms"] == 12.0, (
            f"gust_response_1cosine defaulted to {sim_direct['U_gust_ms']} m/s after the "
            "design gust was set to 12; it is holding its own copy")

        gs = gust.gust_summary(dv, inp, res)
        assert gs["pratt"]["U_de_ms"] == gs["sim"]["U_gust_ms"] == 12.0, (
            f"gust_summary cross-checked a {gs['pratt']['U_de_ms']} m/s Pratt load "
            f"against a {gs['sim']['U_gust_ms']} m/s time march. The agreement ratio it "
            "reports is then meaningless -- that comparison is the function's whole job")

        d = reliability._g_defs()
        assert "12 m/s" in d["gust_load"] and "3.0g" in d["gust_load"], (
            f"the reliability limit-state text still reads {d['gust_load']!r}; a report "
            "that describes a constraint it is not evaluating is worse than no text")
    finally:
        loadcases.DESIGN_GUST_MS, loadcases.MANOEUVRE_LIMIT_N = orig_gust, orig_n

    # and the restore actually restored, or every later test inherits a 12 m/s gust
    assert gust.pratt_gust_load(dv, inp, res)["U_de_ms"] == orig_gust
