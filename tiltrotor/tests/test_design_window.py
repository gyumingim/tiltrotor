"""The conversion corridor, and the rotor-size window it exposed.

Two things are locked here.

**The corridor must be capable of failing.** Until 2026-08-28 both of its margins were
defined as multiples of the hover values, and the corridor's worst point IS hover
(T_req = hypot(W-L, D) peaks at V=0 where L=D=0, giving exactly W). So the check
reduced to "hover thrust versus twice hover thrust" and returned exactly 2.0000 and
2.8284 for every design — measured across aircraft from 5.16 kg to 13.94 kg. A check
that cannot fail is not a check; it is the input assumption restated, and optimize.py
was using `corridor_exists` as a constraint that could never bind.

**The rotor-size window must stay visible.** A fixed-pitch proprotor is bounded on
both sides:

    lower — disk loading too high: hover needs more blade pitch than the section can
            carry, so the blade stalls before it makes the thrust.
    upper — disk loading too low: the hover-trimmed blade angle falls BELOW the cruise
            inflow angle atan(V_cruise / V_tip), and the blade windmills instead of
            propelling.

The upper condition does not depend on rotor radius at all (tip speed is fixed), while
the hover-trimmed pitch falls with disk loading — which is what creates a ceiling.
`mission.evaluate` used to hide both ends by falling back to the flat ETA_PROP_CRUISE,
reporting a comfortable aircraft that could not fly.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor import flight, mission, prop_forward as pf
from tiltrotor.config import DesignInputs, DesignVars


def _dv(R, span=2.0, ar=9.0, taper=0.6, sweep=2.0):
    return DesignVars(span_m=span, aspect_ratio=ar, taper=taper, sweep_deg=sweep,
                      twist_deg=-2.0, rotor_radius_m=R, airfoil="naca4412")


def flyable_window(inp=None, span=2.0, ar=9.0, lo=0.10, hi=0.34, step=0.005):
    """The rotor radii that actually fly, found by scanning rather than hardcoded.

    The window MOVES whenever anything changes MTOW — a heavier motor model, a
    different payload, a different wing. Pinning a radius in these tests meant every
    such change broke them for a reason that had nothing to do with what they test.
    """
    inp = inp or DesignInputs()
    out = []
    R = lo
    while R <= hi + 1e-9:
        if mission.evaluate(_dv(round(R, 4), span=span, ar=ar), inp).feasible:
            out.append(round(R, 4))
        R += step
    return out


_WINDOW = flyable_window()
assert _WINDOW, "no flyable rotor radius at all — every test below is meaningless"
R_MID = _WINDOW[len(_WINDOW) // 2]          # a design comfortably inside the window
R_TOO_SMALL = max(0.10, _WINDOW[0] - 0.04)  # below the hover-stall floor
R_TOO_BIG = _WINDOW[-1] + 0.06              # above the cruise-windmill ceiling

DV = _dv(R_MID)


def test_the_corridor_can_actually_fail():
    """The anti-tautology guard, stated as the property that matters.

    Asking only "do the margins differ between designs?" is a weak test, and it would
    be weak even if the old code had passed it. At the HOVER end the answer is nearly
    constant for a real reason rather than a circular one: a fixed-pitch blade's thrust
    scales as Omega^2 even past stall, so any blade that hovers at 100% rotor speed
    makes about (1.40)^2 = 1.96 times that at the speed limit. The margin at hover is
    therefore set by how far the MOTORS can overspeed the rotor, not by the blade.

    What the corridor could not do before, and must be able to do now, is FAIL — the
    forward-flight end, where a hover-pitched blade windmills instead of propelling.
    """
    inp = DesignInputs()
    ok = mission.evaluate(_dv(R_MID), inp)
    assert ok.feasible
    assert flight.transition_corridor(_dv(R_MID), inp, ok)["corridor_exists"]

    # A rotor past the window's upper edge cannot transition. It is rejected by
    # mission.evaluate now, so build the corridor call on a flyable weight and a
    # too-large rotor to exercise the corridor itself.
    big = _dv(R_TOO_BIG)
    cor = flight.transition_corridor(big, inp, ok)
    assert not cor["corridor_exists"], (
        "a 0.34 m fixed-pitch rotor windmills in cruise; if the corridor now passes "
        "it, the corridor is back to reporting an assumption")
    assert cor["min_thrust_margin"] < 1.0

    # and the hover-end margin must at least track the overspeed limit it comes from
    cor_ok = flight.transition_corridor(_dv(R_MID), inp, ok)
    expected = flight.MAX_ROTOR_SPEED_FRACTION ** 2
    assert 0.8 * expected < cor_ok["achievable_TW"] < 1.3 * expected, (
        "achievable T/W should follow (max rotor speed fraction)^2; if it does not, "
        "the stated mechanism for control authority is wrong")


def test_corridor_thrust_comes_from_the_blade_not_a_target():
    res = mission.evaluate(DV, DesignInputs())
    cor = flight.transition_corridor(DV, DesignInputs(), res)
    assert cor["thrust_from_blade"], "the corridor fell back to the assumed T/W"
    assert cor["T_max_N"] != cor["T_max_assumed_N"], (
        "available thrust equals the old TW_CONTROL_TARGET*W exactly; that is a "
        "coincidence worth investigating, not a pass")
    assert cor["blade_helical_tip_mach"] <= flight.MAX_HELICAL_TIP_MACH + 1e-9


def test_reaching_control_thrust_costs_rotor_speed_and_that_is_reported():
    """T/W ~2 is reachable, but only by overspeeding the rotor — which is a premise
    about ROTOR SPEED, and its Mach and electrical cost must be visible."""
    res = mission.evaluate(DV, DesignInputs())
    cor = flight.transition_corridor(DV, DesignInputs(), res)
    assert cor["blade_rotor_speed_fraction"] > 1.0, (
        "if the design tip speed already delivers the control thrust, say so — but "
        "on this airframe it does not")
    assert 1.5 < cor["achievable_TW"] < 3.5, (
        f"achievable T/W {cor['achievable_TW']:.2f} is implausible for a VTOL")


def test_the_rotor_size_window_is_bounded_on_both_sides():
    """Small rotors stall in hover, large rotors windmill in cruise, and BOTH must be
    reported as infeasible rather than papered over with the flat efficiency."""
    inp = DesignInputs()
    small = mission.evaluate(_dv(R_TOO_SMALL), inp)
    good = mission.evaluate(_dv(R_MID), inp)
    large = mission.evaluate(_dv(R_TOO_BIG), inp)
    assert not small.feasible and "hover" in small.reason.lower(), (
        f"a 0.12 m rotor cannot hover this aircraft; got {small.feasible}/{small.reason}")
    assert good.feasible
    assert not large.feasible, "a 0.30 m fixed-pitch rotor cannot make cruise thrust"
    assert "cruise" in large.reason.lower() or "rotor speed" in large.reason.lower()


def test_the_upper_bound_is_the_cruise_inflow_angle_not_the_twist():
    """The ceiling is set by blade angle versus inflow angle, not by the washout —
    verified by sweeping the washout across its whole range at a too-large rotor."""
    inp = DesignInputs()
    R = R_TOO_BIG
    dv = _dv(R)
    # thrust levels from the last feasible design, so the blade is asked for real work
    ref = mission.evaluate(_dv(R_MID), inp)
    from tiltrotor.propulsion import hover_download_factor
    W = ref.mtow_kg * 9.81
    t_hover = hover_download_factor(dv, inp) * W / inp.n_rotors
    t_cruise = W / ref.cruise_LD / inp.n_rotors
    for washout in (20.0, 35.0, 50.0, 65.0):
        chord, pitch, info = pf.design_blade_for_hover(inp, R, t_hover, washout, "ellipse")
        if not info["pitch_solved"]:
            continue
        cr = pf.fixed_pitch_cruise(inp, R, t_cruise, inp.mission.cruise_speed_ms,
                                   chord, pitch)
        assert not cr["feasible"], (
            f"washout {washout} rescued a {R} m rotor — if real, the ceiling story "
            "changed and this test needs rewriting WITH the reason")

    # and the stated mechanism: tip blade angle below the cruise inflow angle
    inflow_deg = math.degrees(math.atan2(inp.mission.cruise_speed_ms,
                                         inp.rotor_tip_speed_ms))
    _c, _p, info = pf.design_blade_for_hover(inp, R, t_hover, inp.blade_washout_deg,
                                             inp.blade_chord_shape)
    assert info["tip_pitch_deg"] < inflow_deg, (
        f"tip blade angle {info['tip_pitch_deg']:.1f} deg is above the cruise inflow "
        f"angle {inflow_deg:.1f} deg, so the stated reason for the ceiling is wrong")


def test_infeasibility_says_which_limit_was_hit():
    """The window depends on cruise speed and tip speed, so 'infeasible' alone is not
    actionable — the reason must name the boundary."""
    inp = DesignInputs()
    for R in (R_TOO_SMALL, R_TOO_BIG):
        res = mission.evaluate(_dv(R), inp)
        assert not res.feasible
        assert res.reason and len(res.reason) > 20
        assert "proprotor" in res.reason.lower()


def test_raising_tip_speed_moves_the_window_DOWN_not_up():
    """A counter-intuitive result, and a correction to my own first explanation.

    I predicted that raising the rotor tip speed would shrink the cruise inflow angle
    atan(V/V_tip) and so RAISE the rotor-size ceiling. Measured, it does the opposite,
    because both sides of that comparison move: the hover-trimmed blade angle follows
    CT = T/(rho A V_tip^2) and falls as V_tip^-2, while the inflow angle falls only as
    V_tip^-1. The pitch loses the race, so a faster-turning rotor hits the windmilling
    ceiling at a SMALLER radius.

    Locked because the intuitive version is the one a future change is likely to
    "restore".
    """
    def window(tip_speed):
        ok = flyable_window(DesignInputs(rotor_tip_speed_ms=tip_speed),
                            lo=0.08, hi=0.40, step=0.01)
        return (ok[0], ok[-1]) if ok else None

    # 110 is the design tip speed; at 90 the window closes entirely on this airframe,
    # which is itself the same effect taken further.
    slow, fast = window(110.0), window(140.0)
    assert slow and fast, "both tip speeds should leave some flyable rotor size"
    assert fast[1] < slow[1], (
        f"raising tip speed 110->140 m/s moved the ceiling {slow[1]:.2f} -> {fast[1]:.2f} m; "
        "it must move DOWN, because hover pitch falls as V_tip^-2 while the cruise "
        "inflow angle falls only as V_tip^-1")
    assert fast[0] < slow[0], "the floor moves down with it, for the same reason"


def test_front2_only_wins_if_the_stopped_rotors_are_parked_properly():
    """FRONT2 is recommended because it doubles thrust coefficient on the running
    rotors AND removes the fore/aft wake loss. But its entire cost is the drag of the
    two stopped rotors, and a FIXED-PITCH prop cannot feather — there is no pitch
    mechanism. So the win is conditional on folding props or an ESC that parks the
    blades streamwise. Measured, the recommendation flips between Cd 0.4 and 0.8.

    Locked so the conditional cannot be dropped when the recommendation is repeated.
    """
    from tiltrotor.config import TiltConfig
    import tiltrotor.mission as M
    dv = _dv(R_MID, ar=11.0)
    base = M.STOPPED_BLADE_CD
    try:
        all4 = M.evaluate(dv, DesignInputs(tilt=TiltConfig.ALL4))
        assert all4.feasible
        M.STOPPED_BLADE_CD = 0.15                       # parked streamwise
        parked = M.evaluate(dv, DesignInputs(tilt=TiltConfig.FRONT2))
        assert parked.feasible and parked.mtow_kg < all4.mtow_kg, (
            "with the rotors parked, FRONT2 must win — that is the recommendation")
        M.STOPPED_BLADE_CD = 0.80                       # stopped at a random azimuth
        sloppy = M.evaluate(dv, DesignInputs(tilt=TiltConfig.FRONT2))
        assert (not sloppy.feasible) or sloppy.mtow_kg > all4.mtow_kg, (
            "if badly-parked stopped rotors no longer cost anything, the drag model "
            "changed and the FRONT2 recommendation needs re-deriving")
    finally:
        M.STOPPED_BLADE_CD = base


def test_the_return_leg_flies_on_the_blade_it_was_built_with():
    """A delivery aircraft drops its payload and comes home lighter. That must work.

    It also guards a mistake I made while mapping the window: sweeping payload while
    RE-DESIGNING the blade at each weight said the empty aircraft could not cruise,
    which would have been an alarming false alarm. A real aircraft has one blade. Built
    for the loaded case, it carries MORE pitch than the empty aircraft needs, so the
    rotor simply turns slower on the way home.

    The window constrains the DESIGN POINT — which weight you size the blade for — not
    the range of weights the finished aircraft can fly at.
    """
    from tiltrotor.config import TiltConfig
    from tiltrotor.propulsion import hover_download_factor
    inp = DesignInputs(tilt=TiltConfig.FRONT2)
    dv = _dv(R_MID)
    loaded = mission.evaluate(dv, inp)
    assert loaded.feasible
    W_full = loaded.mtow_kg * 9.81
    chord, pitch, info = pf.design_blade_for_hover(
        inp, R_MID, hover_download_factor(dv, inp) * W_full / inp.n_rotors,
        inp.blade_washout_deg, inp.blade_chord_shape)
    assert info["pitch_solved"]

    n_powered = inp.n_rotors - mission._n_stopped_rotors(inp)
    last_frac = None
    for dropped in (0.0, 1.0, 2.0):                  # kg of payload released
        W = W_full - dropped * 9.81
        t_cruise = W / loaded.cruise_LD / n_powered
        cr = pf.fixed_pitch_cruise(inp, R_MID, t_cruise, inp.mission.cruise_speed_ms,
                                   chord, pitch)
        assert cr["feasible"], (
            f"cannot cruise home after dropping {dropped} kg — the aircraft would be "
            "stranded at the delivery point")
        if last_frac is not None:
            assert cr["rpm_fraction"] < last_frac, (
                "a lighter aircraft on the same blade must need LESS rotor speed")
        last_frac = cr["rpm_fraction"]


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")


def test_the_cruise_rpm_band_is_anchored_on_a_flown_design_point():
    """`in_literature_band` tested 0.40-0.70 as a bare literal for a long time. It now
    carries a source, and a measured point inside it: 0.625 (3200 rpm hover -> 2000 rpm
    cruise) on a variable-pitch quadrotor biplane VTOL that was BEMT-validated against
    experiment and flown as a scaled prototype (arXiv:1801.02938).

    The point of the check is that the ratio is an ARCHITECTURE fact. A fixed-pitch rotor
    cannot reach it: slowing a fixed-pitch blade at cruise speed drives it toward
    windmilling, which is this tool's own design-window upper bound. So fixed pitch must
    cruise near hover rotor speed and variable pitch must not.
    """
    from tiltrotor import prop_forward as pf
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.mission import evaluate

    lo, hi = pf.CRUISE_RPM_RATIO_BAND
    assert lo <= pf.CRUISE_RPM_RATIO_FLOWN <= hi, (
        "the flown design point must lie inside the band it anchors")

    dv = DesignVars(span_m=2.0, aspect_ratio=13.0, taper=0.5, sweep_deg=1.0,
                    twist_deg=-3.0, rotor_radius_m=0.15, airfoil="naca4412")
    fixed = evaluate(dv, DesignInputs(tilt=TiltConfig.FRONT2, variable_pitch=False))
    var = evaluate(dv, DesignInputs(tilt=TiltConfig.FRONT2, variable_pitch=True))
    assert fixed.feasible and var.feasible
    f_frac = (fixed.prop_info or {})["rpm_fraction"]
    v_frac = (var.prop_info or {})["rpm_fraction"]
    assert f_frac > hi, (
        f"a fixed-pitch proprotor cruises near its hover rotor speed ({f_frac:.3f}); if "
        "it reached the variable-pitch band the design window's windmilling bound would "
        "not mean anything")
    assert v_frac < f_frac, "variable pitch must be able to slow the rotor down"


def test_thrust_ceiling_is_the_curve_maximum_not_an_asserted_collective():
    """`hover_thrust_margin` is the blade's thrust CEILING over what hover asks for.

    The ceiling is where the thrust-vs-collective curve SATURATES -- and measured on all
    three chord shapes it saturates onto a PLATEAU, flat to ~1e-7 of the maximum from
    20 deg to the 35 deg scan edge. It does not peak and fall. `max_static_thrust`
    reported a strict-`>` argmax over that plateau, which float ties therefore decided:
    the elliptical blade's reported angle moved 23.3 deg -> 8.75 deg under a 0.66% change
    in design thrust with the curve shape unchanged, and the linear blade's sat at
    32.08 deg. Those numbers described nothing.

    What is real, measured on the AR-13 blade:

        shape      saturation onset      ceiling
        ellipse         5.5 deg          20.96 N
        betz            5.7 deg          18.52 N
        linear         11.4 deg          24.15 N

    So the Betz penalty is the LOW CEILING, not an early peak -- and the earlier reading
    of it (that its fat root stalls and so it peaks 16 deg before the others) does not
    survive the plateau. This is still the other half of the ideal-vs-linear result: on
    figure of merit at trim the Betz blade WINS
    (test_bemt_blade_comparison_is_fair_before_it_is_reported); on thrust margin it
    loses, and hover margin is a design constraint here.

    The test locks the mechanism -- saturation, a low Betz ceiling, and a reported angle
    that is an ONSET rather than an argmax -- not the numbers.
    """
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.mission import evaluate
    dv = DesignVars(span_m=2.0, aspect_ratio=13.0, taper=0.5, sweep_deg=1.0,
                    twist_deg=-3.0, rotor_radius_m=0.16, airfoil="naca4412")
    got = {}
    for shape in ("ellipse", "betz", "linear"):
        res = evaluate(dv, DesignInputs(tilt=TiltConfig.FRONT2, blade_chord_shape=shape))
        assert res.feasible, shape
        pi = res.prop_info or {}
        got[shape] = (pi["thrust_peak_collective_deg"], pi["hover_thrust_margin"],
                      pi["max_static_thrust_N"], pi["thrust_plateau_flatness"])
        assert pi["max_static_thrust_N"] > 0
        assert pi["thrust_saturation_onset_deg"] == pi["thrust_peak_collective_deg"]

    for shape, (deg, margin, ceiling, flat) in got.items():
        assert 0.0 < deg < 35.0 - 1e-9, (
            f"{shape}: saturation onset at the scan edge ({deg:.1f} deg), so the curve "
            "was never saturated and this is not a ceiling")
        assert margin > 0.0, f"{shape} cannot lift its own hover thrust"
        # the plateau is what makes an argmax meaningless; measure it rather than say it
        assert flat < 1e-4, (
            f"{shape}: the thrust curve is no longer flat above 60% collective "
            f"({flat:.2e} of max). If it now peaks and falls, an argmax is meaningful "
            "again and the onset reasoning in max_static_thrust has to be revisited")

    # the real Betz penalty: the LOWEST ceiling of the three, and so the worst margin
    assert got["betz"][2] < got["ellipse"][2] < got["linear"][2], (
        "the Betz blade must have the lowest thrust ceiling and the linear the highest: "
        f"{ {k: round(v[2], 2) for k, v in got.items()} }")
    assert got["betz"][1] < got["ellipse"][1] < got["linear"][1], (
        "and the margins must follow the ceilings: "
        f"{ {k: round(v[1], 4) for k, v in got.items()} }")

    # the linear blade takes the most collective to saturate -- it stalls last
    assert got["linear"][0] > got["betz"][0] and got["linear"][0] > got["ellipse"][0], (
        "the linear blade must reach its ceiling LAST: "
        f"{ {k: round(v[0], 2) for k, v in got.items()} }")


def test_the_blade_is_one_part_not_two():
    """The blade was described by two models that could not see each other:
    `blade_structure` sized it as a carbon-skin/foam-core COMPOSITE (allowable 200 MPa)
    while `blade_surface_finish` charged it FDM PRINT roughness (Ra 9.1 um).

    Measured on the design, the blade root runs 61.3 MPa. Against 200 MPa that is a
    margin of safety of 1.17; against a printed PLA blade's 22 MPa (40 MPa yield x 0.55
    FDM interlayer knockdown) it is 2.8x over BEFORE the 1.5 safety factor — and that
    held across the whole assumption band (section fill 0.40-0.68, blade mass fraction
    0.15-0.30) at 2.8-5.2x. Both descriptions cannot be true.

    `blade_material` is now the single input. This test locks three things:
      1. it actually drives the allowable (so a printed blade is judged as one),
      2. the mismatch with the surface finish is REPORTED, and
      3. it is not repaired silently — which blade to build is an open decision.
    """
    import dataclasses as dc
    from tiltrotor import blade_structure as bs
    from tiltrotor.config import DesignInputs, DesignVars
    from tiltrotor.mission import evaluate

    dv = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                    twist_deg=-2.0, rotor_radius_m=0.16, airfoil="naca4412")
    inp = DesignInputs()
    res = evaluate(dv, inp)
    assert res.feasible

    comp = bs.blade_dynamics(dv, inp, res)
    assert comp["blade_allowable_MPa"] == 200.0          # composite, as always
    assert comp["margin_of_safety"] > 0.0

    pla = bs.blade_dynamics(dv, dc.replace(inp, blade_material="printed_pla"), res)
    assert abs(pla["blade_allowable_MPa"] - 40.0 * 0.55) < 1e-9
    assert pla["margin_of_safety"] < 0.0, (
        "a printed PLA blade must FAIL at this root stress; if it passes, either the "
        "allowable or the stress model has moved and the material finding is stale")

    # the conflict must be visible, and must not be silently repaired
    assert not comp["material_consistent"]["ok"]
    assert comp["material_consistent"]["reason"]
    assert inp.blade_surface_finish == "pla_0.1mm", (
        "the surface finish must not have been auto-changed: which blade to build is "
        "a design decision, not something the tool picks on its own")
    assert bs.blade_dynamics(dv, dc.replace(inp, blade_material="printed_pla",
                                            blade_surface_finish="pla_0.1mm"),
                             res)["material_consistent"]["ok"]


def test_the_tool_says_when_the_blade_leaves_its_validation_band():
    """Blade aspect ratio does not depend on rotor radius — it cancels:

        c_mean = sigma*pi*R/Nb,  blade length = (1-root)*R
        =>  AR = (1-root)*Nb/(sigma*pi)

    so AR is fixed by solidity and blade count alone. The section model and hover BEMT
    are anchored on six UIUC propellers whose blade AR runs 4.86-5.00, and the default
    (2 blades, sigma 0.10) sits at 5.41 — just outside, close enough to trust.

    Two design moves walk straight out of that band, and both came up on 2026-08-28:
    the solidity 0.22 a PRINTED PLA blade needs to survive its own root stress gives
    AR 2.46 (half the validated value), and 3 blades gives 8.12. Numbers out there are
    extrapolation. Before this guard the tool computed them silently, which is how the
    printed-blade route briefly looked like a tie on MTOW and cruise power.
    """
    import dataclasses as dc
    from tiltrotor import prop_forward as pf
    from tiltrotor.config import DesignInputs

    inp = DesignInputs()
    lo, hi = pf.BLADE_AR_VALIDATED

    # radius really does cancel
    ar = pf.blade_aspect_ratio(inp)
    assert abs(ar - (1.0 - pf.ROOT_CUTOUT) * inp.rotor_blades
               / (inp.rotor_solidity * math.pi)) < 1e-9

    base = pf.blade_ar_standing(inp)
    assert base["trustworthy"], (
        f"the DEFAULT blade must not be an extrapolation: AR "
        f"{base['blade_aspect_ratio']:.2f} against an anchor band of {lo:.2f}-{hi:.2f}")

    # The standing is ASYMMETRIC and that is the physics, not a convenience. Going UP in
    # aspect ratio the blade is more slender and therefore MORE two-dimensional, so the
    # section model is not strained; going DOWN, three-dimensional relief grows and the
    # Prandtl factor does not carry it. A symmetric tolerance (the first version of this
    # guard) waved through AR 3.87, which is exactly the case it exists to catch.
    fat = pf.blade_ar_standing(dc.replace(inp, rotor_solidity=0.22))
    assert fat["standing"] == "extrapolated" and not fat["trustworthy"], (
        "the printable-solidity blade is half the anchor aspect ratio and the tool must "
        "say so rather than quietly reporting its numbers")
    assert fat["blade_aspect_ratio"] < base["blade_aspect_ratio"]

    # the mission-energy sweep's favourite (solidity 0.14, AR 3.87) must be flagged
    energy_pick = pf.blade_ar_standing(dc.replace(inp, rotor_solidity=0.14))
    assert energy_pick["standing"] == "extrapolated", (
        "solidity 0.14 gives AR 3.87 and looked like the mission-energy optimum; it is "
        "below the stubby limit and must not be quoted as a result")

    three = pf.blade_ar_standing(dc.replace(inp, rotor_blades=3))
    assert three["blade_aspect_ratio"] > base["blade_aspect_ratio"]
    assert three["trustworthy"], (
        "three blades at the same solidity are MORE slender, which is the safe "
        "direction for a 2-D section model -- flagging that as extrapolation would be "
        "backwards")

    # and the standing must travel with the blade the mission actually designs
    from tiltrotor.config import DesignVars, TiltConfig
    from tiltrotor.mission import evaluate
    dv = DesignVars(span_m=2.0, aspect_ratio=13.0, taper=0.5, sweep_deg=1.0,
                    twist_deg=-3.0, rotor_radius_m=0.15, airfoil="naca4412")
    res = evaluate(dv, DesignInputs(tilt=TiltConfig.FRONT2))
    assert res.feasible
    assert (res.prop_info or {}).get("blade_ar_standing") in (
        "validated", "above_band", "near"), (
        "the blade the mission actually designs must carry a trustworthy standing")


def test_variable_pitch_keeps_a_fixed_pitch_fallback():
    """A jammed collective must be a DEGRADATION, not a loss — and that is only true
    inside the fixed-pitch window.

    This aircraft would keep four independent motors under variable pitch: collective
    schedules hover-vs-cruise blade angle, while attitude control stays with rotor
    speed. So a stuck collective leaves a fixed-pitch rotor at whatever angle it stuck,
    and the aircraft flies on if a fixed-pitch rotor of that size flies at all. The
    variable-pitch quadrotors in the literature cannot claim this: they drive all four
    rotors from ONE motor, so pitch is the only control and a jam is a loss
    (docs/LITERATURE_2020s.md 62.7).

    The property is not free, because variable pitch opens a much wider rotor window
    than fixed pitch (0.13-0.32 m against 0.14-0.17 m here). Sizing anywhere in the
    extra range trades the fallback away silently. Charged in robust mode only — it is
    a reliability buffer, not physics.
    """
    from tiltrotor import prop_forward as pf
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.mission import evaluate

    inp = DesignInputs(tilt=TiltConfig.FRONT2, variable_pitch=True)

    def at(R):
        dv = DesignVars(span_m=2.0, aspect_ratio=13.0, taper=0.5, sweep_deg=1.0,
                        twist_deg=-3.0, rotor_radius_m=R, airfoil="naca4412")
        res = evaluate(dv, inp)
        return res, (pf.fixed_pitch_fallback(dv, inp, res) if res.feasible else None)

    inside_res, inside = at(0.15)
    assert inside_res.feasible and inside["applicable"] and inside["ok"]
    assert inside["fixed_pitch_mtow_kg"] > 0

    outside_res, outside = at(0.25)
    assert outside_res.feasible, (
        "variable pitch should still fly a rotor this large; if it does not, the two "
        "windows no longer differ and this test has nothing to protect")
    assert not outside["ok"] and outside["reason"], (
        "a rotor outside the FIXED-pitch window has no fallback, and the tool must say "
        "so rather than reporting it as an ordinary variable-pitch design")

    # fixed-pitch designs are not asked the question at all
    fixed = DesignInputs(tilt=TiltConfig.FRONT2, variable_pitch=False)
    dv = DesignVars(span_m=2.0, aspect_ratio=13.0, taper=0.5, sweep_deg=1.0,
                    twist_deg=-3.0, rotor_radius_m=0.15, airfoil="naca4412")
    fb = pf.fixed_pitch_fallback(dv, fixed, evaluate(dv, fixed))
    assert not fb["applicable"] and fb["ok"]


def test_rotor_group_mass_has_exactly_one_source():
    """Everything that hangs a mass on the nacelle must read the SAME number.

    docs/HANDOFF_AI.md warned that motor mass is read in "three places"
    (mission / thermal / bom) and that leaving one on the old law makes the BOM miss
    MTOW silently. It was five: `whirl_flutter`, `whirl_flutter_flap` and
    `blade_structure` were reading it too, and the first two were taking the
    no-argument path of `propulsion.rotor_mass_kg` -- the one its own docstring calls
    "2-3x light" and says is kept only so nothing crashes. Measured, that was 67.5 g
    against the sized 199.5 g, and it moved the flap-whirl speed from 50.0 to 41.0 m/s.

    Two guards, because a value check alone would not have caught it: any module can
    call the fallback and still look perfectly fine in isolation. So the SHAPE of every
    call site is checked too.
    """
    import re
    from pathlib import Path
    from tiltrotor import propulsion
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.mission import evaluate

    inp = DesignInputs(tilt=TiltConfig.FRONT2)
    dv = DesignVars(span_m=2.0, aspect_ratio=13.0, taper=0.5, sweep_deg=1.0,
                    twist_deg=-3.0, rotor_radius_m=0.15, airfoil="naca4412")
    res = evaluate(dv, inp)
    assert res.feasible
    sized = ((res.prop_info or {}).get("motor") or {})["group_mass_kg"]
    assert sized > 0

    # (1) the entry point the whirl models use resolves to the sized value
    got = propulsion.rotor_group_mass_per_rotor(inp, res, dv.rotor_radius_m)
    assert abs(got - sized) < 1e-12, (
        f"whirl models resolve {got * 1000:.1f} g against the sized "
        f"{sized * 1000:.1f} g")

    # the fallback must stay clearly distinguishable or this guard proves nothing
    fallback = propulsion.rotor_mass_kg(dv.rotor_radius_m, inp.n_rotors) / inp.n_rotors
    assert fallback < 0.7 * sized, (
        "the no-argument fallback is supposed to be the 2-3x light one; if it now "
        "matches the sized mass this guard cannot catch a regression")

    # (2) no module may call rotor_mass_kg without saying WHICH mass it wants. This is
    # the check that would have caught the whirl bug: the call was valid Python and
    # returned a plausible number, it was simply the wrong one of three paths.
    src = Path(__file__).resolve().parent.parent / "src" / "tiltrotor"
    pattern = re.compile(r"\brotor_mass_kg\s*\(")
    offenders = []
    for f in sorted(src.glob("*.py")):
        if f.name == "propulsion.py":          # where the three paths are defined
            continue
        lines = f.read_text(encoding="utf-8").splitlines()
        for n, line in enumerate(lines, 1):
            if not pattern.search(line) or "import" in line:
                continue
            if "rotor-seed" in line:            # explicitly-marked pre-loop seed
                continue
            call = " ".join(lines[n - 1:n + 3])      # the call may wrap over lines
            if "group_mass_kg" not in call and "peak_torque" not in call:
                offenders.append(f"{f.name}:{n}: {line.strip()}")
    assert not offenders, (
        "these call rotor_mass_kg with neither a sized group nor a torque, so they get "
        "the disk-area fallback its own docstring calls 2-3x light: " + " | ".join(offenders))


def test_inertia_says_which_of_its_numbers_are_floors():
    """Two of the three moments of inertia are PICKED floors, not model outputs, and
    the tool has to say which.

    `inertia_tensor` ends with three `max(..., floor)` guards described as protection
    against "a light lumped estimate". On this aircraft the guards are often the answer.
    Swept 2026-08-28 over 45 feasible-mass designs, the Ixx floor binds on 20 of them
    and the Izz floor on 8, while Iyy never binds (it computes to 1.75-3.29x its floor).
    Roll subsidence, dutch roll and spiral all read Ixx and Izz, so on those designs the
    modes are floor-driven. The Ixx floor implies a fixed k_x/b of 0.141 against computed
    values of 0.124-0.161 -- it sits inside the physics rather than below it.

    This is how it was found: correcting the rotor-group mass (it had been taking the
    fallback path `rotor_mass_kg`'s own docstring calls "2-3x light") tripled that mass
    and moved Iyy by 55% while leaving Ixx bit-identical. An input tripling and an
    output not moving at all is the signature of a bound, and this repo treats a
    bound-driven optimum as "nothing designed it" everywhere else.
    """
    from tiltrotor import flightdynamics as fdm, layout
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.mission import evaluate

    inp = DesignInputs(tilt=TiltConfig.FRONT2)
    dv = DesignVars(span_m=2.0, aspect_ratio=13.0, taper=0.5, sweep_deg=1.0,
                    twist_deg=-3.0, rotor_radius_m=0.15, airfoil="naca4412")
    res = evaluate(dv, inp)
    assert res.feasible
    I = fdm.inertia_tensor(dv, inp, res, layout.compute_layout(dv, inp, res))

    for k in ("Ixx", "Iyy", "Izz"):
        assert I[k] >= I[f"{k}_computed"] - 1e-12
        assert I[k] >= I[f"{k}_floor"] - 1e-12
        # the flag must agree with the numbers it describes
        assert I["floor_binding"][k] == (I[k] > I[f"{k}_computed"] + 1e-12)
    assert I["note"]

    # if NOTHING is floor-bound any more the lumped mass model has grown up and this
    # test's warning is stale -- that is a result worth failing on so it gets read
    assert any(I["floor_binding"].values()), (
        "no inertia is floor-bound any more; the lumped mass sums must have gained the "
        "fuselage/booms/payload terms they were missing -- update this test and the "
        "STATUS entry rather than deleting the guard")


def test_roll_inertia_counts_the_tail_and_the_booms():
    """Two real masses were missing from the roll/yaw sums, one of them on purpose.

    `Ixx` was written as `m_wing*b^2/12 + m_rotor*y^2 + m_tail*(0.3b)^2 * 0.0` -- the
    tail term computed and then multiplied by ZERO, with no comment and no reason. A
    tail has span and does contribute. The booms were absent outright: two tubes running
    fore-aft at +-y_rotor, 0.26 kg of them, which for roll are point masses at that
    offset.

    Measured on the 2026-08-28 design, putting both back moves the COMPUTED Ixx from
    0.363 to 0.453 and Izz from 0.458 to 0.546 -- closing about two thirds of the gap to
    the floors that were swallowing them, and bringing Izz to within 1% of its floor.

    The test drives the inputs rather than pinning numbers: a bigger tail and longer
    booms must both raise the computed roll inertia. If either stops mattering, a term
    has gone missing again.
    """
    import dataclasses as dc
    from tiltrotor import flightdynamics as fdm, layout
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.mission import evaluate

    inp = DesignInputs(tilt=TiltConfig.FRONT2)
    dv = DesignVars(span_m=2.0, aspect_ratio=13.0, taper=0.5, sweep_deg=1.0,
                    twist_deg=-3.0, rotor_radius_m=0.15, airfoil="naca4412")
    res = evaluate(dv, inp)
    assert res.feasible
    lay = layout.compute_layout(dv, inp, res)
    base = fdm.inertia_tensor(dv, inp, res, lay)

    # a tail with no area cannot contribute; the computed roll inertia must drop
    class _NoTail:
        S_h_m2 = 0.0
        S_v_m2 = 0.0
    lay_no_tail = dc.replace(lay, tail=_NoTail())
    no_tail = fdm.inertia_tensor(dv, inp, res, lay_no_tail)
    assert no_tail["Ixx_computed"] < base["Ixx_computed"] - 1e-6, (
        "the tail term is not reaching Ixx -- it was multiplied by 0.0 once before")
    assert no_tail["Izz_computed"] < base["Izz_computed"] - 1e-6

    # longer booms are more mass at the same lateral offset
    lay_long = dc.replace(lay, boom_len_mm=lay.boom_len_mm * 2.0)
    longer = fdm.inertia_tensor(dv, inp, res, lay_long)
    assert longer["Ixx_computed"] > base["Ixx_computed"] + 1e-6, (
        "boom mass is not reaching Ixx; the booms were absent from every sum before")


def test_blade_material_drives_stiffness_too_not_just_strength():
    """One material, three consequences — and the third was left hardcoded.

    `blade_material` was wired to the allowable stress and the density but NOT to the
    modulus, which stayed at the module's 20 GPa carbon-skin value. That is not a
    cosmetic gap: blade modulus sets the flap frequency ratio nu, nu sets the gimbal
    whirl-flutter speed, and that speed is the binding aeroelastic screen here.

    Measured on the re-optimised design against a 32.2 m/s requirement:
        20.0 GPa (carbon skin)     49.4 m/s   clears by 53%
         9.0 GPa (glass-filled nylon, what a catalogue propeller actually is)
                                   33.6 m/s   clears by 4%
         3.5 GPa (printed PLA)     25.3 m/s   FAILS
    So the comfortable whirl margin the tool was reporting belonged to an assumption
    about what the blade is made of, and the mass model was meanwhile anchored on an
    APC propeller -- glass nylon. Two materials, one blade, again.

    Honest limit locked with it: the catalogue-prop constants are PICKED, and the
    verdict they give (structurally marginal) disagrees with APC's own rpm rating,
    which says this operating point is well inside the propeller's envelope. The test
    asserts the coupling and the ordering, not the marginal verdict.
    """
    import dataclasses as dc
    from tiltrotor import blade_structure as bs
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.mission import evaluate
    from tiltrotor.whirl_assessment import whirl_assessment

    inp0 = DesignInputs(tilt=TiltConfig.FRONT2)
    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    res = evaluate(dv, inp0)
    assert res.feasible

    seen = {}
    for m in ("composite", "catalogue_prop", "printed_pla"):
        inp = dc.replace(inp0, blade_material=m)
        props = bs.blade_material_props(inp)
        dyn = bs.blade_dynamics(dv, inp, res)
        whirl = whirl_assessment(dv, inp, res)["cases"]["flap_real_nu"]["V_whirl_ms"]
        seen[m] = (props["E_Pa"], dyn["gimbal_freq_ratio_computed"], whirl)

    # the modulus must actually differ per material, or the wiring did nothing
    assert len({v[0] for v in seen.values()}) == 3
    # and it must reach nu, and nu must reach the whirl speed, in that order
    for a, b in (("composite", "catalogue_prop"), ("catalogue_prop", "printed_pla")):
        assert seen[a][0] > seen[b][0], f"{a} must be stiffer than {b}"
        assert seen[a][1] > seen[b][1], (
            f"a stiffer blade must give a higher flap nu: {a} {seen[a][1]:.4f} vs "
            f"{b} {seen[b][1]:.4f}")
        assert seen[a][2] > seen[b][2], (
            f"a higher flap nu must give a higher whirl speed: {a} {seen[a][2]:.2f} vs "
            f"{b} {seen[b][2]:.2f} m/s")

    # the spread must stay large enough that the choice matters — if it collapses,
    # something has stopped propagating and this guard is asleep
    assert seen["composite"][2] / seen["printed_pla"][2] > 1.5, (
        "blade modulus should move the whirl speed by tens of percent; if it no "
        "longer does, check that E is still reaching EI_flap")


def test_blade_mass_stays_anchored_to_a_real_propeller():
    """The blade mass now comes from the part's own geometry and material:

        m_blade = SECTION_FILL * rho * c * t * (1 - root) * R

    It used to come from a FRACTION of the rotor-group mass, and when the group was
    replaced by a motor regression that fraction quietly started multiplying a different
    quantity -- three blade masses were in circulation at one design point (10.12 g here,
    29.93 g from the motor split, 6.4 g from the blade).

    A formula can drift too, so this pins it to something outside the tool: an APC 12x6E
    (R = 0.152 m, glass-filled nylon) is 19-22 g for the whole two-bladed propeller
    INCLUDING the hub, i.e. roughly 7 g of blade each. A model that predicts a blade of
    that size at half or double that mass has lost the plot regardless of how tidy its
    derivation is.
    """
    from tiltrotor import blade_structure as bs
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    inp = DesignInputs(tilt=TiltConfig.FRONT2)
    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.152, airfoil="clarky")
    m = bs.blade_mass_kg(dv, inp)
    assert 0.0035 < m < 0.0140, (
        f"blade mass {m * 1000:.2f} g at R = 152 mm; an APC 12x6E blade of the same "
        "size is about 7 g, so anything outside 3.5-14 g has drifted off the anchor")

    # and it must scale with the PART, not with anything else: mass ~ c*t*L ~ R^3
    big = bs.blade_mass_kg(dv.__class__(**{**dv.__dict__, "rotor_radius_m": 0.304}), inp)
    assert abs(big / m - 8.0) < 0.2, (
        f"doubling the radius must give 8x the blade (c ~ R, t ~ R, L ~ R); got "
        f"{big / m:.2f}x -- the mass is not coming from the geometry any more")

    # all blades on one rotor, which is what the whirl models need
    assert abs(bs.rotor_blades_mass_kg(dv, inp) - m * inp.rotor_blades) < 1e-12


def test_the_inertia_floor_never_decides_airworthiness():
    """The inertia floors are tolerable for exactly one reason, and it is measurable.

    `Ixx_floor = 0.02*m*b^2` implies a FIXED roll radius of gyration k_x/b = 0.141. This
    aircraft computes 0.124-0.161, so the "floor" sits in the middle of its own physics
    and clips the lower half of the design space -- it binds on 20 of 45 feasible-mass
    designs. It reads that low honestly: over half of MTOW is payload, battery and
    avionics ON the centreline, contributing almost nothing to roll, while the 0.02*m*b^2
    form assumes span-distributed mass this configuration does not have.

    So why leave it? Because the consequence was measured, not assumed: disabling the
    floors changes ZERO airworthiness verdicts -- no stable/well_damped flag in
    `flight_modes` (45 designs) and no ADS-33 hover rating (27 designs). What it does
    change is the reported roll time constant (up to 23.5%) and the <ixx> written into
    the JSBSim aircraft XML, which is why `floor_binding` is published.

    That harmlessness is a measurement with a shelf life. This test is its guard: it
    picks designs where the floor actually binds and checks that every verdict survives
    turning the floor off. If it fires, the fix is not a bigger floor -- it is finishing
    the mass distribution (payload, battery and avionics own-inertia are still absent).
    """
    from tiltrotor import flightdynamics as fdm, layout
    import tiltrotor.ads33_hover as A
    from tiltrotor.config import DesignInputs, DesignVars
    from tiltrotor.mission import evaluate

    def _verdicts(d, pre="", out=None):
        out = {} if out is None else out
        for k, v in d.items():
            key = f"{pre}.{k}" if pre else k
            if isinstance(v, dict):
                _verdicts(v, key, out)
            elif isinstance(v, (bool, str)):
                out[key] = v
        return out

    orig = fdm.inertia_tensor

    def nofloor(dv, inp, res, lay):
        I = dict(orig(dv, inp, res, lay))
        for k in ("Ixx", "Iyy", "Izz"):
            I[k] = I[f"{k}_computed"]
        return I

    inp = DesignInputs()
    bound = 0
    for AR, R, tp in ((8.0, 0.145, 0.7), (10.0, 0.145, 0.55),
                      (10.0, 0.16, 0.7), (12.0, 0.13, 0.4)):
        dv = DesignVars(span_m=2.0, aspect_ratio=AR, taper=tp, sweep_deg=1.0,
                        twist_deg=-1.5, rotor_radius_m=R, airfoil="naca4412")
        res = evaluate(dv, inp)
        if not (4.0 < res.mtow_kg < 8.5):
            continue
        lay = layout.compute_layout(dv, inp, res)
        fb = orig(dv, inp, res, lay)["floor_binding"]
        if not (fb["Ixx"] or fb["Izz"]):
            continue
        bound += 1
        try:
            fdm.inertia_tensor = orig
            A.inertia_tensor = orig
            on_modes = _verdicts(fdm.flight_modes(dv, inp, res))
            on_ads = _verdicts(A.ads33_hover_handling(dv, inp, res))
            fdm.inertia_tensor = nofloor
            A.inertia_tensor = nofloor
            off_modes = _verdicts(fdm.flight_modes(dv, inp, res))
            off_ads = _verdicts(A.ads33_hover_handling(dv, inp, res))
        finally:
            fdm.inertia_tensor = orig
            A.inertia_tensor = orig

        for what, on, off in (("flight_modes", on_modes, off_modes),
                              ("ads33_hover", on_ads, off_ads)):
            diff = {k: (on[k], off[k]) for k in on
                    if k in off and on[k] != off[k] and not k.startswith("inertia.")}
            assert not diff, (
                f"AR{AR} R{R} taper{tp}: the inertia floor now DECIDES {what} -- {diff}. "
                "A picked constant is choosing airworthiness. Finish the lumped mass "
                "distribution (payload/battery/avionics own-inertia) instead of raising "
                "the floor, and re-measure before changing this test")

    assert bound >= 2, (
        "no sampled design is floor-bound any more, so this guard is no longer testing "
        "anything -- either the mass sums grew up (good: re-sweep and retire this) or "
        "the sample set drifted off the designs where the floor binds")


def test_blade_material_verdicts_are_thickness_thresholds_not_yes_no():
    """The blade-material decision is a thickness threshold, and the thresholds differ
    in KIND — which is what makes two thirds of the decision closable.

    Root stress is 87% flap bending, 13% centrifugal, and bending goes as
    1/(fill*c*t^2), so section thickness is the strongest lever available without
    changing material. Bisecting `blade_safe` against `BLADE_TC_RATIO` (measured
    2026-08-28, `validation/blade_thickness_threshold.py`):

        composite       7.99%   -- thickness is not a constraint on it
        catalogue_prop 12.41%   -- the model assumes 12.00%, short by 7.0% in c*t^2
        printed_pla    31.08%   -- a 31% section is not an airfoil

    The PLA line is the useful one: it fails on GEOMETRY, not on allowable stress, so
    the verdict does not rest on the 0.55 knockdown applied to the printed allowable.
    And the catalogue prop's "undetermined" is explained rather than asserted -- its
    threshold lands inside the tolerance of the assumed 12%, so a caliper on one real
    section (c and t at 0.15R, against c*t^2 >= 204 mm^3) settles it.

    Bisection is valid here because both stress terms fall monotonically with t, so the
    pass region is a single upper interval -- unlike the delta-3 sweep, which is not
    monotone and is tested for that separately.
    """
    import sys as _sys
    from pathlib import Path as _Path
    _sys.path.insert(0, str(_Path(__file__).resolve().parent.parent / "validation"))
    from blade_thickness_threshold import threshold_tc

    thr = {m: threshold_tc(m) for m in ("composite", "catalogue_prop", "printed_pla")}
    assert all(t is not None for t in thr.values()), thr

    assert thr["composite"] < 0.10, (
        f"moulded composite now needs {thr['composite']:.1%} section; it used to clear "
        "at 8% and thickness was not a constraint on it")
    assert 0.115 < thr["catalogue_prop"] < 0.135, (
        f"the catalogue-prop threshold moved to {thr['catalogue_prop']:.2%}. It sat at "
        "12.41%, just above the assumed 12%, which is exactly why that option reads "
        "'undetermined' -- if it has moved clear of the assumption the decision may now "
        "be closable without measuring anything")
    assert thr["printed_pla"] > 0.25, (
        f"printed PLA now clears at {thr['printed_pla']:.1%}. It needed 31%, which is "
        "not an airfoil -- that is what rules PLA out on geometry rather than on the "
        "0.55 print knockdown, and this assertion is what keeps that argument honest")

    assert thr["composite"] < thr["catalogue_prop"] < thr["printed_pla"], (
        f"the material ordering by required section has changed: {thr}")


def test_a_constant_defined_in_two_modules_must_agree_in_both():
    """One quantity, two definitions, and the copy does not follow. Again.

    This is the defect that produced most of this session's corrections -- the rotor
    group mass in six places, the blade material's E hardcoded away from its allowable,
    a reliability threshold calibrated against a constraint set that had since grown.
    Constants defined at module level in two files are the same trap with a shorter fuse,
    so this checks them all at once.

    Found by it on 2026-08-28: `BATTERY_DENSITY` was 1900 in `layout` and 1800 in
    `thermal`. `layout` divides mass by it to size the bay; `thermal` uses it for the
    pack's exposed area, where a LOWER density means a bigger, better-cooled pack -- so
    the two disagreed in the non-conservative direction. Worse, thermal's comment derived
    it from "~250 Wh/kg", while the tool sizes every pack at
    `BATTERY_SPECIFIC_ENERGY_WH_KG = 180`. Now single-sourced in `weights`.

    Seven more names are duplicated at equal values today (BOOM_CARBON_OD_MM,
    BOOM_WALL_MM, DIVE_FACTOR, MOTOR_MASS_FRACTION, NU_AIR, OSWALD_E, ROOT_CUTOUT,
    SOUTHWELL_K_LAG). Those are fine until someone edits one of them.
    """
    import ast
    from pathlib import Path

    # Deliberately different values under a shared name, with the reason.
    ALLOWED_TO_DIFFER = {
        "POISSON": "0.30 carbon-skin/foam blade vs 0.35 PLA wing — different materials",
        "SEED": "independent RNG streams; equal seeds would correlate them",
    }

    src_dir = Path(__file__).resolve().parent.parent / "src" / "tiltrotor"
    seen: dict[str, dict[str, float]] = {}
    for path in sorted(src_dir.glob("*.py")):
        try:
            tree = ast.parse(path.read_text(encoding="utf-8"))
        except SyntaxError:
            continue
        for node in tree.body:                       # module level only
            if not isinstance(node, ast.Assign) or len(node.targets) != 1:
                continue
            tgt = node.targets[0]
            if not isinstance(tgt, ast.Name) or not tgt.id.isupper():
                continue
            try:
                val = ast.literal_eval(node.value)
            except Exception:
                continue
            if not isinstance(val, (int, float)) or isinstance(val, bool):
                continue
            seen.setdefault(tgt.id, {})[path.name] = float(val)

    duplicated = {n: d for n, d in seen.items() if len(d) > 1}
    assert len(duplicated) >= 5, (
        "the module-level constant scan found almost no duplicates; the AST walk has "
        "probably stopped matching and this guard is no longer guarding anything")

    disagree = {n: d for n, d in duplicated.items()
                if n not in ALLOWED_TO_DIFFER and len(set(d.values())) > 1}
    assert not disagree, (
        "the same constant name holds different values in different modules:\n  "
        + "\n  ".join(f"{n}: {d}" for n, d in sorted(disagree.items()))
        + "\nPick the module that owns the quantity, define it there once, and import "
          "it everywhere else. If the two really are different quantities, give them "
          "different names or add them to ALLOWED_TO_DIFFER with the reason.")

    for name in ALLOWED_TO_DIFFER:
        if name in duplicated:
            assert len(set(duplicated[name].values())) > 1, (
                f"{name} is on the allowed-to-differ list but its values now agree "
                f"({duplicated[name]}); if they are the same quantity after all, "
                "single-source it and drop the exemption")


def test_blade_mass_never_comes_from_a_fraction_again():
    """Blade mass is geometry x density. The group mass RECEIVES it, never defines it.

    `whirl_flutter.BLADE_MASS_FRACTION = 0.30` used to split the rotor-group mass into
    blades and motor. It was calibrated when the group mass came from a disk-area law;
    when a motor regression took that slot the denominator changed meaning underneath it
    and nothing complained. Blade mass came out 29.93 g against 5.27 g from geometry --
    5.7x -- on a blade whose whole 2-blade APC-sized equivalent is 19-22 g INCLUDING the
    hub. The whirl-flutter margin reads that mass and the optimiser penalises it, so a
    heavy phantom blade was steering the design.

    The repair was a direction, not a better fraction, and the constant is now deleted
    rather than left at 0.30 -- a live constant is an invitation to divide by it again.
    What is asserted here is the physical signature of the geometric law
    `m = fill * rho * c * t * (1-root) * R`, with `c = sigma*pi*R/Nb` and `t = tc*c`:

      * m is EXACTLY cubic in R at fixed solidity (measured ratio 1.0000 over 0.12-0.24 m)
      * m is EXACTLY proportional to the material density (4.247e-3 g per kg/m^3 across
        composite 1500, catalogue_prop 1560, printed_pla 1240)

    A mass taken as a share of the motor-driven group mass has neither property.
    """
    from tiltrotor import blade_structure as bs, whirl_flutter
    from tiltrotor.config import DesignInputs, DesignVars

    assert not hasattr(whirl_flutter, "BLADE_MASS_FRACTION"), (
        "BLADE_MASS_FRACTION is back. Blade mass must come from geometry and density; "
        "if something needs the blade share of the group mass, derive it FROM the blade "
        "mass rather than reintroducing a calibrated split")

    inp = DesignInputs()

    def m_of(rotor_r, material="composite"):
        dv = DesignVars(span_m=2.0, aspect_ratio=10.0, taper=0.5, sweep_deg=1.0,
                        twist_deg=-1.5, rotor_radius_m=rotor_r, airfoil="naca4412")
        return bs.blade_mass_kg(dv, DesignInputs(blade_material=material))

    r0, m0 = 0.12, m_of(0.12)
    for rotor_r in (0.15, 0.18, 0.24):
        ratio = (m_of(rotor_r) / m0) / ((rotor_r / r0) ** 3)
        assert abs(ratio - 1.0) < 1e-6, (
            f"blade mass is no longer cubic in rotor radius (ratio {ratio:.4f} at "
            f"R={rotor_r}). At fixed solidity chord goes as R and thickness as chord, so "
            "anything but R^3 means the mass has picked up a term from outside the blade")

    per_density = {}
    for material in ("composite", "catalogue_prop", "printed_pla"):
        rho = bs.blade_material_props(DesignInputs(blade_material=material))["density_kg_m3"]
        per_density[material] = m_of(0.15, material) / rho
    spread = max(per_density.values()) / min(per_density.values())
    assert abs(spread - 1.0) < 1e-9, (
        f"blade mass is not proportional to material density: {per_density}. A mass "
        "carrying a share of the motor/ESC group would not scale cleanly with the "
        "BLADE material at all")


def test_every_keep_in_sync_comment_names_something_that_exists():
    """"matches X" notes rot, and a rotted one is worse than none.

    Thirteen constants in this tree carry a comment admitting they are a hand copy --
    "mirrors solid.BOOM_CARBON_OD_MM", "matches thermal.py", "same as mission.py". Every
    resolvable pair agreed on value when checked on 2026-08-29. What did NOT hold up was
    the pointers: four named something that does not exist.

      conversion_corridor.DIVE_FACTOR   "matches aeroelasticity.py"  -- not defined there
      flight_envelope.DIVE_FACTOR       "aeroelasticity.aeroelastic_summary"  -- likewise
      survivability.OSWALD_E            "matches mission/flight modules"  -- mission had
                                        no such constant, only a bare `e_osw = 0.8`
                                        inside `evaluate`
      fem_shell.SPAR_CHORD_FRAC         "matches solar._spar_channel_geom"  -- `solar`
                                        does not exist; it is `solid`

    A maintainer following any of those is told to keep a value in step with a place that
    cannot be opened, which is how the copies drift in the first place. Those four are
    now single-sourced in `config` or corrected; this keeps the remaining notes honest.
    """
    import importlib
    import re
    from pathlib import Path

    src_dir = Path(__file__).resolve().parent.parent / "src" / "tiltrotor"
    modules = {p.stem for p in src_dir.glob("*.py")}
    # `<module>.<SYMBOL>` inside a comment, where <module> is one of ours
    ref = re.compile(r"\b([a-z_][a-z0-9_]*)\.([A-Za-z_][A-Za-z0-9_]*)\b")

    broken, checked = [], 0
    for path in sorted(src_dir.glob("*.py")):
        for lineno, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
            if "#" not in line:
                continue
            comment = line.split("#", 1)[1]
            if not re.search(r"mirrors|matches|same as|keep in sync|single source",
                             comment, re.I):
                continue
            for mod, sym in ref.findall(comment):
                if mod not in modules or mod == path.stem or not sym.isupper():
                    # "see thermal.py" is a file pointer; `reliability.gust_load` is a
                    # limit-state KEY, not an attribute. The defect class here is copied
                    # CONSTANTS, so only uppercase names are claims this can check.
                    continue
                checked += 1
                try:
                    m = importlib.import_module(f"tiltrotor.{mod}")
                except Exception as exc:                      # pragma: no cover
                    broken.append(f"{path.name}:{lineno} -> tiltrotor.{mod} ({exc})")
                    continue
                if not hasattr(m, sym):
                    broken.append(f"{path.name}:{lineno} names {mod}.{sym}, which does "
                                  "not exist")

    assert checked >= 5, (
        f"only {checked} cross-module references found in sync comments; the pattern "
        "has probably changed and this guard has stopped guarding")
    assert not broken, (
        "these 'keep in sync' comments point at something that is not there:\n  "
        + "\n  ".join(broken)
        + "\nEither fix the pointer or, better, single-source the value so no pointer "
          "is needed.")


def test_both_pitch_architectures_get_a_sized_motor():
    """A variable-pitch design used to skip motor sizing entirely, and the architecture
    trade was read off the resulting mass gap.

    `mission`'s prop block returned early on `if inp.variable_pitch:`, above the motor
    sizing. With no `info["motor"]`, `propulsion.rotor_group_mass_per_rotor` fell through
    to the `0.12*(R/0.20)^2` disk-area law that its own docstring calls "2-3x light".
    Measured 2026-08-29 on one planform:

        fixed    group 279.3 g/rotor   MTOW 7.187 kg   (sized)
        variable group  68.1 g/rotor   MTOW 6.391 kg   (fallback)

    Four rotors times 211 g is 845 g of motor that was not in the model, and fixed-vs-
    variable pitch is an OPEN USER DECISION whose break-even was being read off that
    difference. An unmodelled mass is not a saving.

    Sized on both sides the variable-pitch rotor is still lighter -- it hovers more
    efficiently, so its hover torque is lower (0.367 vs 0.447 N.m) and its motor really
    is smaller -- but by 18%, not by the 76% the fallback implied.

    This asserts the SHAPE: every architecture must reach the motor sizer, and no
    architecture may be evaluated on the fallback path. A value check would not catch it
    -- each half was internally consistent, and the lighter aircraft simply looked better.
    """
    from tiltrotor import mission, propulsion
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    # FRONT2, not the ALL4 default this inherited. ALL4 powers all four rotors in cruise
    # and no longer closes at any solidity searched once the 2026-08-29 mass corrections
    # landed (7.9-8.8 kg); FRONT2 is the project's configuration. Comparing two pitch
    # architectures on an infeasible design compares two sets of clipped numbers.
    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")

    groups = {}
    for variable in (False, True):
        inp = DesignInputs(tilt=TiltConfig.FRONT2, variable_pitch=variable)
        res = mission.evaluate(dv, inp)
        assert res.feasible, f"variable_pitch={variable} baseline stopped closing"
        info = getattr(res, "prop_info", None) or {}

        assert info.get("motor"), (
            f"variable_pitch={variable} produced no sized motor, so "
            "`rotor_group_mass_per_rotor` will fall back to the disk-area law its own "
            "docstring calls 2-3x light. That is exactly how the architecture trade came "
            "to compare a sized motor against an unmodelled one")
        assert info.get("hover_torque_Nm", 0) > 0, (
            f"variable_pitch={variable} has no hover torque; the motor sizer needs the "
            "CONTINUOUS torque, and without it nothing sizes the machine")
        groups[variable] = propulsion.rotor_group_mass_per_rotor(inp, res,
                                                                dv.rotor_radius_m)

    # the fallback is 0.12*(R/0.20)^2 per rotor -- neither architecture may land on it
    fallback = propulsion.rotor_mass_kg(dv.rotor_radius_m, 4) / 4
    for variable, g in groups.items():
        assert g > 1.5 * fallback, (
            f"variable_pitch={variable} group mass {g * 1000:.1f} g is within 50% of the "
            f"{fallback * 1000:.1f} g disk-area fallback; it is probably ON it")

    # and they must stay comparable: a 4x gap was the signature of the bug
    ratio = max(groups.values()) / min(groups.values())
    assert ratio < 1.6, (
        f"the two architectures' rotor groups differ by {ratio:.2f}x ({groups}). They "
        "hover to the same thrust at the same rotor speed, so their motors cannot be "
        "that far apart -- a gap this size means one of them is not being sized")

    # variable pitch should be the lighter one, for a stated reason
    assert groups[True] < groups[False], (
        "the variable-pitch rotor group is no longer lighter. It hovers at lower torque "
        "because collective trims the blade instead of rotor speed; if that has "
        "reversed, find out which torque changed before trusting the trade")


def test_variable_pitch_does_not_borrow_the_fixed_pitch_burst_check():
    """Fixed pitch gets control authority from rotor OVERSPEED; variable pitch gets it
    from collective. The overspeed peak torque does not describe a variable-pitch rotor,
    so it is reported as absent rather than quietly reused."""
    from tiltrotor import mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    # FRONT2, not the ALL4 default: ALL4 no longer closes at any searched solidity after
    # the 2026-08-29 mass corrections, and an infeasible design reports no peak torque
    # because no blade pitch hovers it.
    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    fixed = getattr(mission.evaluate(dv, DesignInputs(tilt=TiltConfig.FRONT2,
                                                      variable_pitch=False)),
                    "prop_info", None) or {}
    var = getattr(mission.evaluate(dv, DesignInputs(tilt=TiltConfig.FRONT2,
                                                    variable_pitch=True)),
                  "prop_info", None) or {}

    assert (fixed.get("peak_torque_Nm") or 0) > 0, "fixed pitch lost its overspeed peak"
    assert fixed.get("burst"), "fixed pitch lost its burst-margin check"
    assert var.get("peak_torque_Nm") is None, (
        "a variable-pitch design now reports an overspeed peak torque. If the "
        "collective-authority peak has actually been modelled, say so and drop the "
        "burst_note; do not let the fixed-pitch number stand in for it")
    assert "burst_note" in var


def test_variable_pitch_declares_the_mass_it_does_not_carry():
    """Four collective mechanisms, charged nothing, on the side of an open decision.

    Nothing in `weights`, `propulsion` or `bom` has a term for a pitch mechanism, so a
    variable-pitch design gets four of them free. That is half of the architecture bias;
    the other half -- the skipped motor sizing -- is fixed and guarded above. This half
    cannot be fixed by inventing a number: the provenance audit records that comparable
    variable-pitch quads all use ONE motor plus a transmission, because collective and
    per-rotor rpm control are substitutes, so their published mechanism masses do not
    transfer to a four-motor layout.

    What CAN be done is refuse to let the gap be invisible while the two architectures
    are being compared on mass. The design reports the mass it is actually carrying --
    zero -- and says which direction that biases the comparison.
    """
    from tiltrotor import mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    # FRONT2, not the ALL4 default this inherited. ALL4 powers all four rotors in cruise
    # and no longer closes at any solidity searched once the 2026-08-29 mass corrections
    # landed (7.9-8.8 kg); FRONT2 is the project's configuration. Comparing two pitch
    # architectures on an infeasible design compares two sets of clipped numbers.
    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    info = getattr(mission.evaluate(dv, DesignInputs(tilt=TiltConfig.FRONT2,
                                                     variable_pitch=True)),
                   "prop_info", None) or {}

    assert info.get("architecture") == "variable pitch"
    assert "pitch_mechanism_mass_kg" in info, (
        "the variable-pitch design no longer reports what it charges for its collective "
        "mechanisms. If a real mass model has appeared, good -- assert the mass instead; "
        "if the field was simply dropped, the bias has gone invisible again")
    charged = info["pitch_mechanism_mass_kg"]
    if charged == 0.0:
        assert "not modelled" in info.get("pitch_mechanism_note", "").lower(), (
            "zero mechanism mass must come with the note saying so; a bare 0.0 reads "
            "like a measurement")
    else:
        assert charged > 0.0, "a negative mechanism mass is not a thing"

    # and the fixed-pitch design must not carry the field at all -- it has no mechanism
    fixed = getattr(mission.evaluate(dv, DesignInputs(variable_pitch=False)),
                    "prop_info", None) or {}
    assert "pitch_mechanism_mass_kg" not in fixed


def test_solidity_buys_hover_stall_margin_almost_free():
    """The measurement that put blade solidity into the optimiser's outer loop.

    100% of the infeasible uncertainty samples on the re-optimised design are hover
    blade stall -- "no blade pitch hovers this thrust before the blade stalls", 84 of 256
    on FRONT2 -- so the reliability ceiling IS the hover-stall edge and nothing else
    reaches it. Windmilling, transition and battery current caught zero samples between
    them.

    That edge is cheap, and on some planforms it is free. Measured across six planforms
    (FRONT2 and ALL4 x three AR/R pairs), solidity 0.10 -> 0.11:

        FRONT2 AR11.5 R0.145   margin 0.043 -> 0.156   6.559 -> 6.509 kg   50 g LIGHTER
        ALL4   AR10.4 R0.151   margin 0.024 -> 0.138   7.187 -> 7.120 kg   67 g LIGHTER
        ALL4   AR11.5 R0.145   margin  none -> 0.109   6.891 -> 6.789 kg  101 g LIGHTER
        the other three        margin x1.7-2.3         cost 24-94 g

    On half the planforms 0.11 DOMINATES the 0.10 default outright -- more margin AND
    less mass, because a rotor working further from stall is also working at a lower
    profile-drag penalty, so hover power falls and the battery shrinks. On the other half
    it buys a large margin for a small mass. In none of the six is 0.10 better on both
    counts.

    `rotor_solidity` is not in `DesignVars`, so the optimiser had never varied it: the
    variable that set the ceiling was the one variable it could not touch. It now rides
    the airfoil outer loop.

    Asserted as RELATIONSHIPS. Numbers move; "more area stalls later" and "the default
    is not dominant" are the claims.
    """
    import dataclasses

    from tiltrotor import mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    def sweep(tilt, ar, rotor_r):
        base = DesignInputs(tilt=tilt)
        dv = DesignVars(span_m=2.0, aspect_ratio=ar, taper=0.47, sweep_deg=0.9,
                        twist_deg=-1.0, rotor_radius_m=rotor_r, airfoil="clarky")
        out = {}
        for sigma in (0.10, 0.11, 0.12):
            res = mission.evaluate(dv, dataclasses.replace(base, rotor_solidity=sigma))
            if res.feasible:
                out[sigma] = ((res.prop_info or {}).get("hover_thrust_margin"),
                              res.mtow_kg)
        return out

    planforms = [(TiltConfig.FRONT2, 11.5, 0.145), (TiltConfig.FRONT2, 10.43, 0.1507),
                 (TiltConfig.ALL4, 10.43, 0.1507), (TiltConfig.ALL4, 9.5, 0.16)]
    dominated, checked = 0, 0
    for tilt, ar, rotor_r in planforms:
        out = sweep(tilt, ar, rotor_r)
        got = {s: v for s, v in out.items() if v[0] is not None}
        if len(got) < 2:
            continue
        checked += 1
        sigmas = sorted(got)
        margins = [got[s][0] for s in sigmas]
        assert all(b > a for a, b in zip(margins, margins[1:])), (
            f"{tilt} AR{ar}: hover-stall margin no longer rises with solidity "
            f"{dict(zip(sigmas, margins))}. More blade area must mean lower blade "
            "loading and later stall; if that reversed, the outer-loop sweep is now "
            "pushing the wrong way")
        if 0.10 in got and 0.11 in got:
            m10, w10 = got[0.10]
            m11, w11 = got[0.11]
            assert not (w10 < w11 and m10 > m11), (
                f"{tilt} AR{ar}: solidity 0.10 is now better on BOTH mass and margin. "
                "That was true on none of the six planforms measured, and it is the "
                "fact that made 0.10 a questionable default")
            if w11 <= w10 and m11 > m10:
                dominated += 1

    assert checked >= 3, f"only {checked} planforms gave a usable sweep"
    assert dominated >= 1, (
        "solidity 0.11 no longer dominates the 0.10 default on any sampled planform. It "
        "did on half of them -- if the blade or hover model has changed enough to undo "
        "that, re-run the trade before trusting the default")


def test_tip_speed_is_the_other_lever_the_optimiser_could_not_reach():
    """Same shape as solidity, same consequence, same fix.

    The reliability ceiling is entirely hover blade stall, and TWO inputs control that
    margin: blade solidity and rotor tip speed. Neither is in `DesignVars`, so the
    optimiser has never varied either. Both defaults turn out to be dominated.

    Measured 2026-08-29 on the FRONT2 re-optimised planform:

        v_tip   margin    MTOW      hover power
          110   0.0817   6.8051 kg     1348 W     <- the default
          120   0.2849   6.8187 kg     1301 W     3.5x margin, LESS power, +14 g
          130   0.4792   6.9515 kg     1345 W
        <=100    infeasible -- the rotor cannot hover this aircraft at all

    120 m/s beats 110 on hover power AND on stall margin for fourteen grams. A faster tip
    makes more thrust per unit blade area, so the blade sits further from stall and out
    of the high-Cl drag rise; the induced-power penalty of the higher disk speed has not
    caught up yet at this size.

    Both levers now ride the airfoil outer loop, off by default. The assertion is the
    relationship and the non-dominance of the default, not the numbers.
    """
    import dataclasses

    from tiltrotor import mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    base = DesignInputs(tilt=TiltConfig.FRONT2)
    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")

    got = {}
    for v_tip in (110.0, 120.0, 130.0):
        res = mission.evaluate(dv, dataclasses.replace(base, rotor_tip_speed_ms=v_tip))
        if res.feasible:
            margin = (res.prop_info or {}).get("hover_thrust_margin")
            if margin is not None:
                got[v_tip] = (margin, res.mtow_kg, res.hover_power_W)

    assert len(got) >= 2, f"too few feasible tip speeds: {got}"
    speeds = sorted(got)
    margins = [got[v][0] for v in speeds]
    assert all(b > a for a, b in zip(margins, margins[1:])), (
        f"hover-stall margin no longer rises with tip speed: {dict(zip(speeds, margins))}")

    if 110.0 in got and 120.0 in got:
        m110, w110, p110 = got[110.0]
        m120, w120, p120 = got[120.0]
        assert m120 > m110, "120 m/s must have the larger stall margin"
        assert p120 < p110, (
            f"120 m/s no longer hovers on less power ({p120:.0f} vs {p110:.0f} W). That "
            "was what made the 110 default dominated rather than merely conservative -- "
            "if the hover model has changed, re-run the trade")
        assert (w120 - w110) < 0.10, (
            f"the tip-speed step now costs {(w120 - w110) * 1000:.0f} g, against 14 g "
            "measured")

    # and the optimiser must be ABLE to reach it, even if it is off by default
    from tiltrotor.optimize import OptResult
    assert hasattr(OptResult, "__dataclass_fields__")
    assert "rotor_tip_speed_ms" in OptResult.__dataclass_fields__, (
        "the winning tip speed is no longer reported. It is an INPUT, not a DesignVar, "
        "so a caller holding only `design` cannot rebuild the aircraft without it")
    assert "rotor_solidity" in OptResult.__dataclass_fields__
    assert DesignInputs().rotor_tip_speed_candidates is None, (
        "the sweep is meant to be opt-in: turning it on multiplies the runtime by the "
        "number of candidates, so it should be a decision and not a surprise")


def test_the_solidity_and_tip_speed_outer_loops_actually_sweep():
    """Covers a path that otherwise only runs inside a 20-minute optimisation.

    Blade solidity and tip speed set the hover-stall margin, which is the entire
    reliability ceiling, and neither is a `DesignVar` -- so they were given the same
    outer loop the airfoil sweep uses. That loop is exercised only by real optimiser
    runs, which no test can afford, so the expensive part is stubbed and the PLUMBING is
    checked: the combinations, the winner's provenance, and backward compatibility.

    The stub matters as much as the assertions. Substituting `differential_evolution`
    lets the loop run in milliseconds while still calling the real objective, so a
    mistake in how the per-combination `DesignInputs` is rebuilt would still show up.
    """
    import numpy as np

    import tiltrotor.optimize as opt
    from tiltrotor.config import Bounds, DesignInputs, TiltConfig

    class _Out:
        def __init__(self, x, fun):
            self.x, self.fun = x, fun

    calls = []
    real_de = opt.differential_evolution

    def _fake_de(objective, bounds, **kw):
        x = np.array([lo for lo, _ in bounds], dtype=float)
        x[1], x[2], x[3], x[4], x[5] = 10.43, 0.47, 0.9, -1.0, 0.1507
        val = objective(x)
        calls.append(val)
        return _Out(x, val)

    base = dict(tilt=TiltConfig.FRONT2, bounds=Bounds(span_m=(2.0, 2.0)),
                airfoils=["clarky", "naca4412"])
    try:
        opt.differential_evolution = _fake_de

        swept = opt.optimize(DesignInputs(**base,
                                          rotor_solidity_candidates=(0.10, 0.12),
                                          rotor_tip_speed_candidates=(110.0, 120.0)),
                             budget="fast", seed=0)
        assert len(calls) == 8, (
            f"the outer loop ran {len(calls)} combinations, not 2 airfoils x 2 "
            "solidities x 2 tip speeds")
        assert len(swept.history) == 8
        assert len(swept.history[0]) == 4, (
            f"a swept history entry is {swept.history[0]!r}; it must carry the airfoil, "
            "the solidity and the tip speed, or the winner cannot be reproduced")
        assert swept.rotor_solidity in (0.10, 0.12)
        assert swept.rotor_tip_speed_ms in (110.0, 120.0)

        calls.clear()
        plain = opt.optimize(DesignInputs(**base), budget="fast", seed=0)
        assert len(calls) == 2, (
            "with no candidates the loop must run once per airfoil; anything else "
            "changes the runtime of every existing caller")
        assert len(plain.history[0]) == 2, (
            "the un-swept history shape changed; it is (airfoil, score) and callers "
            "outside this repo may unpack it")
        assert plain.rotor_solidity == DesignInputs().rotor_solidity
        assert plain.rotor_tip_speed_ms == DesignInputs().rotor_tip_speed_ms
    finally:
        opt.differential_evolution = real_de


def test_no_fourth_lift_slope_formula_appears():
    """Three formulas already compute the same wing's CL_alpha. Do not add a fourth.

    Measured 2026-08-29, for one wing at AR 10.43:

        flight._lift_slope        4.964   Helmbold, a0 = 2*pi*0.95   elevator/rudder/aileron
        gust._lift_curve_slope    5.179   Helmbold, a0 = 2*pi        gust load factor
        2*pi*AR/(AR+2)            5.272   lifting-line limit         tail sizing, neutral point

    A consistent ~6% spread from AR 5 to 21. All three are standard approximations and
    the most physical is `flight`'s -- real sections have a0 below 2*pi -- so the tool
    sizes its tail against a wing 6% stiffer in lift than the one its elevator check
    assumes. That direction is conservative, which is why it has survived.

    They are NOT unified here. Doing that means re-verifying tail sizing, the gust
    calibration and every control-surface margin -- a campaign, not a patch, and picking
    one silently is the move this session has spent its time undoing. What this test does
    is stop the count going up: a fourth implementation would make the inconsistency
    unmeasurable as well as unresolved.
    """
    import ast
    import io
    from pathlib import Path

    src_dir = Path(__file__).resolve().parent.parent / "src" / "tiltrotor"
    # a function is a lift-slope implementation if its name says so, or if its body
    # contains the lifting-line limit written out
    impls = []
    for path in sorted(src_dir.glob("*.py")):
        text = io.open(path, encoding="utf-8").read()
        try:
            tree = ast.parse(text)
        except SyntaxError:
            continue
        for node in ast.walk(tree):
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and \
                    ("lift_slope" in node.name or "lift_curve_slope" in node.name):
                impls.append(f"{path.name}:{node.name}")
    # plus the inline `2*pi*AR/(AR+2)` sites
    inline = []
    for path in sorted(src_dir.glob("*.py")):
        for lineno, line in enumerate(io.open(path, encoding="utf-8").read().splitlines(), 1):
            code = line.split("#", 1)[0]
            if "math.pi" in code and "/ (AR + 2" in code.replace("ar_half", "AR").replace(
                    "ar", "AR").replace("AR_half", "AR"):
                inline.append(f"{path.name}:{lineno}")

    named = {i for i in impls if not i.endswith(":aircraft_lift_slope")}
    assert len(named) == 2, (
        f"there are now {len(named)} named lift-slope functions ({sorted(named)}), not 2. "
        "A fourth way to compute the same wing's CL_alpha makes an already-unresolved 6% "
        "inconsistency unmeasurable too -- reuse one of the existing ones")
    assert 2 <= len(inline) <= 3, (
        f"the inline lifting-line form appears at {sorted(inline)}. It was at two sites "
        "(tail sizing and the neutral point) plus the tandem panel; more copies of a "
        "formula that already disagrees with two others is the wrong direction")


def test_the_tandem_fin_is_in_the_inertia_tensor_and_not_in_the_roll_axis():
    """Two errors in one line, and they pull opposite ways.

    `inertia_tensor` took its tail mass from `lay.tail`, which a tandem does not have,
    so the fin and boom -- 165 g at ~0.8 m from the CG, the longest arm on the aircraft
    -- contributed nothing to PITCH inertia. Measured, putting them in moves Iyy from
    0.109 to 0.159 and the short-period frequency from 24.0 to 19.5 rad/s.

    The same line also applied `m_tail * (0.3*b)^2` to the roll axis. That arm is a
    horizontal stabiliser's SPAN; a tandem's fin is one surface on the centreline and
    has no such span. Had the fin simply been dropped into the old expression it would
    have invented roll inertia the aircraft does not have -- so the roll arm is now zero
    when there is no horizontal tail.

    The monoplane must be untouched by either change.
    """
    from tiltrotor import flightdynamics as fd, layout, mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")

    def inertia(n_wings, add_tail=True):
        # sigma 0.12: at the 0.10 default the tandem WITH its fin no longer hovers once
        # the real wake overlap is charged (propulsion._wing_wake_overlap, 2026-08-29),
        # and an infeasible design's masses are not a thing to take moments of.
        import dataclasses
        inp = dataclasses.replace(
            DesignInputs(tilt=TiltConfig.FRONT2, n_wings=n_wings, add_tail=add_tail),
            rotor_solidity=0.12)
        res = mission.evaluate(dv, inp)
        assert res.feasible, f"n_wings={n_wings} add_tail={add_tail} does not close"
        return fd.inertia_tensor(dv, inp, res, layout.compute_layout(dv, inp, res))

    mono = inertia(1)
    fin = inertia(2)
    bare = inertia(2, add_tail=False)

    assert fin["Iyy_computed"] > bare["Iyy_computed"] * 1.2, (
        f"the tandem's pitch inertia is {fin['Iyy_computed']:.4f} with a fin and "
        f"{bare['Iyy_computed']:.4f} without. The fin sits further from the CG than "
        "anything else aboard; if it moves Iyy by nothing, its mass is not reaching the "
        "tensor")
    assert abs(mono["Iyy"] - 0.1477) < 0.02, (
        "the monoplane's pitch inertia moved; the tandem branch must not touch it")

    # roll: a centreline fin has no span, so adding it must NOT raise Ixx much
    assert fin["Ixx_computed"] < bare["Ixx_computed"] * 1.10, (
        f"the tandem's roll inertia jumped from {bare['Ixx_computed']:.4f} to "
        f"{fin['Ixx_computed']:.4f} when the fin was added. A single centreline surface "
        "has no roll arm -- this is the `0.3*b` horizontal-tail span being applied to a "
        "vertical fin")


def test_the_optimiser_does_not_pay_for_a_gradient_it_cannot_use():
    """The DE polish step was 2-6x the whole global search, for 0.0016% of objective.

    `differential_evolution(polish=True)` appends an L-BFGS-B refinement starting from
    the DE winner. Measured 2026-08-30 on the FRONT2 reference problem at
    popsize=5/maxiter=6: the global search spent 224 objective evaluations and the
    polish spent a further 455 -- twice the entire search -- to move the objective by
    0.0016% and MTOW by 0.1 g, and it did not converge, stopping on "TOTAL NO. OF F,G
    EVALUATIONS EXCEEDS LIMIT" with nit=6.

    That is structural, not a tuning miss. `_score` adds DISCRETE penalties (+2.0 disk
    loading, +2.0 CG balance, +3.0 transition, +3.0 divergence, +3.0 flutter, 1000.0
    infeasible), so the objective is a field of cliffs, and a finite-difference gradient
    taken across a cliff is not a gradient of anything.

    The cost is not academic: it is why the categorical outer loop (airfoil x solidity
    x tip speed) could not be swept -- 48 combinations at ~20 min each instead of ~3.
    So this test holds the budget rather than the flag: the optimiser may spend no more
    objective evaluations than the GLOBAL search it is configured for actually needs.
    Computing that budget here (rather than remembering 224) means the test still means
    something if popsize, maxiter or the variable count change.
    """
    import dataclasses
    from tiltrotor import optimize as opt
    from tiltrotor.config import Bounds, TiltConfig

    P, IT = 5, 6
    calls = [0]
    real_score = opt._score

    def counting_score(*a, **k):
        calls[0] += 1
        return real_score(*a, **k)

    inp = dataclasses.replace(
        DesignInputs(tilt=TiltConfig.FRONT2, n_wings=1,
                     bounds=Bounds(span_m=(2.0, 2.0))),
        airfoils=["naca4412"], rotor_solidity=0.11, rotor_tip_speed_ms=110.0)

    n_var = len(opt._bounds_vector(inp.bounds))
    # scipy seeds a Sobol population, which rounds UP to a power of two.
    pop_actual = 1 << max(0, (P * n_var - 1)).bit_length()
    de_budget = pop_actual * (IT + 1)          # generations = maxiter + 1

    opt.BUDGETS["_evalbudget_test"] = (P, IT)
    try:
        opt._score = counting_score
        r = opt.optimize(inp, budget="_evalbudget_test", seed=0)
    finally:
        opt._score = real_score
        opt.BUDGETS.pop("_evalbudget_test", None)

    assert r.result.feasible, r.result.reason
    assert calls[0] <= 1.5 * de_budget, (
        f"the optimiser spent {calls[0]} objective evaluations where its global search "
        f"needs at most {de_budget} ({pop_actual} individuals x {IT + 1} generations). "
        "That is the L-BFGS-B polish being paid for again -- it costs 2-6x the search "
        "and buys 0.0016% on an objective made of cliffs. If the penalties in `_score` "
        "have been made smooth, re-measure the trade before turning polish back on")
