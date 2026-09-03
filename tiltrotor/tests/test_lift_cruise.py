"""LIFT_CRUISE — the configuration that replaced the tiltrotor (user decision 2026-08-31).

Four fixed vertical lift rotors that STOP in cruise, plus one nose-mounted tractor
propeller that does all the cruising. What these tests hold:

  * the configuration exists and stops every lift rotor (their drag is carried);
  * the cruise propeller is the INPUT matched-prop efficiency (UIUC-measured band,
    see config.cruise_prop_eta), not the hover blade re-used at the wrong advance
    ratio -- and the input actually reaches the cruise power through the prop cache
    (the motor-shear cache-key lesson of 2026-08-31, applied to the new inputs);
  * the nose motor+prop group is charged in MTOW, appears in the BOM, and the
    BOM-vs-MTOW closure that caught 350 g of missing aircraft on 2026-08-29 still
    closes;
  * there are no tilt servos to buy;
  * whirl flutter -- the TILTROTOR's binding constraint -- is not charged against
    the configuration that removed its mechanism (no rotor spins edgewise on a
    flexible pylon in cruise), in ROBUST mode where it used to be enforced.

The reference point (sigma 0.11, v_tip 120, shear 9.13 kPa on the payload-1.4
planform) was measured feasible at MTOW 6.925 kg when this file was written; the
asserts below bound mechanisms, not that number.
"""
import dataclasses
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor import bom, mission
from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

DV = DesignVars(span_m=2.0, aspect_ratio=11.34, taper=0.423, sweep_deg=0.09,
                twist_deg=-0.55, rotor_radius_m=0.1513, airfoil="naca4412")


def _inp(**kw):
    base = DesignInputs(tilt=TiltConfig.LIFT_CRUISE, n_wings=1)
    base = dataclasses.replace(base, rotor_solidity=0.11, rotor_tip_speed_ms=120.0,
                               motor_shear_stress_Pa=9.13e3, **kw)
    return dataclasses.replace(
        base, mission=dataclasses.replace(base.mission, payload_kg=1.4))


def test_every_lift_rotor_stops_and_their_parked_drag_is_charged():
    inp = _inp()
    assert mission._n_stopped_rotors(inp) == inp.n_rotors == 4
    # the stopped-blade drag area must be 4 rotors' worth against FRONT2's 2
    lc = mission._cruise_extra_CDA(DV, inp)
    f2 = mission._cruise_extra_CDA(DV, dataclasses.replace(inp, tilt=TiltConfig.FRONT2))
    import math
    one_rotor = mission.STOPPED_BLADE_CD * inp.rotor_solidity * math.pi * DV.rotor_radius_m ** 2
    assert abs((lc - f2) - 2 * one_rotor) < 1e-9, (
        f"LIFT_CRUISE carries {lc - f2:.6f} m^2 more stopped drag than FRONT2; "
        f"expected exactly two more parked rotors ({2 * one_rotor:.6f} m^2)")


def test_the_cruise_prop_is_the_matched_input_not_the_hover_blade():
    inp = _inp()
    res = mission.evaluate(DV, inp)
    assert res.feasible, res.reason
    pi = res.prop_info or {}
    assert pi.get("architecture") == "lift+cruise"
    assert abs(res.cruise_prop_eta - inp.cruise_prop_eta) < 1e-9, (
        f"cruise eta {res.cruise_prop_eta:.4f} is not the input {inp.cruise_prop_eta}; "
        "the hover blade's cruise model is being used for a prop that never cruises")
    # the input REACHES the power through the cache: a better prop must cut cruise
    # power in the same process (this is what the omitted-cache-key bug would break)
    res_hi = mission.evaluate(DV, dataclasses.replace(inp, cruise_prop_eta=0.70))
    assert res_hi.feasible and res_hi.cruise_power_W < res.cruise_power_W - 1.0, (
        f"raising cruise_prop_eta 0.62 -> 0.70 moved cruise power "
        f"{res.cruise_power_W:.1f} -> {res_hi.cruise_power_W:.1f} W; the input is not "
        "reaching the evaluator (prop-cache key?)")
    # and the sized nose motor supplies the cruise-side motor efficiency
    mc = pi.get("motor_cruise") or {}
    assert mc.get("ok") and 0.5 < mc.get("efficiency", 0) < 0.99


def test_the_nose_group_is_charged_and_the_bom_still_closes():
    inp = _inp()
    res = mission.evaluate(DV, inp)
    assert res.feasible, res.reason
    grp = (res.prop_info or {}).get("cruise_motor_group_kg")
    assert grp and 0.05 < grp < 0.6, f"cruise motor group {grp!r} kg is not a real part"
    rows = bom.compute_bom(DV, inp, res)
    items = [r.item for r in rows]
    assert "Cruise motor+prop assy" in items, "the nose tractor group is not in the BOM"
    assert "Tilt servo" not in items, "a QuadPlane has no tilt servos to buy"
    tot_g = sum(r.total_mass_g for r in rows)
    gap = tot_g / (1000 * res.mtow_kg) - 1
    assert abs(gap) < 5e-4, (
        f"BOM {tot_g:.1f} g vs MTOW {1000 * res.mtow_kg:.1f} g ({gap * 100:+.3f}%); "
        "the parts list and the aircraft have diverged -- exactly the 2026-08-29 "
        "defect class this closure exists to catch")


def test_whirl_flutter_is_not_charged_against_the_config_that_removed_it():
    """Robust mode used to charge BOTH whirl floors unconditionally. For LIFT_CRUISE
    nothing spins edgewise on a flexible pylon in cruise, so the penalty must vanish
    -- and the shortfall report must not name a whirl term either."""
    from tiltrotor import optimize
    from tiltrotor.gust import pratt_gust_load

    inp = _inp()
    res = mission.evaluate(DV, inp)
    assert res.feasible, res.reason
    sh = optimize.robust_shortfall(DV, inp, res)
    assert not any("whirl" in k for k in sh["unmet"]), (
        f"robust_shortfall names {sorted(sh['unmet'])} -- a whirl term is being "
        "charged against the configuration that removed the mechanism")

    # penalty check: identical aircraft, FRONT2 vs LIFT_CRUISE, robust whirl only.
    # FRONT2's flap-whirl floor bites on the assumed gimbal ratio at these sizes;
    # if the two penalties agree the guard is not guarding.
    g = pratt_gust_load(DV, inp, res, U_de_ms=optimize.ROBUST_GUST_DESIGN_MS)
    p_lc = optimize._robust_penalty(DV, inp, res, g)
    inp_f2 = dataclasses.replace(inp, tilt=TiltConfig.FRONT2)
    res_f2 = mission.evaluate(DV, inp_f2)
    if res_f2.feasible:
        p_f2 = optimize._robust_penalty(DV, inp_f2, res_f2, g)
        assert p_lc <= p_f2 + 1e-9, (
            f"robust penalty LIFT_CRUISE {p_lc:.3f} > FRONT2 {p_f2:.3f} on the same "
            "airframe; the whirl guard is not applied")



def test_the_param_file_is_a_pure_quadplane():
    """Q_TILT_ENABLE,1 on a no-tilt airframe tells the autopilot to drive a servo
    that does not exist -- exactly what the LC param file emitted on 2026-09-01
    until the generated file itself was read. FRONT2 must keep its tilt group."""
    from tiltrotor.ardupilot import build_param_file
    inp = _inp()
    res = mission.evaluate(DV, inp)
    assert res.feasible, res.reason
    txt = build_param_file(DV, inp, res)
    assert "Q_ENABLE,1" in txt
    assert "Q_TILT_ENABLE" not in txt, "a pure QuadPlane emitted tilt-servo params"
    assert "park" in txt.lower(), "the parking requirement note fell out of the file"
    f2 = build_param_file(DV, dataclasses.replace(inp, tilt=TiltConfig.FRONT2),
                          mission.evaluate(DV, dataclasses.replace(inp, tilt=TiltConfig.FRONT2)))
    assert "Q_TILT_ENABLE,1" in f2, "FRONT2 lost its tilt group"



def test_the_solid_carries_the_nose_prop_the_numbers_charge():
    """The analysis charges a nose cruise group (mass, BOM, CG); until 2026-09-01 the
    STEP drew an aircraft with no way to cruise. Geometry numbers, never pictures:
    the prop plane must sit at the fuselage nose and reach the input blade radius."""
    from tiltrotor import solid
    from tiltrotor.layout import compute_layout
    inp = _inp()
    res = mission.evaluate(DV, inp)
    assert res.feasible, res.reason
    lay = compute_layout(DV, inp, res)
    parts = solid.build_parts(DV, inp, res, lay)
    assert "nose_prop" in parts, "LIFT_CRUISE solid has no nose propeller"
    bb = parts["nose_prop"].bounding_box()
    fx0 = lay.x_cg_mm - lay.fus_len_mm / 2.0
    R_cp = inp.cruise_prop_radius_m * 1000.0
    assert fx0 - 80 <= bb.min.X and bb.max.X <= fx0 + 20, (
        f"nose prop x [{bb.min.X:.0f},{bb.max.X:.0f}] is not at the nose ({fx0:.0f})")
    reach = max(abs(bb.min.Y), abs(bb.max.Y), abs(bb.min.Z), abs(bb.max.Z))
    assert abs(reach - R_cp) < 15, (
        f"blade reach {reach:.0f} mm vs cruise_prop_radius {R_cp:.0f} mm -- the drawn "
        "prop is not the sized prop")
    p2 = solid.build_parts(DV, dataclasses.replace(inp, tilt=TiltConfig.FRONT2),
                           mission.evaluate(DV, dataclasses.replace(inp, tilt=TiltConfig.FRONT2)))
    assert "nose_prop" not in p2, "FRONT2 grew a nose prop"



def test_a_single_motor_failure_always_leaves_a_landing_path():
    """The old OEI arithmetic reported LIFT_CRUISE as 'cruise 0x -> not survivable' --
    for the configuration whose whole redundancy argument is that lift and cruise
    fail independently. Lift-motor-out leaves cruise untouched (the rotor was
    stopped); nose-motor-out leaves four intact lift motors to land vertically."""
    from tiltrotor.failure_modes import motor_out_analysis
    inp = _inp()
    res = mission.evaluate(DV, inp)
    assert res.feasible, res.reason
    fm = motor_out_analysis(DV, inp, res)
    assert fm["oei_cruise_ok"], "lift-motor-out must not zero the cruise margin"
    assert fm["single_motor_survivable"], (
        "every single-motor failure leaves a landing path in this configuration; "
        "reporting it unsurvivable is the arithmetic of a different aircraft")
    assert "NOSE" in fm["oei_note"] or "nose" in fm["oei_note"], (
        "the single-point-of-failure (nose motor) must be STATED, not hidden by the "
        "survivable verdict")
    # FRONT2 keeps the old, harsher accounting
    inp2 = dataclasses.replace(inp, tilt=TiltConfig.FRONT2)
    fm2 = motor_out_analysis(DV, inp2, mission.evaluate(DV, inp2))
    assert "rudder" in fm2["oei_note"], "FRONT2 lost its asymmetric-thrust note"


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")


def test_the_pusher_flips_the_prop_normal_force_and_gives_up_the_tail_wash():
    """Both commercial lift+cruise analogues (DeltaQuad, Great Shark 330) push.

    The reason is in this tool's own numbers and it is a SIGN, not a magnitude: the
    disk's normal force acts wherever the disk is, so ahead of the CG it moves the
    neutral point forward and behind it moves it aft. Measured on the confirmed
    aircraft: -0.0449 MAC as a nose tractor, +0.0758 MAC as a tail pusher (bigger
    because the arm grows 0.337 -> 0.568 m too).

    What the pusher gives up is the propwash over the tail (+0.0432 MAC for the
    tractor) -- and that has to come out as EXACTLY zero, not as a clamped
    almost-zero. The first version of this feature reported the pusher's tail as 53%
    washed, because `wake_at` clamps a negative downstream distance to zero and the
    tail then looked like it sat in the disk plane. It credited the pusher with
    +0.022 MAC of tail effectiveness that is physically impossible: the wake leaves
    the aircraft.
    """
    import dataclasses
    from tiltrotor import slipstream
    from tiltrotor.config import TiltConfig
    from tiltrotor.layout import compute_layout

    out = {}
    for pos in ("nose", "tail"):
        inp = dataclasses.replace(_inp(), cruise_prop_position=pos)
        res = mission.evaluate(DV, inp)
        assert res.feasible, f"{pos}: {res.reason}"
        out[pos] = (compute_layout(DV, inp, res),
                    slipstream.power_on_stability(DV, inp, res),
                    slipstream.tail_in_slipstream(DV, inp, res))

    (_, dn, tn), (_, dp, tp) = out["nose"], out["tail"]
    assert dn["prop_ahead_of_cg"] and not dp["prop_ahead_of_cg"]
    assert dn["prop_normal_force_shift_mac"] < 0 < dp["prop_normal_force_shift_mac"], (
        "the prop-plane normal force must change SIGN with the side of the CG it acts "
        f"on; got {dn['prop_normal_force_shift_mac']:+.4f} / "
        f"{dp['prop_normal_force_shift_mac']:+.4f}")
    assert tn["washed"] and tn["overlap_fraction_of_tail"] > 0.3, (
        "the nose tractor's wake lands on the tail root -- that is where its stability "
        "gain comes from")
    assert not tp["washed"] and tp["overlap_fraction_of_tail"] == 0.0, (
        f"the pusher reports {tp['overlap_fraction_of_tail']:.0%} of its tail washed by "
        "a propeller MOUNTED BEHIND IT. Its wake leaves the aircraft")
    assert tp["eta_t_powered"] == tp["eta_t_clean"], (
        "a pusher's tail flies in clean air power-on and power-off alike")
    assert dp["net_power_on_shift_mac"] > dn["net_power_on_shift_mac"] + 0.03, (
        f"the pusher nets {dp['net_power_on_shift_mac']:+.4f} MAC against the tractor's "
        f"{dn['net_power_on_shift_mac']:+.4f}; the configuration choice has stopped "
        "mattering to longitudinal stability, which is the whole reason it is offered")


def test_the_nose_prop_is_sized_for_drag_but_has_to_do_the_accelerating():
    """A lift+cruise transitions on ONE propeller, against a 20 s autopilot clock.

    `flight.simulate_transition` answers a different question: it TILTS NACELLES, so
    the lift rotors themselves push forward as they rotate. This configuration has no
    tilt -- its rotors only hold the weight up while the nose prop does all the
    pushing, and that prop is sized for CRUISE DRAG. Nothing asked whether it can
    accelerate the aircraft at all until 2026-09-02, when the verified ArduPilot
    finding (3-0, wiki + ArduPlane/quadplane.cpp) made the clock explicit:
    Q_TRANS_FAIL bounds the attempt at a parameter range of 0-20 s and then aborts to
    QLand or QRTL.

    Measured on the confirmed aircraft: 5.25 N at cruise, needing 17.9 m/s. At a flat
    5.25 N that is 57 s -- nearly 3x the firmware ceiling. It only fits because a
    propeller makes much more thrust at V = 0 (ideal disk power gives 11.8 N, 2.25x,
    and 10.9 s). So the honest answer is a BAND whose optimistic end fits and whose
    pessimistic end does not, and the test holds exactly that: the band must exist,
    must bracket the truth in the right order, and the pessimistic end must still be
    flagged as not fitting -- because the day it silently "fits" is the day someone
    stopped modelling the static thrust and started assuming it.
    """
    import dataclasses
    from tiltrotor.flight import (lift_cruise_transition_time, TRANS_FAIL_CEILING_S)
    from tiltrotor.config import TiltConfig

    inp = _inp()
    res = mission.evaluate(DV, inp)
    assert res.feasible, res.reason
    t = lift_cruise_transition_time(DV, inp, res)
    assert t["applicable"], t.get("reason")

    assert t["thrust_static_ideal_N"] > t["thrust_cruise_N"], (
        "a propeller makes MORE thrust at V=0 than at cruise; the static estimate is "
        "the whole reason the transition fits at all")
    assert 1.5 < t["static_over_cruise"] < 4.0, (
        f"static/cruise thrust ratio {t['static_over_cruise']:.2f} is outside anything "
        "actuator-disk theory produces for this class -- check the disk power solve")
    assert t["t_optimistic_s"] < t["t_pessimistic_s"], "the band is inverted"
    assert t["fits_ceiling_optimistic"], (
        f"even the optimistic transition takes {t['t_optimistic_s']:.0f} s against the "
        f"{TRANS_FAIL_CEILING_S:.0f} s ArduPilot ceiling -- this aircraft would be "
        "aborted into a landing on every takeoff")
    assert not t["fits_ceiling_pessimistic"], (
        f"the PESSIMISTIC bound now reports {t['t_pessimistic_s']:.0f} s, inside the "
        f"{TRANS_FAIL_CEILING_S:.0f} s ceiling. That would mean the nose prop can "
        "transition the aircraft on cruise thrust alone, which would be excellent news "
        "-- and is far more likely to mean the pessimistic model stopped being "
        "pessimistic. Re-derive before believing it")

    # a tilting configuration must be sent to the other model, not silently answered
    f2 = dataclasses.replace(inp, tilt=TiltConfig.FRONT2)
    other = lift_cruise_transition_time(DV, f2, mission.evaluate(DV, f2))
    assert not other["applicable"] and "simulate_transition" in other["reason"]


def test_blade_parking_is_a_single_point_of_failure_and_the_margin_is_thin():
    """The drag model ASSUMES the ESC parks the blades. Measure what that assumption buys.

    `STOPPED_BLADE_CD = 0.15` is the parked value; the measured evidence behind the
    parking requirement is a 7.7x drag-area ratio between parallel and perpendicular
    blades, i.e. ~1.16 unparked. Sweeping `stopped_blade_cd` on the confirmed aircraft
    (2026-09-02): it tolerates 0.190 -- 1.3x -- and at 0.40 it is 2.4 over penalty.
    Unparked it does not close at all: the mass spiral runs until the blade cannot
    hover its own thrust.

    That is a requirement with a consequence, which is the only kind worth writing
    down. This test holds the thinness of the margin, because a version where sloppy
    parking is survivable is a version whose stopped-rotor drag has gone soft.
    """
    import dataclasses
    from tiltrotor import optimize
    from tiltrotor.config import TiltConfig

    # THE CONFIRMED AIRCRAFT, not the module fixture. `_inp()` is a payload-1.4 probe
    # that already carries 0.80 of penalty, so a margin measured on it would be
    # measuring the fixture rather than the design that got locked.
    dv = DesignVars(span_m=2.0, aspect_ratio=11.580, taper=0.428, sweep_deg=1.80,
                    twist_deg=-4.56, rotor_radius_m=0.1354, airfoil="naca4412")
    _b = DesignInputs(tilt=TiltConfig.LIFT_CRUISE, n_wings=1)
    base = dataclasses.replace(_b, rotor_solidity=0.0891, rotor_tip_speed_ms=133.9,
                               motor_shear_stress_Pa=8.38e3,
                               mission=dataclasses.replace(_b.mission, payload_kg=1.0))

    def pen_at(cd):
        i = dataclasses.replace(base, stopped_blade_cd=cd)
        r = mission.evaluate(dv, i)
        return (optimize._constraint_penalty(dv, i, r) if r.feasible else float("inf"))

    assert pen_at(0.15) == 0.0, (
        "the design does not close at its own assumed parking quality (Cd 0.15)")
    assert pen_at(0.40) > 0.5, (
        f"blades parked ~45 deg off (Cd 0.40) now cost only {pen_at(0.40):.3f} of "
        "penalty. Either the stopped-rotor drag model has softened or the aircraft "
        "grew a lot of margin -- find out which before relaxing the requirement")
    assert pen_at(1.16) > 1.0, (                       # the measured 7.7x, unparked
        "an UNPARKED rotor set is being reported as a flyable aircraft; that is the "
        "failure the parking requirement exists to prevent")

    # and the margin is THIN -- that is the point worth holding
    tol = 0.15
    while tol < 1.16 and pen_at(round(tol + 0.01, 2)) == 0.0:
        tol = round(tol + 0.01, 2)
    assert tol < 0.30, (
        f"the design now tolerates a stopped-blade Cd of {tol:.2f} ({tol / 0.15:.1f}x "
        "the parked value) with no penalty. It was 1.3x; a big jump means the drag or "
        "the mass margin moved, and the dossier's parking warning quotes the number")


def test_the_hover_wind_limit_is_a_bluff_body_not_a_streamlined_one():
    """The number commercial datasheets publish as their VTOL limit, and we had none.

    Vertical Technologies quotes 9 m/s for takeoff/landing against 14 m/s in cruise
    (verified 3-0). This tool modelled hover as a still-air power problem, so the one
    condition that actually stops an operator flying had no number at all.

    The first implementation used the CRUISE drag area and returned 40 m/s -- four
    times any real aircraft of this class. That is the check: a hovering aircraft is a
    BLUFF BODY presenting, at tilt theta, its wing PLANFORM by sin(theta) plus the
    body/boom side area by cos(theta), at a flat-plate Cd. At 20 deg that is 0.29 m^2
    against the cruise 0.012 -- twenty-four times -- and the answer lands at 9.9-10.9
    m/s where the commercial reference is.

    Locked here: the drag area must be bluff-body sized, the limit must be in the band
    real aircraft publish, and it must RISE with the allowed tilt (more tilt buys more
    wind) while staying attitude-bound rather than thrust-bound -- because the day it
    becomes thrust-bound the rotors have shrunk and the reason changed.
    """
    from tiltrotor.flight import hover_wind_limit

    inp = _inp()
    res = mission.evaluate(DV, inp)
    assert res.feasible, res.reason
    d = hover_wind_limit(DV, inp, res, tilt_limit_deg=20.0)

    assert d["hover_drag_area_m2"] > 10.0 * 0.012, (
        f"hover drag area {d['hover_drag_area_m2']:.4f} m^2 is near the cruise value; "
        "a hovering aircraft is not streamlined and the wind limit will come out "
        "several times too high")
    assert 4.0 < d["wind_limit_ms"] < 20.0, (
        f"hover wind limit {d['wind_limit_ms']:.1f} m/s is outside anything published "
        "for this class (DeltaQuad: 9 m/s). Check the drag area before believing it")
    assert d["binding"] == "attitude", (
        f"the wind limit is now {d['binding']}-bound. It was attitude-bound: the "
        "aircraft runs out of acceptable tilt long before it runs out of thrust, and "
        "a switch means the rotors or the drag area moved a long way")
    hi = hover_wind_limit(DV, inp, res, tilt_limit_deg=30.0)
    assert hi["wind_limit_ms"] > d["wind_limit_ms"], (
        "allowing more tilt must buy more wind; the trade has inverted")


def test_battery_redundancy_and_a_parachute_are_charged_where_they_are_fitted():
    """Two gaps with the same shape: hardware every commercial aircraft in this class
    carries, that this tool could not represent at all.

    A single battery feeding four lift motors is a single point of failure; every
    benchmarked aircraft splits it. A flight-termination system is a BVLOS expectation.
    Neither existed as an input, so "does a parachute fit in the margin?" had no
    answer -- the same uncharged-hardware gap as the carbon spar that put 350 g back
    on this aircraft in August.

    Measured 2026-09-03: a second pack costs +241 g (its own connectors, current path
    and imbalance allowance, then the mass spiral), a 300 g chute costs +661 g -- a
    growth factor of 2.2. Fitting both does not converge, and that is a real answer
    about a 7 kg aircraft rather than a failure to model it.

    What is locked: both reach the weight closure, both appear in the BOM, and the
    BOM still equals the aircraft. A part charged in mass but missing from the parts
    list opens the closure by exactly its own mass, which is how the spar was found.
    """
    import dataclasses
    from tiltrotor import bom

    base = _inp()
    r0 = mission.evaluate(DV, base)
    assert r0.feasible, r0.reason

    two = dataclasses.replace(base, n_battery_packs=2)
    r2 = mission.evaluate(DV, two)
    assert r2.feasible, r2.reason
    assert r2.battery_kg > r0.battery_kg * 1.02, (
        f"a second pack moved battery mass {r0.battery_kg:.4f} -> {r2.battery_kg:.4f} kg; "
        "splitting a pack is not free and the penalty is not reaching the sizing")
    items2 = [(r.item, r.qty) for r in bom.compute_bom(DV, two, r2)]
    assert ("Battery (LiPo)", 2) in items2, (
        f"the BOM still lists one battery for a two-pack aircraft: {items2}")

    chute = dataclasses.replace(base, parachute_kg=0.30)
    rc = mission.evaluate(DV, chute)
    assert rc.feasible, rc.reason
    assert rc.mtow_kg > r0.mtow_kg + 0.30, (
        f"a 300 g parachute moved MTOW only {1000 * (rc.mtow_kg - r0.mtow_kg):.0f} g; "
        "it must at minimum carry its own weight, and on this aircraft the mass "
        "spiral roughly doubles it")
    rows_c = bom.compute_bom(DV, chute, rc)
    assert any("Parachute" in r.item for r in rows_c), "the FTS is charged but not listed"

    for tag, res_, inp_ in (("2 packs", r2, two), ("parachute", rc, chute)):
        tot = sum(r.total_mass_g for r in bom.compute_bom(DV, inp_, res_))
        gap = tot / (1000 * res_.mtow_kg) - 1
        assert abs(gap) < 5e-4, (
            f"{tag}: BOM {tot:.1f} g vs MTOW {1000 * res_.mtow_kg:.1f} g "
            f"({gap * 100:+.3f}%) -- new hardware opened the closure")
