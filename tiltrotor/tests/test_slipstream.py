"""Propeller slipstream over the wing and tail — sized, then judged.

The tool models the hover case (rotor wake pressing on the wing) and nothing in forward
flight, where the powered rotors sit AHEAD of the wing. This locks two conclusions, and
they are different kinds of conclusion:

* On the WING the effect is small and that is the answer. Lower CL (less induced drag)
  and a higher-q strip (more profile drag) nearly cancel; the net is under 1% of drag,
  far inside the 35% `drag_margin` already carried. Leaving it out is defensible — but
  as a measured statement, not an omission.
* On the TAIL the SIZE is not the point. A washed tail changes tail effectiveness and so
  the static margin, and the clearance on this layout is a couple of centimetres. It is
  checked so it cannot become true silently.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor import mission, slipstream
from tiltrotor.config import DesignInputs, DesignVars, TiltConfig


def _design():
    inp = DesignInputs(tilt=TiltConfig.FRONT2)
    radius = 0.12
    while radius <= 0.28 + 1e-9:
        dv = DesignVars(span_m=2.0, aspect_ratio=13.0, taper=0.5, sweep_deg=1.0,
                        twist_deg=-3.0, rotor_radius_m=round(radius, 4),
                        airfoil="naca4412")
        res = mission.evaluate(dv, inp)
        if res.feasible:
            return dv, inp, res
        radius += 0.005
    raise AssertionError("no flyable design to test slipstream on")


def test_slipstream_accelerates_and_contracts():
    dv, inp, res = _design()
    st = slipstream.slipstream_state(dv, inp, res)
    assert st["speed_ratio"] > 1.0, "a thrusting rotor must accelerate its wake"
    assert abs(st["contracted_radius_m"] - dv.rotor_radius_m / 2 ** 0.5) < 1e-9
    assert 0.0 < st["thrust_coefficient"] < 2.0


def test_the_wing_effect_is_small_and_that_is_the_finding():
    """Induced relief and profile penalty nearly cancel. Reported separately so the
    cancellation is visible rather than hidden inside one net number."""
    dv, inp, res = _design()
    w = slipstream.wing_effect(dv, inp, res)
    assert w["cl_change"] < 0.0, "a higher-q strip must let the aircraft trim at less CL"
    assert w["induced_drag_change"] < 0.0 < w["profile_drag_change"], (
        "the two must pull opposite ways; if they do not, the bookkeeping is wrong")
    assert abs(w["net_drag_change"]) < 0.05, (
        f"net slipstream drag {w['net_drag_change']:+.1%} is no longer small — it now "
        "deserves to be modelled in the drag build-up rather than measured and dismissed")
    assert w["negligible_vs_drag_margin"], (
        "the point of this check is that the effect is inside the drag margin already "
        "carried; if it is not, that reasoning has expired")


def test_the_washed_tail_is_measured_and_its_effect_is_stabilising():
    """The tail IS in the slipstream, and this pins what that does.

    This test used to assert the tail stayed clear "by about 17 mm per side". Both halves
    of that were wrong: it compared a tail sized WITHOUT the fuselage (321 cm2 against the
    real 380, so 19 mm short in semi-span) to a wake contracted by the HOVER formula
    R/sqrt(2) (107 mm against the forward-flight 148). Fixing either one alone already
    puts the tail in the wake.

    Measured now: the tail sits 847 mm behind the front disks, 28% of its span flies at
    1.166x dynamic pressure, eta_t goes 0.90 -> 0.942 and the neutral point moves 1.6 mm
    aft. The effect is STABILISING, which is why the tail is still sized power-off: the
    aircraft has to hold its margin in the glide, when the propwash is gone.
    """
    from tiltrotor.stability_buildup import buildup
    from tiltrotor.layout import compute_layout
    dv, inp, res = _design()
    t = slipstream.tail_in_slipstream(dv, inp, res)
    assert t["tail_span_m"] > 0
    assert t["washed"], "the tail left the wake — re-derive, do not just flip this"
    assert 0.05 < t["overlap_fraction_of_tail"] < 0.9, t["overlap_fraction_of_tail"]

    # propwash RAISES tail effectiveness; anything else means a sign error upstream
    assert t["eta_t_powered"] > t["eta_t_clean"], (
        f"propwash lowered eta_t: {t['eta_t_powered']:.4f} vs {t['eta_t_clean']:.4f}")

    lay = compute_layout(dv, inp, res)
    np_clean = buildup(dv, lay, eta_t=t["eta_t_clean"])["np_mac"]
    np_pwr = buildup(dv, lay, eta_t=t["eta_t_powered"])["np_mac"]
    assert np_pwr > np_clean, "a more effective tail must move the neutral point AFT"
    shift_mm = (np_pwr - np_clean) * dv.mean_chord_m * 1000
    assert 0.2 < shift_mm < 15.0, (
        f"powered neutral-point shift {shift_mm:.2f} mm is outside the range this "
        "module claims is small enough to report rather than design to")


def test_the_wake_reduces_to_the_hover_contraction_at_zero_speed():
    """`CONTRACTION = 1/sqrt(2)` is the HOVER far-wake ratio and was being used in cruise.

    The forward-flight radius comes from the same continuity relation, so the hover
    constant has to fall out of it as V -> 0. That limit is the check that the
    replacement is the same physics and not a new guess. In cruise the two differ by 28%,
    which is the size of the error being removed.
    """
    import math
    dv, inp, res = _design()
    far = slipstream.wake_at(dv, inp, res, 50.0)
    R = dv.rotor_radius_m
    V = inp.mission.cruise_speed_ms
    Tc = slipstream.slipstream_state(dv, inp, res)["thrust_coefficient"]

    # far field: q ratio -> 1 + Tc exactly
    assert abs(far["dynamic_pressure_ratio"] - (1.0 + Tc)) < 1e-6

    # at the disk: radius R, induced velocity half the far-wake value
    disk = slipstream.wake_at(dv, inp, res, 0.0)
    assert abs(disk["radius_m"] - R) < 1e-9
    assert abs(disk["induced_local_ms"] - 0.5 * far["induced_far_ms"]) < 1e-9

    # V -> 0 is the hover limit: r_far/R -> 1/sqrt(2)
    w_far = V * (math.sqrt(1.0 + Tc) - 1.0)
    for v_small in (1e-3, 1e-4):
        ratio = math.sqrt((v_small + 0.5 * w_far) / (v_small + w_far))
        assert abs(ratio - slipstream.CONTRACTION) < 1e-3, ratio

    # and in cruise it is emphatically NOT the hover value
    assert far["radius_m"] > 1.25 * R * slipstream.CONTRACTION


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")


def test_the_wake_is_centred_where_the_propelling_disk_actually_is():
    """LIFT_CRUISE propels with a nose prop; this module was written for boom rotors.

    Measured 2026-09-02 before the fix: the wake was placed in two annuli at
    y = 0.19-0.45 m (the boom stations) and 21% of the tail was called washed --
    on an aircraft whose only turning propeller sits on the centreline. A nose
    prop's wake lands on the tail ROOT and cannot be missed; the outboard tips are
    the part that stays clean. Same aeroplane, wake on the wrong side of the tail.

    The radius was wrong too: the lift rotor's (0.135 m) instead of the cruise
    prop's (0.127 m), for a disk the lift rotor is not.
    """
    import dataclasses
    from tiltrotor.config import TiltConfig

    dv = DesignVars(span_m=2.0, aspect_ratio=11.58, taper=0.428, sweep_deg=1.8,
                    twist_deg=-4.56, rotor_radius_m=0.1354, airfoil="naca4412")
    _b = DesignInputs(tilt=TiltConfig.LIFT_CRUISE, n_wings=1)
    inp = dataclasses.replace(_b, rotor_solidity=0.0891, rotor_tip_speed_ms=133.9,
                              motor_shear_stress_Pa=8.38e3,
                              mission=dataclasses.replace(_b.mission, payload_kg=1.0))
    res = mission.evaluate(dv, inp)
    assert res.feasible, res.reason

    g = slipstream.disk_geometry(dv, inp, res)
    assert g["n_disks"] == 1 and g["y_centres_m"] == [0.0], (
        f"the propelling disk is at {g['y_centres_m']} -- a nose tractor is on the "
        "centreline")
    assert abs(g["radius_m"] - inp.cruise_prop_radius_m) < 1e-9, (
        f"wake radius {g['radius_m']:.4f} m is not the cruise prop's "
        f"{inp.cruise_prop_radius_m:.4f} m -- the lift rotor is not what is turning")

    t = slipstream.tail_in_slipstream(dv, inp, res)
    assert t["slipstream_inner_y_m"] == 0.0, (
        "a centreline wake starts at the tail root, not at an inboard annulus edge")
    assert t["overlap_fraction_of_tail"] > 0.35, (
        f"only {t['overlap_fraction_of_tail']:.1%} of the tail is washed by a wake "
        "centred on it; that is the boom-mounted geometry answering again")

    # FRONT2 keeps the annulus: its disks are out on the booms
    f2 = dataclasses.replace(inp, tilt=TiltConfig.FRONT2)
    g2 = slipstream.disk_geometry(dv, f2, mission.evaluate(dv, f2))
    assert max(abs(y) for y in g2["y_centres_m"]) > 0.1, "FRONT2 lost its boom stations"


def test_the_two_propeller_stability_effects_are_both_reported_and_oppose():
    """Reporting only the flattering one would be the optimism this repo exists to remove.

    A tractor prop RAISES tail effectiveness (its wake washes the tail) and LOWERS the
    neutral point (normal force on the disk, ahead of the CG). Measured on the
    confirmed aircraft: -4.42% MAC from the disk against +4.32% from the wash, netting
    -0.10% -- the power-on margin is 0.1490 against the 0.1500 it is sized to.

    The near-cancellation has a reason (both terms grow with disk area and arm), but it
    is far tighter than either term's accuracy, so what is locked here is the MECHANISM:
    both present, opposite in sign, and the same order. A version that reports only the
    gain would pass a test written around the net.
    """
    import dataclasses
    from tiltrotor.config import TiltConfig

    dv = DesignVars(span_m=2.0, aspect_ratio=11.58, taper=0.428, sweep_deg=1.8,
                    twist_deg=-4.56, rotor_radius_m=0.1354, airfoil="naca4412")
    _b = DesignInputs(tilt=TiltConfig.LIFT_CRUISE, n_wings=1)
    inp = dataclasses.replace(_b, rotor_solidity=0.0891, rotor_tip_speed_ms=133.9,
                              motor_shear_stress_Pa=8.38e3,
                              mission=dataclasses.replace(_b.mission, payload_kg=1.0))
    res = mission.evaluate(dv, inp)
    assert res.feasible, res.reason

    d = slipstream.power_on_stability(dv, inp, res)
    prop, wash = d["prop_normal_force_shift_mac"], d["slipstream_tail_shift_mac"]
    assert prop < 0, "the prop-plane normal force must move the neutral point FORWARD"
    assert wash > 0, "propwash on the tail must move it AFT"
    ratio = abs(prop) / abs(wash) if wash else float("inf")
    assert 0.4 < ratio < 2.5, (
        f"the two effects are {abs(prop):.4f} and {abs(wash):.4f} MAC -- no longer the "
        "same order, so the cancellation that makes the power-on margin safe has gone")
    assert abs(d["net_power_on_shift_mac"]) < 0.05, (
        f"net power-on shift {d['net_power_on_shift_mac']:+.4f} MAC would move the "
        "static margin by a third of itself; that is a design question, not a report")
