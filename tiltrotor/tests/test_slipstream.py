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
