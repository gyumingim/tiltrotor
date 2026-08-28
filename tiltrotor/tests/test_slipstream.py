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


def test_the_tail_stays_clear_of_the_slipstream():
    """A washed tail changes STABILITY, not drag, and the clearance here is thin
    (about 17 mm per side on the reference design). If a design change puts the tail in
    the wake, tail effectiveness and the static margin need re-deriving — this test is
    what makes that visible instead of silent."""
    dv, inp, res = _design()
    t = slipstream.tail_in_slipstream(dv, inp, res)
    assert t["tail_span_m"] > 0
    assert not t["washed"], (
        f"the horizontal tail now sits inside the rotor slipstream (overlap "
        f"{t['overlap_m'] * 1000:.0f} mm per side). Tail effectiveness and the static "
        "margin are computed in clean air and would need re-deriving.")
    assert t["clearance_m"] > 0


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
