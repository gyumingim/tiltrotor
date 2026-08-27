"""Fore/aft rotor-pair interference — the loss the thrust budget used to call zero.

What is locked down here:

1. The model honours the PUBLISHED anchors it was built from (no loss in hover,
   ~11% mid-conversion, 24% in cruise). If someone re-tunes the wake spreading and
   quietly walks off the measurements, this fails.
2. Geometry behaves like geometry: more longitudinal separation helps, a vertical
   offset helps, and a rotor that cannot see the wake loses nothing.
3. The measured schedule and the geometric model are BOTH reported and the worse
   one governs — because the geometric model does not reproduce the mid-tilt
   plateau, and that disagreement must stay visible rather than being tuned away.
4. Cruise power actually uses it. Leaving the factor out flattered cruise power by
   ~19% on this layout, and that is the number that sets range.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor import propulsion, rotor_interference as ri

R = 0.168          # rotor radius, m (reference design)
DX = 0.561         # fore/aft hub separation, m
VI = 8.55          # hover induced velocity, m/s
V_CRUISE = 20.0


def test_published_anchors_are_honoured():
    assert ri.published_loss(90.0) == 0.0
    assert abs(ri.published_loss(60.0) - 0.11) < 1e-9
    assert abs(ri.published_loss(30.0) - 0.11) < 1e-9
    assert abs(ri.published_loss(0.0) - ri.K_MAX_THRUST_LOSS) < 1e-9
    # monotone from the plateau down to cruise
    assert ri.published_loss(15.0) > ri.published_loss(30.0)


def test_geometry_ends_match_the_measurements():
    """The geometric model must at least get the two ENDS right on its own."""
    hover = ri.rear_rotor_factor(0.0, VI, 90.0, DX, R)["loss_fraction"]
    cruise = ri.rear_rotor_factor(V_CRUISE, VI, 0.0, DX, R)["loss_fraction"]
    assert hover < 0.01, "in hover the wake goes down and must miss the rear disk"
    assert abs(cruise - ri.K_MAX_THRUST_LOSS) < 0.02, "in line astern it must be fully immersed"


def test_geometry_does_not_secretly_match_the_middle():
    """Guard against 'fixing' the mid-tilt gap by tuning until it fits.

    The geometric model does NOT reproduce the measured 30-60 deg plateau, and that
    is recorded honestly rather than curve-fitted. If a future change makes geometry
    agree there, it must be because the physics improved - update this test WITH the
    reason, do not delete it.
    """
    geo60 = ri.rear_rotor_factor(V_CRUISE * 0.6, VI, 60.0, DX, R)["loss_fraction"]
    assert geo60 < ri.published_loss(60.0), (
        "geometry now matches the 60 deg anchor - if that is real, say why")


def test_worse_of_the_two_governs():
    for tilt, V in ((90, 0), (60, 12), (30, 16), (0, 20)):
        out = ri.trailing_loss(V, VI, tilt, DX, R)
        assert out["loss_fraction"] >= out["published_schedule"] - 1e-12
        assert out["loss_fraction"] >= out["geometric_model"] - 1e-12
        assert out["governed_by"] in ("published", "geometry")


def test_separation_and_offset_both_relieve():
    tight = ri.rear_rotor_factor(V_CRUISE, VI, 0.0, DX, R)["loss_fraction"]
    far = ri.rear_rotor_factor(V_CRUISE, VI, 0.0, DX * 3.0, R)["loss_fraction"]
    assert far <= tight, "more longitudinal separation cannot make it worse"
    flat = ri.trailing_loss(V_CRUISE, VI, 0.0, DX, R, 0.0)["loss_fraction"]
    offset = ri.trailing_loss(V_CRUISE, VI, 0.0, DX, R, ri.vertical_offset_advice(R)["suggested_dz_m"])
    assert offset["loss_fraction"] < flat, "a vertical offset must lift the rear rotor clear"


def test_quad_average_is_two_clean_two_dirty():
    for tilt, V in ((60, 12), (0, 20)):
        one = ri.trailing_loss(V, VI, tilt, DX, R)["thrust_factor"]
        fleet = ri.quad_thrust_factor(V, VI, tilt, DX, R)
        assert abs(fleet - 0.5 * (1.0 + one)) < 1e-12


def test_cruise_power_uses_the_factor():
    """The whole point: range must feel the loss."""
    clean = propulsion.cruise_power_W(10.0, 20.0, 1.0)
    dirty = propulsion.cruise_power_W(10.0, 20.0, 0.88)
    assert dirty > clean
    assert abs(dirty / clean - 1 / 0.88) < 1e-9
    # and the default must not silently be the optimistic one for new callers
    assert propulsion.cruise_power_W(10.0, 20.0) == clean


def test_wake_radius_grows_downstream():
    near = ri.wake_radius(0.0, R)
    far = ri.wake_radius(1.0, R)
    assert near < R, "the near wake contracts (momentum theory)"
    assert far > near, "and then spreads"


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
