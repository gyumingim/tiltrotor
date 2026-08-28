"""Fore/aft rotor-pair interference — the loss the thrust budget used to call zero.

What is locked down here:

1. The model honours the PUBLISHED anchors it was built from (no loss in hover,
   ~11% mid-conversion, 24% in cruise). If someone re-tunes the wake spreading and
   quietly walks off the measurements, this fails.
2. Geometry behaves like geometry -- WHERE IT DOES. A vertical offset helps and a
   rotor that cannot see the wake loses nothing, both robustly. Longitudinal
   separation is the exception and this file used to overclaim it: it helps only in
   the 30-45 deg conversion band, does nothing at all in cruise, and RUNS BACKWARDS
   at 15-25 deg. See `test_separation_helps_only_where_it_actually_does`.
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


def test_separation_helps_only_where_it_actually_does():
    """This was `test_separation_and_offset_both_relieve`, and the separation half of it
    asserted `far <= tight` -- a NON-STRICT inequality, at tilt 0, where both sides are
    clamped to 0.24. It passed on equality while its name, and the header of this file,
    claimed separation relieves. Measured 2026-08-28, that claim is false in two of the
    three regimes:

        tilt  0 (cruise)      0.2400 -> 0.2400   flat: wake concentric, immersion capped
        tilt 15-25            0.2217 -> 0.2400   BACKWARDS: the tube widens faster than
                                                 the wake drops away, so immersion rises
        tilt 30-45            0.1643 -> 0.0849   relieves, as advertised
        tilt 60+              0.0000 -> 0.0000   already clear, nothing to relieve

    So the assertion is written per regime. The point is not that the model is wrong to
    be calibrated the way it is -- it reproduces the published anchors at the nominal
    spacing, which is what it is for -- but that its SPACING DERIVATIVE is not a physical
    result and no design advice may lean on it.
    """
    def geo(tilt, V, dx):
        return ri.rear_rotor_factor(V, VI, tilt, dx, R)["loss_fraction"]

    assert abs(geo(0.0, V_CRUISE, DX * 3.0) - geo(0.0, V_CRUISE, DX)) < 1e-9, (
        "cruise separation now moves the loss; see the module comment on why that "
        "cannot come from this geometry without re-tuning the anchor")
    assert geo(20.0, 16.0, DX * 3.0) > geo(20.0, 16.0, DX), (
        "the 15-25 deg reversal is gone. If the wake now dilutes as it spreads, check "
        "that `test_geometry_ends_match_the_measurements` still holds WITHOUT K_MAX or "
        "the spread rate having been re-tuned to bring it back")
    assert geo(35.0, 14.0, DX * 3.0) < geo(35.0, 14.0, DX), (
        "separation no longer relieves even in the conversion band, where it is the one "
        "regime the geometric model gets right")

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


def test_cruise_interference_does_not_move_with_rotor_spacing():
    """The module says the geometric model is kept for "telling you how the loss moves
    when the layout moves (dx, dz)". In cruise, half of that is not true, and the tool
    must not be read as saying fore/aft spacing is free.

    Measured 2026-08-28 at tilt 0, R = 0.15 m: the loss is 0.2400 at a rear-hub
    separation of 2 R and still 0.2400 at 66 R -- ten metres. Two causes compound:

      1. At beta = 0 the wake axis is horizontal, `drop` is zero, and the rear disk sits
         concentric with the wake. `_disk_overlap_fraction(0, R, R_w)` is 1.0 for any
         R_w >= R, so the model has the wake SPREADING with travel but never DILUTING as
         it spreads -- a tube five radii across still counts as full immersion.
      2. `trailing_loss` takes max(published, geometric), and at tilt 0 the geometric
         branch is 0.24 * f_imm <= 0.24 = published. Geometry can only ever match the
         anchor in cruise, never beat it.

    Fixing (1) alone would change no answer, because max() would discard the smaller
    geometric value. Earning a spacing trade needs a published anchor measured AS A
    FUNCTION of separation, not the single K_MAX = 0.24 point this schedule rests on.

    Pinned rather than fixed, deliberately: inventing a decay law here would be
    curve-fitting in a physics costume, which is exactly what the module comment above
    `PUBLISHED_LOSS_VS_TILT` refuses to do for the mid-tilt plateau.
    """
    R, vi, V = 0.15, 8.0, 20.0
    losses = [ri.trailing_loss(V, vi, 0.0, dx, R)["loss_fraction"]
              for dx in (0.30, 0.60, 1.50, 10.0)]
    assert max(losses) - min(losses) < 1e-9, (
        f"cruise loss now MOVES with spacing: {losses}. If that is a real improvement, "
        "say where the spacing-dependent anchor came from and rewrite this test; if it "
        "is a tuned decay, it is the curve-fit the module refuses to make elsewhere")
    assert abs(losses[0] - ri.K_MAX_THRUST_LOSS) < 1e-9

    # ...while a vertical offset does move it, which is why that is the advice given
    flat = ri.trailing_loss(V, vi, 0.0, 0.45, R, 0.0)["loss_fraction"]
    offset = ri.trailing_loss(V, vi, 0.0, 0.45, R, 2.0 * R)["loss_fraction"]
    assert offset < 0.15 * flat, (
        f"a 2R vertical offset now buys only {1 - offset / flat:.0%}; it used to take "
        "the cruise loss from 0.240 to 0.018, and `vertical_offset_advice` is built on "
        "that being the one geometric lever the model can actually see")
