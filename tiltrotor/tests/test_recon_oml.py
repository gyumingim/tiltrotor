"""The recon quadplane OML generator (tools/generate_recon_vtol_oml.py) -- wing pass.

`tools/` is not otherwise covered by the suite, and the wing pass of 2026-09-04 found a
defect that every existing check missed: the rotation sign. `bd.Rot(0, -twist, 0)` is
NOSE-DOWN in this frame (+X aft, +Z up), so the baseline CAD carried -2 deg incidence
against the +2 deg its own analysis assumed, and the -2 deg washout was +2 deg wash-in.
Nothing failed because the shoulder and saddle were AIMED by a formula that shared the
same assumption -- a ruler that agrees with the thing it measures sees no error. The
guard here compares the built root section against the formula, so the two cannot
drift apart again without a test saying so.

Only the wing (0.3 s) is built; the full assembly is exercised by the generator's own
verify() at export time.
"""
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "tools"))

import build123d as bd
import numpy as np

import generate_recon_vtol_oml as g
from generate_recon_vtol import P

MIN_WALL = g.MIN_WALL


@pytest.fixture(scope="module")
def wing():
    return g._wing_half(1)


def _slab(w, y, t=0.4):
    s = w & (bd.Pos(0.0, float(y), 0.0) * bd.Box(4000.0, t, 4000.0))
    b = s.bounding_box()
    return None if b.max.X - b.min.X <= 0 else (b.max.X - b.min.X, b.min.Z, b.max.Z)


def _column(w, x, y, t=0.4, hw=3.0):
    s = w & (bd.Pos(float(x), float(y), 0.0) * bd.Box(t, 2 * hw, 4000.0))
    b = s.bounding_box()
    return None if b.max.X - b.min.X <= 0 else (b.min.Z, b.max.Z)


# --- incidence sign -------------------------------------------------------------------

def test_root_section_is_nose_up_by_the_decided_incidence(wing):
    """Chord-line angle from the built solid: the TE must sit BELOW the LE by
    c*sin(2 deg) = 7.0 mm. With the old sign it sat 7 mm ABOVE."""
    le = _column(wing, 1.0, 0.0)
    te = _column(wing, P.root_chord_mm - 1.0, 0.0)
    # take the mid-thickness of each column as the chord-line height
    z_le = 0.5 * (le[0] + le[1])
    z_te = 0.5 * (te[0] + te[1])
    ang = math.degrees(math.atan2(z_le - z_te, P.root_chord_mm - 2.0))
    # the section's own camber puts the TE mid a little above the LE mid at zero
    # incidence, so compare against the decided angle with a 0.6 deg tolerance
    assert ang == pytest.approx(P.wing_incidence_deg, abs=0.6), (
        f"root chord line is {ang:+.2f} deg, decided {P.wing_incidence_deg:+.0f}")


def test_tip_washout_has_the_decided_sign(wing):
    """The tip flies at incidence + washout = 0 deg: its chord line must be LEVEL,
    i.e. 2 deg nose-DOWN relative to the root. Wash-IN (tip nose-up) is the failure."""
    b2 = P.span_mm / 2
    y = b2 - g.CAP_THICKNESSES * 0.15 * P.tip_chord_mm - 5.0   # just inboard of the cap
    c = g.planform_chord(y)
    le = _column(wing, 1.0, y)
    te = _column(wing, c - 1.0, y)
    ang = math.degrees(math.atan2(0.5 * (le[0] + le[1]) - 0.5 * (te[0] + te[1]), c - 2.0))
    # the twist is LINEAR over the taper (root incidence at y=700, incidence+washout at
    # the tip), so the expectation at the sampled station is the interpolated value --
    # the first version compared against the tip's 0 deg and failed on +0.82 at y=847,
    # where the law gives +0.53. What matters for the SIGN is that it is below the root's
    # +2: wash-in would put it above.
    u = (y - P.straight_panel_mm) / (b2 - P.straight_panel_mm)
    expect = P.wing_incidence_deg + P.washout_deg * u
    assert ang == pytest.approx(expect, abs=0.6), (
        f"chord line at y={y:.0f} is {ang:+.2f} deg, linear washout law says {expect:+.2f}")
    assert ang < P.wing_incidence_deg - 0.5, "wash-IN: outboard incidence above the root"


def test_the_lower_surface_formula_matches_the_built_solid(wing):
    """`_wing_lower_z_at` aims the pod shoulder and the boom saddles. If it and the CAD
    disagree the junctions are wrong while looking right; they disagreed by 13.4 mm at
    the TE before the sign fix."""
    for x in (60.0, 130.0, 195.0):
        built = _column(wing, x, 0.0)[0]
        assert abs(built - g._wing_lower_z_at(x, 0.0)) < 0.5, f"x={x}"


# --- planform ------------------------------------------------------------------------

def test_planform_area_is_the_decided_352000(wing):
    n = 90
    b2 = P.span_mm / 2
    area = sum((_slab(wing, (i + 0.5) / n * b2) or (0.0,))[0] * (b2 / n) for i in range(n))
    assert 2 * area == pytest.approx(P.wing_area_mm2, rel=1e-3)


def test_te_corner_is_rounded_and_the_planform_excursion_is_bounded():
    """C1 corner, monotone chord, and an HONEST bound on how far the built planform
    departs from the DECIDED (160 mm tip) one. The first version compared against the
    two-line planform drawn with the effective tip, which the function lies inside by
    construction -- a test that cannot fail. Against the decided lines it is inside the
    corner and outside along the taper (+1.17 mm at the tip); that is the price of
    holding the area, and it is bounded here so it cannot grow unnoticed."""
    ys = np.arange(600.0, 901.0, 1.0)
    c = np.array([g.planform_chord(y) for y in ys])
    slope = np.gradient(c, ys)
    assert np.abs(np.diff(slope[:200])).max() < 0.01, "slope jump: the corner is not C1"
    assert np.all(np.diff(c) <= 1e-9), "chord must not increase outboard"
    b2 = P.span_mm / 2
    decided = np.where(ys <= P.straight_panel_mm, P.root_chord_mm,
                       P.root_chord_mm + (P.tip_chord_mm - P.root_chord_mm)
                       * (ys - P.straight_panel_mm) / (b2 - P.straight_panel_mm))
    excursion = c - decided
    assert excursion.max() < 1.5, f"built planform {excursion.max():.2f} mm outside decided"
    assert excursion.min() > -3.0, f"built planform {excursion.min():.2f} mm inside decided"
    # and the two areas balance: what the corner cuts, the tip returns
    dy = ys[1] - ys[0]
    assert abs(excursion.sum() * dy) < 5.0, "net area change vs the decided planform"


def test_leading_edge_stays_straight(wing):
    b2 = P.span_mm / 2
    x_le = []
    for y in (100.0, 450.0, 700.0, 800.0, b2 - 10.0):
        s = wing & (bd.Pos(0.0, float(y), 0.0) * bd.Box(4000.0, 0.4, 4000.0))
        x_le.append(s.bounding_box().min.X)
    assert max(x_le) - min(x_le) < 0.5, f"LE x drifts: {x_le}"


# --- printability --------------------------------------------------------------------

def test_loft_stations_land_on_the_print_joints():
    st = g.wing_stations()
    for joint in (g.PRINT_SEGMENT_MM, 2 * g.PRINT_SEGMENT_MM, 3 * g.PRINT_SEGMENT_MM):
        assert any(abs(s - joint) < 1e-6 for s in st), f"no station at {joint}"


def test_trailing_edge_is_printable_everywhere(wing):
    for y in (100.0, 450.0, 700.0, 800.0, 860.0):
        s = wing & (bd.Pos(0.0, y, 0.0) * bd.Box(4000.0, 0.3, 4000.0))
        b = s.bounding_box()
        t = s & (bd.Pos(b.max.X - 0.15, y, 0.0) * bd.Box(0.3, 0.3, 4000.0))
        tb = t.bounding_box()
        assert tb.max.Z - tb.min.Z >= MIN_WALL - 0.05, f"TE at y={y}"


def test_hoerner_tip_keeps_the_upper_surface_and_closes_to_one_wall(wing):
    b2 = P.span_mm / 2
    y0 = b2 - g.CAP_THICKNESSES * 0.15 * P.tip_chord_mm
    x = 0.3 * P.tip_chord_mm
    top0 = _column(wing, x, y0 - 2.0)[1]
    top1 = _column(wing, x, b2 - 1.0)[1]
    bot0 = _column(wing, x, y0 - 2.0)[0]
    bot1 = _column(wing, x, b2 - 1.0)[0]
    assert abs(top1 - top0) < 1.5, "rule 5: the upper surface moved through the cap"
    assert bot1 > bot0 + 5.0, "rule 6: the lower surface did not sweep up"
    # THICKNESS at the last station, from a chordwise column -- not the slab's bounding
    # box, which spans LE point to upper crest (18 mm here) and does not shrink with a
    # Hoerner tip because rule 5 keeps the upper surface where it is.
    # ... and a NARROW column in y: the thickness falls from 3.7 mm to 1.2 mm over the
    # last 3 mm of span, so a +/-3 mm column reads the inboard value (measured 3.80 mm
    # with hw=3.0 against 1.21 at the station itself).
    last = _column(wing, x, b2 - 0.3, t=0.4, hw=0.3)
    assert last is not None and (last[1] - last[0]) < 2.0 * MIN_WALL, (
        f"tip did not close: {last[1] - last[0]:.2f} mm thick at 0.3c")
