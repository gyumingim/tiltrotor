"""The wing has to be MANUFACTURABLE, not just optimal (2026-09-03).

Three defects lived in the geometry for the whole project because a MISSING dimension
has no wrong value for a test to catch:

  * the trailing edge came off the catalogue section at 0.25% of chord -- 0.60 mm at
    the 242 mm root and 0.26 mm at the 104 mm tip -- against an FDM minimum wall of
    n_walls * line_width = 0.80 mm. The tip was under even ONE extrusion (0.40 mm),
    i.e. that region does not print at all;
  * the loft ended ON the tip section: a flat cut, no cap, no rounding;
  * the wing passed through the pod at an acute unfilleted corner, which is both a
    stress concentration at the highest-moment station and a place a slicer cannot fit
    two perimeters.

What these tests hold is that the fixes are REAL on the built solid, and that they did
not quietly change the aeroplane the analysis is about:

  * TE >= one minimum wall at every station, measured on the solid, not on intent;
  * the section forward of the blend start is bit-identical to the catalogue one;
  * the tip actually rolls over, and the roll is not a silent no-op;
  * span and projected planform survive -- the CAD and the analysis stay one aeroplane;
  * a cap that fails to loft WARNS instead of returning an uncapped wing (the first
    version of this swallowed the failure, and the tip cap read as built while the
    geometry was identical to the old one).

NOTE ON MEASUREMENT. `Shape.volume` is NOT usable here and these tests deliberately
never assert on it: measured 2026-09-03, a loft of a CONSTANT airfoil section 1000 mm
long -- whose volume is unambiguously face.area * 1000 -- comes back from OCC 24% low
(3613.57 cm3 against 4772.90). A `Box` reports exactly right, so the fault is specific
to these spline-section lofts. Everything below measures thin-slab intersections, whose
bounding boxes are correct.
"""
import math
import sys
import warnings
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import build123d as bd
import numpy as np

from tiltrotor import airfoils, solid
from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
from tiltrotor.geometry import _trapezoid_chords

DV = DesignVars(span_m=2.0, aspect_ratio=11.580, taper=0.428, sweep_deg=1.80,
                twist_deg=-4.56, rotor_radius_m=0.1354, airfoil="naca4412")
INP = DesignInputs(tilt=TiltConfig.LIFT_CRUISE, n_wings=1)
MAT = INP.material
MIN_WALL = MAT.n_walls * MAT.line_width_mm          # 0.80 mm
HALF = DV.span_m / 2 * 1000.0
C_ROOT, C_TIP = [c * 1000 for c in _trapezoid_chords(DV.wing_area_m2, DV.span_m, DV.taper)]
SWEEP_OFF = HALF * math.tan(math.radians(DV.sweep_deg))


def _half_wing(tip_cap=True, mat=MAT):
    return solid._lofted_surface(DV.airfoil, C_ROOT, C_TIP, HALF, 0.0, SWEEP_OFF,
                                 mirror=False, mat=mat, tip_cap=tip_cap)


def _slab(w, y, thick=0.20):
    """Bounding box of a thin spanwise slice: (chord, thickness) in mm, or None."""
    s = w & (bd.Pos(0, y, 0) * bd.Box(4000, thick, 4000))
    b = s.bounding_box()
    if b.max.X - b.min.X <= 0:
        return None
    return b.max.X - b.min.X, b.max.Z - b.min.Z


# --- the section maths ---------------------------------------------------------------

def test_catalogue_trailing_edge_really_is_unprintable():
    """The premise. If this ever fails the fix below is solving a problem we no longer
    have, and the added base drag is being paid for nothing."""
    h = airfoils.te_thickness_over_chord(airfoils.resolve(DV.airfoil).coordinates)
    assert h * C_ROOT < MIN_WALL, "root TE already printable -- re-check the premise"
    assert h * C_TIP < MAT.line_width_mm, (
        "tip TE is above one extrusion; it would at least print as a thin wall")


@pytest.mark.parametrize("chord_mm", [C_ROOT, 0.5 * (C_ROOT + C_TIP), C_TIP])
def test_opened_section_reaches_the_minimum_wall_at_every_chord(chord_mm):
    need = airfoils.printable_te_over_chord(chord_mm / 1000.0, MAT)
    opened = airfoils.open_trailing_edge(
        airfoils.resolve(DV.airfoil).coordinates, need)
    assert airfoils.te_thickness_over_chord(opened) * chord_mm == pytest.approx(
        MIN_WALL, abs=1e-6)


def test_the_forward_section_is_effectively_untouched():
    """XFOIL's TGAP blend is analytic, so it is never EXACTLY zero forward -- it decays
    exponentially. What matters is that the displacement forward of mid-chord is far
    below anything the polar or the printer can resolve."""
    base = np.asarray(airfoils.resolve(DV.airfoil).coordinates, dtype=float)
    opened = np.asarray(airfoils.open_trailing_edge(
        base, airfoils.printable_te_over_chord(C_TIP / 1000.0, MAT)), dtype=float)
    d = np.hypot(opened[:, 0] - base[:, 0], opened[:, 1] - base[:, 1])
    fwd = base[:, 0] < 0.5
    assert d[fwd].max() * C_TIP < 0.02, (
        f"forward half moved {d[fwd].max() * C_TIP:.3f} mm")
    assert d.max() * C_TIP < 0.60, "displacement larger than the gap it is opening"


def test_the_blend_is_smooth_with_no_station_that_could_trip_a_bubble():
    """The first version was a smoothstep starting at 70% chord, which puts a CURVATURE
    discontinuity right in the pressure recovery -- at Re 1.4e5-3.3e5 that is exactly
    where a laminar separation bubble decides the section drag. XFOIL's TGAP blend
    x/c * exp[-(1-x/c)(1/D-1)] is analytic, so no station stands out. Checked as a
    bounded third difference of the added thickness along the upper surface."""
    base = np.asarray(airfoils.resolve(DV.airfoil).coordinates, dtype=float)
    opened = np.asarray(airfoils.open_trailing_edge(
        base, airfoils.printable_te_over_chord(C_TIP / 1000.0, MAT)), dtype=float)
    i_le = int(np.argmin(base[:, 0]))
    x = base[:i_le + 1, 0][::-1]                    # upper surface, LE -> TE
    dz = (opened[:i_le + 1, 1] - base[:i_le + 1, 1])[::-1]
    order = np.argsort(x)
    # RESAMPLE onto a uniform grid first. The section's own points crowd toward the
    # trailing edge, and a second difference divided by a single spacing is meaningless
    # on a non-uniform grid -- the first version of this test failed on that artefact,
    # not on the geometry.
    xu = np.linspace(0.05, 0.98, 300)
    zu = np.interp(xu, x[order], dz[order])
    slope = np.gradient(zu, xu)
    # The crease signature of a blend that starts at a station x0 is a JUMP in this
    # slope at x0. TGAP's x*exp(-k(1-x)) has f' = (1 + kx)*exp(-k(1-x)), which rises
    # monotonically all the way to the trailing edge and never jumps.
    assert np.all(np.diff(slope) > -1e-9), "added-thickness slope is not monotone"
    # A crease is a LOCAL jump: one step far larger than its neighbours. An exponential
    # blend's steps grow by three orders of magnitude across the chord and that is not a
    # crease, so compare each step to the one before it rather than to the median.
    steps = np.abs(np.diff(slope))
    steps = steps[steps > 1e-12]
    ratio = steps[1:] / steps[:-1]
    assert ratio.max() < 3.0, (
        f"a slope step is {ratio.max():.1f}x its neighbour -- that is a crease, and at "
        "Re 1.4e5-3.3e5 it is where a laminar separation bubble would fix itself")


def test_opening_never_thins_a_section():
    base = airfoils.resolve(DV.airfoil).coordinates
    have = airfoils.te_thickness_over_chord(base)
    same = airfoils.open_trailing_edge(base, have * 0.5)
    assert airfoils.te_thickness_over_chord(same) == pytest.approx(have, abs=1e-12)


def test_required_thickness_is_a_fixed_length_so_h_over_c_grows_toward_the_tip():
    """A constant number of MILLIMETRES, not a constant fraction -- which is why root
    and tip are genuinely different sections and every consumer must ask at ITS chord."""
    root = airfoils.printable_te_over_chord(C_ROOT / 1000.0, MAT)
    tip = airfoils.printable_te_over_chord(C_TIP / 1000.0, MAT)
    assert tip > root
    assert root * C_ROOT == pytest.approx(tip * C_TIP)


# --- the built solid -----------------------------------------------------------------

@pytest.mark.parametrize("frac", [0.0, 0.25, 0.5, 0.75, 0.9])
def test_trailing_edge_on_the_built_solid_is_printable(frac):
    w = _half_wing()
    y = frac * HALF
    s = w & (bd.Pos(0, y, 0) * bd.Box(4000, 0.20, 4000))
    b = s.bounding_box()
    te = s & (bd.Pos(b.max.X - 0.15, y, 0) * bd.Box(0.30, 0.20, 4000))
    tb = te.bounding_box()
    assert tb.max.Z - tb.min.Z >= MIN_WALL - 0.02


def _section_thickness(coords, chord_mm):
    """Max upper-minus-lower at the same x, in mm. NOT the bounding-box height: for a
    cambered section the crest and the trough sit at different x, so the bbox is a
    different (larger) number and reading it as thickness hid what the tip was doing."""
    c = np.asarray(coords, dtype=float)
    i_le = int(np.argmin(c[:, 0]))
    ux, uz = c[:i_le + 1, 0][::-1], c[:i_le + 1, 1][::-1]
    lx, lz = c[i_le + 1:, 0], c[i_le + 1:, 1]
    xs = np.linspace(0.02, 0.98, 200)
    t = np.interp(xs, ux, uz) - np.interp(xs, lx, lz)
    return float(t.max()) * chord_mm, float(t.min()) * chord_mm


def test_the_tip_closes_to_exactly_one_printable_wall():
    """Hoerner rule 3, "the edge formed at this blend to be as thin as possible", meets
    FDM: as thin as possible here IS one minimum wall. Closing further is a knife edge
    the slicer emits nothing for."""
    base = airfoils.resolve(DV.airfoil).coordinates
    tc = float(airfoils.resolve(DV.airfoil).max_thickness())
    blend_end = min(0.995, max(0.0, 1.0 - MIN_WALL / (tc * C_TIP)))
    tip = airfoils.hoerner_tip_section(base, blend_end)
    tip = airfoils.open_trailing_edge(
        tip, airfoils.printable_te_over_chord(C_TIP / 1000.0, MAT))
    t_max, t_min = _section_thickness(tip, C_TIP)
    assert t_max == pytest.approx(MIN_WALL, abs=0.05)
    assert t_min > 0.0, "the blend inverted the section (lower surface above upper)"


def test_the_tip_is_hoerner_asymmetric_not_a_symmetric_round_over():
    """Rules 5 and 6 ARE the mechanism: only the LOWER surface sweeps up, so the closing
    edge lands at the TOP of the section and the tip vortex leaves there instead of
    climbing onto the upper surface. A symmetric roll (what this used to build) puts the
    edge at mid-thickness and is described in the literature as neutral at best."""
    base = np.asarray(airfoils.resolve(DV.airfoil).coordinates, dtype=float)
    tip = np.asarray(airfoils.hoerner_tip_section(base, 0.9), dtype=float)
    i_le = int(np.argmin(base[:, 0]))
    upper_moved = np.abs(tip[:i_le + 1, 1] - base[:i_le + 1, 1]).max()
    lower_moved = (tip[i_le + 1:, 1] - base[i_le + 1:, 1]).min()
    assert upper_moved == 0.0, "rule 5 broken: the upper surface moved"
    assert lower_moved > 0.0, "rule 6 broken: the lower surface did not come up"
    assert np.abs(tip[:, 0] - base[:, 0]).max() == 0.0, "chord changed -> planform lost"


def test_the_upsweep_is_convex_and_tangent_where_it_leaves_the_wing():
    """Rule 6 says convex. `sin(pi*u/2)` was tried first and is CONCAVE -- it leaves the
    clean wing at maximum rate, putting a crease exactly at the junction. `1-cos(pi*u/2)`
    is zero-slope there and closes hard at the tip, which is the right way round."""
    u = np.linspace(0.0, 1.0, 200)
    blend = 1.0 - np.cos(0.5 * np.pi * u)
    d1 = np.gradient(blend, u)
    d2 = np.gradient(d1, u)
    # RATIO, not an absolute zero: np.gradient's one-sided endpoint stencil returns
    # 0.0062 for a function whose analytic slope there is exactly 0, and that is
    # discretisation, not a crease. The ratio is what distinguishes the two blends --
    # 1-cos gives ~0.004 here, sin (the concave one) would give a number far above 1.
    assert d1[0] < 0.05 * d1[-1], (
        f"upsweep starts at {d1[0]:.3f} against {d1[-1]:.3f} at the tip -- that is a "
        "crease where it leaves the clean wing")
    assert np.all(d2[:-2] > 0), "upsweep is not convex"
    assert d1[-1] > 1.0, "upsweep does not close hard at the tip"


def test_the_tip_thickness_falls_monotonically():
    base = airfoils.resolve(DV.airfoil).coordinates
    tc = float(airfoils.resolve(DV.airfoil).max_thickness())
    blend_end = min(0.995, max(0.0, 1.0 - MIN_WALL / (tc * C_TIP)))
    ts = []
    for i in range(solid.TIP_CAP_SECTIONS):
        u = i / (solid.TIP_CAP_SECTIONS - 1)
        b = blend_end * (1.0 - math.cos(0.5 * math.pi * u))
        ts.append(_section_thickness(airfoils.hoerner_tip_section(base, b), C_TIP)[0])
    assert all(a >= b - 1e-9 for a, b in zip(ts, ts[1:])), f"not monotone: {ts}"
    assert ts[-1] < 0.12 * ts[0], "the tip barely closed"


def test_the_cap_does_not_change_the_span():
    """Span is a hard requirement (transport), and a cap built OUTBOARD would grow it."""
    bb = _half_wing().bounding_box()
    assert bb.max.Y - bb.min.Y == pytest.approx(HALF, abs=MAT.line_width_mm)


def test_the_cap_preserves_the_planform_the_analysis_uses():
    """Thickness is scaled, chord is not -- so the projected area stays `b^2/AR` and no
    'the CAD is a different aeroplane' gap opens. 0.2% is well inside the tessellation
    and slab-width noise of this measurement."""
    w = _half_wing()
    n = 60
    area = sum((_slab(w, (i + 0.5) / n * HALF) or (0.0, 0.0))[0] * (HALF / n)
               for i in range(n))
    assert 2 * area / 1e6 == pytest.approx(DV.wing_area_m2, rel=2e-3)


def test_a_failed_cap_warns_instead_of_silently_returning_an_uncapped_wing():
    """The first version swallowed the loft failure, so the cap read as built while the
    geometry was bit-identical to the old one. A fallback that hides a missing feature
    turns a build error into a silently wrong shape."""
    real_loft = bd.loft
    calls = {"n": 0}

    def flaky(faces, *a, **kw):
        calls["n"] += 1
        if len(faces) > 2:                     # the cap loft, not the plain fallback
            raise RuntimeError("synthetic loft failure")
        return real_loft(faces, *a, **kw)

    bd.loft = flaky
    try:
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            _half_wing()
        assert any(issubclass(c.category, RuntimeWarning) and "tip cap" in str(c.message)
                   for c in caught), "a failed cap must say so"
    finally:
        bd.loft = real_loft


def test_no_material_passes_none_and_gets_the_unprintable_section_by_accident():
    """`mat=None` keeps the catalogue TE. That path exists for the tail and the
    fairing, so it must stay OBVIOUSLY different from the wing's, not quietly equal."""
    thin = _half_wing(mat=None)
    y = 0.5 * HALF
    s = thin & (bd.Pos(0, y, 0) * bd.Box(4000, 0.20, 4000))
    b = s.bounding_box()
    te = s & (bd.Pos(b.max.X - 0.15, y, 0) * bd.Box(0.30, 0.20, 4000))
    tb = te.bounding_box()
    assert tb.max.Z - tb.min.Z < MIN_WALL


def test_the_tip_treatment_is_a_wing_decision_and_does_not_leak_into_the_tail():
    """`_lofted_surface` is shared by the wing and the horizontal stabiliser. When the
    Hoerner tip was briefly its DEFAULT, the stabiliser grew one it was never given, and
    the 0.8 mm swept sliver at its tip made `printing._split_for_bed`'s boolean return
    None on the smoke design (b_h/2 = 268 mm, so the stab splits at the 250 mm bed and
    the outer segment carried the sliver). The default must be off; the wing opts in."""
    import inspect
    sig = inspect.signature(solid._lofted_surface)
    assert sig.parameters["tip_cap"].default is False
    # and the wing really does opt in while the default loft (the tail's path) does not.
    # Measured on the bounding box's Z LIMITS, not its height: a Hoerner tip leaves the
    # upper surface where it is and sweeps the LOWER one up, so the height barely moves
    # -- the first version of this assertion read that as "no tip" (10.3 vs 13.3 mm).
    w = _half_wing(True)
    plain = solid._lofted_surface(DV.airfoil, C_ROOT, C_TIP, HALF, 0.0, SWEEP_OFF,
                                  mirror=False, mat=MAT)          # default tip_cap
    y = HALF - 1.0
    bw = (w & (bd.Pos(0, y, 0) * bd.Box(4000, 0.2, 4000))).bounding_box()
    bp = (plain & (bd.Pos(0, y, 0) * bd.Box(4000, 0.2, 4000))).bounding_box()
    assert bw.max.Z == pytest.approx(bp.max.Z, abs=0.5), "rule 5: upper surface moved"
    assert bw.min.Z > bp.min.Z + 2.0, (
        f"rule 6: lower surface did not sweep up ({bp.min.Z:.2f} -> {bw.min.Z:.2f})")
    assert bp.max.Z - bp.min.Z > 12.0, "the default loft (used by the tail) must stay uncapped"


def test_bed_splitting_survives_the_smoke_design():
    """The exact case that failed: DesignVars(span 2.0, AR 9.0, taper 0.7, R 0.18),
    whose stabiliser half-span exceeds the 250 mm bed and must split cleanly."""
    from tiltrotor import mission, printing
    dv = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                    twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")
    inp = DesignInputs()
    parts = printing.printable_parts(dv, inp, mission.evaluate(dv, inp), bed_mm=250)
    assert len(parts) > 5
    assert all(s.is_valid for s in parts.values())


# --- the root fillet -----------------------------------------------------------------

def test_root_fillet_defaults_off_because_it_busts_a_binding_constraint():
    """Re-added on a structure/printability argument in the morning, then WEIGHED:
    122 g of printed structure, +288 g of MTOW at the 2.36x growth factor, and disk
    loading 245.7 -> 258.0 against a 250 limit -- to buy 0.7-3 drag counts that sit
    inside the tool's own 1.35 drag_margin and that nothing here can measure."""
    assert INP.wing_root_fillet is False


def test_the_fillet_is_charged_whenever_it_is_fitted():
    """The defect this file exists to prevent. The fillet was drawn by `solid` and
    weighed nowhere -- not weights, not bom, not mission -- exactly as the tandem fin
    was in August. Turning it on must move MTOW."""
    import dataclasses
    from tiltrotor import mission, weights
    # The CONFIRMED aircraft, not the module default. `DesignInputs()` carries payload
    # 2.0 kg, which this configuration cannot close -- and comparing two INFEASIBLE
    # results is meaningless: the fixed point bails at whatever it reached, so the first
    # version of this test read a 371 g DROP from adding 122 g of fillet, at hover powers
    # of 954 W against 1491 W. Two different aircraft, not a mass effect.
    conf = dataclasses.replace(
        INP, rotor_solidity=0.0891, rotor_tip_speed_ms=133.9,
        motor_shear_stress_Pa=8.38e3,
        mission=dataclasses.replace(INP.mission, payload_kg=1.0))
    off = dataclasses.replace(conf, wing_root_fillet=False)
    on = dataclasses.replace(conf, wing_root_fillet=True)
    assert weights.root_fillet_mass_kg(DV, off) == 0.0
    m_on = weights.root_fillet_mass_kg(DV, on)
    assert m_on > 0.05, f"fillet charged only {m_on*1000:.0f} g -- expected ~120 g"
    r_off, r_on = mission.evaluate(DV, off), mission.evaluate(DV, on)
    assert r_off.feasible and r_on.feasible, "compare converged aircraft, not bailouts"
    assert r_on.mtow_kg > r_off.mtow_kg + 0.05, (
        f"fitting the fillet moved MTOW only {1000*(r_on.mtow_kg-r_off.mtow_kg):.0f} g; "
        "it is being drawn without being weighed again")


def test_the_fillet_mass_tracks_radius_and_chord_rather_than_being_frozen():
    """The coefficients are one measurement divided through by r^2*c_root, so a
    different radius or chord has to change the answer -- otherwise the model is this
    aircraft's number wearing a function's clothes."""
    from tiltrotor import weights
    m1 = weights.printed_fillet_mass_kg(14.51, 241.9, MAT)
    m2 = weights.printed_fillet_mass_kg(2 * 14.51, 241.9, MAT)
    assert m2 > 3.0 * m1, "mass should scale roughly with r^2"
    m3 = weights.printed_fillet_mass_kg(14.51, 2 * 241.9, MAT)
    assert m3 > 1.8 * m1, "mass should scale roughly with root chord"


def test_the_fillet_delivers_hoerners_radius_not_a_tenth_of_it():
    """The constant was right and the application was not: scaling the CHORD by
    (1 + 2*ff*g) gave ~1.5 mm of surface offset at the pod wall where Hoerner's
    r = 0.06*c_root asks for 14.5 mm. Measure the offset the geometry actually builds."""
    from tiltrotor import mission
    from tiltrotor.layout import compute_layout
    res = mission.evaluate(DV, INP)
    lay = compute_layout(DV, INP, res)
    fair = solid._wing_root_fairings(DV, lay)
    r_wanted = solid.WING_FAIRING_FRAC * C_ROOT
    # innermost fairing section vs the clean wing chord at the same station
    y = max(lay.fus_width_mm * 0.15, 1.0)
    fb = (fair & (bd.Pos(0, y, 0) * bd.Box(4000, 0.20, 4000))).bounding_box()
    wing = _half_wing()
    wb = (wing & (bd.Pos(0, y, 0) * bd.Box(4000, 0.20, 4000))).bounding_box()
    grew_thick = (fb.max.Z - fb.min.Z) - (wb.max.Z - wb.min.Z)
    assert grew_thick / 2.0 == pytest.approx(r_wanted, rel=0.25), (
        f"fillet offset {grew_thick / 2:.1f} mm vs Hoerner radius {r_wanted:.1f} mm")


def test_the_fillet_dies_away_over_about_its_own_radius():
    """A fillet is a corner blend, not a wing-wide bulge. The old version decayed over
    half a root chord (171 mm from the centreline)."""
    from tiltrotor import mission
    from tiltrotor.layout import compute_layout
    res = mission.evaluate(DV, INP)
    lay = compute_layout(DV, INP, res)
    fair = solid._wing_root_fairings(DV, lay)
    r = solid.WING_FAIRING_FRAC * C_ROOT
    reach = fair.bounding_box().max.Y - lay.fus_width_mm / 2
    assert reach < 4.0 * r, f"fillet reaches {reach:.0f} mm past the pod, r is {r:.0f}"


def test_the_fairing_geometry_exists_and_lands_on_the_wing():
    """Sections must run from inside the pod out to a station where the fairing has
    blended back to the clean wing chord."""
    from tiltrotor import mission
    from tiltrotor.layout import compute_layout
    res = mission.evaluate(DV, INP)
    lay = compute_layout(DV, INP, res)
    fair = solid._wing_root_fairings(DV, lay)
    assert fair is not None
    bb = fair.bounding_box()
    assert bb.max.Y > lay.fus_width_mm / 2, "fairing never reaches outside the pod"
    assert bb.min.Y < 0 < bb.max.Y, "fairing must exist on both sides"


# --- the polar and the solid must be the same wing -----------------------------------

def test_every_build_airplane_call_site_passes_the_material():
    """The polar has to be computed on the section that gets PRINTED. `material=None`
    silently returns the sharp catalogue wing, so a call site that forgets it analyses
    an aeroplane nobody can build -- the exact 'one quantity, two values' defect this
    project keeps paying for. Source-level, because a runtime test would only cover the
    paths it happens to walk."""
    import re
    src = Path(__file__).resolve().parent.parent / "src" / "tiltrotor"
    bad = []
    for path in src.glob("*.py"):
        if path.name == "geometry.py":
            continue                                  # the definition itself
        for i, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
            if re.search(r"\bbuild_airplane\(", line) and "material=" not in line:
                bad.append(f"{path.name}:{i}")
    assert not bad, "build_airplane called without material at: " + ", ".join(bad)


def test_opening_the_trailing_edge_actually_reaches_the_polar():
    """And that it costs what it was measured to cost, rather than nothing."""
    from tiltrotor.geometry import build_airplane
    sharp = build_airplane(DV, 1)
    printable = build_airplane(DV, 1, material=MAT)
    h_sharp = airfoils.te_thickness_over_chord(sharp.wings[0].xsecs[1].airfoil.coordinates)
    h_print = airfoils.te_thickness_over_chord(
        printable.wings[0].xsecs[1].airfoil.coordinates)
    assert h_print > h_sharp
    assert h_print * C_TIP == pytest.approx(MIN_WALL, abs=1e-6)
    # root and tip are DIFFERENT sections: the requirement is a fixed length, not a ratio
    h_root = airfoils.te_thickness_over_chord(
        printable.wings[0].xsecs[0].airfoil.coordinates)
    assert h_root < h_print, "root and tip should not share one opened section"
