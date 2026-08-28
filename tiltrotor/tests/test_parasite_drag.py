"""Booms, nacelles, hubs, junctions — the parts the drag buildup forgot.

The booms were charged for MASS from the rotor spacing and never charged for DRAG.
Nacelles, hubs and junction interference were absent outright. What is locked here:

1. A boom cannot be heavy and dragless at the same time: the drag model reads the
   SAME length the mass model does.
2. Form factors are used inside their validity. Applying the slender-body factor to
   a stubby nacelle (f = 2.6) gave FF = 4.4 and put the hub+nacelle share at 60% of
   parasite drag — caught by `check_against_literature`, which exists for that.
3. The published rotorcraft hub share is a plausibility BAND, never a rescaling.
4. Fairing the hubs is a real decision with a real number, and it must stay visible.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor import mission, parasite_drag as pdrag, weights
from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.layout import (AVIONICS_VOLUME_M3, PACKING_MARGIN, PAYLOAD_DENSITY,
                              fuselage_dims_m)

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.6, sweep_deg=2.0,
                twist_deg=-2.0, rotor_radius_m=0.168, airfoil="naca4412")


def _fus_width(inp):
    v = (inp.mission.payload_kg / PAYLOAD_DENSITY + 5e-4 + AVIONICS_VOLUME_M3) * PACKING_MARGIN
    return fuselage_dims_m(v)[1]


def test_boom_drag_uses_the_same_length_as_boom_mass():
    """Single source. mission.evaluate sizes the boom MASS from the rotor stations;
    the drag must come from the same geometry or the aircraft has invisible booms."""
    inp = DesignInputs()
    w = _fus_width(inp)
    l_drag = pdrag.boom_length_m(DV, w)
    from tiltrotor.layout import rotor_positions_m
    xs = [x for x, _ in rotor_positions_m(DV, w)]
    l_mass = (max(xs) - min(xs)) + 0.10
    assert abs(l_drag - l_mass) < 1e-12
    assert l_drag > 0.3, "the booms must actually span the fore/aft rotor pairs"


def test_boom_diameter_is_the_built_tube_not_a_guess():
    inp = DesignInputs()
    comp = pdrag.buildup(DV, inp, 20.0, _fus_width(inp))
    expected = (weights.BOOM_CARBON_OD_MM + 2 * weights.BOOM_WALL_MM) / 1000.0
    assert abs(comp["boom_diameter_m"] - expected) < 1e-12


def test_form_factors_stay_inside_their_validity():
    """The slender-body form factor diverges for stubby bodies; a nacelle needs the
    nacelle formula. This is the bug the literature check caught."""
    assert pdrag._form_factor_nacelle(2.6) < 1.2, "a short pod is not 4x its skin friction"
    assert pdrag._form_factor_slender(2.0) == pdrag._form_factor_slender(4.0), (
        "the slender formula must be clamped at the bottom of its validity, not "
        "extrapolated into nonsense")
    assert pdrag._form_factor_slender(10.0) > 1.0


def test_hub_and_nacelle_share_is_checked_against_published_data():
    """The published 30%/40% rotorcraft hub share is a BAND to test against, not a
    number to multiply by: it is measured in edgewise flow and these hubs cruise in
    axial flow behind spinners."""
    inp = DesignInputs()
    comp = pdrag.buildup(DV, inp, 20.0, _fus_width(inp), hub_faired=True)
    res = mission.evaluate(DV, inp)
    parasite = res.mtow_kg * 9.81 / res.cruise_LD / (0.5 * 1.225 * 20.0 ** 2)
    chk = pdrag.check_against_literature(comp, parasite)
    assert 0.0 < chk["share"] < 0.40, (
        f"hub+nacelle at {chk['share']:.0%} of parasite drag is at or past the "
        "published edgewise ceiling — the geometry or the nose treatment is wrong")
    assert chk["published_hub_share"] == 0.30


def test_fairing_the_hubs_is_worth_a_stated_amount():
    """A printed spinner over each hub is nearly free in mass. Keep its value visible
    so it does not get silently dropped from the build."""
    inp = DesignInputs()
    w = _fus_width(inp)
    faired = pdrag.buildup(DV, inp, 20.0, w, hub_faired=True)["total_CDA"]
    bare = pdrag.buildup(DV, inp, 20.0, w, hub_faired=False)["total_CDA"]
    assert bare > 2.0 * faired, "an exposed hub must cost much more than a spinner"


def test_component_drag_actually_reaches_the_mission():
    on = mission.evaluate(DV, DesignInputs(model_component_drag=True))
    off = mission.evaluate(DV, DesignInputs(model_component_drag=False))
    assert on.cruise_LD < off.cruise_LD, "adding real components must cost L/D"
    assert on.mtow_kg > off.mtow_kg


def test_bare_hubs_cost_more_than_faired_at_aircraft_level():
    faired = mission.evaluate(DV, DesignInputs(hub_faired=True))
    bare = mission.evaluate(DV, DesignInputs(hub_faired=False))
    assert bare.cruise_LD < faired.cruise_LD
    assert bare.mtow_kg > faired.mtow_kg


def test_the_drag_model_credits_the_fairing_the_cad_actually_builds():
    """The CAD builds a multi-section cosine-blend wing-root fairing at 6% of root
    chord — inside the 4-8% optimum — and its docstring says "geometry only, no drag
    number claimed". The junction fraction meanwhile sat at the 6-10% band MIDPOINT no
    matter what the aircraft looked like. The geometry knew something the drag build-up
    refused to use.

    The band is not a coin flip: it is "rarely less than 5-6% for a well-designed, clean
    airplane" and "can be much higher" for a poorly designed one, and a 4-8%-of-chord
    fillet is exactly what buys the low end.
    """
    from tiltrotor.solid import WING_FAIRING_FRAC
    lo, hi = pdrag.JUNCTION_FILLET_OPTIMUM
    assert lo <= WING_FAIRING_FRAC <= hi, (
        f"the built fairing ({WING_FAIRING_FRAC:.3f} of chord) has left the optimal "
        f"{lo:.2f}-{hi:.2f} band, so the drag credit below is no longer earned")

    assert pdrag.junction_fraction(None) == pdrag.JUNCTION_FRACTION_UNFAIRED
    assert pdrag.junction_fraction(WING_FAIRING_FRAC) == pdrag.JUNCTION_FRACTION_FAIRED
    assert (pdrag.JUNCTION_FRACTION_FAIRED
            < pdrag.junction_fraction(lo / 2)
            < pdrag.JUNCTION_FRACTION_UNFAIRED), "partial fillets should interpolate"

    inp = DesignInputs()
    comp = pdrag.buildup(DV, inp, 20.0, _fus_width(inp))
    assert comp["junction_fraction"] == pdrag.JUNCTION_FRACTION_FAIRED, (
        "the build-up must use the faired value on an aircraft that is faired")


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
