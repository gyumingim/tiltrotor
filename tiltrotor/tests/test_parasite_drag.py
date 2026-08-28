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


def test_component_drag_never_silently_returns_zero():
    """A broken drag model must not come back as a fast aeroplane.

    `mission._component_CDA` used to end in `except Exception: return 0.0`. That does
    not fail safe, it fails FLATTERING: whichever design breaks the build-up is handed
    back with no boom, nacelle, hub or junction drag at all, and the optimiser is drawn
    straight to it. The same function also re-defaulted `model_component_drag` to False
    while the dataclass default is True, so this file was quietly claiming component
    drag is off unless asked for.

    The swallow is gone. This is what makes that safe: the build-up is exercised across
    the optimiser's own bound box and has to produce a positive area every time. If a
    real design ever breaks it, the run stops and says so instead of optimising into it.
    """
    import itertools
    import random

    from tiltrotor.config import DesignInputs, DesignVars
    from tiltrotor.layout import (AVIONICS_VOLUME_M3, PACKING_MARGIN, PAYLOAD_DENSITY,
                                  fuselage_dims_m)

    inp = DesignInputs()
    b = inp.bounds

    def cda(dv):
        v_pay = (0.0 if inp.mission.payload_external
                 else inp.mission.payload_kg / PAYLOAD_DENSITY)
        _, fus_w, _ = fuselage_dims_m((v_pay + 5e-4 + AVIONICS_VOLUME_M3) * PACKING_MARGIN)
        return pdrag.buildup(dv, inp, inp.mission.cruise_speed_ms, fus_w,
                             hub_faired=inp.hub_faired)["total_CDA"]

    def rng(lo, hi, n):
        return [lo + (hi - lo) * i / (n - 1) for i in range(n)]

    corners = itertools.product(rng(*b.aspect_ratio, 3), rng(*b.rotor_radius_m, 3),
                                rng(*b.taper, 3), rng(*b.sweep_deg, 2))
    checked = 0
    for AR, R, tp, sw in corners:
        dv = DesignVars(span_m=2.0, aspect_ratio=AR, taper=tp, sweep_deg=sw,
                        twist_deg=-1.5, rotor_radius_m=R, airfoil="naca4412")
        assert cda(dv) > 0.0, f"non-positive component CDA at AR{AR} R{R} taper{tp}"
        checked += 1

    random.seed(0)
    for _ in range(24):
        dv = DesignVars(
            span_m=2.0, aspect_ratio=random.uniform(*b.aspect_ratio),
            taper=random.uniform(*b.taper), sweep_deg=random.uniform(*b.sweep_deg),
            twist_deg=random.uniform(*b.twist_deg),
            rotor_radius_m=random.uniform(*b.rotor_radius_m),
            airfoil=random.choice(["naca4412", "clarky", "naca2412", "sd7037"]))
        assert cda(dv) > 0.0, f"non-positive component CDA at {dv}"
        checked += 1

    assert checked >= 70

    # and the flag must be read, not re-defaulted: turning it off is the ONLY way to
    # get zero, and it must cost L/D when on
    on = mission.evaluate(DV, DesignInputs(model_component_drag=True))
    off = mission.evaluate(DV, DesignInputs(model_component_drag=False))
    assert on.cruise_LD < off.cruise_LD
    assert DesignInputs().model_component_drag is True, (
        "the dataclass default flipped; `mission._component_CDA` reads the field "
        "directly now, so this changes what every un-parameterised call models")


def test_no_getattr_default_disagrees_with_the_dataclass():
    """`getattr(inp, "x", D)` is a SECOND default for `x`, and it drifts.

    Found 2026-08-28: `mission._component_CDA` read
    `getattr(inp, "model_component_drag", False)` while `DesignInputs` defaults it to
    True. Nothing failed -- a real `DesignInputs` always has the attribute, so the
    fallback never fired -- but the file said the opposite of the config, and any
    duck-typed input would have been modelled with no component drag in `mission` and
    with component drag in `flight_envelope`, which defaults the same flag to True.

    This is the same defect class as the mass and reliability findings this session: one
    quantity, two sources, and the copy does not follow when the original changes. The
    other 35 in-tree fallbacks agree today; this keeps them agreeing.
    """
    import re
    from pathlib import Path

    from tiltrotor.config import DesignInputs

    inp = DesignInputs()
    pat = re.compile(r'getattr\(\s*inp\s*,\s*["\'](\w+)["\']\s*,\s*([^)]+?)\s*\)')
    src_dir = Path(__file__).resolve().parent.parent / "src" / "tiltrotor"

    # `tilt` is compared against a sentinel (`== TiltConfig.FRONT2`), not substituted for
    # a value, so a None fallback there is a presence test rather than a second default.
    ALLOWED_SENTINELS = {"tilt"}

    disagree = []
    checked = 0
    for path in sorted(src_dir.glob("*.py")):
        for lineno, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
            # Code only. A comment that QUOTES a fallback is prose, and scanning it made
            # the first run of this test flag the very line whose fix it was documenting
            # -- the same way the reliability gate guard first matched a docstring.
            code = line.split("#", 1)[0]
            for name, raw in pat.findall(code):
                if name in ALLOWED_SENTINELS or not hasattr(inp, name):
                    continue
                checked += 1
                try:
                    fallback = eval(raw, {"__builtins__": {}}, {})
                except Exception:
                    continue                       # not a literal; nothing to compare
                actual = getattr(inp, name)
                if fallback != actual and str(fallback) != str(actual):
                    disagree.append(f"{path.name}:{lineno} getattr(inp, {name!r}, "
                                    f"{raw}) vs DesignInputs.{name} = {actual!r}")

    assert checked >= 25, "the fallback scan found almost nothing; the pattern broke"
    assert not disagree, (
        "these fallbacks disagree with the dataclass, so the same input has two "
        "defaults:\n  " + "\n  ".join(disagree) +
        "\nRead the field directly instead of re-defaulting it.")
