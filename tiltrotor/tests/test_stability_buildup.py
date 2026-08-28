"""Wing + fuselage + tail neutral point — the one module the test suite never named.

`stability_buildup` exists to correct an OPTIMISTIC number: the tool sized the tail
against a wing+tail neutral point and reported that as the aircraft's static margin,
with the fuselage — which is destabilising — absent. On this airframe the body eats
~3.5% MAC, so a "15%" margin was really ~11.5%. A module whose whole job is to remove
optimism from a safety number, and no test named it. This is that test.

What is locked here:

1. The three physics directions, each of which would be invisible if inverted: a
   fuselage destabilises, a tail further aft flies in less downwash, and a higher
   aspect ratio leaves less downwash behind it.
2. Munk's couple is proportional to VOLUME, exactly. That is the whole content of
   NACA TR-184 in this context, and a fuselage term that has picked up an area or a
   length term instead would still look plausible.
3. The correction actually reaches the aircraft: a bigger body must buy a bigger tail,
   because the tail is sized so the target margin survives the body.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor import stability_buildup as sb
from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.layout import compute_layout
from tiltrotor.mission import evaluate

DV = DesignVars(span_m=2.0, aspect_ratio=10.0, taper=0.5, sweep_deg=1.0,
                twist_deg=-1.5, rotor_radius_m=0.16, airfoil="naca4412")


def test_apparent_mass_factor_tends_to_one_for_a_slender_body():
    """(k2-k1) -> 1 as fineness -> infinity; ~0.9-0.95 at aircraft fineness."""
    vals = [sb.apparent_mass_factor(f) for f in (3.0, 5.0, 6.7, 10.0, 20.0)]
    assert all(b >= a for a, b in zip(vals, vals[1:])), f"not monotone: {vals}"
    assert 0.85 <= vals[0] < vals[-1] <= 1.0
    assert 0.90 <= sb.apparent_mass_factor(6.7) <= 0.95, (
        "at the fineness of an aircraft fuselage the factor should sit in the "
        "0.90-0.95 the docstring cites")


def test_munk_couple_is_exactly_proportional_to_volume():
    """Cm_alpha_fus = (k2-k1) * 2 * Vol / (S * MAC). Volume, not area, not length."""
    base = sb.fuselage_Cm_alpha(0.002, 0.4, 0.2, 6.7)
    assert base > 0.0, "a fuselage must DEstabilise: positive Cm_alpha"
    for factor in (2.0, 4.0, 7.5):
        got = sb.fuselage_Cm_alpha(0.002 * factor, 0.4, 0.2, 6.7)
        assert abs(got / base - factor) < 1e-9, (
            f"doubling volume {factor}x changed Cm_alpha by {got / base:.4f}x; Munk's "
            "couple is linear in volume and anything else means a length or area term "
            "has crept in")
    assert sb.fuselage_Cm_alpha(0.0, 0.4, 0.2, 6.7) == 0.0
    assert sb.fuselage_Cm_alpha(-1.0, 0.4, 0.2, 6.7) == 0.0, "negative volume clamped"


def test_downwash_knows_where_the_tail_is():
    """The far-field form 2*CL_alpha/(pi*AR) does not, which is why DATCOM replaced it."""
    def de(ar=10.0, arm=0.5, height=0.0):
        return sb.downwash_gradient(ar, 0.5, arm, 2.0, tail_height_m=height,
                                    sweep_c4_deg=1.0)

    arms = [de(arm=L) for L in (0.3, 0.5, 0.8, 1.2, 2.0)]
    assert all(b < a for a, b in zip(arms, arms[1:])), (
        f"downwash does not fall as the tail moves aft: {arms}. If tail position "
        "stops mattering, the estimate has fallen back to the far-field limit and "
        "tail placement has become a free variable that changes nothing")

    ars = [de(ar=AR) for AR in (5.0, 8.0, 12.0, 16.0)]
    assert all(b < a for a, b in zip(ars, ars[1:])), f"not falling with AR: {ars}"

    heights = [de(height=h) for h in (0.0, 0.1, 0.3)]
    assert all(b < a for a, b in zip(heights, heights[1:])), (
        f"raising the tail out of the wake does not reduce downwash: {heights}")

    assert de(ar=3.0, arm=0.2) <= 0.95, "the estimate must stay clamped below 1"


def test_the_fuselage_moves_the_neutral_point_forward():
    kw = dict(x_ac_wing=0.25, V_H=0.5, eta_t=0.9, de_da=0.3, CL_alpha_wing=5.0)
    clean = sb.neutral_point(Cm_alpha_fus=0.0, **kw)
    bodied = sb.neutral_point(Cm_alpha_fus=0.25, **kw)
    assert clean["np_mac"] == clean["np_wing_tail_mac"]
    assert bodied["np_mac"] < bodied["np_wing_tail_mac"], (
        "a fuselage must move the neutral point FORWARD; if it moves aft the sign of "
        "the Munk term has been flipped and every static margin this tool reports is "
        "optimistic by that amount")
    assert bodied["fuselage_shift_mac"] < 0.0, "negative = forward, per the docstring"
    assert abs(bodied["np_wing_tail_mac"] - bodied["np_mac"] - 0.05) < 1e-9, (
        "Cm_alpha_fus 0.25 over CL_alpha 5.0 is a 0.05 MAC shift")


def test_the_correction_reaches_the_aircraft_a_bigger_body_buys_a_bigger_tail():
    """The point of the module: the tail is sized so the target margin survives the body.

    Payload sets the pod volume, so a heavier payload is a bigger fuselage. If the tail
    did not grow with it, the reported margin would be the wing+tail number again.
    """
    small = DesignInputs()
    big = DesignInputs()
    big.mission.payload_kg = 3.2

    lay_s = compute_layout(DV, small, evaluate(DV, small))
    lay_b = compute_layout(DV, big, evaluate(DV, big))

    vol_s = lay_s.fus_len_mm * lay_s.fus_width_mm * lay_s.fus_height_mm
    vol_b = lay_b.fus_len_mm * lay_b.fus_width_mm * lay_b.fus_height_mm
    assert vol_b > vol_s, "the heavier payload did not make a bigger pod"
    assert lay_b.tail.S_h_m2 > lay_s.tail.S_h_m2, (
        f"the horizontal tail did not grow with the body ({lay_s.tail.S_h_m2:.5f} -> "
        f"{lay_b.tail.S_h_m2:.5f} m2). The fuselage term is computed but is not sizing "
        "the tail, so the reported static margin is the wing+tail number again")

    out = sb.buildup(DV, lay_s)
    assert out["np_mac"] < out["np_wing_tail_mac"]
    assert isinstance(sb.report(DV, lay_s), str)


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
