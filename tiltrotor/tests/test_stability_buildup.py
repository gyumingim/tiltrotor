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


def test_the_tandem_rear_wing_station_matches_the_geometry():
    """Two files place the rear wing and they must not drift.

    `geometry.build_airplane` puts the rear panel at `x_le = 2.5 * c_root`, and
    `layout.REAR_WING_X_LE_OVER_ROOT` is what `tandem_neutral_point` uses to work out
    the arm. If they disagree, the neutral point is computed for an aeroplane that is
    not the one being drawn or run through AVL -- and nothing would raise, because both
    halves are individually sensible.

    This is the same defect class as the constants this repo has been un-duplicating all
    session, with one difference: the number in `geometry` is a bare literal inside a
    function, so an AST scan for module-level constants cannot see it. Hence the
    hand-written check.
    """
    import inspect
    import re

    from tiltrotor import geometry
    from tiltrotor.layout import REAR_WING_X_LE_OVER_ROOT

    # Single-sourced in `config` on 2026-08-29 -- there were THREE copies of the 2.5:
    # `geometry.build_airplane` (what AVL and the polars see), `export._wings` (what the
    # CAD and the drawings see) and `layout` (what the neutral-point arm is measured
    # from). Drift between any two means the aeroplane being analysed is not the one
    # being drawn, and nothing raises. So the check is now that no file has its own.
    # FOUR files place this wing now: geometry (what AVL and the polars see), export
    # (drawings), solid (the CAD body) and layout (the neutral-point arm). The first
    # single-sourcing pass caught three and missed `solid`, which is exactly why the
    # check enumerates them instead of naming two.
    from tiltrotor import export, solid
    for mod, fn in ((geometry, geometry.build_airplane), (export, export._wings),
                    (solid, solid.build_parts)):
        src = inspect.getsource(fn)
        assert "REAR_WING_X_LE_OVER_ROOT" in src, (
            f"{mod.__name__} places the rear wing with its own number again; it must "
            "read the one in `config`")
        assert not re.search(r"[\d.]+\s*\*\s*c_root", src.replace(
            "REAR_WING_X_LE_OVER_ROOT * c_root", "")), (
            f"{mod.__name__} still has a bare literal times c_root")
    assert abs(REAR_WING_X_LE_OVER_ROOT - 2.5) < 1e-9, (
        "the rear-wing station moved. That is a real configuration change -- the tandem "
        "neutral point, the CAD and the polars all follow it, so re-run the tandem trade")


def test_the_tandem_neutral_point_behaves_like_a_tandem():
    """Directions that would be invisible if the formula were wrong in sign or weight."""
    from tiltrotor.config import DesignVars
    from tiltrotor.stability_buildup import tandem_neutral_point

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")

    near = tandem_neutral_point(dv, x_le_rear_over_mac=1.0)
    far = tandem_neutral_point(dv, x_le_rear_over_mac=3.0)
    assert far["np_mac"] > near["np_mac"], (
        "moving the rear wing aft must move the neutral point aft; if it does not, the "
        "area-weighted sum has lost the arm")
    assert far["de_da_rear"] < near["de_da_rear"], (
        "a rear wing further back flies in less downwash")
    assert 0.0 < near["rear_weight_fraction"] < 0.5, (
        f"the rear panel carries {near['rear_weight_fraction']:.2f} of the stabilising "
        "weight; equal areas discounted by downwash and eta must give it LESS than half")

    # the fuselage moves it forward, exactly as in the monoplane build-up
    clean = tandem_neutral_point(dv, x_le_rear_over_mac=2.0)
    bodied = tandem_neutral_point(dv, x_le_rear_over_mac=2.0, fus_volume_m3=0.006)
    assert bodied["np_mac"] < clean["np_mac"]
    assert bodied["fuselage_shift_mac"] < 0.0


def test_the_analytic_neutral_point_agrees_with_the_vlm_for_both_configurations():
    """The monoplane's analytic NP matched AVL to 0.004 MAC. The tandem's was 0.14 out.

    `downwash_gradient` is the USAF DATCOM correlation for a small horizontal TAIL well
    behind a wing. A tandem's rear panel is the same size as the front and about 1.7 MAC
    behind, and the analytic model additionally gives the FRONT panel clean air -- it has
    no term for the upwash the rear panel induces on it. Both omissions push the neutral
    point aft, and measured against AVL they did: analytic 0.982 MAC against a VLM 0.843,
    so a tandem designed to a 0.150 static margin really had about 0.011.

    `tandem_downwash_ratio` is the VLM calibration that closes it -- 9 geometries over
    panel AR 16-26 and arm/span 0.10-0.30, fitted to 1.5% max error. What is checked here
    is the AGREEMENT, per configuration, because that is the claim; the monoplane is the
    control that says the machinery was never the problem.

    The tandem's residual is the fuselage: AVL is given no body, so the analytic result
    keeps its Munk shift (-0.026 MAC) that the VLM cannot see. That is the whole
    remaining gap, which is why the bound below is tighter for the like-for-like number.
    """
    import dataclasses
    from tiltrotor import mission, verify
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.layout import compute_layout

    if not verify.binaries_available():
        import pytest
        pytest.skip("AVL not available")

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    cases = (("monoplane", DesignInputs(tilt=TiltConfig.FRONT2, n_wings=1)),
             ("tandem", dataclasses.replace(
                 DesignInputs(tilt=TiltConfig.FRONT2, n_wings=2), rotor_solidity=0.12)))
    for tag, inp in cases:
        res = mission.evaluate(dv, inp)
        assert res.feasible, f"{tag}: {res.reason}"
        lay = compute_layout(dv, inp, res)
        avl_np = verify.verify(dv, inp, res)["avl"]["Xnp_m"] / dv.mean_chord_m
        gap = lay.np_mac - avl_np
        assert abs(gap) < 0.05, (
            f"{tag}: analytic neutral point {lay.np_mac:.4f} MAC against AVL "
            f"{avl_np:.4f} -- {gap:+.4f} MAC apart. A static margin designed against a "
            "neutral point the VLM does not agree with is not a margin")
        # and the analytic answer must not be OPTIMISTIC: a neutral point aft of the
        # VLM's is a margin the aircraft does not have
        assert gap < 0.02, (
            f"{tag}: the analytic neutral point is {gap:+.4f} MAC AFT of AVL's, which "
            "overstates the static margin by that much")


def test_the_tandem_downwash_calibration_is_bounded_and_monotone():
    """The VLM ratio is a fit, so its shape and its limits are what must hold.

    Measured ratios ran 1.78-2.51 over the sampled box (panel AR 16-26, arm/span
    0.10-0.30), rising with panel aspect ratio and falling with arm. Both directions are
    physical: a higher-AR wing has less far-field downwash so the small-tail correlation
    under-reads it by more, and the near-field enhancement decays with distance. Outside
    the box the ratio is clamped rather than extrapolated.
    """
    from tiltrotor.stability_buildup import (TANDEM_DOWNWASH_RATIO_BOUNDS,
                                             tandem_downwash_ratio)
    lo, hi = TANDEM_DOWNWASH_RATIO_BOUNDS
    for ar in (16.0, 20.86, 26.0):
        for lb in (0.105, 0.165, 0.295):
            r = tandem_downwash_ratio(ar, lb)
            assert lo <= r <= hi, f"AR {ar} l/b {lb} -> {r:.3f} outside {lo}-{hi}"
    # monotone in each variable, inside the box
    assert tandem_downwash_ratio(26.0, 0.165) > tandem_downwash_ratio(16.0, 0.165)
    assert tandem_downwash_ratio(20.86, 0.105) > tandem_downwash_ratio(20.86, 0.295)
    # clamped, not extrapolated, far outside it
    assert tandem_downwash_ratio(200.0, 0.001) == hi
    assert tandem_downwash_ratio(1.0, 50.0) == lo


def test_the_multhopp_integral_collapses_to_munk_on_an_undisturbed_body():
    """Multhopp eq. 3.6, used as a self-check the SOURCE hands us.

    The strip form is (1/q) dM_R/dalpha = -(pi/2) INTEGRAL b_R^2 (dbeta/dalpha) dx.
    Multhopp states, and the verified quote reads: "For surfaces of revolution on
    which the flow is not disturbed by the presence of the wing, we get, because
    beta = constant ... = - 2 vol. or the same result as Munk's for the free moments
    of airship hulls."

    So with the wing's flow field switched off (dbeta/dalpha = 1 everywhere) the
    integral must return exactly 2 x volume. That is a validation of the quadrature,
    the width distribution and the constant all at once, against the paper rather
    than against a remembered number -- and it is why the implementation can be
    trusted to be measuring physics when it DISAGREES with Munk.
    """
    import math
    from tiltrotor.layout import fus_scale, nominal_fuselage_m

    dv = DesignVars(span_m=2.0, aspect_ratio=11.58, taper=0.428, sweep_deg=1.8,
                    twist_deg=-4.56, rotor_radius_m=0.1354, airfoil="naca4412")
    inp = DesignInputs()
    L, W, H, vol, _fin = nominal_fuselage_m(dv, inp)
    assert abs(W / H - 1.0) < 1e-6, (
        "this identity is stated for a BODY OF REVOLUTION; the pod cross-section is "
        f"no longer circular (W {W:.4f} vs H {H:.4f}), so compare against the "
        "elliptic volume instead of assuming it still holds")

    n = 20000
    dx = L / n
    integral = sum((W * fus_scale(((i + 0.5) * dx) / L)) ** 2 for i in range(n)) * dx
    munk_form = (math.pi / 2.0) * integral
    assert abs(munk_form / (2.0 * vol) - 1.0) < 0.01, (
        f"(pi/2)*INTEGRAL b^2 dx = {munk_form:.6f} m^3 against 2*vol = {2 * vol:.6f}; "
        "the strip integral does not reduce to Munk's airship result, so either the "
        "quadrature, the width profile or the leading constant is wrong")


def test_multhopp_and_munk_bracket_the_body_couple_with_munk_conservative():
    """Two methods for one quantity -- so difference them, and know which way it errs.

    `fuselage_Cm_alpha` (Munk) treats the pod as an ISOLATED body: apparent-mass
    factor times 2*Vol, with no knowledge of the wing it is bolted to.
    `fuselage_Cm_alpha_multhopp` puts it in the wing's flow field, where the covered
    section contributes nothing and the aft body only (1 - de/da).

    Measured on the confirmed aircraft (2026-09-01): Munk 2.26% chord against
    Multhopp 1.78% -- BOTH inside Multhopp's own Table I validation band for real
    aircraft (1.4-9.2%), and Munk the larger. That ordering is why Munk stays the
    tail-SIZING driver: it buys a slightly bigger tail (380.7 vs 370.2 cm^2) for a
    margin the body has to eat. If Multhopp ever exceeds Munk here, the conservative
    choice has silently flipped and the sizing rationale needs revisiting.
    """
    import math
    from tiltrotor.layout import (nominal_fuselage_m, compute_layout, TAIL_ARM_FACTOR)
    from tiltrotor.stability_buildup import (downwash_gradient, fuselage_Cm_alpha,
                                             fuselage_Cm_alpha_multhopp)
    from tiltrotor.geometry import _trapezoid_chords
    from tiltrotor.mission import evaluate

    # THE CONFIRMED AIRCRAFT's inputs, not DesignInputs() -- the bare default is an
    # ALL4 tiltrotor at 2.0 kg payload, which this planform cannot hover.
    import dataclasses
    from tiltrotor.config import TiltConfig
    dv = DesignVars(span_m=2.0, aspect_ratio=11.58, taper=0.428, sweep_deg=1.8,
                    twist_deg=-4.56, rotor_radius_m=0.1354, airfoil="naca4412")
    _b = DesignInputs(tilt=TiltConfig.LIFT_CRUISE, n_wings=1)
    inp = dataclasses.replace(_b, rotor_solidity=0.0891, rotor_tip_speed_ms=133.9,
                              motor_shear_stress_Pa=8.38e3,
                              mission=dataclasses.replace(_b.mission, payload_kg=1.0))
    res = evaluate(dv, inp)
    assert res.feasible, res.reason
    lay = compute_layout(dv, inp, res)

    L, W, _H, vol, fineness = nominal_fuselage_m(dv, inp)
    S, MAC, AR, b = dv.wing_area_m2, dv.mean_chord_m, dv.aspect_ratio, dv.span_m
    CLa = 2 * math.pi * AR / (AR + 2)
    de_da = downwash_gradient(AR, dv.taper, TAIL_ARM_FACTOR * MAC, b,
                              tail_height_m=0.0, sweep_c4_deg=dv.sweep_deg)
    c_root = _trapezoid_chords(S, b, dv.taper)[0]
    x_le_on_body = L / 2.0 - lay.x_cg_mm / 1000.0

    cm_munk = fuselage_Cm_alpha(vol, S, MAC, fineness)
    cm_mult = fuselage_Cm_alpha_multhopp(L, W, x_le_on_body, c_root, S, MAC, de_da)
    pct_munk, pct_mult = 100 * cm_munk / CLa, 100 * cm_mult / CLa

    for name, pct in (("Munk", pct_munk), ("Multhopp", pct_mult)):
        assert 1.4 <= pct <= 9.2, (
            f"{name} puts the body's neutral-point shift at {pct:.2f}% of chord, "
            "outside the 1.4-9.2% band Multhopp's Table I measured on seven real "
            "aircraft. One of the two models has stopped describing an aeroplane")
    assert cm_munk > cm_mult, (
        f"Multhopp ({pct_mult:.2f}%) now exceeds Munk ({pct_munk:.2f}%). Munk is the "
        "tail-sizing driver precisely because it was the conservative one; that "
        "rationale no longer holds")
    assert cm_mult > 0.5 * cm_munk, (
        f"the two body models disagree by more than 2x ({pct_munk:.2f}% vs "
        f"{pct_mult:.2f}%); at that point they are not two estimates of one quantity")


def test_dihedral_and_incidence_reach_the_aircraft_and_move_the_right_things():
    """Both were ABSENT from DesignVars until 2026-09-02, and no test could have said so.

    A missing design variable has no wrong value to assert on: the suite can only check
    that a number is right, never that a number exists. AVL was handed a wing with
    z = 0 at root and tip, so every lateral result this project published was for a
    flat wing held stable by its fin alone -- and the gap was found by a user looking
    at the 3-view, not by 450 tests. `docs/DESIGN_GAPS.md` is the standing answer.

    What is locked here is the MECHANISM of each, so a future refactor that silently
    drops one from the geometry gets caught:

      dihedral  -> tip rises, Clb goes MORE negative (roll stability), spiral
                   time-constant lengthens. The classic cost is directional: Cnb falls
                   as the fin sees less of the sideslip, so a design leaning on
                   dihedral has to keep the fin honest.
      incidence -> rotates the whole surface, so BOTH sections' twist shifts by it and
                   the tip's washout relative to the root is unchanged.
    """
    import dataclasses
    from tiltrotor import flightdynamics as fdm, geometry
    from tiltrotor.config import TiltConfig
    from tiltrotor.mission import evaluate

    def dv_at(**kw):
        base = dict(span_m=2.0, aspect_ratio=11.58, taper=0.428, sweep_deg=1.8,
                    twist_deg=-4.56, rotor_radius_m=0.1354, airfoil="naca4412")
        return DesignVars(**{**base, **kw})

    _b = DesignInputs(tilt=TiltConfig.LIFT_CRUISE, n_wings=1)
    inp = dataclasses.replace(_b, rotor_solidity=0.0891, rotor_tip_speed_ms=133.9,
                              motor_shear_stress_Pa=8.38e3,
                              mission=dataclasses.replace(_b.mission, payload_kg=1.0))

    # --- geometry: the tip has to actually rise, by the angle asked for -------------
    import math
    flat = geometry.build_airplane(dv_at(dihedral_deg=0.0), 1).wings[0]
    cranked = geometry.build_airplane(dv_at(dihedral_deg=4.0), 1).wings[0]
    assert float(flat.xsecs[1].xyz_le[2]) == 0.0, "the flat wing is no longer flat"
    z_tip = float(cranked.xsecs[1].xyz_le[2])
    expect = 1.0 * math.tan(math.radians(4.0))          # half span 1.0 m
    assert abs(z_tip - expect) < 1e-6, (
        f"4 deg of dihedral raised the tip {z_tip:.4f} m against {expect:.4f} expected; "
        "the angle is not reaching the surface AVL is given")

    # --- incidence rotates the SURFACE, not just the tip ----------------------------
    inc = geometry.build_airplane(dv_at(incidence_deg=2.0), 1).wings[0]
    tw = [float(x.twist) for x in inc.xsecs]
    assert abs(tw[0] - 2.0) < 1e-9, "incidence did not reach the root section"
    assert abs((tw[1] - tw[0]) - (-4.56)) < 1e-9, (
        f"washout root->tip is {tw[1] - tw[0]:.3f} deg with incidence on; incidence must "
        "shift both sections equally and leave the twist BETWEEN them alone")

    # --- and it moves the derivative it exists for ----------------------------------
    got = {}
    for g in (0.0, 4.0):
        dv = dv_at(dihedral_deg=g)
        res = evaluate(dv, inp)
        assert res.feasible, res.reason
        md = fdm.flight_modes(dv, inp, res)
        d = md.get("derivatives")
        assert d is not None, (
            "flight_modes computes Clb, uses it for the spiral mode, and does not "
            "return it -- so nothing can check the roll stability dihedral is for")
        got[g] = (d["Clb"], d["Cnb"], md["spiral"]["tau_s"])
    (clb0, cnb0, sp0), (clb4, cnb4, sp4) = got[0.0], got[4.0]
    assert clb0 < 0 and clb4 < 0, "Clb must be negative (roll away from the sideslip)"
    assert clb4 < clb0 - 0.02, (
        f"4 deg of dihedral moved Clb {clb0:+.5f} -> {clb4:+.5f}; that is the whole "
        "point of dihedral and it is barely responding")
    assert cnb4 < cnb0, (
        "dihedral should COST directional stability (the fin sees less sideslip); "
        f"Cnb went {cnb0:+.5f} -> {cnb4:+.5f}, so the trade has vanished and one of the "
        "two derivatives is not being computed from the same geometry")
    assert sp4 > sp0, f"spiral time-constant {sp0:.1f} -> {sp4:.1f} s: dihedral should lengthen it"


def test_the_wing_stalls_at_the_root_and_washout_is_what_makes_it():
    """Root-first or tip-first is the difference between a nose drop and a wing drop.

    A wing that stalls inboard loses lift where the ailerons are not, so it pitches
    down with roll control intact. A wing that stalls at the TIP loses the aileron
    first and drops a wing. The tool had no opinion: CLmax was one number for the
    whole wing, so `twist_deg` -- a design variable the optimiser moves freely -- had
    no consequence anywhere. It does now.

    Measured 2026-09-03 on the confirmed aircraft: with its -4.56 deg of washout the
    first station to run out of margin is at 9% span (root-first, safe); take the
    washout away and it moves to 58% span and the wing goes tip-first. The taper is
    what drives it -- 0.428 puts a small chord where the elliptic load still wants
    lift -- and washout is the classic fix. So the aircraft's twist is not incidental.

    Two honest scopes are locked here as well, because a model whose limits are not
    tested will be trusted past them:
      * stations stop at 0.90 span. Right at the tip the elliptic load goes to zero
        while the washout term does not, and simple superposition drives cl negative
        (measured -0.07 at 0.98 before the limit was set). The missing piece is the
        induced angle, which needs a real spanwise solve.
      * every local cl must be POSITIVE. A level-cruise wing does not carry download,
        and the two earlier versions of this function both produced tips that did.
    """
    import dataclasses
    from tiltrotor.config import TiltConfig
    from tiltrotor.mission import evaluate
    from tiltrotor.stability_buildup import stall_progression

    def dv_at(**kw):
        base = dict(span_m=2.0, aspect_ratio=11.58, taper=0.428, sweep_deg=1.8,
                    twist_deg=-4.56, rotor_radius_m=0.1354, airfoil="naca4412")
        return DesignVars(**{**base, **kw})

    _b = DesignInputs(tilt=TiltConfig.LIFT_CRUISE, n_wings=1)
    inp = dataclasses.replace(_b, rotor_solidity=0.0891, rotor_tip_speed_ms=133.9,
                              motor_shear_stress_Pa=8.38e3,
                              mission=dataclasses.replace(_b.mission, payload_kg=1.0))

    dv = dv_at()
    res = evaluate(dv, inp)
    assert res.feasible, res.reason
    d = stall_progression(dv, inp, res)

    assert d["root_first"], (
        f"the confirmed aircraft now stalls first at {d['first_stall_eta']:.2f} span. "
        "Tip-first means it drops a wing instead of its nose, and its washout is "
        "supposed to prevent exactly that")
    assert min(d["cl_local"]) > 0.0, (
        f"a station carries cl = {min(d['cl_local']):+.3f} in level cruise. A wing does "
        "not pull down at any station here; the washout is being applied to the lift "
        "coefficient instead of to the angle of attack again")
    assert d["outboard_station_limit"] <= 0.95, (
        "the model claims stations past 0.95 span, where its superposition breaks down")

    flat = stall_progression(dv_at(twist_deg=0.0), inp, evaluate(dv_at(twist_deg=0.0), inp))
    assert not flat["root_first"], (
        f"with the washout removed the wing still stalls root-first (at "
        f"{flat['first_stall_eta']:.2f}). Then washout is not what is buying the safe "
        "progression and the aircraft's -4.56 deg has no justification")
    assert flat["first_stall_eta"] > d["first_stall_eta"] + 0.2, (
        "removing washout must move the first stall outboard by a visible margin")
