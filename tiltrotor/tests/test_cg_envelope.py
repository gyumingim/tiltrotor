"""CG / loading-envelope tests — run: .venv/Scripts/python.exe tests/test_cg_envelope.py

Verifies the loading-state sweep is consistent with the layout's single-source weight
balance, shifts the CG in the physically-correct direction per case, and honestly
reports the (real) marginal payload-drop finding. Plain asserts, no pytest.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor.layout import compute_layout
from tiltrotor.cg_envelope import cg_envelope, SM_MIN, SM_MAX

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def _env():
    inp = DesignInputs()
    res = evaluate(DV, inp)
    return cg_envelope(DV, inp, res), compute_layout(DV, inp, res)


def test_nominal_matches_layout_single_source():
    """The nominal case must reproduce the layout's own achieved CG and SM exactly —
    proof the envelope reuses the same weight model rather than a duplicate."""
    e, lay = _env()
    nom = e["cases"]["nominal"]
    assert abs(nom["cg_mm"] - lay.cg_actual_mm) < 1e-6
    assert abs(nom["static_margin"] - lay.static_margin_actual) < 1e-9


def test_case_directions_physical():
    """Each loading perturbation must move the CG in the physically-correct direction:
    payload packed fwd/aft -> CG fwd/aft; battery fwd/aft -> CG fwd/aft."""
    e, _ = _env()
    c = e["cases"]
    assert c["payload_fwd"]["cg_mm"] < c["nominal"]["cg_mm"]
    assert c["payload_aft"]["cg_mm"] > c["nominal"]["cg_mm"]
    assert c["battery_fwd"]["cg_mm"] < c["nominal"]["cg_mm"]
    assert c["battery_aft"]["cg_mm"] > c["nominal"]["cg_mm"]


def test_limits_and_travel_consistent():
    """CG limits follow from the SM band; travel is the span of the case CGs; the
    binding case is the one with the smallest margin."""
    e, _ = _env()
    x_fwd, x_aft = e["cg_limits_mm"]
    assert x_fwd < x_aft                                          # fwd limit ahead of aft
    lo, hi = e["cg_range_mm"]
    assert abs((hi - lo) - e["cg_travel_mm"]) < 1e-9
    b = e["binding_case"]
    assert e["cases"][b]["static_margin"] == min(c["static_margin"]
                                                 for c in e["cases"].values())
    for c in e["cases"].values():
        assert math.isfinite(c["cg_mm"]) and math.isfinite(c["static_margin"])


def test_payload_drop_no_longer_destabilizes():
    """REGRESSION GUARD for the fixed defect: with the old forward payload station
    (-0.08*fus_len) the optimized design went statically UNSTABLE after payload drop
    (SM -0.13). The root fix places droppable payload AT the CG (standard stores
    practice), so dropping it must now barely move the CG and stay inside the band."""
    e, _ = _env()
    nom = e["cases"]["nominal"]["static_margin"]
    absent = e["cases"]["payload_absent"]["static_margin"]
    assert abs(absent - nom) < 0.03            # drop shifts SM only marginally
    assert absent >= SM_MIN - 1e-9             # never below the stability floor
    assert e["envelope_ok"]                    # the whole envelope now clears


def test_sm_band_sane():
    assert 0.0 < SM_MIN < SM_MAX < 0.5


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")


def test_the_cg_envelope_uses_this_configuration_s_neutral_point():
    """Sixth instance of one root cause: `lay.tail is None` read as "monoplane defaults".

    `_weight_balance` had `np_mac = tail.np_mac if tail else X_AC_WING`, which was the
    whole story while only a monoplane could reach it. A tandem has no tail -- the rear
    wing is the stabiliser -- and its neutral point sits near 0.96 MAC. The fallback gave
    0.25, so the swept static margins came out at -0.62 to -0.49 and `envelope_ok` came
    back False: a stable aircraft reported as violently unstable, because this module had
    no way to know what configuration it was in.

    The neutral point now rides on the `Layout`, computed once by whoever knows the
    configuration. Measured after: tandem np 0.957, SM 0.150, swept range 0.086-0.214,
    envelope closes -- and the monoplane is untouched at np 0.400, SM 0.150, 0.089-0.211.
    """
    from tiltrotor import cg_envelope as cge, layout, mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")

    got = {}
    for n_wings in (1, 2):
        inp = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=n_wings)
        res = mission.evaluate(dv, inp)
        lay = layout.compute_layout(dv, inp, res)
        got[n_wings] = (lay, cge.cg_envelope(dv, inp, res, lay))

    mono_lay, mono_env = got[1]
    tand_lay, tand_env = got[2]

    assert tand_lay.tail is None and mono_lay.tail is not None
    assert tand_lay.np_mac > 0.6, (
        f"the tandem neutral point is back at {tand_lay.np_mac:.3f} MAC. Anything near "
        "0.25 is the single-wing default leaking through `tail is None` again, and every "
        "static margin computed from it is meaningless")
    assert abs(mono_lay.np_mac - mono_lay.tail.np_mac) < 1e-12, (
        "the monoplane must still take its neutral point from its sized tail")

    for n_wings, (lay, env) in got.items():
        assert env["np_mac"] == lay.np_mac, (
            f"n_wings={n_wings}: cg_envelope is using {env['np_mac']:.3f} while the "
            f"layout says {lay.np_mac:.3f}; one of them is re-deriving it")
        lo, hi = env["sm_range"]
        assert lo > 0.0, (
            f"n_wings={n_wings}: the aft-most loading state gives a NEGATIVE static "
            f"margin ({lo:.3f}); that is an unstable aeroplane, not a reporting quirk")
        assert env["envelope_ok"], f"n_wings={n_wings}: CG envelope does not close"


def test_the_tandem_fin_mass_reaches_the_balance_not_just_the_total():
    """Charged in one file, unplaced in another -- the session's recurring defect, in
    code written the same session.

    `mission` charges the tandem's fin and boom to MTOW. `_weight_balance` computed
    `m_tail = ... if tail else 0.0`, and a tandem has no `tail`, so 165 g sitting
    690-990 mm aft of a CG at 155 mm was in the weight and absent from the moment. The
    trimming battery then sits where a finless aircraft would want it.

    Measured: with the fin placed, the battery moves to 150.4 mm; without, 218.9 mm --
    68.5 mm of error in the one component whose whole job is to trim the CG.
    """
    from tiltrotor import layout, mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    # AR 10.0 / R 0.150 / naca4412 at sigma 0.12: the tandem stopped hovering at the
    # old reference once the corrected hover download and mass accounting landed, and a
    # balance computed from an infeasible design's masses is not a balance.
    import dataclasses
    dv = DesignVars(span_m=2.0, aspect_ratio=10.0, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.150, airfoil="naca4412")

    def lay_for(add_tail):
        inp = dataclasses.replace(
            DesignInputs(tilt=TiltConfig.FRONT2, n_wings=2, add_tail=add_tail),
            rotor_solidity=0.12)
        res = mission.evaluate(dv, inp)
        assert res.feasible, f"add_tail={add_tail}: {res.reason}"
        return layout.compute_layout(dv, inp, res), res

    with_fin, res_fin = lay_for(True)
    no_fin, res_bare = lay_for(False)

    assert res_fin.mtow_kg > res_bare.mtow_kg + 0.15, (
        "the fin has stopped being charged to MTOW; this test is about it also being "
        "PLACED, which only matters if it is charged")
    assert with_fin.battery_x_mm < no_fin.battery_x_mm - 30.0, (
        f"the battery sits at {with_fin.battery_x_mm:.1f} mm with the fin and "
        f"{no_fin.battery_x_mm:.1f} mm without it. Aft mass must pull the trimming "
        "battery FORWARD; if the two agree, the fin's moment is missing from "
        "`_weight_balance` again and the reported CG is not the aircraft's")
    assert with_fin.balance_ok and no_fin.balance_ok


def test_the_tandem_reports_the_static_margin_it_is_designed_to():
    """`res.static_margin` was 0.0 for a tandem while the layout placed it at 0.15.

    `mission.evaluate` set it only in the monoplane branch, so five consumers read a
    tandem as neutrally stable: the dossier printed "Static margin 0% MAC", `flight`
    computed a zero elevator-to-trim requirement out of it, `jsbsim_fdm` floored it at
    0.05, and `substantiation` and `verify` reported it.

    The second half of this test is the near-miss that fixing it produced. The tandem's
    static margin and its FIN are set in the same `elif inp.n_wings == 2` branch, and
    adding a second such branch above made the fin one unreachable -- MTOW fell 410 g
    (166 g of hardware times the growth factor) from what should have been a change to a
    reported field alone. A reporting field must not move the mass, so both are checked
    together.
    """
    import dataclasses
    from tiltrotor import bom, mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.layout import compute_layout

    dv = DesignVars(span_m=2.0, aspect_ratio=10.0, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.150, airfoil="naca4412")
    for n_wings, sigma in ((1, 0.11), (2, 0.12)):
        inp = dataclasses.replace(
            DesignInputs(tilt=TiltConfig.FRONT2, n_wings=n_wings), rotor_solidity=sigma)
        res = mission.evaluate(dv, inp)
        assert res.feasible, f"n_wings={n_wings}: {res.reason}"
        lay = compute_layout(dv, inp, res)

        assert abs(res.static_margin - lay.static_margin_actual) < 0.01, (
            f"n_wings={n_wings}: mission reports a static margin of "
            f"{res.static_margin:.4f} and the layout achieves "
            f"{lay.static_margin_actual:.4f}")
        assert res.static_margin > 0.05, (
            f"n_wings={n_wings}: static margin {res.static_margin:.4f} -- a design "
            "reported as nearly neutral is one whose elevator sizing and jsbsim pitch "
            "stiffness are computed from nothing")

        # the fin is still charged: the parts list must sum to the mass model
        rows = bom.compute_bom(dv, inp, res)
        total_g = sum(r.qty * r.unit_mass_g for r in rows)
        assert abs(total_g - res.mtow_kg * 1000) < 1.0, (
            f"n_wings={n_wings}: BOM {total_g:.1f} g against MTOW "
            f"{res.mtow_kg*1000:.1f} g -- something is listed and not charged, or "
            "charged and not listed")
        if n_wings == 2:
            items = {r.item for r in rows}
            assert "Fin (printed)" in items and "Tail boom (carbon tube)" in items, (
                f"the tandem's fin left the parts list: {sorted(items)}")
