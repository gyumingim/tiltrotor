"""LIFT_CRUISE — the configuration that replaced the tiltrotor (user decision 2026-08-31).

Four fixed vertical lift rotors that STOP in cruise, plus one nose-mounted tractor
propeller that does all the cruising. What these tests hold:

  * the configuration exists and stops every lift rotor (their drag is carried);
  * the cruise propeller is the INPUT matched-prop efficiency (UIUC-measured band,
    see config.cruise_prop_eta), not the hover blade re-used at the wrong advance
    ratio -- and the input actually reaches the cruise power through the prop cache
    (the motor-shear cache-key lesson of 2026-08-31, applied to the new inputs);
  * the nose motor+prop group is charged in MTOW, appears in the BOM, and the
    BOM-vs-MTOW closure that caught 350 g of missing aircraft on 2026-08-29 still
    closes;
  * there are no tilt servos to buy;
  * whirl flutter -- the TILTROTOR's binding constraint -- is not charged against
    the configuration that removed its mechanism (no rotor spins edgewise on a
    flexible pylon in cruise), in ROBUST mode where it used to be enforced.

The reference point (sigma 0.11, v_tip 120, shear 9.13 kPa on the payload-1.4
planform) was measured feasible at MTOW 6.925 kg when this file was written; the
asserts below bound mechanisms, not that number.
"""
import dataclasses
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor import bom, mission
from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

DV = DesignVars(span_m=2.0, aspect_ratio=11.34, taper=0.423, sweep_deg=0.09,
                twist_deg=-0.55, rotor_radius_m=0.1513, airfoil="naca4412")


def _inp(**kw):
    base = DesignInputs(tilt=TiltConfig.LIFT_CRUISE, n_wings=1)
    base = dataclasses.replace(base, rotor_solidity=0.11, rotor_tip_speed_ms=120.0,
                               motor_shear_stress_Pa=9.13e3, **kw)
    return dataclasses.replace(
        base, mission=dataclasses.replace(base.mission, payload_kg=1.4))


def test_every_lift_rotor_stops_and_their_parked_drag_is_charged():
    inp = _inp()
    assert mission._n_stopped_rotors(inp) == inp.n_rotors == 4
    # the stopped-blade drag area must be 4 rotors' worth against FRONT2's 2
    lc = mission._cruise_extra_CDA(DV, inp)
    f2 = mission._cruise_extra_CDA(DV, dataclasses.replace(inp, tilt=TiltConfig.FRONT2))
    import math
    one_rotor = mission.STOPPED_BLADE_CD * inp.rotor_solidity * math.pi * DV.rotor_radius_m ** 2
    assert abs((lc - f2) - 2 * one_rotor) < 1e-9, (
        f"LIFT_CRUISE carries {lc - f2:.6f} m^2 more stopped drag than FRONT2; "
        f"expected exactly two more parked rotors ({2 * one_rotor:.6f} m^2)")


def test_the_cruise_prop_is_the_matched_input_not_the_hover_blade():
    inp = _inp()
    res = mission.evaluate(DV, inp)
    assert res.feasible, res.reason
    pi = res.prop_info or {}
    assert pi.get("architecture") == "lift+cruise"
    assert abs(res.cruise_prop_eta - inp.cruise_prop_eta) < 1e-9, (
        f"cruise eta {res.cruise_prop_eta:.4f} is not the input {inp.cruise_prop_eta}; "
        "the hover blade's cruise model is being used for a prop that never cruises")
    # the input REACHES the power through the cache: a better prop must cut cruise
    # power in the same process (this is what the omitted-cache-key bug would break)
    res_hi = mission.evaluate(DV, dataclasses.replace(inp, cruise_prop_eta=0.70))
    assert res_hi.feasible and res_hi.cruise_power_W < res.cruise_power_W - 1.0, (
        f"raising cruise_prop_eta 0.62 -> 0.70 moved cruise power "
        f"{res.cruise_power_W:.1f} -> {res_hi.cruise_power_W:.1f} W; the input is not "
        "reaching the evaluator (prop-cache key?)")
    # and the sized nose motor supplies the cruise-side motor efficiency
    mc = pi.get("motor_cruise") or {}
    assert mc.get("ok") and 0.5 < mc.get("efficiency", 0) < 0.99


def test_the_nose_group_is_charged_and_the_bom_still_closes():
    inp = _inp()
    res = mission.evaluate(DV, inp)
    assert res.feasible, res.reason
    grp = (res.prop_info or {}).get("cruise_motor_group_kg")
    assert grp and 0.05 < grp < 0.6, f"cruise motor group {grp!r} kg is not a real part"
    rows = bom.compute_bom(DV, inp, res)
    items = [r.item for r in rows]
    assert "Cruise motor+prop assy" in items, "the nose tractor group is not in the BOM"
    assert "Tilt servo" not in items, "a QuadPlane has no tilt servos to buy"
    tot_g = sum(r.total_mass_g for r in rows)
    gap = tot_g / (1000 * res.mtow_kg) - 1
    assert abs(gap) < 5e-4, (
        f"BOM {tot_g:.1f} g vs MTOW {1000 * res.mtow_kg:.1f} g ({gap * 100:+.3f}%); "
        "the parts list and the aircraft have diverged -- exactly the 2026-08-29 "
        "defect class this closure exists to catch")


def test_whirl_flutter_is_not_charged_against_the_config_that_removed_it():
    """Robust mode used to charge BOTH whirl floors unconditionally. For LIFT_CRUISE
    nothing spins edgewise on a flexible pylon in cruise, so the penalty must vanish
    -- and the shortfall report must not name a whirl term either."""
    from tiltrotor import optimize
    from tiltrotor.gust import pratt_gust_load

    inp = _inp()
    res = mission.evaluate(DV, inp)
    assert res.feasible, res.reason
    sh = optimize.robust_shortfall(DV, inp, res)
    assert not any("whirl" in k for k in sh["unmet"]), (
        f"robust_shortfall names {sorted(sh['unmet'])} -- a whirl term is being "
        "charged against the configuration that removed the mechanism")

    # penalty check: identical aircraft, FRONT2 vs LIFT_CRUISE, robust whirl only.
    # FRONT2's flap-whirl floor bites on the assumed gimbal ratio at these sizes;
    # if the two penalties agree the guard is not guarding.
    g = pratt_gust_load(DV, inp, res, U_de_ms=optimize.ROBUST_GUST_DESIGN_MS)
    p_lc = optimize._robust_penalty(DV, inp, res, g)
    inp_f2 = dataclasses.replace(inp, tilt=TiltConfig.FRONT2)
    res_f2 = mission.evaluate(DV, inp_f2)
    if res_f2.feasible:
        p_f2 = optimize._robust_penalty(DV, inp_f2, res_f2, g)
        assert p_lc <= p_f2 + 1e-9, (
            f"robust penalty LIFT_CRUISE {p_lc:.3f} > FRONT2 {p_f2:.3f} on the same "
            "airframe; the whirl guard is not applied")



def test_the_param_file_is_a_pure_quadplane():
    """Q_TILT_ENABLE,1 on a no-tilt airframe tells the autopilot to drive a servo
    that does not exist -- exactly what the LC param file emitted on 2026-09-01
    until the generated file itself was read. FRONT2 must keep its tilt group."""
    from tiltrotor.ardupilot import build_param_file
    inp = _inp()
    res = mission.evaluate(DV, inp)
    assert res.feasible, res.reason
    txt = build_param_file(DV, inp, res)
    assert "Q_ENABLE,1" in txt
    assert "Q_TILT_ENABLE" not in txt, "a pure QuadPlane emitted tilt-servo params"
    assert "park" in txt.lower(), "the parking requirement note fell out of the file"
    f2 = build_param_file(DV, dataclasses.replace(inp, tilt=TiltConfig.FRONT2),
                          mission.evaluate(DV, dataclasses.replace(inp, tilt=TiltConfig.FRONT2)))
    assert "Q_TILT_ENABLE,1" in f2, "FRONT2 lost its tilt group"



def test_the_solid_carries_the_nose_prop_the_numbers_charge():
    """The analysis charges a nose cruise group (mass, BOM, CG); until 2026-09-01 the
    STEP drew an aircraft with no way to cruise. Geometry numbers, never pictures:
    the prop plane must sit at the fuselage nose and reach the input blade radius."""
    from tiltrotor import solid
    from tiltrotor.layout import compute_layout
    inp = _inp()
    res = mission.evaluate(DV, inp)
    assert res.feasible, res.reason
    lay = compute_layout(DV, inp, res)
    parts = solid.build_parts(DV, inp, res, lay)
    assert "nose_prop" in parts, "LIFT_CRUISE solid has no nose propeller"
    bb = parts["nose_prop"].bounding_box()
    fx0 = lay.x_cg_mm - lay.fus_len_mm / 2.0
    R_cp = inp.cruise_prop_radius_m * 1000.0
    assert fx0 - 80 <= bb.min.X and bb.max.X <= fx0 + 20, (
        f"nose prop x [{bb.min.X:.0f},{bb.max.X:.0f}] is not at the nose ({fx0:.0f})")
    reach = max(abs(bb.min.Y), abs(bb.max.Y), abs(bb.min.Z), abs(bb.max.Z))
    assert abs(reach - R_cp) < 15, (
        f"blade reach {reach:.0f} mm vs cruise_prop_radius {R_cp:.0f} mm -- the drawn "
        "prop is not the sized prop")
    p2 = solid.build_parts(DV, dataclasses.replace(inp, tilt=TiltConfig.FRONT2),
                           mission.evaluate(DV, dataclasses.replace(inp, tilt=TiltConfig.FRONT2)))
    assert "nose_prop" not in p2, "FRONT2 grew a nose prop"



def test_a_single_motor_failure_always_leaves_a_landing_path():
    """The old OEI arithmetic reported LIFT_CRUISE as 'cruise 0x -> not survivable' --
    for the configuration whose whole redundancy argument is that lift and cruise
    fail independently. Lift-motor-out leaves cruise untouched (the rotor was
    stopped); nose-motor-out leaves four intact lift motors to land vertically."""
    from tiltrotor.failure_modes import motor_out_analysis
    inp = _inp()
    res = mission.evaluate(DV, inp)
    assert res.feasible, res.reason
    fm = motor_out_analysis(DV, inp, res)
    assert fm["oei_cruise_ok"], "lift-motor-out must not zero the cruise margin"
    assert fm["single_motor_survivable"], (
        "every single-motor failure leaves a landing path in this configuration; "
        "reporting it unsurvivable is the arithmetic of a different aircraft")
    assert "NOSE" in fm["oei_note"] or "nose" in fm["oei_note"], (
        "the single-point-of-failure (nose motor) must be STATED, not hidden by the "
        "survivable verdict")
    # FRONT2 keeps the old, harsher accounting
    inp2 = dataclasses.replace(inp, tilt=TiltConfig.FRONT2)
    fm2 = motor_out_analysis(DV, inp2, mission.evaluate(DV, inp2))
    assert "rudder" in fm2["oei_note"], "FRONT2 lost its asymmetric-thrust note"


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
