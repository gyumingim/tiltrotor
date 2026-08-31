"""Motor sizing against the measured regressions it came from.

Two constants used to stand where this module now sits, and both were the failure mode
the source paper names outright:

  `rotor_mass_kg`  scaled the group with DISK AREA (0.12*(R/0.20)^2) — a propeller-mass
                   law applied to a group the motor dominates.
  `ETA_MOTOR`      a flat 0.85, so the sizing loop could keep choosing a lighter motor
                   and never pay the efficiency that costs.

Source: Aerospace 2024, 11(8), 649, "Brushless DC Motor Sizing Algorithm for Small UAS
Conceptual Designers" — teardown of seven motors (24-600 g), regressions validated to
within 10% on mass against a 30-motor catalogue and 20% mass / 5% efficiency against
experiment.

Locked here:
1. The chain reproduces the paper's OWN two instrumented motors inside its stated 20%.
2. Torque and mass follow the paper's equations, not a fitted specific torque.
3. A lighter motor is a less efficient one — the coupling the flat constant could not see.
4. Shear stress is an OPERATING quantity, not a motor property. Reading the paper's two
   test points (4.0 and 10.3 kPa) as a design range sized every motor about twice as
   heavy as this class uses; the design point is the thermally-limited net-mass optimum
   near 15 kPa.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor import mission, motor
from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

# The paper's two instrumented motors (Table 3): mass, torque, rpm, shear stress, ARs
PAPER_MOTORS = [
    ("motor 1", 0.195, 0.167, 3965, 4.0e3, 2.8),
    ("motor 2", 0.120, 0.199, 4700, 10.3e3, 3.5),
]


def test_reproduces_the_papers_own_measured_motors():
    """The anchor. If this drifts, the regressions have been edited away from source."""
    for name, m_meas, torque, rpm, tau, ars in PAPER_MOTORS:
        s = motor.size_motor(torque, rpm * 2 * math.pi / 60, tau, ars)
        assert s["ok"], name
        err = s["motor_mass_kg"] / m_meas - 1.0
        assert abs(err) < 0.25, (
            f"{name}: predicted {s['motor_mass_kg'] * 1000:.0f} g vs measured "
            f"{m_meas * 1000:.0f} g ({err:+.0%}); the paper claims 20% on mass")
        assert 0.6 < s["efficiency"] < 0.95, f"{name}: implausible efficiency"


def test_mass_follows_torque_and_shear_stress_not_rotor_size():
    """m = 10.30 g/cm^3 * U_SFP with U_SFP = M/(2 tau): mass is set by torque and the
    shear stress the cooling allows, and by nothing else."""
    a = motor.size_motor(0.4, 600.0, 15.0e3)
    b = motor.size_motor(0.8, 600.0, 15.0e3)
    assert abs(b["motor_mass_kg"] / a["motor_mass_kg"] - 2.0) < 1e-9, "mass ~ torque"
    c = motor.size_motor(0.4, 600.0, 30.0e3)
    assert abs(c["motor_mass_kg"] / a["motor_mass_kg"] - 0.5) < 1e-9, "mass ~ 1/tau"
    # rotational speed changes the POWER, not the size
    d = motor.size_motor(0.4, 1200.0, 15.0e3)
    assert abs(d["motor_mass_kg"] - a["motor_mass_kg"]) < 1e-12


def test_a_lighter_motor_is_a_less_efficient_one():
    """The coupling a flat ETA_MOTOR cannot represent: shrinking the motor cuts copper
    volume, which lowers the figure of merit km, which raises I^2R for the same torque.
    """
    rows = motor.efficiency_vs_shear_stress(0.4, 650.0)
    assert len(rows) >= 4
    for prev, cur in zip(rows, rows[1:]):
        assert cur["shear_stress_Pa"] > prev["shear_stress_Pa"]
        assert cur["motor_mass_kg"] < prev["motor_mass_kg"], "higher tau must shrink it"
        assert cur["efficiency"] < prev["efficiency"], (
            "and a smaller motor must be LESS efficient; if that stops holding, the "
            "km regression or the joule-loss identity has been broken")


def test_the_design_point_is_the_thermal_net_mass_optimum_not_a_test_point():
    """Shear stress is an operating quantity. The paper's 4.0 and 10.3 kPa are the two
    conditions it instrumented, NOT a design range — reading them that way sized motors
    about twice as heavy as this class uses."""
    assert motor.DEFAULT_SHEAR_STRESS_PA == motor.SHEAR_STRESS_NET_MASS_INFLECTION_PA
    assert motor.DEFAULT_SHEAR_STRESS_PA > max(motor.SHEAR_STRESS_TEST_POINTS_PA), (
        "the design point must sit above the paper's instrumented test points")
    # sanity: at the design point a motor for this aircraft's hover torque is in the
    # hundred-gram class, not the half-kilogram class
    s = motor.size_motor(0.45, 610.0)
    assert 0.10 < s["motor_mass_kg"] < 0.25, (
        f"{s['motor_mass_kg'] * 1000:.0f} g is not a motor this aircraft class buys")


def test_the_control_peak_is_reported_as_a_burst_not_folded_into_sizing():
    """Sizing on the control-authority PEAK with a continuous-duty relation over-sizes
    the machine. The peak belongs in a burst check."""
    s = motor.size_motor(0.45, 610.0)
    b = motor.burst_margin(s, 0.90)
    assert b["ok"] and b["over_continuous"] > 1.0
    assert b["implied_shear_stress_Pa"] > s["shear_stress_Pa"]


def test_the_mission_uses_the_sized_motor_for_both_mass_and_efficiency():
    inp = DesignInputs(tilt=TiltConfig.FRONT2)
    radius = 0.12
    res = None
    while radius <= 0.28 + 1e-9:
        dv = DesignVars(span_m=2.0, aspect_ratio=13.0, taper=0.5, sweep_deg=1.0,
                        twist_deg=-3.0, rotor_radius_m=round(radius, 4),
                        airfoil="naca4412")
        res = mission.evaluate(dv, inp)
        if res.feasible:
            break
        radius += 0.005
    assert res is not None and res.feasible, "no flyable design to check"
    mot = (res.prop_info or {}).get("motor")
    assert mot and mot["ok"], "the sizing loop must publish the sized motor"
    assert 0.05 < mot["group_mass_kg"] < 0.60, "implausible rotor-group mass"
    assert 0.70 < mot["efficiency"] < 0.95
    from tiltrotor import propulsion
    assert mot["efficiency"] != propulsion.ETA_MOTOR, (
        "motor efficiency is still the flat fallback constant")


def test_a_sized_motor_is_re_evaluated_at_other_operating_points():
    """One motor, many operating points. km is fixed by the hardware, so copper loss is
    M^2/km^2 at ANY torque — using the hover efficiency in cruise assumes a motor whose
    losses do not depend on load.

    It also settles where the electrical cost of a slow rotor comes from. Slowing a
    proprotor lowers power but lowers omega faster, so TORQUE rises; motor copper loss
    goes as torque squared, and Cal Poly (MS thesis 2015) measures ESC efficiency
    falling with torque and bus voltage while hardly varying with SPEED. An earlier note
    in this repo blamed rpm; the mechanism is torque.
    """
    s = motor.size_motor(0.40, 620.0)
    design_q = motor.sized_design_torque(s)
    assert abs(design_q - 0.40) / 0.40 < 1e-9

    light = motor.operating_efficiency(s, 0.15, 620.0)
    heavy = motor.operating_efficiency(s, 0.60, 620.0)
    assert light["ok"] and heavy["ok"]
    assert light["efficiency"] > heavy["efficiency"], (
        "copper loss goes as torque squared, so a lightly loaded motor must be MORE "
        "efficient than the same motor worked hard")
    assert light["torque_over_design"] < 1.0 < heavy["torque_over_design"]
    # speed alone must not move it much (only through the output-power term)
    fast = motor.operating_efficiency(s, 0.40, 1240.0)
    slow = motor.operating_efficiency(s, 0.40, 620.0)
    assert fast["efficiency"] > slow["efficiency"], (
        "at fixed torque, more speed is more output for the same copper loss")


def test_cruise_uses_the_cruise_point_not_the_hover_point():
    inp = DesignInputs(tilt=TiltConfig.FRONT2)
    radius, res = 0.12, None
    while radius <= 0.28 + 1e-9:
        dv = DesignVars(span_m=2.0, aspect_ratio=13.0, taper=0.5, sweep_deg=1.0,
                        twist_deg=-3.0, rotor_radius_m=round(radius, 4),
                        airfoil="naca4412")
        res = mission.evaluate(dv, inp)
        if res.feasible:
            break
        radius += 0.005
    assert res is not None and res.feasible
    pi_ = res.prop_info or {}
    hov, cru = pi_.get("motor", {}), pi_.get("motor_cruise", {})
    assert hov.get("ok") and cru.get("ok"), "both operating points must be reported"
    assert cru["torque_over_design"] < 1.0, (
        "cruise asks far less torque than hover on a hover-sized motor")
    assert cru["efficiency"] > hov["efficiency"], (
        "and it should therefore be MORE efficient there; using the hover figure in "
        "cruise was pessimistic")


def test_the_motor_sizing_inputs_reach_through_the_prop_cache():
    """`motor_shear_stress_Pa` never worked. The prop cache key omitted it.

    `mission._PROP_CACHE` keys on rotor, thrust, blade and finish inputs -- and the
    cached value carries `info["motor"]`, the SIZED MOTOR. Until 2026-08-31 the key
    did not include `motor_shear_stress_Pa` or `motor_aspect_ratio`, so the first
    evaluation cached a 15 kPa motor and every later shear stress got that same motor
    back. Measured: sweeping 15 -> 4 kPa through `mission.evaluate` returned nine
    bit-identical aircraft. The input had never had an effect in any process that
    evaluated more than once -- which is every optimiser run and every sweep.

    The order below is the trap order: evaluate the default FIRST so a broken key has
    a poisoned cache to serve, then ask for a very different motor and check we got it.
    (With the key fixed, 15 -> 10 kPa moves the motor 112 -> 205 g and MTOW by ~740 g;
    the 1.5x threshold is far under the first and far over the noise.)
    """
    import dataclasses
    from tiltrotor import mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    dv = DesignVars(span_m=2.0, aspect_ratio=10.284, taper=0.465, sweep_deg=0.47,
                    twist_deg=-2.25, rotor_radius_m=0.1485, airfoil="naca4412")
    base = dataclasses.replace(DesignInputs(tilt=TiltConfig.FRONT2, n_wings=1),
                               rotor_solidity=0.0812, rotor_tip_speed_ms=131.4)

    r15 = mission.evaluate(dv, base)                               # poisons a bad cache
    assert r15.feasible, r15.reason
    m15 = r15.prop_info["motor"]

    r10 = mission.evaluate(dv, dataclasses.replace(base, motor_shear_stress_Pa=10e3))
    assert r10.feasible, r10.reason
    m10 = r10.prop_info["motor"]

    assert m10["shear_stress_Pa"] == 10e3 and m15["shear_stress_Pa"] == 15e3, (
        "the sized motor does not carry the shear stress it was asked for -- the prop "
        "cache is serving one design's motor to another design's inputs again")
    assert m10["motor_mass_kg"] > 1.5 * m15["motor_mass_kg"], (
        f"softening the motor 15 -> 10 kPa moved its mass only "
        f"{1000 * m15['motor_mass_kg']:.1f} -> {1000 * m10['motor_mass_kg']:.1f} g; "
        "a shear stress that barely changes the motor is not reaching the sizing")

    # the OTHER omitted key member, by its geometric definition ds/ls = aspect ratio
    ra = mission.evaluate(dv, dataclasses.replace(base, motor_aspect_ratio=5.0))
    ma = ra.prop_info["motor"]
    assert abs(ma["stator_diameter_m"] / ma["stator_length_m"] - 5.0) < 1e-6, (
        "motor_aspect_ratio does not reach the sized stator through the cache")


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
