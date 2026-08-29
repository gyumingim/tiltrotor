"""Pitch-SAS / stability-augmentation tests — run:
    .venv/Scripts/python.exe tests/test_control.py

No pytest dependency; plain asserts so it runs anywhere. The SAS design needs the
bare-airframe short-period mode (flightdynamics.flight_modes), which needs the AVL
binary; tests skip cleanly with a message when it is missing.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def _design():
    """Run the SAS design; return None (and print SKIP) if AVL is unavailable."""
    from tiltrotor import control_design as cd
    inp = DesignInputs()
    d = cd.design_pitch_sas(DV, inp, evaluate(DV, inp))
    if not d.get("available"):
        print("SKIP test_control (no avl.exe; flight_modes unavailable)")
        return None
    return d


def test_sas_improves_short_period():
    """The augmented aircraft must be no worse: more damped OR a better HQ level,
    and it must reach MIL-STD-1797A Level 1 (the whole point of the SAS)."""
    d = _design()
    if d is None:
        return
    bare, aug = d["bare"], d["augmented"]
    # more damped OR a better (lower) handling-qualities level
    assert aug["zeta"] >= bare["zeta"] - 1e-9 or aug["level"] <= bare["level"]
    assert aug["level"] == 1                      # SAS recovers Level 1
    assert aug["level"] <= bare["level"]          # never a regression
    assert d["improved"] is True


def test_gains_finite():
    """Reported feedback gains must be finite real numbers."""
    d = _design()
    if d is None:
        return
    Kq, Ktheta = d["gains"]["Kq"], d["gains"]["Ktheta"]
    assert math.isfinite(Kq) and math.isfinite(Ktheta)


def test_step_response_well_damped():
    """Closed-loop attitude step must settle in finite time with bounded overshoot."""
    d = _design()
    if d is None:
        return
    step = d["step"]
    assert math.isfinite(step["settling_time_s"]) and step["settling_time_s"] > 0
    assert 0.0 <= step["overshoot_pct"] < 100.0    # well-damped, not a wild ring
    assert step["settling_time_s"] < 60.0          # actually settles in a sane time


def test_improved_is_bool():
    """`improved` must be a plain bool (contract for downstream code)."""
    d = _design()
    if d is None:
        return
    assert isinstance(d["improved"], bool)


def test_augmented_cap_in_level1_band():
    """Closed-loop CAP and damping must sit inside the reused Level-1 bands."""
    d = _design()
    if d is None:
        return
    from tiltrotor import handling_qualities as hq
    aug = d["augmented"]
    assert hq.CAP_L1[0] <= aug["CAP"] <= hq.CAP_L1[1]
    assert hq.ZSP_L1[0] <= aug["zeta"] <= hq.ZSP_L1[1]
    assert hq._level_short_period(aug["CAP"], aug["zeta"]) == 1


def test_lqr_alternative_also_level1():
    """The LQR design path is a valid alternative that also reaches Level 1."""
    d = _design()
    if d is None:
        return
    from tiltrotor import control_design as cd
    inp = DesignInputs()
    dl = cd.design_pitch_sas(DV, inp, evaluate(DV, inp), method="lqr")
    assert dl["available"]
    assert dl["augmented"]["level"] == 1
    assert math.isfinite(dl["gains"]["Kq"]) and math.isfinite(dl["gains"]["Ktheta"])


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")


def test_the_modes_are_for_the_condition_the_aircraft_cruises_at():
    """The 6-DOF derivatives came from AVL at a hard-coded alpha = 3 deg.

    Both configurations cruise near 4.18 deg (CL 0.72 per panel), so 3.0 was a nearby but
    different flight condition. Measured on the monoplane: Cma -0.8357 -> -0.8292,
    CLa 5.640 -> 5.615, Cnb +0.0606 -> +0.0615, about 1%. Small -- and free to remove,
    because everything downstream (the modes, the MIL-STD handling grades,
    `control_design`'s gains) is then for the condition the aircraft is actually in
    rather than one near it.

    The polar is linear over this range, so one Newton step off the seed solve lands the
    trim: measured, alpha 4.182 deg gives CL 0.7163 against a 0.7166 target.
    """
    from tiltrotor import flightdynamics as fd, mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    for n_wings in (1, 2):
        inp = DesignInputs(tilt=TiltConfig.FRONT2, n_wings=n_wings)
        res = mission.evaluate(dv, inp)
        m = fd.flight_modes(dv, inp, res)
        if not m.get("available"):
            import pytest
            pytest.skip("AVL unavailable")
        assert abs(m["CL_at_alpha"] - m["cruise_CL_target"]) < 0.01, (
            f"n_wings={n_wings}: derivatives taken where CL is {m['CL_at_alpha']:.4f}, "
            f"but the aircraft cruises at {m['cruise_CL_target']:.4f} -- the modes "
            "describe a flight condition this aeroplane is not in")
        assert abs(m["alpha_deg"] - 3.0) > 0.1, (
            f"n_wings={n_wings}: alpha stayed at the 3 deg seed, so the trim step is "
            "not running")
        assert 0.0 < m["alpha_deg"] < 12.0, m["alpha_deg"]


def test_every_configuration_reaches_the_jsbsim_six_dof():
    """A tandem crashed the JSBSim path outright.

    `jsbsim_fdm` took `main_tail(dv, inp)` and dereferenced `tail.arm_mm`. `main_tail`
    correctly returns None for a tandem -- it has no tail; its pitch surface is the rear
    wing -- so the whole 6-DOF simulation raised
    `AttributeError: 'NoneType' object has no attribute 'arm_mm'` for half the
    configurations the tool can design. `flight` had already built its own tail-shaped
    adapter for exactly this; `jsbsim` had not, so the two disagreed about whether a
    tandem has a pitch surface at all.

    `layout.equivalent_tail` is now that adapter, and both callers use it. The check is
    that BOTH configurations get a simulation and a full set of control surfaces --
    which is what says the adapter reached everybody, rather than one caller having been
    patched.
    """
    import dataclasses
    from tiltrotor import flight, jsbsim_fdm, mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.layout import compute_layout, equivalent_tail

    dv = DesignVars(span_m=2.0, aspect_ratio=10.0, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.150, airfoil="naca4412")
    seen = {}
    for n_wings, sigma in ((1, 0.11), (2, 0.12)):
        inp = dataclasses.replace(
            DesignInputs(tilt=TiltConfig.FRONT2, n_wings=n_wings), rotor_solidity=sigma)
        res = mission.evaluate(dv, inp)
        assert res.feasible, f"n_wings={n_wings}: {res.reason}"
        lay = compute_layout(dv, inp, res)

        eq = equivalent_tail(dv, inp, lay)
        assert eq is not None, f"n_wings={n_wings} has no pitch surface at all"
        assert eq.arm_mm > 0 and eq.S_h_m2 > 0 and eq.V_H > 0, (
            f"n_wings={n_wings}: equivalent tail has no arm/area/volume")

        out = jsbsim_fdm.simulate_flight(dv, inp, res)
        assert isinstance(out, dict) and out, f"n_wings={n_wings}: jsbsim returned nothing"
        seen[n_wings] = out.get("short_period_omega_rad_s")

        cs = flight.control_surfaces(dv, inp, res, lay)
        for surface in ("aileron", "elevator", "rudder"):
            assert surface in cs, (
                f"n_wings={n_wings} has no {surface} sized; a builder reading the parts "
                "list gets an aircraft that cannot be controlled on that axis")

    # the tandem's pitch surface is bigger but its arm is shorter, so its short period
    # sits well below the monoplane's -- if they converge, one of them stopped being
    # computed from its own geometry
    if all(isinstance(v, (int, float)) and v > 0 for v in seen.values()):
        assert seen[2] < seen[1], (
            f"short-period omega: monoplane {seen[1]:.3f}, tandem {seen[2]:.3f} -- the "
            "tandem's should be the lower one")


def test_no_analysis_raises_for_one_configuration_and_not_the_other():
    """The sweep that found the tandem's crashes, kept as a check.

    Every geometry defect this session found was a tandem one, and they were found by
    tripping over them one at a time. Running every geometry-consuming analysis across
    BOTH configurations found the last two in one go -- `control_design.design_pitch_sas`
    and `control_schedule`, both `'NoneType' object has no attribute 'arm_mm'` out of
    `verify._ctrl_airplane`, which built one full-area wing plus `main_tail`'s H/V tail
    whatever the configuration was.

    An analysis that works for one configuration and raises for the other is not a
    configuration-independent tool, so that is what this asserts -- not that any
    particular analysis succeeds. The list is the geometry-dependent half of what
    `dossier._gather` runs; the Monte-Carlo entries (reliability, uq) are left out
    because they cost minutes and branch on nothing this is testing.
    """
    import dataclasses
    from tiltrotor import (aeroelasticity, composite, control_design, control_schedule,
                           fem, flight, flightdynamics, flight_envelope, joint_sizing,
                           loadcases, machupx_analysis, mission, slipstream,
                           stability_buildup, structures, verify, weight_statement,
                           whirl_flutter)
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
    from tiltrotor.layout import compute_layout

    dv = DesignVars(span_m=2.0, aspect_ratio=10.0, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.150, airfoil="naca4412")
    raised = {}
    for n_wings, sigma in ((1, 0.11), (2, 0.12)):
        inp = dataclasses.replace(
            DesignInputs(tilt=TiltConfig.FRONT2, n_wings=n_wings), rotor_solidity=sigma)
        res = mission.evaluate(dv, inp)
        assert res.feasible, f"n_wings={n_wings}: {res.reason}"
        lay = compute_layout(dv, inp, res)

        checks = {
            "structures": lambda: structures.compute_structures(dv, inp, res),
            "composite": lambda: composite.compute_composite(dv, inp, res),
            "fem_beam": lambda: fem.fem_beam(dv, inp, res),
            "joint_sizing": lambda: joint_sizing.wing_joint_sizing(dv, inp, res),
            "loadcases": lambda: loadcases.margin_of_safety_table(dv, inp, res),
            "envelope": lambda: flight_envelope.flight_envelope(dv, inp, res),
            "aeroelastic": lambda: aeroelasticity.aeroelastic_summary(dv, inp, res),
            "whirl": lambda: whirl_flutter.whirl_flutter(dv, inp, res),
            "buildup": lambda: stability_buildup.buildup(dv, lay),
            "modes": lambda: flightdynamics.flight_modes(dv, inp, res),
            "inertia": lambda: flightdynamics.inertia_tensor(dv, inp, res, lay),
            "control_surfaces": lambda: flight.control_surfaces(dv, inp, res, lay),
            "control_effectiveness": lambda: verify.control_effectiveness(dv, inp, res),
            "pitch_sas": lambda: control_design.design_pitch_sas(dv, inp, res),
            "gain_schedule": lambda: control_schedule.gain_schedule(dv, inp, res),
            "slipstream_wing": lambda: slipstream.wing_effect(dv, inp, res),
            "slipstream_tail": lambda: slipstream.tail_in_slipstream(dv, inp, res),
            "machupx": lambda: machupx_analysis.machupx_cruise(dv, inp, res),
            "weight_statement": lambda: weight_statement.weight_statement(dv, inp, res),
            "verify": lambda: verify.verify(dv, inp, res),
        }
        errs = {}
        for name, fn in checks.items():
            try:
                fn()
            except Exception as ex:                      # noqa: BLE001
                errs[name] = f"{type(ex).__name__}: {ex}"
        # a sweep where everything raises for BOTH configurations would pass the
        # difference check while testing nothing, so require most of it to work
        assert len(errs) <= 2, (
            f"n_wings={n_wings}: {len(errs)} of {len(checks)} analyses raised, so the "
            f"difference below compares two broken sweeps: {errs}")
        raised[n_wings] = errs

    only_tandem = set(raised[2]) - set(raised[1])
    only_mono = set(raised[1]) - set(raised[2])
    assert not only_tandem, (
        "these analyses raise for the TANDEM and not the monoplane: "
        + "; ".join(f"{k}: {raised[2][k]}" for k in sorted(only_tandem)))
    assert not only_mono, (
        "these analyses raise for the MONOPLANE and not the tandem: "
        + "; ".join(f"{k}: {raised[1][k]}" for k in sorted(only_mono)))


def test_the_two_six_dof_models_disagree_by_the_same_factor_for_both_configurations():
    """Two 6-DOF models, one aeroplane, and nobody differenced them.

    `flightdynamics.flight_modes` solves the short-period quadratic from AVL derivatives;
    `jsbsim_fdm.simulate_flight` runs a time-domain JSBSim model built from the tool's
    own analytic derivatives. They share the inertia tensor. Measured, they disagreed by
    1.91x on the monoplane and 4.66x on the tandem.

    The CONFIGURATION-dependent part of that was a bug and is fixed: `flight_modes` was
    non-dimensionalising AVL's derivatives on `dv.wing_area_m2` and `dv.mean_chord_m`
    while AeroSandbox references them to the FIRST wing -- half the area and half the
    chord on a tandem (0.200 m^2 / 0.1043 m against 0.400 / 0.200), which made Ma four
    times too large and the short-period frequency twice too high. It now reads
    `ap.s_ref` / `ap.c_ref` off the same airplane the derivatives came from. That is the
    same reference-area trap `flight_envelope.corner_speed_closure` was carrying.

    What is left is a ~1.95x difference that is the SAME for both configurations -- a
    systematic gap between an analytic quadratic and a time-domain fit, not a
    configuration bug. This test does not pretend the two agree. It checks that their
    ratio does not DEPEND on the configuration, because that is what says the reference
    bases match, and it is what would catch the same class of defect again.
    """
    import dataclasses
    from tiltrotor import flightdynamics as fd, jsbsim_fdm, mission
    from tiltrotor.config import DesignInputs, DesignVars, TiltConfig

    dv = DesignVars(span_m=2.0, aspect_ratio=10.0, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.150, airfoil="naca4412")
    ratios = {}
    for n_wings, sigma in ((1, 0.11), (2, 0.12)):
        inp = dataclasses.replace(
            DesignInputs(tilt=TiltConfig.FRONT2, n_wings=n_wings), rotor_solidity=sigma)
        res = mission.evaluate(dv, inp)
        assert res.feasible, f"n_wings={n_wings}: {res.reason}"
        modes = fd.flight_modes(dv, inp, res)
        if not modes.get("available"):
            import pytest
            pytest.skip("AVL unavailable")
        sim = jsbsim_fdm.simulate_flight(dv, inp, res)
        w_a = modes["short_period"]["omega_rad_s"]
        w_j = sim.get("short_period_omega_rad_s")
        assert w_a > 0 and w_j and w_j > 0, (
            f"n_wings={n_wings}: omega {w_a} / {w_j}")
        ratios[n_wings] = w_a / w_j

    assert abs(ratios[1] / ratios[2] - 1.0) < 0.15, (
        f"the two 6-DOF models disagree by {ratios[1]:.2f}x on the monoplane and "
        f"{ratios[2]:.2f}x on the tandem. A ratio that depends on the CONFIGURATION is "
        "a reference-basis mismatch, not a modelling difference -- check that the "
        "derivatives and the areas they are divided by come from the same airplane")
    # and neither model may drift into nonsense
    for n_wings, r in ratios.items():
        assert 1.0 < r < 3.0, (
            f"n_wings={n_wings}: the analytic short period is {r:.2f}x the simulated "
            "one. That gap was 1.95 when last measured; if it has moved a long way, one "
            "of the two models has changed and the handling-qualities grades ride on "
            "`flight_modes`")
