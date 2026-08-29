"""Proprotor whirl-flutter tests — run: .venv/Scripts/python.exe tests/test_whirl.py

No pytest dependency; plain asserts so it runs anywhere (mirrors test_smoke.py).
Covers the Houbolt-Reed 2-DOF pitch/yaw whirl-flutter screen in
``tiltrotor.whirl_flutter``.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
from tiltrotor.mission import evaluate
from tiltrotor.whirl_flutter import whirl_flutter

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def _run(dv=DV, inp=None, **kw):
    inp = inp or DesignInputs()
    return whirl_flutter(dv, inp, evaluate(dv, inp), **kw)


def test_whirl_flutter_returns_valid_speed():
    """Either a finite whirl-flutter speed > 0, or the documented no-flutter flag."""
    w = _run()
    v = w["V_whirl_flutter_ms"]
    if w["no_flutter_in_range"]:
        assert not math.isfinite(v)                 # inf => cleared the whole sweep
    else:
        assert math.isfinite(v) and v > 0           # a real critical speed


def test_whirl_frequency_positive():
    """A whirl mode oscillates: its frequency must be strictly positive."""
    w = _run()
    assert w["whirl_frequency_Hz"] > 0


def test_stable_at_low_speed():
    """The pylon/proprotor must be dynamically STABLE at low airspeed (damping < 0)."""
    w = _run()
    assert w["damping_low_speed"] < 0


def test_whirl_direction_reported():
    """Whirl direction is classified; the unstable proprotor mode is classically
    backward whirl (this design)."""
    w = _run()
    assert w["whirl_direction"] in ("backward", "forward", "indeterminate")
    if not w["no_flutter_in_range"]:
        assert w["whirl_direction"] == "backward"   # classic proprotor whirl-flutter mode


def test_clearance_is_boolean_and_consistent():
    """Clearance vs the required speed (1.15 * V_dive) is a bool, consistent with V."""
    w = _run()
    assert isinstance(w["clear"], bool)
    v = w["V_whirl_flutter_ms"]
    expected = w["no_flutter_in_range"] or (v >= w["V_required_ms"])
    assert w["clear"] == bool(expected)
    assert w["V_dive_ms"] == 1.4 * w["V_cruise_ms"]       # reuse of the V_dive rule
    assert w["V_required_ms"] > w["V_dive_ms"]            # 1.15 margin on top


def test_margins_and_envelope_sane():
    """Reported margins and the pylon modal data are physical."""
    w = _run()
    assert w["pylon_pitch_freq_Hz"] > 0 and w["pylon_yaw_freq_Hz"] > 0
    assert w["I_polar_spin_kgm2"] > 0 and w["overhang_a_m"] > 0
    assert w["margin_vs_V_dive"] > 0
    if not w["no_flutter_in_range"]:
        # margin vs V_dive is larger than margin vs the (higher) required speed
        assert w["margin_vs_V_dive"] >= w["margin_vs_required"]
        assert 0 < w["advance_ratio_at_flutter"] < 5     # V/(Omega R), sane range


def test_no_flutter_flag_when_range_truncated():
    """Capping the sweep below the critical speed yields the documented no-flutter
    flag (inf speed), yet still reports a whirl frequency and clears."""
    w = _run(v_max=15.0)
    assert w["no_flutter_in_range"] is True
    assert not math.isfinite(w["V_whirl_flutter_ms"])
    assert w["whirl_frequency_Hz"] > 0
    assert w["clear"] is True


def test_softer_wing_lowers_flutter_speed():
    """Whirl flutter is stiffness-driven: a larger, more flexible wing with a bigger
    proprotor must flutter at a LOWER speed than a small stiff one."""
    stiff = _run(DesignVars(span_m=1.2, aspect_ratio=7.0, taper=0.7, sweep_deg=3.0,
                            twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412"))
    soft = _run(DesignVars(span_m=2.5, aspect_ratio=11.0, taper=0.7, sweep_deg=3.0,
                           twist_deg=-2.0, rotor_radius_m=0.35, airfoil="naca4412"))
    if not (stiff["no_flutter_in_range"] or soft["no_flutter_in_range"]):
        assert soft["V_whirl_flutter_ms"] < stiff["V_whirl_flutter_ms"]


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")


def test_delta3_is_not_monotone_and_the_code_no_longer_claims_it_is():
    """`delta3_sweep`'s note used to read "raises V_whirl monotonically". It does not.

    Measured on the optimised baseline: V_whirl rises to a local maximum near -17 deg
    (36.49 m/s), falls through a shallow trough bottoming near -21 deg (36.07 m/s), and
    only then resumes rising to 43.7 m/s at -45 deg. The drop is 0.2 m/s -- smaller than
    the 0.5 m/s airspeed step, so the first question was whether it was discretisation.
    It is not: at v_step=0.05 the whole curve is unchanged to three significant figures.
    It is a switch in which branch governs.

    Why it matters even though the trough is only 0.6% deep: everything downstream of
    `min_abs_delta3_that_clears_deg` -- "the threshold is 13.9 deg, so build 20 for
    margin" -- assumes more coupling is more speed. On a non-monotone curve that has to
    be CHECKED, which is what `clear_region_contiguous` now does. Here it is True, so
    the advice survives; it survives as a measurement rather than as an assumption.
    """
    import math
    from tiltrotor.whirl_delta3 import delta3_sweep
    dv = DesignVars(span_m=2.0, aspect_ratio=10.43, taper=0.47, sweep_deg=0.9,
                    twist_deg=-1.0, rotor_radius_m=0.1507, airfoil="clarky")
    # FRONT2, not the ALL4 default: ALL4 stopped closing after the 2026-08-29 mass
    # corrections, and the trough is a property of a design that flies. On FRONT2 it is
    # still there at nu 1.10 -- the local maximum has moved from -17 to -19 deg
    # (32.63, 35.35, 36.62, 36.42, 36.43 m/s) as the aircraft got heavier, which is the
    # point: it is a governing-branch switch, not a fixed feature of delta-3.
    inp = DesignInputs(tilt=TiltConfig.FRONT2)
    res = evaluate(dv, inp)
    assert res.feasible, res.reason
    from tiltrotor.blade_structure import GIMBAL_FREQ_RATIO_ASSUMED, blade_dynamics
    nu_real = blade_dynamics(dv, inp, res)["gimbal_freq_ratio_computed"]

    # The trough is a property of the GIMBAL RATIO, not of delta-3 alone. It was found
    # at nu = 1.1, which `whirl_delta3` defaulted to and which nothing else in the tool
    # used: `whirl_flutter_flap` (and so the optimiser) ran at 1.05, and the blade's
    # computed ratio is 1.2548. Measured across all three:
    #     1.05    23.22 -> 26.08                          monotone
    #     1.10    33.56, 36.38, 36.07, 36.01, 36.12       max at -17, trough at -21
    #     1.2548  53.00 -> 55.55                          monotone
    at_11 = delta3_sweep(dv, inp, res, deltas_deg=(-15, -17, -19, -21, -23),
                         gimbal_freq_ratio=1.10)
    assert not at_11["monotone_over_swept_points"], (
        "the -17..-21 deg trough has disappeared AT nu = 1.10, where it was found: "
        f"{[(p['delta3_deg'], round(p['V_whirl_ms'], 3)) for p in at_11['points']]}. "
        "Either the flap/pylon model changed or the governing branch no longer "
        "switches -- re-measure before restoring any general monotonicity claim")
    assert at_11["non_monotone_at_deg"], "the flag and the list must agree"

    # ... and it is NOT there at the ratio the optimiser enforces, nor at the one this
    # aircraft's blade has. A builder told "more negative delta-3 always helps" is right
    # for this blade; the claim just cannot be made ratio-independently.
    for nu, tag in ((GIMBAL_FREQ_RATIO_ASSUMED, "the ratio the optimiser enforces"),
                    (nu_real, "the blade's computed ratio")):
        sw_nu = delta3_sweep(dv, inp, res, deltas_deg=(-15, -17, -19, -21, -23),
                             gimbal_freq_ratio=nu)
        assert sw_nu["monotone_over_swept_points"], (
            f"a trough appeared at nu={nu:.4f} ({tag}): "
            f"{[(p['delta3_deg'], round(p['V_whirl_ms'], 3)) for p in sw_nu['points']]}"
            " -- 'build more delta-3 for margin' stops being safe and the module note "
            "has to say so")

    sw = delta3_sweep(dv, inp, res, deltas_deg=(-15, -17, -19, -21, -23))
    vs = [(p["delta3_deg"], p["V_whirl_ms"]) for p in sw["points"]]
    assert vs and all(v > 0 for _, v in vs)

    # the claim a builder actually leans on, measured rather than assumed
    assert sw["clear_region_contiguous"] is True, (
        f"V_whirl now dips back below V_required at {sw['first_dip_below_required_deg']} "
        "deg, so 'more delta-3 is safer' is false for this design and the dossier "
        "recommendation must say where to stop")
    assert sw["first_dip_below_required_deg"] is None

    # the note must report what THIS run measured, not one ratio's answer as a general
    # claim -- it used to say "NOT monotonically" unconditionally, which is false at the
    # gimbal ratio the optimiser enforces and at the blade's own.
    assert ("NOT monotonically" in sw["note"]) == (not sw["monotone_over_swept_points"]), (
        f"note and measurement disagree: monotone={sw['monotone_over_swept_points']}, "
        f"note says {'NOT monotone' if 'NOT monotonically' in sw['note'] else 'monotone'}")

    # How much delta-3 this design needs depends ENTIRELY on nu, and the answer crosses
    # the XV-15/V-22 practice of ~-15 deg in both directions. Reporting one of these
    # without the ratio is how "a standard delta-3 is enough" became a verdict.
    thresholds = {}
    for nu in (1.05, 1.10, nu_real):
        thresholds[round(nu, 4)] = delta3_sweep(
            dv, inp, res, gimbal_freq_ratio=nu)["min_abs_delta3_that_clears_deg"]
    assert thresholds[1.05] > 25.0, (
        f"nu 1.05 now needs only {thresholds[1.05]:.1f} deg; it needed 32.1, which is "
        "well beyond the -15 deg flown on the XV-15 and V-22")
    assert 12.0 < thresholds[1.10] < 16.0, (
        f"nu 1.10 threshold moved to {thresholds[1.10]:.1f} deg (was 13.8)")
    assert thresholds[round(nu_real, 4)] < 5.0, (
        f"the blade's computed nu={nu_real:.4f} now needs "
        f"{thresholds[round(nu_real, 4)]:.1f} deg of delta-3; it cleared at 0.0, and if "
        "that has changed the dossier's delta-3 recommendation has to move with it")
    assert thresholds[1.05] > thresholds[1.10] > thresholds[round(nu_real, 4)], (
        f"the ordering broke: {thresholds}. A stiffer gimbal (higher nu) must need LESS "
        "pitch-flap coupling, not more")
