"""Rotor blade phasing — a tonal-noise reduction that costs no mass.

Four rotors at the same speed radiate the same blade-passing tone, so what a listener
hears is a COHERENT sum and the relative blade phase is a design variable — a software
one, since the controller already knows each rotor's angular position.

What is locked here:

1. The identity. Straight down, path lengths from a horizontal rotor plane are equal,
   so an even phase spread nulls every harmonic except multiples of the rotor count.
   That is arithmetic, not a fit, and it must not quietly stop holding.
2. The honest ceiling. The null is limited by amplitude and phase matching, not by the
   arithmetic; the reported figure must be the hardware-limited one (~-20 dB), never
   the ideal.
3. The cost. Energy is steered, not destroyed — the loudest direction barely improves,
   and reporting only the direction under the aircraft would be reporting the
   favourable one.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor import mission, rotor_phasing as rp
from tiltrotor.config import DesignInputs, DesignVars, TiltConfig


def _design():
    inp = DesignInputs(tilt=TiltConfig.FRONT2)
    radius = 0.10
    while radius <= 0.34 + 1e-9:
        dv = DesignVars(span_m=2.0, aspect_ratio=11.0, taper=0.6, sweep_deg=2.0,
                        twist_deg=-2.0, rotor_radius_m=round(radius, 4),
                        airfoil="naca4412")
        res = mission.evaluate(dv, inp)
        if res.feasible:
            return dv, inp, res
        radius += 0.005
    raise AssertionError("no flyable design to test phasing on")


def test_even_spread_nulls_every_harmonic_except_multiples_of_rotor_count():
    """The identity. If this stops holding, the array-factor arithmetic is wrong."""
    positions = [(0.3, 0.3), (-0.3, 0.3), (0.3, -0.3), (-0.3, -0.3)]
    phases = rp.even_spread_phases(4)
    down = (0.0, 0.0, -1.0)
    for m in range(1, 13):
        af = rp.array_factor(positions, phases, m, 200.0, down)
        if m % 4 == 0:
            assert af > 0.99, f"harmonic {m} is a multiple of 4 and must NOT be nulled"
        else:
            assert af < 1e-9, f"harmonic {m} should null exactly, got {af}"


def test_the_reported_reduction_is_hardware_limited_not_ideal():
    """A perfect null is not a number any rotor can hold. The quoted figure must come
    from amplitude/phase matching, and it should land near the published ~19 dB."""
    floor = rp.realistic_floor_af(0.05, 5.0)
    db = 20.0 * math.log10(floor)
    assert -24.0 < db < -16.0, (
        f"5% amplitude and 5 deg phase error should give about -20 dB, got {db:.1f}")
    # tighter matching must help, looser must hurt
    assert rp.realistic_floor_af(0.02, 2.0) < floor < rp.realistic_floor_af(0.10, 10.0)


def test_report_gives_both_the_good_direction_and_the_honest_one():
    dv, inp, res = _design()
    rep = rp.phasing_report(dv, inp, res)
    assert rep["phases_deg"][:2] == [0.0, 90.0]
    assert rep["unnullable_harmonics"], "with N rotors, harmonics N, 2N ... never null"
    assert all(h % rep["n_rotors"] == 0 for h in rep["unnullable_harmonics"])

    first = rep["harmonics"][0]
    assert first["below_dB_realistic"] > first["below_dB_ideal"], (
        "the realistic figure must be WORSE than the ideal one")
    assert -24.0 < first["below_dB_realistic"] < -14.0

    # and the cost: the loudest direction is barely helped, which must stay visible
    worst = max(h["worst_dB"] for h in rep["harmonics"])
    assert worst > -6.0, (
        "phasing at this spacing steers energy rather than destroying it; a large "
        "worst-direction gain would mean the array model has changed")


def test_benefit_decays_with_phase_error():
    """A reduction that needs perfect phase is not one you can fly with."""
    dv, inp, res = _design()
    tight = rp.phasing_report(dv, inp, res, amplitude_mismatch=0.02,
                              phase_error_deg=2.0)["first_harmonic_below_dB"]
    loose = rp.phasing_report(dv, inp, res, amplitude_mismatch=0.10,
                              phase_error_deg=15.0)["first_harmonic_below_dB"]
    assert tight < loose, "sloppier matching must give LESS reduction"
    assert loose > -15.0, "at 10% and 15 deg the benefit should be clearly eroded"


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
