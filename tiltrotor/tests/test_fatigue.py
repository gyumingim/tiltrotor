"""Fatigue-life (rainflow + Goodman + Ezeh-Susmel S-N + Miner) tests — run:
    .venv/Scripts/python.exe tests/test_fatigue.py

Plain asserts, no pytest. Skips cleanly if aerosandbox / numpy are unavailable.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

try:
    import numpy as np
    from tiltrotor.config import DesignInputs, DesignVars
    from tiltrotor.mission import evaluate
    from tiltrotor import fatigue as F
except Exception as e:                       # missing dependency -> skip whole file
    print(f"SKIP test_fatigue (missing dependency: {type(e).__name__}: {e})")
    sys.exit(0)

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def test_rainflow_astm_e1049():
    """KEY correctness check: the ASTM E1049-85 / `rainflow`-package reference vector
    is reproduced cycle-for-cycle (range, mean, count) and in the range aggregate."""
    series = [-2, 1, -3, 5, -1, 3, -4, 4, -2]
    got = F.rainflow_cycles(series)
    expected = [
        (3, -0.5, 0.5), (4, -1.0, 0.5), (4, 1.0, 1.0), (8, 1.0, 0.5),
        (9, 0.5, 0.5), (8, 0.0, 0.5), (6, 1.0, 0.5),
    ]
    # Compare as multisets (extraction order is an implementation detail).
    assert sorted(got) == sorted([(float(r), float(m), float(c)) for r, m, c in expected]), \
        f"rainflow cycles {got} != ASTM E1049 expected {expected}"
    # Aggregate counts by range.
    agg = {}
    for rng, _m, c in got:
        agg[rng] = agg.get(rng, 0.0) + c
    assert agg == {3: 0.5, 4: 1.5, 6: 0.5, 8: 1.0, 9: 0.5}, agg
    # Total count is conserved: 9 points -> 4 full-cycle-equivalents.
    assert abs(sum(c for _r, _m, c in got) - 4.0) < 1e-9


def test_miner_constant_amplitude_matches_analytic():
    """Whole chain analytically: a constant-amplitude fully-reversed history at an
    amplitude with a known S-N N_f gives D ~ n/N_f (mean 0 -> Goodman is a no-op)."""
    uts = 40.0
    sigma_a = 2.0                                # MPa amplitude -> range 4 MPa
    n = 200
    Nf = F.sn_cycles_to_failure(sigma_a, uts)    # sigma_A=4 -> 2e6*(4/2)^5.5
    assert abs(Nf - 2.0e6 * 2.0 ** 5.5) < 1.0
    # Build an actual fully-reversed history and run it through rainflow+Miner.
    hist = [0.0] + [sigma_a if i % 2 == 0 else -sigma_a for i in range(2 * n)]
    cycles = F.rainflow_cycles(hist)
    dmg = F.miner_damage(cycles, uts)
    # ~n full cycles (two half-cycles at the record ends are negligible for n=200).
    assert abs(dmg["damage"] - n / Nf) / (n / Nf) < 0.01, \
        f"D={dmg['damage']:.3e} vs analytic {n/Nf:.3e}"


def test_goodman_tensile_mean_reduces_life():
    """A tensile mean stress shortens life monotonically (Goodman); zero/compressive
    mean gets no life credit."""
    uts = 40.0
    sigma_a = 4.0
    ar0 = F.goodman_equivalent_amplitude(sigma_a, 0.0, uts)
    ar_t = F.goodman_equivalent_amplitude(sigma_a, 10.0, uts)
    ar_t2 = F.goodman_equivalent_amplitude(sigma_a, 20.0, uts)
    ar_c = F.goodman_equivalent_amplitude(sigma_a, -10.0, uts)
    assert ar0 == sigma_a and ar_c == sigma_a          # no credit for <=0 mean
    assert ar_t > ar0 and ar_t2 > ar_t                 # tensile mean raises equiv amp
    # More tensile mean -> fewer cycles to failure -> shorter life.
    assert F.sn_cycles_to_failure(ar_t2, uts) < F.sn_cycles_to_failure(ar_t, uts) \
        < F.sn_cycles_to_failure(ar0, uts)


def test_doubling_amplitude_strongly_reduces_life():
    """Basquin slope k=5.5: doubling every cycle amplitude cuts life by ~2^5.5 (~45x)."""
    uts = 40.0
    cyc1 = [(4.0, 0.0, 100.0)]                          # range 4 -> amp 2
    cyc2 = [(8.0, 0.0, 100.0)]                          # range 8 -> amp 4 (doubled)
    d1 = F.miner_damage(cyc1, uts)["damage"]
    d2 = F.miner_damage(cyc2, uts)["damage"]
    ratio = d2 / d1
    assert abs(ratio - 2.0 ** 5.5) / 2.0 ** 5.5 < 1e-9, ratio
    assert ratio > 40.0                                # strong, > 40x more damage


def test_reference_design_finite_positive_life():
    """Reference design at moderate turbulence: finite, positive fatigue life; every
    reported quantity finite; the dominant bin is a real cycle bin."""
    inp = DesignInputs()
    r = evaluate(DV, inp)
    o = F.fatigue_life(DV, inp, r, severity="moderate")
    for key in ("uts_MPa", "sn_endurance_MPa", "sigma_n", "char_frequency_Hz",
                "sigma_root_1g_MPa", "sigma_root_3p5g_MPa", "n_cycles_per_hour",
                "damage_per_hour", "life_hours"):
        v = o[key]
        assert math.isfinite(v) and v > 0.0, f"{key}={v} not finite/positive"
    assert o["life_hours"] > 0.0
    assert o["dominant_bin"] is not None and o["dominant_bin"]["damage"] > 0.0
    assert "ASTM E1049" in o["references"] and "Ezeh" in o["references"]
    print(f"    [reference-design life: {o['life_hours']:.3e} h "
          f"({o['n_cycles_per_hour']:.0f} cyc/h, f0={o['char_frequency_Hz']:.3f} Hz, "
          f"sigma_n={o['sigma_n']:.3f})]")


def test_life_reproducible_and_seed_sensitive():
    """Seeded spectrum -> identical life on repeat; a different seed perturbs it."""
    inp = DesignInputs()
    r = evaluate(DV, inp)
    a = F.fatigue_life(DV, inp, r, severity="moderate", seed=1)
    b = F.fatigue_life(DV, inp, r, severity="moderate", seed=1)
    c = F.fatigue_life(DV, inp, r, severity="moderate", seed=2)
    assert a["life_hours"] == b["life_hours"]          # deterministic
    assert a["life_hours"] != c["life_hours"]          # seed actually drives the RNG


def test_severe_turbulence_shortens_life():
    """More severe turbulence (bigger sigma_n, bigger stress cycles) -> shorter life."""
    inp = DesignInputs()
    r = evaluate(DV, inp)
    light = F.fatigue_life(DV, inp, r, severity="light")
    severe = F.fatigue_life(DV, inp, r, severity="severe")
    assert severe["life_hours"] < light["life_hours"]
    assert severe["damage_per_hour"] > light["damage_per_hour"]


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
