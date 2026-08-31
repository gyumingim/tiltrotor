"""FLAP whirl-flutter RBDO tests — run: .venv/Scripts/python.exe tests/test_whirl_rbdo.py

Closes the higher-fidelity loop: the gimballed / flapping proprotor whirl flutter
(whirl_flutter_flap.py) — the flap-regressing mode that is the REAL tiltrotor design
driver (XV-15 / V-22 class) — fed back into optimize(..., robust=True). The rigid
Houbolt-Reed screen (whirl_flutter.py) is optimistic; the flap model binds far lower,
and the deterministic optimum FAILS it badly.

These assert that (1) turning on robust=True does not make the flap whirl margin
worse, (2) the default robust=False path is untouched, and (3) — the honest engineering
finding, RESTATED 2026-08-29 — whether the design box clears flap whirl flutter depends
entirely on the ROTOR HUB, which is now a stated input (`config.rotor_hub`):

  * rigid (hingeless, the default -- the BOM lists a bolted-on commercial prop and no
    gimbal hardware anywhere): the flap frequency is the blade's own computed one and
    the box CLEARS, margin ~1.53 against a 1.15 target.
  * gimballed: the assumed ratio applies and the box CANNOT clear, margin ~0.56,
    because the flap-regressing instability caps V_flutter near 18 m/s however stiff
    the wing or small the rotor.

This file used to assert the second case unconditionally, as "the box ceiling". It was
the ceiling of an assumption, not of the design box, and the tests below now measure
both rather than remembering one.

Mirrors tests/test_smoke.py: plain asserts (no pytest), a __main__ runner. Single
airfoil + 'fast' budget keeps it quick; the two optimizations are cached & shared.
Does NOT touch test_smoke.py or test_rbdo.py.
"""
import sys
from dataclasses import replace
from functools import lru_cache
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs
from tiltrotor.optimize import FLAP_WHIRL_MARGIN_TARGET, optimize
from tiltrotor.whirl_flutter_flap import whirl_flutter_flap

# Single airfoil (the winner sd7037) + fast budget => same design, ~4x faster to search.
INP = replace(DesignInputs(), airfoils=["sd7037"])


@lru_cache(maxsize=1)
def _designs():
    """Optimize once (baseline vs robust) and reuse across every test."""
    base = optimize(INP, budget="fast", seed=0, robust=False)
    rob = optimize(INP, budget="fast", seed=0, robust=True)
    return base, rob


def _flap_margin(opt):
    return whirl_flutter_flap(opt.design, INP, opt.result)["margin_vs_required"]


def test_default_path_untouched_by_the_robust_option():
    """robust=False must be a feasible deterministic optimum, and the flap floor
    must NOT leak into it (that floor is a robust-only device).

    What this test does NOT do any more is pin the mass to a literal. It used to
    assert 4.377 kg, which quietly turned every legitimate design change into a
    test failure: on 2026-08-07 the fuselage sizing was corrected (the pod had been
    solved as a box while being built as a body of revolution, so it held only 75%
    of its own payload+battery+avionics) and the mass moved to ~5.2 kg — a real
    aircraft instead of an impossible one. The invariant worth protecting here is
    the RELATIONSHIP between the two paths, not a snapshot of one of them.
    """
    base, rob = _designs()
    assert base.result.feasible
    assert base.result.cruise_LD > 3
    assert 2 < base.result.mtow_kg < 20                 # buildable, not a snapshot
    # The deterministic path must be the lighter/more efficient one: robustness is
    # bought with mass, so if these ever cross, the flap floor has leaked.
    assert base.result.mtow_kg <= rob.result.mtow_kg + 1e-9, (
        "robust=True should cost mass; the deterministic path looks contaminated")


def test_robust_returns_feasible_design():
    """robust=True still returns a buildable, flyable design."""
    _, rob = _designs()
    assert rob.result.feasible
    assert 2 < rob.result.mtow_kg < 20
    assert rob.result.cruise_LD > 3


def test_robust_does_not_spend_the_flap_whirl_margin():
    """Robust mode must not buy its other buffers with flap-whirl margin.

    This used to assert `m_base < 1.0` -- that the baseline FAILED flap whirl -- and that
    robust strictly improved it. Under the assumed gimbal ratio that was the situation;
    with `config.rotor_hub` defaulting to "rigid" (the parts list has no gimbal in it)
    both designs clear comfortably, so the flap floor no longer bites and cannot be the
    thing robust mode is improving.

    What must still hold is that robustness is not bought at the flap mode's expense.

    The first version of this test asserted `m_rob >= m_base - 1e-6` -- a strict ordering
    to the sixth decimal between the whirl margins of TWO SEPARATE OPTIMISER RUNS. That
    is a precision the method does not have. Turning off the DE polish step (2026-08-30,
    see `optimize.optimize`) moved each optimum in the fourth digit and flipped the sign
    of a 0.037% difference: 1.5263/1.5316 became 1.5245/1.5239, and the test failed while
    nothing about the aircraft had changed.

    So the tolerance now matches what "spending margin" means. The two designs are
    different points found by different objectives; agreeing to a few tenths of a percent
    IS the finding, and a real regression -- robust mode trading stability for its other
    buffers -- would be a visible fraction of the margin, not a fourth-digit tie.
    """
    base, rob = _designs()
    m_base, m_rob = _flap_margin(base), _flap_margin(rob)
    # Both must still clear the target outright; that is the substance.
    for tag, m in (("deterministic", m_base), ("robust", m_rob)):
        assert m > FLAP_WHIRL_MARGIN_TARGET, (
            f"the {tag} design's flap-whirl margin is {m:.4f}, under the "
            f"{FLAP_WHIRL_MARGIN_TARGET} target. Both cleared at ~1.52 on the rigid hub; "
            "losing that is a real regression, not a threshold to lower")
    TIE = 0.02          # 2% of the margin -- below this the two runs simply agree
    assert m_rob >= m_base * (1.0 - TIE), (
        f"robust mode gave up {100 * (1 - m_rob / m_base):.1f}% of the flap-whirl margin "
        f"({m_base:.4f} -> {m_rob:.4f}); it is allowed to cost mass, not stability. "
        "Anything inside 2% is two optima agreeing, not a trade")


def test_whether_the_box_clears_flap_whirl_depends_on_the_hub():
    """HONEST FINDING, restated: the ceiling was the ceiling of an ASSUMPTION.

    This asserted, unconditionally, that the design box cannot clear flap whirl flutter
    -- margin under 1.0 even for the robust optimum. That was true of the ASSUMED gimbal
    flap ratio (1.05), and false of the blade's own computed one (1.29): the same
    aircraft goes from a whirl speed near 18 m/s to near 55 m/s. `config.rotor_hub` makes
    the choice explicit and defaults to "rigid", because the BOM lists a bolted-on
    commercial prop and no gimbal, teeter hub or flap hinge anywhere.

    So the test measures BOTH rather than remembering one, and holds the thing that is
    actually true: the hub decides, and it decides by a wide margin.
    """
    from dataclasses import replace as _replace
    from tiltrotor.config import GIMBAL_FREQ_RATIO_ASSUMED
    _, rob = _designs()
    dv = rob.design
    m_rigid = _flap_margin(rob)
    m_gimbal = whirl_flutter_flap(
        dv, INP, rob.result,
        gimbal_freq_ratio=GIMBAL_FREQ_RATIO_ASSUMED)["margin_vs_required"]

    assert m_rigid > FLAP_WHIRL_MARGIN_TARGET, (
        f"the rigid-hub flap margin is {m_rigid:.4f}, below the {FLAP_WHIRL_MARGIN_TARGET} "
        "target. It cleared at ~1.53; if the box has stopped clearing on the blade's own "
        "flap frequency that is a real regression, not a threshold to lower")
    assert m_gimbal < 1.0, (
        f"the gimballed-hub flap margin is {m_gimbal:.4f}, at or above bare clearance. "
        "It could not clear at ~0.56, and the fact that the two hubs give opposite "
        "answers is why `config.rotor_hub` had to become an explicit input")
    assert m_rigid > 2.0 * m_gimbal, (
        f"the two hubs have converged ({m_rigid:.4f} vs {m_gimbal:.4f}); the choice has "
        "stopped mattering and this test no longer guards anything")


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
