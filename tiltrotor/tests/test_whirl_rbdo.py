"""FLAP whirl-flutter RBDO tests — run: .venv/Scripts/python.exe tests/test_whirl_rbdo.py

Closes the higher-fidelity loop: the gimballed / flapping proprotor whirl flutter
(whirl_flutter_flap.py) — the flap-regressing mode that is the REAL tiltrotor design
driver (XV-15 / V-22 class) — fed back into optimize(..., robust=True). The rigid
Houbolt-Reed screen (whirl_flutter.py) is optimistic; the flap model binds far lower,
and the deterministic optimum FAILS it badly.

These assert that (1) turning on robust=True demonstrably IMPROVES the flap whirl
margin over the deterministic baseline (the flap floor actually bites), (2) the default
robust=False path is untouched (still the feasible ~4.377 kg design), and (3) — the
honest engineering finding — the current design box CANNOT fully clear flap whirl
flutter: even the robust optimum's flap margin stays well below 1.0, because the
flap-regressing instability caps V_flutter at ~17-18 m/s regardless of how stiff the
wing / how small the rotor is. Clearing it outright would need a dedicated stiff pylon
mount / gimbal-spring (delta-3) design / lower cruise speed, all outside the design box.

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


def test_robust_improves_flap_whirl_margin():
    """The flap-whirl floor bites: the robust design's FLAP whirl margin is strictly
    better than the deterministic baseline's (the whole point of folding the
    higher-fidelity flap model into the optimizer)."""
    base, rob = _designs()
    m_base, m_rob = _flap_margin(base), _flap_margin(rob)
    assert m_base < 1.0                                 # baseline fails flap whirl (the problem)
    assert m_rob >= m_base - 1e-6                       # robust is no worse ...
    assert m_rob > m_base                               # ... and strictly improves it


def test_flap_whirl_box_ceiling_is_honest():
    """HONEST FINDING: the current design box cannot CLEAR flap whirl flutter — even
    the robust optimum stays well under the FLAP_WHIRL_MARGIN_TARGET (1.15) and under
    1.0. This test documents that infeasibility so it is not silently 'passed'."""
    _, rob = _designs()
    m_rob = _flap_margin(rob)
    assert m_rob < FLAP_WHIRL_MARGIN_TARGET             # cannot reach the robust target ...
    assert m_rob < 1.0                                  # ... nor even bare clearance (box ceiling)


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
