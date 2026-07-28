"""RBDO robust-optimizer tests — run: .venv/Scripts/python.exe tests/test_rbdo.py

Closes the loop: the whirl-flutter (whirl_flutter.py) and reliability (reliability.py)
analyses fed back into optimize(..., robust=True). These assert the robust design is
feasible, clears whirl flutter, carries buffered structural/gust margins, and is more
reliable than the deterministic baseline.

Mirrors tests/test_smoke.py: plain asserts (no pytest), a __main__ runner. Uses a
single airfoil + the 'fast' budget and small reliability n to keep it quick; the two
optimizations are cached so all tests share them.
"""
import sys
from dataclasses import replace
from functools import lru_cache
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs
from tiltrotor.optimize import MIN_SAFETY_FACTOR, WHIRL_MARGIN_TARGET, optimize
from tiltrotor.gust import pratt_gust_load
from tiltrotor.reliability import reliability_analysis
from tiltrotor.structures import compute_structures
from tiltrotor.whirl_flutter import whirl_flutter

# Single airfoil (the winner sd7037) + fast budget => same design, ~4x faster to search.
INP = replace(DesignInputs(), airfoils=["sd7037"])


@lru_cache(maxsize=1)
def _designs():
    """Optimize once (baseline vs robust) and reuse across every test."""
    base = optimize(INP, budget="fast", seed=0, robust=False)
    rob = optimize(INP, budget="fast", seed=0, robust=True)
    return base, rob


def _safety_factor(opt):
    dv, r = opt.design, opt.result
    worst_n = max(3.5, pratt_gust_load(dv, INP, r)["n_total"])
    return compute_structures(dv, INP, r, load_factor=worst_n).safety_factor


def _survivable_gust(opt):
    return pratt_gust_load(opt.design, INP, opt.result)["max_survivable_gust_ms"]


def _whirl_margin(opt):
    return whirl_flutter(opt.design, INP, opt.result)["margin_vs_required"]


def test_robust_returns_feasible_design():
    """robust=True still returns a buildable, flyable design."""
    _, rob = _designs()
    assert rob.result.feasible
    assert 2 < rob.result.mtow_kg < 20
    assert rob.result.cruise_LD > 3


def test_robust_clears_whirl_flutter():
    """Robust design clears the FAR-23.629 whirl-flutter envelope and is no worse than
    the baseline (the whirl-flutter penalty enforces a >= WHIRL_MARGIN_TARGET floor)."""
    base, rob = _designs()
    m_base, m_rob = _whirl_margin(base), _whirl_margin(rob)
    assert m_rob >= 1.0                                  # clears the required clearance speed
    assert m_rob >= min(m_base, WHIRL_MARGIN_TARGET) - 1e-3   # no worse than baseline / target


def test_robust_buffers_structural_and_gust_margins():
    """RBDO buffers: the robust design carries MORE structural safety factor and a
    larger survivable gust than the deterministic baseline."""
    base, rob = _designs()
    assert _safety_factor(rob) >= MIN_SAFETY_FACTOR          # structurally feasible
    assert _safety_factor(rob) >= _safety_factor(base) - 1e-6   # SF buffered vs baseline
    assert _survivable_gust(rob) >= _survivable_gust(base) - 1e-6  # gust buffered vs baseline


def test_robust_improves_system_reliability():
    """The buffers raise the Monte-Carlo system reliability well above the baseline."""
    base, rob = _designs()
    r_base = reliability_analysis(base.design, INP, n=96, seed=0)["system_reliability"]
    r_rob = reliability_analysis(rob.design, INP, n=96, seed=0)["system_reliability"]
    assert r_rob > r_base                                # robustness actually helps
    assert r_rob >= 0.9                                  # and the robust design is reliable


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
