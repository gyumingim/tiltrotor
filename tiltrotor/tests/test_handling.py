"""Handling-qualities tests — run: .venv/Scripts/python.exe tests/test_handling.py

Grades the flight_modes() output against MIL-STD-1797A / MIL-F-8785C (CAP,
short-period / phugoid / dutch-roll / spiral levels). No pytest dependency;
plain asserts. Skips cleanly if the AVL/XFOIL binaries are missing (the modes,
and therefore the grades, can't be computed without them).
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor import handling_qualities as hq

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def _grade():
    """Compute a handling-qualities grade, or None if AVL/XFOIL is unavailable."""
    inp = DesignInputs(add_tail=True, target_static_margin=0.15)
    h = hq.handling_qualities(DV, inp, evaluate(DV, inp))
    if not h.get("available"):
        print(f"SKIP (no AVL/XFOIL): {h.get('reason')}")
        return None
    return h


def test_cap_positive():
    """CAP = omega_sp^2 / (n/alpha) must be a finite positive number."""
    h = _grade()
    if h is None:
        return
    assert h["CAP"] > 0
    assert h["n_per_alpha"] > 0
    # CAP is echoed on the short-period mode as its headline value.
    assert h["short_period"]["value"] == h["CAP"]


def test_every_mode_has_a_level():
    """Each graded mode must land in Level {1, 2, 3} with a pass_level1 flag."""
    h = _grade()
    if h is None:
        return
    for name in ("short_period", "phugoid", "dutch_roll", "spiral"):
        mode = h[name]
        assert mode["level"] in (1, 2, 3), f"{name} level={mode['level']}"
        assert isinstance(mode["pass_level1"], bool)
        assert mode["pass_level1"] == (mode["level"] == 1)


def test_overall_verdict_is_bool():
    """Overall level in {1,2,3} and flyable is a bool = worst of the modes."""
    h = _grade()
    if h is None:
        return
    assert h["level"] in (1, 2, 3)
    assert isinstance(h["flyable"], bool)
    # overall level is the worst (highest) of the individual mode levels
    worst = max(h[n]["level"] for n in
                ("short_period", "phugoid", "dutch_roll", "spiral"))
    assert h["level"] == worst


def test_unavailable_is_graceful():
    """A no-modes result must be an honest {available: False} dict, never a crash."""
    # Monkeypatch flight_modes to report unavailable, exercise the skip path.
    import tiltrotor.flightdynamics as fd
    orig = fd.flight_modes
    fd.flight_modes = lambda *a, **k: {"available": False}
    try:
        inp = DesignInputs()
        h = hq.handling_qualities(DV, inp, evaluate(DV, inp))
        assert h["available"] is False
        assert "reason" in h
    finally:
        fd.flight_modes = orig


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
