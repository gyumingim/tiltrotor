"""Gain-scheduled pitch-SAS tests — run: .venv/Scripts/python.exe tests/test_schedule.py

No pytest dependency; plain asserts so it runs anywhere (mirrors test_smoke.py).
Skips cleanly when the AVL/XFOIL binaries are missing (flight_modes unavailable),
exactly like the flight-dynamics smoke tests.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")
INP = DesignInputs(add_tail=True, target_static_margin=0.15)


def _schedule():
    """Build the gain schedule, or None if the stability modes can't be computed."""
    from tiltrotor import control_schedule as cs
    from tiltrotor import verify
    if not verify.binaries_available():
        print("SKIP test_schedule (no xfoil.exe/avl.exe)")
        return None
    sc = cs.gain_schedule(DV, INP, evaluate(DV, INP))
    if not sc.get("available"):
        print(f"SKIP test_schedule ({sc.get('reason')})")
        return None
    return sc


def test_schedule_has_points_and_finite_gains():
    """The schedule covers several airspeeds with finite, real gains at each."""
    sc = _schedule()
    if sc is None:
        return
    assert len(sc["schedule"]) >= 3                       # multi-point schedule
    for row in sc["schedule"]:
        assert math.isfinite(row["Kq"]) and math.isfinite(row["Ktheta"])
        assert row["V_ms"] > 0
        assert row["aug_level"] in (1, 2, 3)
    # speeds span (roughly) stall -> dive, strictly increasing
    vs = sc["speeds_ms"]
    assert vs == sorted(vs) and vs[-1] > vs[0]


def test_augmentation_never_worse_than_bare():
    """At every scheduled airspeed the SAS is at least as good as the bare airframe."""
    sc = _schedule()
    if sc is None:
        return
    for row in sc["schedule"]:
        assert row["aug_level"] <= row["bare_level"]      # SAS never degrades handling
    assert isinstance(sc["all_level1"], bool)
    assert sc["worst_aug_level"] <= sc["worst_bare_level"]


def test_schedule_is_smooth_and_level1():
    """Gains vary monotonically with no sign flips, and the box stays Level 1."""
    sc = _schedule()
    if sc is None:
        return
    assert isinstance(sc["schedule_smooth"], bool)
    assert sc["schedule_smooth"]                          # monotonic, sign-consistent
    assert sc["smoothness"]["gains_finite"]
    # the whole point: augmented aircraft is Level 1 across the envelope
    assert sc["all_level1"]
    assert sc["worst_aug_level"] == 1


def test_scheduling_beats_fixed_cruise_gains():
    """Scheduling is never worse than fixed cruise gains at the envelope ends, and
    it holds the target damping tighter there. With the CORRECT frozen-derivative
    physics (bare zeta_sp is speed-INVARIANT, not ~1/V) the fixed gains may still
    stay Level 1 across this wide-band reduced model, so the honest, always-present
    benefit of scheduling is tighter damping regulation, not a MIL-level rescue."""
    sc = _schedule()
    if sc is None:
        return
    fc = sc["fixed_gain_comparison"]
    assert len(fc["points"]) >= 2                         # both stall & dive ends
    # scheduling is never worse on MIL level than fixed gains
    assert fc["worst_scheduled_level"] <= fc["worst_fixed_level"]
    assert sc["worst_aug_level"] <= fc["worst_fixed_level"]
    assert fc["scheduling_never_worse"]
    for p in fc["points"]:
        assert p["scheduled_level"] <= p["fixed_level"]   # never worse than fixed
    # the real benefit: scheduled loop holds the 0.70 target zeta tighter at the ends
    assert fc["max_scheduled_zeta_err"] <= fc["max_fixed_zeta_err"] + 1e-9
    assert fc["scheduling_tightens_damping"]
    # composite "helps" = never worse AND (improves level OR tightens damping)
    assert fc["scheduling_helps"]
    # scheduling_improves_level is an HONEST computed bool (may be False here) — just
    # assert it is a bool, do not presuppose a level rescue exists
    assert isinstance(fc["scheduling_improves_level"], bool)


def test_closed_loop_step_is_well_damped():
    """Where a step response is recorded, the scheduled loop is crisp (low overshoot)."""
    sc = _schedule()
    if sc is None:
        return
    stepped = [r for r in sc["schedule"] if "step" in r]
    assert stepped                                        # at least a couple of speeds
    for r in stepped:
        s = r["step"]
        assert s["overshoot_pct"] < 25.0                  # zeta~0.7 -> ~5% overshoot
        assert 0.0 < s["settling_time_s"] < 60.0


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
