"""Flight-envelope (V-n diagram) tests — run:
    .venv/Scripts/python.exe tests/test_envelope.py

No pytest dependency; plain asserts so it runs anywhere (mirrors test_smoke.py).
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import numpy as np

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor import loadcases
from tiltrotor.flight_envelope import flight_envelope

# R = 0.16, not 0.18. The flyable window for this configuration is about 0.16-0.18 and
# 0.18 is its TOP edge: on 2026-08-28 the blade-solidity fix made the design 3.9%
# heavier, which walked the manoeuvre corner V_A past the dive speed V_D and turned
# this whole file red. A fixture pinned to the edge of a moving window is the trap
# docs/HANDOFF_AI.md warns about; `test_fixture_radius_is_inside_the_window` below now
# says so in one clear message instead of letting six tests fail obscurely.
DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.16, airfoil="naca4412")


def _env():
    inp = DesignInputs()
    return flight_envelope(DV, inp, evaluate(DV, inp)), DV, inp


def test_speeds_ordered():
    """Corner speeds are physically ordered.

    NOTE: for this design the maneuver corner V_A (=V_stall*sqrt(n_max)) lands
    ABOVE cruise V_C — a legitimate slow-cruise / modest-CLmax result — so we
    assert the orderings that must hold (V_stall<V_A, V_stall<V_C<=V_D, V_A<=V_D)
    rather than the textbook V_A<V_C which does not hold here."""
    env, _, _ = _env()
    s = env["speeds"]
    assert s["V_stall"] < s["V_A"]
    assert s["V_stall"] < s["V_C"] <= s["V_D"]
    assert s["V_A"] <= s["V_D"]
    assert s["V_stall_neg"] > s["V_stall"]              # inverted stall is faster (less CLmax)


def test_load_factors_within_structural_limits():
    """n_max matches the loadcases positive limit (single source) and n_max>1>n_min."""
    env, dv, inp = _env()
    lf = env["load_factors"]
    rows = loadcases.margin_of_safety_table(dv, inp, evaluate(dv, inp))["rows"]
    n_pos_struct = max(r.load_factor for r in rows if r.name.startswith("maneuver +"))
    assert abs(lf["n_max"] - n_pos_struct) < 1e-6       # reused, no drift
    assert lf["n_max"] > 1.0
    assert lf["n_min"] < 0.0


def test_gust_lines_finite():
    """Three Pratt gust lines (V_B, V_C, V_D) with finite up/down load factors."""
    env, _, _ = _env()
    lines = env["gust"]["lines"]
    assert len(lines) == 3
    for l in lines:
        assert math.isfinite(l["n_up"]) and math.isfinite(l["n_dn"])
        assert l["n_up"] > 1.0 > l["n_dn"]              # gust adds/subtracts load
    assert env["gust"]["slope_per_msq"] > 0
    assert env["gust"]["Kg"] > 0


def test_maneuver_boundary_sane():
    """Sampled maneuver boundary is nonempty and stays inside the +/-n limits."""
    env, _, _ = _env()
    lf = env["load_factors"]
    V = np.asarray(env["maneuver_boundary"]["V"], dtype=float)
    n = np.asarray(env["maneuver_boundary"]["n"], dtype=float)
    assert V.size > 0 and V.size == n.size
    assert np.all(np.isfinite(V)) and np.all(np.isfinite(n))
    margin = 0.05
    assert n.min() >= lf["n_min"] - margin
    assert n.max() <= lf["n_max"] + margin
    assert n.max() > 1.0                                # boundary reaches beyond 1g


def test_aeroelastic_clearance_and_binding():
    """Divergence & flutter clear the dive speed, so V_D is the binding limit."""
    env, _, _ = _env()
    ae = env["aeroelastic"]
    s = env["speeds"]
    assert ae["V_flutter_ms"] > 0 and ae["V_divergence_ms"] > 0
    assert ae["V_flutter_ms"] > s["V_D"]                # flutter above dive
    assert ae["V_divergence_ms"] > s["V_D"]             # divergence above dive
    assert env["binding_limit"]["name"] == "V_D (dive)"


def test_envelope_ok_is_bool():
    """The overall verdict is a clean bool (and True for this cleared design)."""
    env, _, _ = _env()
    assert isinstance(env["envelope_ok"], bool)
    assert env["envelope_ok"] is True


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")


def test_fixture_radius_is_inside_the_window():
    """Fail LOUDLY and once if the flyable rotor window moves off this fixture.

    The window shifts with anything that changes MTOW, and every test in this file
    reads the same DV. Without this check, a window shift shows up as several
    unrelated-looking envelope failures.
    """
    _, dv, inp = _env()
    r = evaluate(dv, inp)
    assert r.feasible, (
        f"fixture R={dv.rotor_radius_m:.3f} is outside the flyable window "
        f"({r.reason}); rescan and move the fixture, do not relax the tests")


def test_the_vn_envelope_closes_and_that_is_a_constraint():
    """V_A = V_stall*sqrt(n_max) must stay inside V_D = 1.4*V_C, and the OPTIMISER
    must be the thing that enforces it.

    For a long time `envelope_ok` was computed, printed in the dossier, and read by
    nothing: `optimize` had no term for it. So the optimiser chased cruise L/D by
    raising aspect ratio, which at fixed SPAN shrinks the wing (S = b^2/AR), raises
    wing loading and walks V_A through V_D. Measured at 20 m/s cruise the envelope
    closed only to AR 10, while the converged design sat at AR 13 -- 5.9% outside its
    own envelope, with no term able to see it.
    """
    from tiltrotor.flight_envelope import corner_speed_closure
    from tiltrotor.optimize import _constraint_penalty

    env, dv, inp = _env()
    res = evaluate(dv, inp)
    cl = corner_speed_closure(dv, inp, res)

    # single source: the report and the constraint must read the same speeds
    assert abs(cl["V_A"] / env["speeds"]["V_A"] - 1.0) < 1e-3
    assert abs(cl["V_D"] - env["speeds"]["V_D"]) < 1e-9
    assert cl["closes"] and env["envelope_ok"]

    # and the closure must actually cost something in the objective when it fails
    thin = DesignVars(span_m=2.0, aspect_ratio=16.0, taper=0.7, sweep_deg=3.0,
                      twist_deg=-2.0, rotor_radius_m=0.16, airfoil="naca4412")
    r_thin = evaluate(thin, inp)
    if r_thin.feasible:
        c_thin = corner_speed_closure(thin, inp, r_thin)
        assert not c_thin["closes"], (
            "a much higher aspect ratio at fixed span must eventually break closure; "
            "if it no longer does, the wing-loading coupling has changed")
        assert _constraint_penalty(thin, inp, r_thin) > _constraint_penalty(dv, inp, res)
        assert c_thin["cruise_speed_required_ms"] > inp.mission.cruise_speed_ms, (
            "the tool must say HOW MUCH faster it would have to cruise to close")
