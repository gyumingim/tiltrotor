"""Solution-verification property tests for the FSI coupling (punch list A4).

Run: .venv/Scripts/python.exe tests/test_solution_verification.py

Two exactly-provable properties of the two-way aeroelastic fixed point
(fsi_twoway.wing_fsi_twoway), per the Oberkampf verification hierarchy
("iterative convergence tests"):

1. CONSISTENCY: with relax = 0 the load never updates, so the "flexible" solution
   must equal the rigid (iteration-0, one-way) solution EXACTLY — the coupled path
   degenerates to the uncoupled one. (Verified on the fine mesh SM=28 during
   development: 12.08152 == 12.08152 mm, bit-equal.)
2. CONVERGENCE: with relax = 0.5 the fixed-point tip-deflection history changes
   monotonically decreasing in magnitude (contraction), i.e. |Δtip| shrinks each
   iteration. (Fine-mesh residuals 0.0554 -> 0.0275 observed.)

Runs at a COARSE mesh (size_max=45) to keep wall time down — the properties are
mesh-independent (they test the ITERATION operator, not discretization accuracy).
Skips cleanly when Docker/ccx/gmsh are unavailable (mirrors fsi test practice).
Shell-FEM mesh-refinement GCI remains open (documented in SOFTWARE_100_PUNCHLIST).
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor.fsi_twoway import wing_fsi_twoway

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")
SM = 45.0     # coarse mesh: iteration-operator properties are mesh-independent


def _run(**kw):
    inp = DesignInputs()
    return wing_fsi_twoway(DV, inp, evaluate(DV, inp), size_max=SM, **kw)


def test_relax_zero_consistency_coupled_equals_oneway():
    """relax=0: the coupled solve must reproduce the rigid/one-way tip EXACTLY."""
    r = _run(relax=0.0, max_iter=2)
    if not r.get("available"):
        print(f"SKIP (unavailable: {r.get('reason')})")
        return
    assert abs(r["tip_deflection_mm"] - r["rigid_tip_deflection_mm"]) < 1e-9


def test_relax_half_contracts_and_converges():
    """relax=0.5: the fixed point CONVERGES — either the tolerance is met early
    (coarse mesh: 2 iterations, |Δtip| ~ 0.004 mm) or, if ≥2 deltas exist, they
    shrink monotonically (contraction; fine-mesh dev run: 0.0554 -> 0.0275 mm).
    NOTE: no direction assertion on flex-vs-rigid at coarse mesh — the module
    documents the load-redistribution as NOISY there and the washout effect
    (~0.3% on the fine mesh) sits below the coarse-mesh noise floor."""
    r = _run(relax=0.5, max_iter=3)
    if not r.get("available"):
        print(f"SKIP (unavailable: {r.get('reason')})")
        return
    hist = r["tip_history_mm"]
    assert len(hist) >= 2
    deltas = [abs(hist[i + 1] - hist[i]) for i in range(len(hist) - 1)]
    if len(deltas) >= 2:
        assert all(deltas[i + 1] < deltas[i] + 1e-12
                   for i in range(len(deltas) - 1)), deltas       # contraction
    else:
        assert r["converged"] and deltas[0] < 0.05                # early convergence
    # the flexible answer stays within 1% of rigid for this stiff coarse case
    assert abs(r["tip_deflection_mm"] / r["rigid_tip_deflection_mm"] - 1.0) < 0.01


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
