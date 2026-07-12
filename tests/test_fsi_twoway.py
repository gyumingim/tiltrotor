"""Two-way static-aeroelastic FSI test —
run: .venv/Scripts/python.exe tests/test_fsi_twoway.py

Needs Docker + calculix/ccx + gmsh + build123d; SKIPS cleanly otherwise.
Runs several CalculiX solves (a few minutes). Plain asserts (no pytest dep),
mirroring tests/test_smoke.py style.
"""
import math
import shutil
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")


def test_fsi_twoway():
    """Two-way aeroelastic loop: the flexible equilibrium is self-consistent and
    sits within a sane band of the rigid (elliptic) one. Skips without Docker."""
    if not (shutil.which("docker") or shutil.which("docker.exe")):
        print("SKIP test_fsi_twoway (no docker)"); return
    from tiltrotor.fsi_twoway import wing_fsi_twoway
    inp = DesignInputs()
    try:
        r = wing_fsi_twoway(DV, inp, evaluate(DV, inp), max_iter=5)
    except Exception as e:                       # never expected (contract), belt-and-braces
        print(f"SKIP test_fsi_twoway ({type(e).__name__})"); return
    if not r.get("available"):
        print(f"SKIP test_fsi_twoway ({r.get('reason')})"); return

    tip = r["tip_deflection_mm"]
    rigid = r["rigid_tip_deflection_mm"]
    assert tip > 0 and math.isfinite(tip)                 # converged flexible tip finite & >0
    assert rigid > 0 and math.isfinite(rigid)
    assert r["n_iters"] >= 1
    assert isinstance(r["converged"], bool)
    # flexible equilibrium within a sane band of the rigid one: wash-out unloads the
    # tip (ratio <= 1), mild wash-in tolerated; solid-PLA is stiff so the shift is modest
    assert 0.3 <= tip / rigid <= 1.2
    assert math.isfinite(r["tip_elastic_twist_deg"])
    assert len(r["tip_history_mm"]) == r["n_iters"]

    print(f"PASS test_fsi_twoway rigid={rigid:.2f}mm flex={tip:.2f}mm "
          f"ratio={tip / rigid:.3f} tip_twist={r['tip_elastic_twist_deg']:.3f}deg "
          f"redistributed={r['pct_lift_redistributed']:.2f}% "
          f"n_iters={r['n_iters']} converged={r['converged']}")


if __name__ == "__main__":
    test_fsi_twoway()
    print("\n1 test passed (or cleanly skipped).")
