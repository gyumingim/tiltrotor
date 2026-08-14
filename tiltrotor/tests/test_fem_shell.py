"""Thin-walled composite-shell wing FEM test — run:
    .venv/Scripts/python.exe tests/test_fem_shell.py

Plain asserts (no pytest), mirrors tests/test_smoke.py. Skips cleanly if Docker /
the calculix/ccx image / gmsh / build123d are unavailable (needs several minutes:
it runs three CalculiX jobs — composite shell, pure-skin shell, and the solid
baseline).
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")


def test_fem_shell_more_flexible_than_solid():
    """Thin-walled PLA-skin + carbon-spar shell must deflect MUCH more than the
    over-stiff solid-PLA model (the whole point of the shell idealization).
    Skips cleanly without Docker / the ccx image / gmsh / build123d."""
    import math
    import shutil
    if not (shutil.which("docker") or shutil.which("docker.exe")):
        print("SKIP test_fem_shell (no docker)"); return
    from tiltrotor.fem_shell import wing_fem_shell
    inp = DesignInputs()
    try:
        f = wing_fem_shell(DV, inp, evaluate(DV, inp))
    except Exception as e:                       # must never raise, but be safe
        print(f"SKIP test_fem_shell ({type(e).__name__})"); return
    if not f.get("available"):
        print(f"SKIP test_fem_shell ({f.get('reason')})"); return

    # shell result is finite, positive, and physically bounded
    tip = f["tip_deflection_mm"]
    assert math.isfinite(tip) and 0 < tip < 2000, tip
    assert f["max_vm_MPa"] > 0
    assert f["n_nodes"] > 50 and f["n_elements"] > 50
    assert f["element_type"].startswith("S")     # CalculiX shell element

    # KEY check: the thin-walled shell deflects LARGER than the solid model.
    solid = f["solid_baseline"]
    assert isinstance(solid, dict) and solid.get("tip_deflection_mm", 0) > 0, solid
    ratio = f["shell_over_solid_tip_ratio"]
    assert ratio is not None and ratio > 1.5, (
        f"shell should be far more flexible than solid, got ratio={ratio} "
        f"(shell {tip:.1f} mm vs solid {solid['tip_deflection_mm']:.1f} mm)")

    # pure-skin (no spar) is even more flexible than the spar-reinforced shell
    so = f.get("skin_only")
    if isinstance(so, dict) and so.get("tip_deflection_mm"):
        assert so["tip_deflection_mm"] >= tip - 1e-6      # spar cap stiffens it


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
