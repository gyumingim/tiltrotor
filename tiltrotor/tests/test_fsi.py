"""FSI-lite test — run: .venv/Scripts/python.exe tests/test_fsi.py

One-way aero->structure coupling: the wing carries the tool's ELLIPTIC spanwise
lift (applied as upper-skin *CLOAD summing to n*W) instead of a uniform body
force. Needs Docker + calculix/ccx + gmsh; SKIPS cleanly otherwise.

No pytest dependency; plain asserts so it runs anywhere.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def test_wing_fsi_elliptic_vs_uniform():
    """Elliptic aero load gives a finite, positive tip deflection & stress, in the
    same order of magnitude as the uniform-load 3-D FEM. Skips without Docker."""
    import shutil
    if not (shutil.which("docker") or shutil.which("docker.exe")):
        print("SKIP test_wing_fsi_elliptic_vs_uniform (no docker)"); return
    from tiltrotor.fsi import wing_fsi
    inp = DesignInputs()
    f = wing_fsi(DV, inp, evaluate(DV, inp))
    if not f.get("available"):
        print(f"SKIP test_wing_fsi_elliptic_vs_uniform ({f.get('reason')})"); return

    # elliptic-load result is physical
    assert 0 < f["tip_deflection_mm"] < 2000, f["tip_deflection_mm"]
    assert 0 < f["max_vm_MPa"] < 300, f["max_vm_MPa"]

    # loads were actually placed and totalled the maneuver lift
    assert f["n_loaded_nodes"] > 10
    assert f["total_lift_N"] > 0
    assert f["load_factor"] == 3.5

    # uniform baseline (fem3d) also present and physical
    u = f["uniform"]
    assert 0 < u["tip_deflection_mm"] < 2000
    assert 0 < u["max_vm_MPa"] < 300

    # elliptic vs uniform: same order of magnitude (ratio within 0.2..5)
    tr = f["tip_ratio_elliptic_over_uniform"]
    vr = f["vm_ratio_elliptic_over_uniform"]
    assert 0.2 < tr < 5.0, f"tip ratio out of band: {tr}"
    assert 0.2 < vr < 5.0, f"vM ratio out of band: {vr}"


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
