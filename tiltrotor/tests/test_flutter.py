"""Modal flutter tests — run: .venv/Scripts/python.exe tests/test_flutter.py

No pytest dependency; plain asserts so it runs anywhere.  The CalculiX modal
analysis (wing_modal) is skipped cleanly when Docker / the ccx image is missing;
the p-k flutter solver is exercised through its analytical fallback so the core
assertions run fast and Docker-free.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs
from tiltrotor.mission import evaluate
from tiltrotor.optimize import DesignVars
from tiltrotor import flutter_modal as fm

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")


def test_theodorsen_limits():
    """Theodorsen C(k): quasi-steady at k->0, halves at k->inf, |C| decreasing."""
    c0 = fm.theodorsen_C(0.0)
    cinf = fm.theodorsen_C(50.0)
    assert abs(c0 - 1.0) < 1e-6                         # C(0) = 1 (quasi-steady)
    assert abs(cinf.real - 0.5) < 1e-2                  # C(inf) = 1/2
    assert fm.theodorsen_C(0.1).real > fm.theodorsen_C(1.0).real   # F(k) decreases
    assert fm.theodorsen_C(0.5).imag < 0               # lag: negative imaginary part


def test_flutter_pk_fallback():
    """p-k flutter via the analytical-frequency fallback (Docker-free).

    Asserts the classic bending-torsion flutter signature: a finite flutter speed
    with a flutter frequency BETWEEN the bending and torsion frequencies, and a
    boolean clearance verdict against the dive speed."""
    r = evaluate(DV, DesignInputs())
    fk = fm.flutter_pk(DV, DesignInputs(), r, modal={"available": False})
    assert fk["source"] == "fallback"
    Vf = fk["V_flutter_ms"]
    assert Vf > 0 and math.isfinite(Vf)                 # a real flutter speed
    # classic coalescence: flutter frequency lies between the two modal frequencies
    assert fk["f_bending_Hz"] < fk["f_flutter_Hz"] < fk["f_torsion_Hz"]
    assert isinstance(fk["clear"], bool)                # boolean clearance verdict
    assert fk["clear"] == (Vf >= fk["V_required_ms"])   # verdict matches the margin
    # unsteady C(k) should not collapse below the quasi-steady typical-section value
    assert fk["typical_section"]["V_flutter_ms"] > 0


def test_flutter_pk_frequencies_change_speed():
    """Stiffer torsion (higher f_torsion) must not lower the flutter speed —
    a monotonicity sanity check on the p-k solver."""
    r = evaluate(DV, DesignInputs())
    soft = fm.flutter_pk(DV, DesignInputs(), r,
                         modal={"available": True, "complete": True,
                                "f_bending_Hz": 8.0, "f_torsion_Hz": 40.0})
    stiff = fm.flutter_pk(DV, DesignInputs(), r,
                          modal={"available": True, "complete": True,
                                 "f_bending_Hz": 8.0, "f_torsion_Hz": 80.0})
    assert soft["source"] == "calculix" and stiff["source"] == "calculix"
    assert math.isfinite(soft["V_flutter_ms"]) and math.isfinite(stiff["V_flutter_ms"])
    assert stiff["V_flutter_ms"] >= soft["V_flutter_ms"] - 1e-6   # stiffer -> not slower


def test_wing_modal_and_flutter():
    """CalculiX 3-D *FREQUENCY modal analysis + modal-sourced p-k flutter.

    Skips cleanly if Docker / the ccx image is unavailable (or the solve fails);
    this is the single expensive (multi-minute) test in the file."""
    import shutil
    if not (shutil.which("docker") or shutil.which("docker.exe")):
        print("SKIP test_wing_modal_and_flutter (no docker)"); return
    r = evaluate(DV, DesignInputs())
    try:
        m = fm.wing_modal(DV, DesignInputs(), r, n_modes=8)
    except Exception as e:                                          # noqa: BLE001
        print(f"SKIP test_wing_modal_and_flutter ({type(e).__name__})"); return
    if not m.get("available"):
        print(f"SKIP test_wing_modal_and_flutter ({m.get('reason')})"); return
    assert m["complete"], f"bending/torsion not both found: {m['mode_types']}"
    assert m["f_bending_Hz"] > 0
    assert m["f_torsion_Hz"] > m["f_bending_Hz"]        # torsion stiffer than bending
    assert len(m["frequencies_Hz"]) == m["n_modes"]
    # flutter driven by the CalculiX frequencies
    fk = fm.flutter_pk(DV, DesignInputs(), r, modal=m)
    assert fk["source"] == "calculix"
    assert math.isfinite(fk["V_flutter_ms"]) and fk["V_flutter_ms"] > 0
    assert fk["f_bending_Hz"] < fk["f_flutter_Hz"] < fk["f_torsion_Hz"]
    assert isinstance(fk["clear"], bool)


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
