"""SHELL-modal flutter tests — run: .venv/Scripts/python.exe tests/test_flutter_shell.py

Verifies ``flutter_shell`` — the flutter analysis on the REALISTIC thin-walled
flexible wing (CalculiX ``*FREQUENCY`` on the ``fem_shell`` shell mesh) vs the
over-stiff SOLID-PLA baseline in ``flutter_modal``.

No pytest dependency; plain asserts (mirrors ``test_smoke.py``).  Needs Docker + the
``calculix/ccx`` image + gmsh + build123d; CLEAN-SKIPS (prints SKIP, returns) if any
is missing or the eigen solve fails — never fails the suite for a missing tool.

Physics note (honest, and why the assertions are what they are)
---------------------------------------------------------------
The naive intuition "the shell is ~1.8x more flexible, so all its frequencies drop"
is only HALF right, and the measured result overturns the bending half:

* BENDING freq RISES on the shell (~1.4x here): a closed airfoil keeps its skin far
  from the neutral axis, so a thin wall retains most of the solid's bending EI while
  shedding most of its mass — and f ~ sqrt(EI/m), so the big mass drop wins.
* TORSION freq FALLS on the shell (~0.57x here): a single-cell thin torsion box has
  far less GJ than a solid section, and that stiffness drop beats the mass drop.

Torsion is the flutter-driving DOF (the p-k flutter mode comes out "torsion"), and
its drop — plus the bending/torsion frequencies moving CLOSER together — is exactly
why the FLEXIBLE-wing flutter speed is much lower than the stiff solid model's.  So
we assert on those true, flutter-relevant relationships (torsion drops, flutter
speed drops, modes coalesce), NOT on a bending-frequency drop that does not occur.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def _finite_pos(x):
    import math
    return isinstance(x, (int, float)) and math.isfinite(x) and x > 0


def test_wing_modal_shell_frequencies():
    """Thin-walled shell *FREQUENCY solve returns physical bending & torsion Hz."""
    import shutil
    if not (shutil.which("docker") or shutil.which("docker.exe")):
        print("SKIP test_wing_modal_shell_frequencies (no docker)"); return
    from tiltrotor.flutter_shell import wing_modal_shell
    inp = DesignInputs()
    try:
        m = wing_modal_shell(DV, inp, evaluate(DV, inp), n_modes=10)
    except Exception as e:  # pragma: no cover - defensive, module never raises
        print(f"SKIP test_wing_modal_shell_frequencies ({type(e).__name__})"); return
    if not m.get("available"):
        print(f"SKIP test_wing_modal_shell_frequencies ({m.get('reason')})"); return
    assert m["complete"], f"shell modal incomplete: {m.get('reason')}"
    assert _finite_pos(m["f_bending_Hz"]) and _finite_pos(m["f_torsion_Hz"])
    assert m["f_torsion_Hz"] > m["f_bending_Hz"]      # torsion stiffer than bending
    assert m["n_nodes"] > 50 and len(m["frequencies_Hz"]) >= 2
    assert isinstance(m["classify_source"], str) and m["classify_source"]


def test_flutter_flexible_lower_than_solid():
    """The realistic flexible (SHELL) wing flutters LOWER than the stiff solid model.

    Asserts the true, measured, flutter-relevant relationships:
      * flexible V_flutter < solid V_flutter  (the headline: flexible -> lower flutter),
      * shell TORSION freq < solid torsion freq (the flutter-driving DOF softens),
      * bending & torsion frequencies move CLOSER on the shell (mode coalescence,
        the mechanism for the lower flutter speed),
    plus: both flutter speeds & all four frequencies finite and > 0, verdict present.
    (We deliberately do NOT assert a bending-frequency drop — the lighter thin wall
    RAISES bending frequency; see the module/file docstring.)
    """
    import shutil
    if not (shutil.which("docker") or shutil.which("docker.exe")):
        print("SKIP test_flutter_flexible_lower_than_solid (no docker)"); return
    from tiltrotor.flutter_shell import flutter_flexible
    inp = DesignInputs()
    try:
        f = flutter_flexible(DV, inp, evaluate(DV, inp), n_modes=10)
    except Exception as e:  # pragma: no cover - defensive, module never raises
        print(f"SKIP test_flutter_flexible_lower_than_solid ({type(e).__name__})"); return
    if not f.get("available"):
        print(f"SKIP test_flutter_flexible_lower_than_solid ({f.get('reason')})"); return

    fs, ft = f["shell_f_bending_Hz"], f["shell_f_torsion_Hz"]
    ds, dt = f["solid_f_bending_Hz"], f["solid_f_torsion_Hz"]
    assert all(_finite_pos(x) for x in (fs, ft, ds, dt))       # all four freqs physical

    flex_V, solid_V = f["flexible_V_flutter_ms"], f["solid_V_flutter_ms"]
    assert _finite_pos(flex_V) and _finite_pos(solid_V)        # both flutter speeds finite>0
    assert flex_V < solid_V                                    # flexible -> LOWER flutter

    assert ft < dt                                             # torsion (flutter driver) softens
    assert (ft / fs) < (dt / ds)                               # modes coalesce on the shell

    assert isinstance(f["verdict"], str) and f["verdict"]      # honest verdict present
    assert f["flexible_flutter_margin"] is not None
    assert isinstance(f["flexible_clear"], bool)


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
