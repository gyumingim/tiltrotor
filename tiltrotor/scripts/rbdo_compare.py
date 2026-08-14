"""RBDO before/after: baseline vs robust optimizer design — CLOSE THE LOOP.

Runs ``optimize(inp)`` (deterministic optimum) against ``optimize(inp, robust=True)``
(RBDO-lite: hover-thermal + structural-SF + gust-load buffers and BOTH the rigid and
the higher-fidelity gimballed/flapping proprotor whirl-flutter clearance floors), then
screens EACH with ``whirl_flutter_flap`` (rigid + flap) and a Monte-Carlo
``reliability_analysis`` and prints a comparison table. The FLAP whirl row is the
binding tiltrotor driver — see the note in optimize.py: the current design box cannot
fully clear it, so the robust run only pushes the flap margin toward its achievable
ceiling.

Usage:
    .venv/Scripts/python.exe scripts/rbdo_compare.py [budget] [n_rel]
      budget : fast | normal | thorough   (default: fast)
      n_rel  : reliability Monte-Carlo samples (default: 256)
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs
from tiltrotor.optimize import compare_designs

if __name__ == "__main__":
    budget = sys.argv[1] if len(sys.argv) > 1 else "fast"
    n_rel = int(sys.argv[2]) if len(sys.argv) > 2 else 256
    out = compare_designs(DesignInputs(), budget=budget, n_rel=n_rel)
    b, r = out["baseline"], out["robust"]
    print("\n  design vars:")
    for tag, d in (("baseline", b), ("robust", r)):
        print("    %-8s span=%.3f AR=%.2f rotorR=%.3f airfoil=%s | flap-whirl margin=%.3f (clears=%s)"
              % (tag, d["span_m"], d["aspect_ratio"], d["rotor_radius_m"], d["airfoil"],
                 d["flap_whirl_margin"], d["flap_whirl_clear"]))
