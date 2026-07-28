"""Aeroelastic-tailoring tests — run: .venv/Scripts/python.exe tests/test_tailoring.py

No pytest dependency; plain asserts so it runs anywhere (mirrors test_smoke.py).
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate
from tiltrotor import aeroelastic_tailoring as at

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")


def test_psi_bounded_and_zero_for_symmetric_crossply():
    """psi is in (-1,1); an uncoupled symmetric cross-ply stack gives psi ~ 0."""
    base = at.bend_twist_coupling(at.WING_SKIN_STACKUP)   # 0/90 only => D16=0
    assert -1.0 < base["psi"] < 1.0
    assert abs(base["psi"]) < 1e-6                        # no off-axis plies => no coupling
    assert base["sign"] == "none"
    # a genuinely coupled (off-axis) stack must land strictly inside (-1,1)
    coupled = at.bend_twist_coupling(tuple(a + 20 for a in at.WING_SKIN_STACKUP))
    assert -1.0 < coupled["psi"] < 1.0
    assert abs(coupled["psi"]) > 1e-3


def test_psi_sign_flips_with_ply_rotation():
    """Flipping the ply rotation flips the sign of the bend-twist coupling."""
    pos = at.bend_twist_coupling(tuple(a + 15 for a in at.WING_SKIN_STACKUP))["psi"]
    neg = at.bend_twist_coupling(tuple(a - 15 for a in at.WING_SKIN_STACKUP))["psi"]
    assert pos > 0 and neg < 0            # washout vs washin
    assert pos * neg < 0                  # opposite signs


def test_sweep_all_divergence_positive_and_bounded_psi():
    """Every rotation yields a positive divergence speed and a psi in (-1,1)."""
    r = evaluate(DV, DesignInputs())
    sw = at.tailoring_sweep(DV, DesignInputs(), r)
    assert len(sw["table"]) == 5
    for row in sw["table"]:
        assert row["V_divergence_ms"] > 0
        assert -1.0 < row["psi"] < 1.0


def test_sweep_best_beats_baseline_and_sign_trend():
    """Best (washout) orientation is >= the 0-deg baseline; psi trend flips across it."""
    r = evaluate(DV, DesignInputs())
    sw = at.tailoring_sweep(DV, DesignInputs(), r)
    base = next(row for row in sw["table"] if row["rotation_deg"] == 0.0)
    assert abs(base["psi"]) < 1e-6                                   # 0-deg is uncoupled
    assert sw["best"]["V_divergence_ms"] >= base["V_divergence_ms"]  # tailoring never worse
    assert sw["divergence_gain_pct"] >= 0.0
    # sign trend: most-negative rotation washin (psi<0), most-positive washout (psi>0)
    by_rot = sorted(sw["table"], key=lambda x: x["rotation_deg"])
    assert by_rot[0]["psi"] < 0 < by_rot[-1]["psi"]
    # washout raises, washin lowers the divergence speed vs the uncoupled baseline
    assert by_rot[-1]["V_divergence_ms"] > base["V_divergence_ms"] > by_rot[0]["V_divergence_ms"]


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
