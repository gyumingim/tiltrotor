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
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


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
    """Tailoring buys a real divergence-speed gain -- and its optimum sits on the bound.

    `assert sw["best"]["V_divergence_ms"] >= base["V_divergence_ms"]` stood here. That is
    TRUE BY CONSTRUCTION: `best` is the maximum over a table that contains the 0-deg row,
    so a maximum cannot be below a member. Paired with `divergence_gain_pct >= 0.0`, the
    test could not fail whatever the physics did. Measured instead (2026-08-28):

        rot -20  psi -0.737  V_div 118.96
        rot -10  psi -0.569  V_div 126.62
        rot   0  psi  0.000  V_div 149.67   <- baseline
        rot +10  psi +0.569  V_div 169.62
        rot +20  psi +0.737  V_div 175.07   <- best, AND the top of the search range

    So washout is worth 17.0% on divergence speed, which is the claim worth locking. But
    note the second half: V_div rises monotonically to the +20 deg bound, so the OPTIMUM
    IS THE BOUND, not a turning point -- the model has no mechanism that ever stops
    rewarding more washout. That is the same shape as the delta-3 sweep pinning at -45
    deg, and it means "+20 deg is best" is a statement about the search range. Anyone
    building to it needs a laminate-manufacturability limit from outside this model.
    """
    r = evaluate(DV, DesignInputs())
    sw = at.tailoring_sweep(DV, DesignInputs(), r)
    base = next(row for row in sw["table"] if row["rotation_deg"] == 0.0)
    assert abs(base["psi"]) < 1e-6                                   # 0-deg is uncoupled
    assert sw["divergence_gain_pct"] > 5.0, (
        f"tailoring now buys {sw['divergence_gain_pct']:.1f}% divergence speed, against "
        "17.0% measured. Below 5% the whole feature stops paying for its complexity")
    assert sw["best"]["V_divergence_ms"] > base["V_divergence_ms"] * 1.05

    rows = sorted(sw["table"], key=lambda x: x["rotation_deg"])
    assert all(b["V_divergence_ms"] > a["V_divergence_ms"]
               for a, b in zip(rows, rows[1:])), (
        f"V_divergence is no longer monotone in rotation: "
        f"{[(r_['rotation_deg'], round(r_['V_divergence_ms'], 2)) for r_ in rows]}. If a "
        "turning point has appeared INSIDE the range that is a real improvement -- the "
        "optimum would stop being the bound -- so record why and rewrite this")
    assert rows[-1]["rotation_deg"] == sw["best"]["rotation_deg"], (
        "the optimum has left the top of the search range; if that is because the model "
        "gained a mechanism that limits washout, say which")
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
