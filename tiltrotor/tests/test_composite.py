"""Ply-level composite (CLT + Tsai-Wu) tests — run:
    .venv/Scripts/python.exe tests/test_composite.py

No pytest dependency; plain asserts so it runs anywhere (mirrors test_smoke.py).
Checks the carbon spar-cap laminate check in tiltrotor.composite.
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.composite import build_abd, compute_composite
from tiltrotor.config import DesignInputs, DesignVars
from tiltrotor.mission import evaluate

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")


def test_abd_shape_and_symmetry():
    """ABD is 6x6, symmetric, and B ~ 0 for the symmetric [0/+-45/0]s layup."""
    ABD, A, B, D, z, Qbars = build_abd()
    assert ABD.shape == (6, 6)
    assert np.allclose(ABD, ABD.T, rtol=1e-8, atol=1e-6)     # ABD must be symmetric
    assert np.abs(B).max() / np.abs(A).max() < 1e-6          # symmetric => B ~ 0
    assert np.all(np.linalg.eigvalsh(ABD) > 0)               # positive-definite stiffness


def test_failure_indices_finite_and_positive():
    """Every ply must return a real, positive, finite Tsai-Wu index."""
    r = compute_composite(DV, DesignInputs(), evaluate(DV, DesignInputs()))
    assert len(r["ply_failure"]) == len(r["stackup_deg"]) == 8
    for p in r["ply_failure"]:
        assert np.isfinite(p["tsai_wu_index"]) and p["tsai_wu_index"] > 0
        assert np.isfinite(p["max_stress_index"]) and p["max_stress_index"] > 0
        assert np.isfinite(p["strength_ratio"]) and p["strength_ratio"] > 0
    assert r["N_x_Npm"] > 0 and r["M_root_Nm"] > 0


def test_critical_ply_identified():
    """A critical ply is flagged and it owns the worst Tsai-Wu failure index."""
    r = compute_composite(DV, DesignInputs(), evaluate(DV, DesignInputs()))
    ci = r["critical_ply"]
    assert 0 <= ci < len(r["stackup_deg"])
    worst = max(p["tsai_wu_index"] for p in r["ply_failure"])
    assert abs(r["critical_tsai_wu"] - worst) < 1e-9
    # Both caps are checked: the bending couple compresses the top cap. CFRP is weaker
    # in fibre compression (Xc<Xt), so the 0-deg plies govern first-ply failure in the
    # COMPRESSION cap, and its index exceeds the tension cap's.
    assert r["governing_cap"] == "compression"
    assert abs(r["critical_ply_angle_deg"]) == 0.0
    assert r["compression_crit_tsai_wu"] >= r["tension_crit_tsai_wu"]
    # critical index must equal the smallest strength ratio (in the governing cap): FI = 1/R
    min_R = min(p["strength_ratio"] for p in r["ply_failure"])
    assert abs(r["critical_tsai_wu"] - 1.0 / min_R) < 1e-9


def test_ply_safe_at_1g_and_margin_reported():
    """Under 1g the spar cap must be ply-safe with a positive margin of safety."""
    r1g = compute_composite(DV, DesignInputs(), evaluate(DV, DesignInputs()), load_factor=1.0)
    assert r1g["ply_safe"] is True
    assert r1g["margin_of_safety"] > 0
    assert r1g["critical_tsai_wu"] < 1.0


def test_load_factor_monotonic():
    """Higher maneuver load factor -> higher failure index, smaller margin."""
    lo = compute_composite(DV, DesignInputs(), evaluate(DV, DesignInputs()), load_factor=1.0)
    hi = compute_composite(DV, DesignInputs(), evaluate(DV, DesignInputs()), load_factor=3.5)
    assert hi["critical_tsai_wu"] > lo["critical_tsai_wu"]
    assert hi["margin_of_safety"] < lo["margin_of_safety"]


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    # Report the headline numbers at the maneuver (3.5g) sizing case.
    r = compute_composite(DV, DesignInputs(), evaluate(DV, DesignInputs()), load_factor=3.5)
    print(f"\n[3.5g] critical ply #{r['critical_ply']} @ {r['critical_ply_angle_deg']:.0f}deg  "
          f"Tsai-Wu={r['critical_tsai_wu']:.4f}  MoS={r['margin_of_safety']:.2f}  "
          f"ply_safe={r['ply_safe']}")
    print(f"       N_x={r['N_x_Npm']:.0f} N/m  Ex_eff={r['Ex_eff_GPa']:.1f} GPa  "
          f"B_norm={r['B_norm']:.2e}")
    print(f"\n{len(fns)} tests passed.")
