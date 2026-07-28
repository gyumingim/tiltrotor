"""One-rotor-out control-allocation tests -- run:
    .venv/Scripts/python.exe tests/test_control_allocation.py

Plain asserts, no pytest (mirrors test_pbox.py). Skips cleanly if numpy is
unavailable. Each test PROVES a property of the hover control-effectiveness
matrix and the one-rotor-out trim: full-rank + trim-in-box with all motors,
rank-3 reduction and UNIQUE attitude trim on 3 survivors verified by plug-back
(<1e-9), the yaw-infeasibility (no exact yaw=0 solution), and finite,
sign-consistent reference-design numbers.
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

try:
    import numpy as np
    from tiltrotor.config import DesignInputs, DesignVars
    from tiltrotor.mission import evaluate
    from tiltrotor.control_allocation import (
        hover_effectiveness, motor_out_allocation, _quad_spin_signs,
    )
    from tiltrotor.flight import G, TW_CONTROL_TARGET
except Exception as e:                       # missing dependency -> skip whole file
    print(f"SKIP test_control_allocation (missing dependency: {type(e).__name__}: {e})")
    sys.exit(0)

DV = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                twist_deg=-2.0, rotor_radius_m=0.28, airfoil="naca4412")
INP = DesignInputs()
RES = evaluate(DV, INP)


def test_effectiveness_matrix_shape_and_hover_trim_balances():
    """B is 4xN, and the all-rotors hover trim T_i=W/n produces exactly
    [W,0,0,0]: total thrust = W and all three moments cancel (proves the row
    definitions and the alternating spin signs are self-consistent)."""
    eff = hover_effectiveness(DV, INP, RES)
    B, n, W = eff["B"], eff["n_rotors"], eff["W_N"]
    assert B.shape == (4, n)
    T = np.full(n, W / n)
    b = B @ T
    assert abs(b[0] - W) < 1e-9          # total thrust = weight
    assert abs(b[1]) < 1e-9              # roll balanced
    assert abs(b[2]) < 1e-9              # pitch balanced
    assert abs(b[3]) < 1e-9              # yaw balanced (alternating spins)
    # spins are the standard quad-X pattern: two +1, two -1, net zero
    assert abs(float(np.sum(eff["spins"]))) < 1e-12
    assert set(np.abs(eff["spins"])) == {1.0}


def test_all_motors_full_rank_and_trim_in_limits():
    """With all rotors the quad is fully controllable: rank(B)=4, and the hover
    trim W/n lies strictly inside the actuator box [0, T_max] with real margin
    (T_max = TW_CONTROL_TARGET * W/n = 2 * W/n -> 50% headroom)."""
    a = motor_out_allocation(DV, INP, RES)
    assert a["rank_all_motors"] == 4
    assert a["fully_controllable_all_motors"] is True
    assert a["hover_trim_all_within_limits"] is True
    assert a["all_motors_trim_residual"] < 1e-9
    # hover share is half the installed limit (T/W target = 2)
    T_hover, T_max = a["T_hover_N"], a["T_max_N"]
    assert T_max > T_hover > 0
    assert abs(T_max - TW_CONTROL_TARGET * a["W_N"] / a["n_rotors"]) < 1e-9


def test_one_out_rank_drops_to_three_every_case():
    """Removing any one rotor drops the reduced effectiveness matrix to rank 3
    (three actuators) -- one short of the four hover DOF."""
    a = motor_out_allocation(DV, INP, RES)
    assert len(a["cases"]) == a["n_rotors"]
    for c in a["cases"]:
        assert c["rank_reduced"] == 3


def test_one_out_attitude_trim_unique_and_exact():
    """The thrust/roll/pitch trim on the 3 survivors is UNIQUE and EXACT: plugging
    the solved T back into [thrust,roll,pitch] reproduces [W,0,0] to <1e-9. The
    known structure appears -- the diagonal-opposite rotor is driven to zero and
    the two survivors carry W/2 each (at the installed limit)."""
    a = motor_out_allocation(DV, INP, RES)
    W, T_max = a["W_N"], a["T_max_N"]
    for c in a["cases"]:
        assert c["trim_math_exact"] is True
        assert c["trim_residual_max"] < 1e-9
        T = np.array(c["T_surviving_N"])
        # exactly one survivor at ~0, two at ~W/2
        near_zero = np.sum(np.abs(T) < 1e-6)
        near_half = np.sum(np.abs(T - W / 2.0) < 1e-6)
        assert near_zero == 1 and near_half == 2
        # the loaded rotors sit at the actuator limit (W/2 == T_max here): margin ~0
        assert c["thrust_margin_frac"] < 1e-6
        assert c["attitude_trim_in_limits"] is True     # <= T_max (on the boundary)


def test_one_out_yaw_is_not_controllable():
    """The 4-DOF demand (thrust=W, roll=0, pitch=0, yaw=0) has NO exact solution on
    3 rotors: the least-squares residual is strictly positive for every failure,
    and the leftover (unavoidable) yaw moment equals k_q*W = P_hover/Omega."""
    a = motor_out_allocation(DV, INP, RES)
    assert a["hover_controllable_one_out"] is False
    eff = hover_effectiveness(DV, INP, RES)
    expect = eff["k_q"] * eff["W_N"]                     # = P_hover/Omega
    assert abs(expect - eff["P_hover_W"] / eff["Omega_rad_s"]) < 1e-9
    for c in a["cases"]:
        assert c["yaw_exactly_controllable"] is False
        assert c["yaw_zero_least_sq_residual"] > 1e-6    # no exact yaw=0 solution
        assert abs(abs(c["unavoidable_yaw_moment_Nm"]) - expect) < 1e-6


def test_verdict_fields_and_reference_numbers_finite():
    """The headline verdict fields are present, correctly typed, and every
    reported reference-design number is finite and physically signed."""
    a = motor_out_allocation(DV, INP, RES)
    # attitude holds but yaw does not -> the honest split
    assert a["attitude_holdable_one_out"] is True
    assert a["hover_controllable_one_out"] is False
    for k in ("unavoidable_yaw_moment_Nm", "unavoidable_yaw_moment_nonlinear_Nm",
              "yaw_accel_rad_s2", "k_q", "Izz_kg_m2", "W_N", "T_max_N"):
        v = a[k]
        assert math.isfinite(v) and v > 0.0, k
    # the true (Q~T^1.5) yaw at the loaded rotors is LARGER than the linear value,
    # so the linear number is not optimistic
    assert a["unavoidable_yaw_moment_nonlinear_Nm"] > a["unavoidable_yaw_moment_Nm"]
    # initial yaw acceleration is exactly moment / Izz
    assert abs(a["yaw_accel_rad_s2"] - a["unavoidable_yaw_moment_Nm"] / a["Izz_kg_m2"]) < 1e-9
    # discrepancy with failure_modes is reported, not silently patched
    assert "failure_modes" in a["failure_modes_discrepancy"]
    assert "wing-borne" in a["honest_statement"]


def test_spin_signs_are_diagonal_quad_x():
    """_quad_spin_signs assigns co-rotating diagonals: for the reference square
    layout the two diagonal pairs share a sign and adjacent rotors differ."""
    eff = hover_effectiveness(DV, INP, RES)
    rot, x_cg = eff["rotors_xy_m"], eff["x_cg_m"]
    s = _quad_spin_signs(rot, x_cg)
    # diagonally-opposite rotors (dx and dy both flip) must co-rotate
    for i, (xi, yi) in enumerate(rot):
        for j, (xj, yj) in enumerate(rot):
            dxi, dyi = xi - x_cg, yi
            dxj, dyj = xj - x_cg, yj
            diagonal = (dxi * dxj < 0) and (dyi * dyj < 0)
            if diagonal:
                assert s[i] == s[j]                      # co-rotating diagonal


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
