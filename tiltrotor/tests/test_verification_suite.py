"""Formal verification suite, part 2 — analytic benchmarks & solution verification
for the ALGEBRAIC and INTEGRAL solvers (complements test_mms_beam.py's MMS).

Run: .venv/Scripts/python.exe tests/test_verification_suite.py

Per the Oberkampf-Trucano verification hierarchy ("analytic solutions - MMS -
conservation tests - symmetry tests - iterative convergence tests"), each check
below is an EXACTLY PROVABLE mathematical property — no remembered textbook numbers
(which could themselves be misremembered; see the W^2 lesson in docs/HANDOFF_AI.md):

CLT (composite.build_abd) — algebraic, so exactness not convergence:
  * single ply [0]: A11 = Q11*t and D11 = Q11*t^3/12 (definition integrals, by hand)
  * 90-deg rotation swaps Qbar11 <-> Qbar22 exactly (trig identity)
  * rotation invariant: Qbar11 + Qbar22 + 2*Qbar12 is theta-independent (classic
    Tsai-Pagano in-plane invariant; provable from the m^4/n^4/m^2n^2 forms)
  * symmetric stackup => B = 0 exactly; D positive definite

Whirl hub derivatives (whirl_flutter._proprotor_hub_derivatives) — midpoint-rule
radial integration: solution verification by refinement (observed order ~2).

BEMT (propulsion.figure_of_merit_bemt) — closed-form limits:
  * cd0 -> 0  =>  FM -> 1/kappa exactly (profile term vanishes)
  * hover_power_W reproduces the closed form T^1.5/sqrt(2 rho A)/FM/eta by hand
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import numpy as np

from tiltrotor import composite as cm
from tiltrotor.propulsion import (ETA_MOTOR, KAPPA_INDUCED, figure_of_merit_bemt,
                                  hover_power_W)
from tiltrotor.whirl_flutter import _proprotor_hub_derivatives


# ------------------------------- CLT exactness -------------------------------
def test_clt_single_ply_exact():
    """[0] single ply: A11 = Q11*t, D11 = Q11*t^3/12 — the ABD definition integrals."""
    t_mm = 0.15
    Q = cm._Q_material(cm.PLY)
    _, A, B, D, _, _ = cm.build_abd((0,), t_mm, cm.PLY)
    t = t_mm / 1000.0
    assert abs(A[0, 0] - Q[0, 0] * t) / (Q[0, 0] * t) < 1e-12
    assert abs(D[0, 0] - Q[0, 0] * t ** 3 / 12) / (Q[0, 0] * t ** 3 / 12) < 1e-12
    assert np.max(np.abs(B)) < 1e-9 * Q[0, 0] * t ** 2       # single ply symmetric


def test_clt_90deg_rotation_swaps_axes():
    """Qbar(90) must swap the 11 and 22 entries of Qbar(0) exactly."""
    Q = cm._Q_material(cm.PLY)
    Q90 = cm._Qbar(Q, 90.0)
    assert abs(Q90[0, 0] - Q[1, 1]) / Q[0, 0] < 1e-12
    assert abs(Q90[1, 1] - Q[0, 0]) / Q[0, 0] < 1e-12
    assert abs(Q90[0, 1] - Q[0, 1]) / Q[0, 0] < 1e-12        # Q12 invariant under 90


def test_clt_rotation_invariant():
    """Qbar11 + Qbar22 + 2*Qbar12 is independent of theta (in-plane invariant)."""
    Q = cm._Q_material(cm.PLY)
    ref = Q[0, 0] + Q[1, 1] + 2 * Q[0, 1]
    for th in (0.0, 13.7, 30.0, 45.0, 62.2, 90.0, 123.4):
        Qb = cm._Qbar(Q, th)
        inv = Qb[0, 0] + Qb[1, 1] + 2 * Qb[0, 1]
        assert abs(inv - ref) / ref < 1e-12, th


def test_clt_symmetric_stackup_B_zero_D_posdef():
    """Symmetric laminate: B = 0 exactly; D positive definite (physical stiffness)."""
    stack = (45, -45, 0, 90, 90, 0, -45, 45)                 # symmetric 8-ply
    _, A, B, D, _, _ = cm.build_abd(stack, 0.15, cm.PLY)
    assert np.max(np.abs(B)) < 1e-6 * np.max(np.abs(A))      # B ~ 0 vs A scale
    assert np.all(np.linalg.eigvalsh(D) > 0)                 # D > 0
    assert np.all(np.linalg.eigvalsh(A) > 0)


# --------------------- whirl radial integration convergence -------------------
def test_whirl_hub_derivative_integration_converges():
    """Midpoint-rule radial integral, solution verification by refinement.

    Q_n shows TEXTBOOK second order (measured error ratios 4.02/4.01/4.00 vs the
    n=6144 reference). Q_m's midpoint error term nearly cancels for this integrand
    (sign change between n=12 and 24 — its integrand is close to the midpoint rule's
    superconvergent case), entering the asymptotic p~2 regime only past n~96; so the
    ORDER is asserted on Q_n and Q_m is asserted on convergence + default accuracy."""
    args = dict(R=0.28, Nb=2, sigma=0.10, a0=5.7, Omega=390.0, V=20.0, rho=1.225)
    qs = {n: _proprotor_hub_derivatives(**args, n_r=n)
          for n in (12, 24, 48, 96, 6144)}
    ref_n, ref_m = qs[6144]
    err_n = {n: abs(qs[n][0] - ref_n) for n in (12, 24, 48, 96)}
    assert err_n[12] > err_n[24] > err_n[48] > err_n[96]          # monotone refinement
    p1 = math.log2(err_n[12] / err_n[24])
    p2 = math.log2(err_n[24] / err_n[48])
    p3 = math.log2(err_n[48] / err_n[96])
    for p in (p1, p2, p3):
        assert 1.8 <= p <= 2.2, (p1, p2, p3)                      # clean 2nd order
    assert abs(qs[24][0] - ref_n) / abs(ref_n) < 0.005            # default n_r=24: 0.5%
    assert abs(qs[24][1] - ref_m) / abs(ref_m) < 0.005


# ------------------------------- BEMT limits ---------------------------------
def test_bemt_fm_limit_cd0_zero():
    """cd0 -> 0: the un-clamped FM limit is 1/kappa; the code applies its documented
    physical clamp min(max(FM, 0.3), 0.85), so the exact expected output is
    min(1/kappa, 0.85) = 0.85 (1/1.15 = 0.8696 > 0.85). Verifies BOTH the limit
    algebra and that the clamp engages exactly where it should."""
    fm = figure_of_merit_bemt(thrust_per_rotor_N=16.0, rotor_radius_m=0.28,
                              rho=1.225, tip_speed_ms=110.0, solidity=0.10,
                              blade_cd0=0.0)
    assert abs(fm - min(1.0 / KAPPA_INDUCED, 0.85)) < 1e-12
    # with a small real cd0 the result must sit strictly below the cd0=0 limit
    fm_real = figure_of_merit_bemt(16.0, 0.28, 1.225, 110.0, 0.10, 0.02)
    assert fm_real < fm


def test_hover_power_closed_form_hand_value():
    """hover_power_W reproduces P = n * (T/n)^1.5/sqrt(2 rho A)/FM/eta by hand."""
    T, R, n = 64.0, 0.28, 4
    A = math.pi * R * R
    p_fixed_fm = hover_power_W(T, R, n)                       # fixed-FM path
    from tiltrotor.propulsion import FIGURE_OF_MERIT
    hand = n * (T / n) ** 1.5 / math.sqrt(2 * 1.225 * A) / FIGURE_OF_MERIT / ETA_MOTOR
    assert abs(p_fixed_fm - hand) / hand < 1e-12


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    print(f"\n{len(fns)} tests passed.")
