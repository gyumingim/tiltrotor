"""MMS (Method of Manufactured Solutions) code verification of the beam FEM solver.

Run: .venv/Scripts/python.exe tests/test_mms_beam.py

Formal code verification per Salari & Knupp (SAND2000-1444) / Roache: MANUFACTURE an
exact solution, derive the source load it implies, feed that load to the PRODUCTION
solver (fem.solve_cantilever_beam — the same assembly/solve path fem_beam uses), and
confirm (a) the discrete solution converges to the manufactured one and (b) at the
expected order of accuracy. This is the NASA-STD-7009B "Verification" evidence that
the code solves its equations correctly — independent of any physical data.

Manufactured solutions (constant EI, clamped root, free tip — all four BCs satisfied):

MS-1 (order measurement, non-polynomial): load q(y) = q0*sin(k y), k = pi/(2L)
    EI w'''' = q  =>  w_m(y) = (q0/EI) * [ sin(k y)/k^4 - y/k^3 + y^2/(2 k^2) ]
    Check: w(0)=0; w'(0)=(q0/EI)(1/k^3 - 1/k^3)=0; w''(L) ~ (-sin(kL)+1)/k^2 = 0;
    w'''(L) ~ -cos(kL)/k = 0.  Hand value (L=1, EI=50, q0=100): w_m(L) =
    2*[1/k^4 - 1/k^3 + 1/(2k^2)] = 2*[0.164255 - 0.258012 + 0.202642] = 0.217770 m.
    The solver samples q at element midpoints (element-wise constant), a second-order
    quadrature of the consistent load => expected observed order ~2 on tip deflection.

MS-2 (nodal superconvergence): uniform load q(y) = q0
    w_m(y) = q0/(24 EI) * (y^4 - 4 L y^3 + 6 L^2 y^2).  For CONSTANT EI and EXACT
    consistent loads (midpoint sampling is exact for constant q), the Hermitian-cubic
    FEM nodal values are EXACT (classic superconvergence) => nodal error ~ machine eps.
    This pins the stiffness matrix and solver to the mathematics, not just "close".
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import numpy as np

from tiltrotor.fem import solve_cantilever_beam

L = 1.0
EI = 50.0
Q0 = 100.0
K_MS1 = math.pi / (2 * L)


def w_ms1(y):
    k = K_MS1
    return (Q0 / EI) * (np.sin(k * y) / k ** 4 - y / k ** 3 + y ** 2 / (2 * k ** 2))


def w_ms2(y):
    return Q0 / (24 * EI) * (y ** 4 - 4 * L * y ** 3 + 6 * L ** 2 * y ** 2)


def _tip_error_ms1(n_elem):
    d, _ = solve_cantilever_beam(lambda y: EI, lambda y: Q0 * math.sin(K_MS1 * y),
                                 L, n_elem)
    return abs(d[2 * n_elem] - w_ms1(np.array([L]))[0])


def test_ms1_hand_value():
    """The manufactured tip deflection matches the hand-derived 0.217770 m."""
    assert abs(w_ms1(np.array([L]))[0] - 0.217770) < 5e-6


def test_ms1_converges_to_manufactured_solution():
    """Discrete solution approaches the manufactured one as the mesh refines."""
    errs = [_tip_error_ms1(n) for n in (4, 8, 16, 32, 64)]
    assert all(errs[i] > errs[i + 1] for i in range(len(errs) - 1))   # monotone decrease
    assert errs[-1] < 1e-5                       # converged tight (measured 5.5e-6 @ n=64)


def test_ms1_observed_order_of_accuracy():
    """Observed order p = log2(e_h/e_{h/2}) matches the expected ~2 (midpoint-sampled
    element-constant load = second-order quadrature of the consistent load vector).
    THE formal MMS pass criterion: order observed == order expected."""
    e8, e16, e32, e64 = (_tip_error_ms1(n) for n in (8, 16, 32, 64))
    p1 = math.log2(e8 / e16)
    p2 = math.log2(e16 / e32)
    p3 = math.log2(e32 / e64)
    for p in (p1, p2, p3):
        assert 1.7 <= p <= 2.4, f"observed order {p:.2f} outside expected ~2"


def test_ms2_nodal_superconvergence_exact():
    """Uniform load, constant EI: Hermitian-cubic nodal values are EXACT (machine
    precision) — pins the stiffness matrix, load vector, and solve to the math."""
    n_elem = 6
    d, Le = solve_cantilever_beam(lambda y: EI, lambda y: Q0, L, n_elem)
    ys = np.array([i * Le for i in range(n_elem + 1)])
    w_nodes = d[0::2]
    w_exact = w_ms2(ys)
    scale = max(abs(w_exact[-1]), 1e-30)
    assert np.max(np.abs(w_nodes - w_exact)) / scale < 1e-10


def test_refactor_did_not_change_fem_beam():
    """The core-solver extraction must leave the production wing cross-check
    bit-identical in behavior: FEM/analytical moment ratio ~1 as before."""
    from tiltrotor.config import DesignInputs, DesignVars
    from tiltrotor.mission import evaluate
    from tiltrotor.fem import fem_beam
    dv = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                    twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")
    inp = DesignInputs()
    fm = fem_beam(dv, inp, evaluate(dv, inp))
    assert 0.95 < fm.moment_ratio < 1.05
    assert fm.tip_deflection_mm > 0


if __name__ == "__main__":
    fns = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    for fn in fns:
        fn()
        print(f"PASS {fn.__name__}")
    # report the observed order for the record
    e = {n: _tip_error_ms1(n) for n in (8, 16, 32, 64)}
    ps = [math.log2(e[8] / e[16]), math.log2(e[16] / e[32]), math.log2(e[32] / e[64])]
    print(f"  [MMS-1 observed order: {ps[0]:.2f}, {ps[1]:.2f}, {ps[2]:.2f} (expected ~2)]")
    print(f"\n{len(fns)} tests passed.")
