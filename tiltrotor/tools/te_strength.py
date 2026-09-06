# -*- coding: utf-8 -*-
"""How much load / impact the printed trailing edge takes, per trailing-edge thickness.

Model: the aft part of the SD7062 c200 section (opened to TE_H, tapered cantilever plate clamped where the section is
thick) loaded by a force P at the TE edge, per 10 mm of span. The section is 0.8 mm PLA skins (2 perimeters) each side;
where the skins are closer than GAPFILL the slicer fills the gap solid, elsewhere the strip is a sandwich of two skins
with a 5 % gyroid core that is ignored (conservative). Stress from M = P x, sigma = M (t/2) / I(x); find the section that
yields first, then tip deflection (Castigliano) and elastic energy 1/2 P delta -- PLA is brittle, so yield ~ fracture.
"""
import sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src")); sys.path.insert(0, str(ROOT / "tools"))
from tiltrotor.airfoils import open_trailing_edge, resolve  # noqa: E402

CHORD = 200.0
SKIN, GAPFILL = 0.8, 1.2          # mm: perimeter pair per side; gaps narrower than this print solid
SIG = {"perimeter direction (chordwise bending)": 50.0, "across layers (spanwise split)": 25.0}   # MPa, printed PLA
E = 3000.0                        # MPa
B = 10.0                          # mm of span carrying the load (a fingertip / a corner strike)

def thickness(te_h):
    c = np.array(resolve("sd7062").coordinates, float)
    c = open_trailing_edge(c, te_h / CHORD)
    i_le = int(np.argmin(c[:, 0])); up, lo = c[:i_le + 1][::-1], c[i_le:]
    xs = np.linspace(0.75, 1.0, 400)
    zu = np.interp(xs, up[:, 0], up[:, 1]); zl = np.interp(xs, lo[:, 0], lo[:, 1])
    return (1.0 - xs) * CHORD, (zu - zl) * CHORD          # x measured forward from the TE, t(x) in mm

def inertia(t):
    """second moment per width B: solid where the skins touch, two-skin sandwich elsewhere."""
    if t <= 2 * SKIN + GAPFILL: return B * t ** 3 / 12.0
    d = (t - SKIN) / 2.0
    return 2 * (B * SKIN ** 3 / 12.0 + B * SKIN * d ** 2)

def capacity(te_h, sig):
    x, t = thickness(te_h)
    m = (x > 0.05) & (x < 0.15 * CHORD)
    x, t = x[m], t[m]
    I = np.array([inertia(v) for v in t])
    sig_per_N = x * (t / 2.0) / I                       # MPa per N
    k = int(np.argmax(sig_per_N)); P = sig / sig_per_N[k]
    delta = abs(np.trapezoid(P * x ** 2 / (E * I), x)) # tip deflection under P (x runs from the TE inboard)
    return dict(P_N=P, x_crit=x[k], t_crit=t[k], delta_mm=delta, U_mJ=0.5 * P * delta)

if __name__ == "__main__":
    if len(sys.argv) > 1: SKIN = float(sys.argv[1])       # e.g. 1.2 for three 0.4 mm walls
    print("skin %.1f mm = %d walls of 0.4 mm" % (SKIN, round(SKIN / 0.4)))
    for name, sig in SIG.items():
        print("== %s, sigma_allow %.0f MPa, per %.0f mm of span ==" % (name, sig, B))
        for te in (0.8, 1.6, 2.5, 3.0, 4.0):
            r = capacity(te, sig)
            print("  TE %.1f mm: breaks at %5.1f N (%.2f kgf) applied at the edge | weakest %4.1f mm ahead of the TE (t %.1f) | "
                  "tip moves %.2f mm | absorbs %.0f mJ" % (te, r["P_N"], r["P_N"] / 9.81, r["x_crit"], r["t_crit"], r["delta_mm"], r["U_mJ"]))
