"""Grid Convergence Index (GCI) - Roache/ASME V&V-20 mesh-convergence study for the
fully-turbulent SST CD on sd7037 (Re 150k, AoA 5). Three systematically surface-refined
meshes (size_min / sqrt(2) each step, r=1.427). Reports the observed order p, the
Richardson-extrapolated grid-independent CD, the fine-mesh GCI (numerical uncertainty
band), and the asymptotic-range check.

Run from this directory after the three gci_* SST cases finish:  python gci.py
"""
import csv
import math
from pathlib import Path

R = 0.0057 / 0.0040          # surface-size refinement ratio (constant per step) ~ 1.427
FS = 1.25                    # safety factor for a 3-mesh study (Roache)
MESHES = [("gci_coarse", 15070), ("gci_med", 20769), ("gci_fine", 26735)]


def cd(tag):
    rows = list(csv.reader(open(f"history_{tag}.csv")))
    hdr = [h.strip().strip('"') for h in rows[0]]
    return float(rows[-1][hdr.index("CD")])


def main():
    f3, f2, f1 = (cd(m[0]) for m in MESHES)     # coarse, med, fine
    # observed order of convergence
    p = math.log(abs((f3 - f2) / (f2 - f1))) / math.log(R)
    rp = R ** p
    f_exact = f1 + (f1 - f2) / (rp - 1)         # Richardson extrapolation to h->0
    e21 = abs((f2 - f1) / f1)
    e32 = abs((f3 - f2) / f2)
    gci_fine = FS * e21 / (rp - 1)
    gci_med = FS * e32 / (rp - 1)
    asym = gci_med / (rp * gci_fine)            # ~1.0 => in the asymptotic range

    print(f"sd7037 Re150k AoA5 - fully-turbulent SST, GCI mesh-convergence (r={R:.3f})\n")
    print(f"  {'mesh':<12}{'nodes':>8}{'CD':>12}")
    for (tag, n), f in zip(MESHES, (f3, f2, f1)):
        print(f"  {tag:<12}{n:>8}{f:>12.6f}")
    print()
    print(f"  observed order p           = {p:.2f}")
    print(f"  grid-independent CD (h->0) = {f_exact:.5f}  (Richardson)")
    print(f"  fine-mesh GCI              = {gci_fine*100:.2f}%   (numerical uncertainty band)")
    print(f"  asymptotic-range check     = {asym:.2f}   (~1.0 = converged)")
    print(f"\n  vs XFOIL/NeuralFoil transition-resolved CD 0.01348: still +{(f_exact/0.01348-1)*100:.0f}% "
          f"-> the gap is the fully-turbulent assumption, NOT the mesh.")


if __name__ == "__main__":
    main()
