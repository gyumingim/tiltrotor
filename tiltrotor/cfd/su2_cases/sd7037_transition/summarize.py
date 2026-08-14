"""Summarise the sd7037 transition study: parse each SU2 history + the LM gamma
field, tabulate CD/CL/(L/D), and compare against the transition-resolved
XFOIL/NeuralFoil reference. Run from this directory after the SU2 cases finish:

    python summarize.py

Reproduces the table documented in ../../CFD_RESULTS.md (section 6).
"""
import csv
from pathlib import Path

CASES = [
    ("SA  fully-turbulent", "../sd7037/history.csv"),
    ("SST fully-turbulent", "history_fullturb.csv"),
    ("SST + LM (gamma-Re_theta)", "history_transition.csv"),
    ("SA + BCM (algebraic)", "history_bc.csv"),
]
# transition-resolved reference (NeuralFoil/XFOIL, eN transition) at Re 150k, AoA 5
REF_CD, REF_CL = 0.01348, 0.9016


def final(path):
    rows = list(csv.reader(open(path)))
    hdr = [h.strip().strip('"') for h in rows[0]]
    d = {hdr[i]: rows[-1][i].strip() for i in range(len(hdr))}
    return float(d["CD"]), float(d["CL"])


def main():
    print(f"sd7037, Re 150k, AoA 5 deg   (reference XFOIL/NeuralFoil: CD={REF_CD:.5f}, L/D={REF_CL/REF_CD:.1f})\n")
    print(f"{'case':<28}{'CD':>10}{'CL':>9}{'L/D':>8}{'CD vs ref':>12}")
    for label, path in CASES:
        p = Path(path)
        if not p.exists():
            print(f"{label:<28}{'(missing)':>10}")
            continue
        cd, cl = final(p)
        print(f"{label:<28}{cd:>10.5f}{cl:>9.4f}{cl/cd:>8.1f}{(cd/REF_CD - 1)*100:>11.0f}%")


if __name__ == "__main__":
    main()
