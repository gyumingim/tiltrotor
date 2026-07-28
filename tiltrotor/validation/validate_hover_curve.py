"""Full-curve hover-FM validation: the tool's BEMT vs three PUBLIC proprotor datasets.

Extends validate_xv15.py's single-point FM check to the whole FM-vs-CT/sigma CURVE
against the mined data in docs/DATA_MINING_PROPROTOR_HOVER.md:
  * XV-15 full-scale, OARF   (NASA TM-86833, 1985; Felker/Betzina/Signor)
  * XV-15 full-scale, NFAC   (Betzina, AHS 2002) — same rotor, other facility
  * TRAM DNW 1/4-scale V-22  (Johnson, AHS 2000, Fig. 12; helicopter mode)

Honest pass band: the two INDEPENDENT full-scale XV-15 measurements themselves differ
by ~3.5% at peak FM (stated in Betzina 2002, "expected facility effects"), and the
mined points are figure-read +/-0.02-0.03 FM. So the model is graded against a
+/-0.05 ABSOLUTE FM band vs each curve — claiming better would out-precise the data.

Blind grade: WEAK BLIND (data values arrived with collection; predictions were not
tuned to them — the BEMT constants predate the mining, see git history).

Run:  .venv/Scripts/python.exe validation/validate_hover_curve.py
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.propulsion import figure_of_merit_bemt

A_SOUND = 340.3   # m/s, sea-level standard
RHO = 1.225

# --- mined datasets (docs/DATA_MINING_*.md) -------------------------------------
# XV-15/TRAM: figure-read +/-0.02-0.03. JVX: TABLE-EXACT (NASA/TP-20260001346 raw
# numeric addendum, derived from balance T/Q — the highest-pedigree set here).
XV15 = dict(R=7.62, sigma=0.0891, mtip=0.691, cd0=0.010)   # full-scale blades cd0~0.010
TRAM = dict(R=1.448, sigma=0.105, mtip=0.63, cd0=0.010)    # 4.75 ft, heli-mode Mtip
JVX = dict(R=3.81, sigma=0.1138, mtip=0.733, cd0=0.010)    # 0.656-scale V-22, OARF 1984

OARF_FM = {0.022: 0.30, 0.045: 0.50, 0.067: 0.62, 0.090: 0.70,
           0.112: 0.76, 0.135: 0.78, 0.157: 0.78, 0.180: 0.77}          # CT/sigma -> FM
NFAC_FM = {0.022: 0.29, 0.045: 0.48, 0.067: 0.60, 0.090: 0.68,
           0.112: 0.72, 0.135: 0.735, 0.157: 0.73}
TRAM_FM = {0.04: 0.57, 0.06: 0.68, 0.08: 0.75, 0.10: 0.78,
           0.12: 0.79, 0.14: 0.79}                                       # helicopter mode
JVX_FM = {0.0515: 0.619, 0.0673: 0.697, 0.0847: 0.766,
          0.1058: 0.790, 0.1239: 0.796, 0.1441: 0.796}                   # table-exact
JVX60 = dict(R=3.81, sigma=0.1138, mtip=0.60, cd0=0.010)   # TM-89419 Fig.21a, Mtip 0.60
JVX60_FM = {0.045: 0.575, 0.06: 0.665, 0.08: 0.735, 0.095: 0.775,
            0.105: 0.785, 0.115: 0.795, 0.125: 0.795, 0.14: 0.81,
            0.145: 0.815, 0.155: 0.805, 0.16: 0.80}          # figure-read +/-0.005-0.01

PASS_BAND = 0.05   # abs FM: facility-to-facility 3.5% + digitization +/-0.03


def tool_fm(rotor: dict, ct_over_sigma: float) -> float:
    """The tool's own BEMT figure of merit at a dataset operating point."""
    vtip = rotor["mtip"] * A_SOUND
    A = math.pi * rotor["R"] ** 2
    ct = ct_over_sigma * rotor["sigma"]
    thrust = ct * RHO * A * vtip ** 2
    return figure_of_merit_bemt(thrust, rotor["R"], RHO, vtip, rotor["sigma"], rotor["cd0"])


def compare(name: str, rotor: dict, data: dict) -> dict:
    errs = []
    print(f"\n=== {name}  (R={rotor['R']} m, sigma={rotor['sigma']}, Mtip={rotor['mtip']}) ===")
    print(f"  {'CT/sigma':>9} {'FM_data':>8} {'FM_tool':>8} {'err':>7}")
    for cts, fm_d in sorted(data.items()):
        fm_t = tool_fm(rotor, cts)
        e = fm_t - fm_d
        errs.append(e)
        print(f"  {cts:9.3f} {fm_d:8.3f} {fm_t:8.3f} {e:+7.3f}")
    mean_e = sum(errs) / len(errs)
    max_e = max(abs(e) for e in errs)
    n_in = sum(1 for e in errs if abs(e) <= PASS_BAND)
    print(f"  -> mean {mean_e:+.3f}, max |err| {max_e:.3f}, "
          f"{n_in}/{len(errs)} points within +/-{PASS_BAND}")
    return {"mean": mean_e, "max": max_e, "n_in": n_in, "n": len(errs)}


def main() -> int:
    print("Full-curve hover FM validation vs public proprotor data")
    print(f"(pass band +/-{PASS_BAND} abs FM = facility spread 3.5% + digitization 0.03)")
    r1 = compare("XV-15 OARF (TM-86833)", XV15, OARF_FM)
    r2 = compare("XV-15 NFAC (Betzina 2002)", XV15, NFAC_FM)
    r3 = compare("TRAM DNW heli mode (Johnson 2000)", TRAM, TRAM_FM)
    r4 = compare("JVX 0.656-scale OARF (TP-20260001346, TABLE-EXACT)", JVX, JVX_FM)
    r5 = compare("JVX Mtip=0.60 (TM-89419 Fig.21a)", JVX60, JVX60_FM)
    total_in = r1["n_in"] + r2["n_in"] + r3["n_in"] + r4["n_in"] + r5["n_in"]
    total = r1["n"] + r2["n"] + r3["n"] + r4["n"] + r5["n"]
    ok = total_in >= 0.8 * total          # >=80% of points inside the honest band
    print(f"\nTOTAL: {total_in}/{total} points within band -> "
          f"{'VALIDATES (curve-level, weak blind)' if ok else 'DOES NOT VALIDATE'}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
