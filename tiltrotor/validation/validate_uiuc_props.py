"""UIUC propeller static-data validation: the tool's BEMT FM at the SMALL scale.

The hover-curve validation (validate_hover_curve.py) covers full/model-scale
proprotors (R 1.4-7.6 m). This harness closes the OTHER end -- the tool's actual
vehicle scale (R ~0.13-0.24 m, chord Re ~5e4-1e5) -- against the UIUC Propeller
Database static tests (Brandt & Selig, AIAA 2011-1255), which are measured at
exactly this Reynolds regime.

Method (docs/DATA_MINING_PROPS_UIUC_TTR.md):
  * geometry: validation/data/uiuc/<prop>_geom.txt (r/R, c/R, beta) -> thrust-weighted
    solidity  sigma_tw = 3 * integral( sigma(r) * r^2 dr ),  sigma(r) = Nb*c(r)/(pi*R)
    (standard thrust-weighted definition; Nb = 2 for these props)
  * static data: prop-convention CT_p = T/(rho n^2 D^4), CP_p = P/(rho n^3 D^5)
    -> rotor convention CT_r = CT_p*4/pi^3,  CP_r = CP_p*4/pi^4  (Vtip = pi n D)
  * FM_data = CT_r^1.5 / (sqrt(2) * CP_r);  FM_tool = figure_of_merit_bemt at the
    same CT with the tool's small-rotor default blade_cd0 = 0.02 (config default --
    validating the number the tool actually flies with).

Uncertainty: Brandt & Selig state NO quantitative error bounds (only RPM < 0.1%);
low-RPM points sit at the load cell's bottom range, so expect the largest scatter
there. Purpose is an ERROR MAP vs Reynolds/scale, not a single pass/fail.
Blind grade: weak blind (constants predate the mining; no tuning).
"""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

from tiltrotor.propulsion import figure_of_merit_bemt

RHO = 1.225
NB = 2                      # all six are 2-blade APC props
CD0_SMALL = 0.02            # the tool's small-rotor default (config.blade_cd0)
DATA_DIR = Path(__file__).resolve().parent / "data" / "uiuc"

# static test points (RPM, CT_prop, CP_prop) -- docs/DATA_MINING_PROPS_UIUC_TTR.md
PROPS = {
    "apce_19x12": dict(D_in=19, pts=[(1261, .0884, .0403), (1612, .0917, .0400),
                                     (2070, .0940, .0398), (2537, .0970, .0390),
                                     (3007, .0972, .0399)]),
    "apce_17x12": dict(D_in=17, pts=[(1392, .0851, .0523), (1793, .0872, .0522),
                                     (2291, .0886, .0523), (2803, .0901, .0527),
                                     (3290, .0915, .0530)]),
    "apcsp_14x13": dict(D_in=14, pts=[(1502, .1068, .0875), (1908, .1106, .0875),
                                      (2451, .1117, .0859), (2969, .1146, .0844),
                                      (3501, .1168, .0820)]),
    "apce_14x12": dict(D_in=14, pts=[(1496, .0868, .0623), (1904, .0881, .0624),
                                     (2444, .0895, .0625), (2972, .0909, .0631),
                                     (3506, .0929, .0638)]),
    "apcsf_11x7": dict(D_in=11, pts=[(1868, .1463, .0688), (2678, .1496, .0697),
                                     (3705, .1560, .0743), (4732, .1601, .0774),
                                     (5745, .1649, .0812)]),
    "apce_10x7": dict(D_in=10, pts=[(1975, .0981, .0547), (2908, .1021, .0538),
                                    (4144, .1051, .0536), (5011, .1071, .0529),
                                    (6542, .1139, .0512)]),
}


def thrust_weighted_sigma(geom_path: Path) -> float:
    """sigma_tw = 3 * integral sigma(r) r^2 dr, trapezoidal over the geom stations."""
    rs, cs = [], []
    for line in geom_path.read_text().splitlines():
        parts = line.split()
        if len(parts) >= 2:
            try:
                r, c = float(parts[0]), float(parts[1])
            except ValueError:
                continue                       # header line
            rs.append(r)
            cs.append(c)
    total = 0.0
    for i in range(len(rs) - 1):
        f0 = (NB * cs[i] / math.pi) * rs[i] ** 2       # sigma(r)*r^2, R-normalized
        f1 = (NB * cs[i + 1] / math.pi) * rs[i + 1] ** 2
        total += 0.5 * (f0 + f1) * (rs[i + 1] - rs[i])
    return 3.0 * total


def main() -> int:
    print("UIUC static-prop FM validation (tool BEMT, cd0=0.02 small-rotor default)")
    print(f"{'prop':>12} {'sigma_tw':>8} {'Re_tip(k)':>9}  mean_err  max|err|  n")
    all_errs = []
    for name, d in PROPS.items():
        R = d["D_in"] * 0.0254 / 2.0
        sigma = thrust_weighted_sigma(DATA_DIR / f"{name}_geom.txt")
        errs = []
        re_tip_k = 0.0
        for rpm, ct_p, cp_p in d["pts"]:
            n = rpm / 60.0
            vtip = math.pi * n * (2 * R)
            ct_r = ct_p * 4.0 / math.pi ** 3
            cp_r = cp_p * 4.0 / math.pi ** 4
            fm_data = ct_r ** 1.5 / (math.sqrt(2) * cp_r)
            thrust = ct_r * RHO * (math.pi * R * R) * vtip ** 2
            fm_tool = figure_of_merit_bemt(thrust, R, RHO, vtip, sigma, CD0_SMALL)
            errs.append(fm_tool - fm_data)
            re_tip_k = 1.225 * vtip * 0.10 * 2 * R / 1.81e-5 / 1000  # c~0.10D rough
        mean_e = sum(errs) / len(errs)
        max_e = max(abs(e) for e in errs)
        all_errs.extend(errs)
        print(f"{name:>12} {sigma:8.4f} {re_tip_k:9.0f}  {mean_e:+8.3f}  {max_e:8.3f}  {len(errs)}")
    mean_all = sum(all_errs) / len(all_errs)
    max_all = max(abs(e) for e in all_errs)
    n_in = sum(1 for e in all_errs if abs(e) <= 0.07)
    print(f"\nALL: mean {mean_all:+.3f}, max |err| {max_all:.3f}, "
          f"{n_in}/{len(all_errs)} within +/-0.07")
    print("(purpose: error MAP vs scale/Re -- source states no measurement uncertainty, "
          "low-RPM points at load-cell bottom range)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
