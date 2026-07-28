"""Drive a full 2-D airfoil RANS in SU2: mesh -> config -> solve -> parse CL/CD.

Reproducible offline validation (NOT in the core pipeline — SU2 is an external
binary and each run is minutes). Usage:
    python cfd/run_airfoil_su2.py <airfoil> <Re> <Mach> <AoA_deg>

Honest caveat: SU2 with a fully-turbulent SA model has NO transition, so at the
low Reynolds numbers of this class (~1.5e5) it OVER-predicts CD versus XFOIL
(which resolves the laminar run). Use it as a turbulent upper bound / a lift and
3-D-interference check, and keep XFOIL/NeuralFoil for section drag.
"""
import csv
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SU2 = ROOT / "bin" / "su2" / "bin" / "SU2_CFD.exe"

CFG = """SOLVER= RANS
KIND_TURB_MODEL= SA
MATH_PROBLEM= DIRECT
RESTART_SOL= NO
MACH_NUMBER= {mach}
AOA= {aoa}
FREESTREAM_TEMPERATURE= 288.15
REYNOLDS_NUMBER= {Re}
REYNOLDS_LENGTH= 1.0
REF_DIMENSIONALIZATION= FREESTREAM_VEL_EQ_ONE
REF_LENGTH= 1.0
REF_AREA= 1.0
MARKER_HEATFLUX= ( airfoil, 0.0 )
MARKER_FAR= ( farfield )
MARKER_PLOTTING= ( airfoil )
MARKER_MONITORING= ( airfoil )
NUM_METHOD_GRAD= WEIGHTED_LEAST_SQUARES
CFL_NUMBER= 5.0
CFL_ADAPT= YES
CFL_ADAPT_PARAM= ( 0.1, 2.0, 0.5, 1e3 )
LINEAR_SOLVER= FGMRES
LINEAR_SOLVER_PREC= ILU
LINEAR_SOLVER_ERROR= 1E-4
LINEAR_SOLVER_ITER= 15
CONV_NUM_METHOD_FLOW= ROE
MUSCL_FLOW= YES
SLOPE_LIMITER_FLOW= VENKATAKRISHNAN
VENKAT_LIMITER_COEFF= 0.03
TIME_DISCRE_FLOW= EULER_IMPLICIT
CONV_NUM_METHOD_TURB= SCALAR_UPWIND
MUSCL_TURB= NO
TIME_DISCRE_TURB= EULER_IMPLICIT
ITER= 4000
CONV_FIELD= RMS_DENSITY
CONV_RESIDUAL_MINVAL= -8
CONV_STARTITER= 10
MESH_FILENAME= mesh.su2
MESH_FORMAT= SU2
TABULAR_FORMAT= CSV
CONV_FILENAME= history
OUTPUT_FILES= ( RESTART )
SCREEN_OUTPUT= ( INNER_ITER, RMS_DENSITY, LIFT, DRAG )
HISTORY_OUTPUT= ( ITER, RMS_RES, AERO_COEFF )
SCREEN_WRT_FREQ_INNER= 250
"""


def _parse_history(case_dir: Path) -> dict:
    """Read the last row of SU2's history.csv and pull CL/CD by column name."""
    with open(case_dir / "history.csv", newline="") as f:
        rows = list(csv.reader(f))
    header = [h.strip().strip('"') for h in rows[0]]
    last = rows[-1]
    idx = {name: i for i, name in enumerate(header)}
    def col(*names):
        for n in names:
            if n in idx:
                return float(last[idx[n]])
        return float("nan")
    return {"CL": col("CL"), "CD": col("CD"),
            "rms_rho": col("rms[Rho]"), "iters": int(float(last[idx.get("Inner_Iter", 0)]))}


def run(airfoil: str, Re: float, mach: float, aoa: float) -> dict:
    from gen_airfoil_mesh import gen_mesh          # cfd/ is the cwd for imports
    case = ROOT / "cfd" / "su2_cases" / airfoil
    case.mkdir(parents=True, exist_ok=True)
    gen_mesh(airfoil, Re, str(case / "mesh.su2"))
    (case / "run.cfg").write_text(CFG.format(mach=mach, aoa=aoa, Re=int(Re)), encoding="utf-8")
    subprocess.run([str(SU2), "run.cfg"], cwd=case, check=True,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    res = _parse_history(case)
    res.update(airfoil=airfoil, Re=Re, mach=mach, aoa=aoa)
    return res


if __name__ == "__main__":
    sys.path.insert(0, str(ROOT / "cfd"))
    af = sys.argv[1] if len(sys.argv) > 1 else "sd7037"
    Re = float(sys.argv[2]) if len(sys.argv) > 2 else 150000
    mach = float(sys.argv[3]) if len(sys.argv) > 3 else 0.15
    aoa = float(sys.argv[4]) if len(sys.argv) > 4 else 5.0
    r = run(af, Re, mach, aoa)
    print(f"SU2 RANS {af} Re={Re:.0f} M={mach} a={aoa}deg -> "
          f"CL={r['CL']:.3f} CD={r['CD']:.5f} (rms {r['rms_rho']:.1f}, {r['iters']} it)")
