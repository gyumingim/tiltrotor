"""Validation of the tool against real data.

  A. Airfoil engine (NeuralFoil) vs the real XFOIL binary + thin-airfoil theory.
  B. Whole-aircraft ballpark vs the published DTU flying-wing VTOL
     (Sethi et al., arXiv 2101.05672) and the QuadPlane wind-tunnel geometry
     (arXiv 2301.12316).

Run:  .venv/Scripts/python.exe validation/validate.py
Requires bin/xfoil.exe for part A (tools/download_solvers.py).
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import aerosandbox as asb
import numpy as np

from tiltrotor.config import DesignInputs, DesignVars, Mission, TiltConfig
from tiltrotor.mission import evaluate

BIN = Path(__file__).resolve().parent.parent / "bin"


def validate_airfoil():
    print("=== A. Airfoil: NeuralFoil (our engine) vs real XFOIL, Re=3e5 ===")
    xf_cmd = str(BIN / "xfoil.exe")
    for name in ["naca4415", "naca0012"]:
        af = asb.Airfoil(name)
        xf = asb.XFoil(airfoil=af, Re=3e5, xfoil_command=xf_cmd, timeout=60).alpha([0, 4, 8])
        for a in (0, 4, 8):
            nf = af.get_aero_from_neuralfoil(alpha=a, Re=3e5)
            i = int(np.argmin(np.abs(np.array(xf["alpha"]) - a)))
            print(f"  {name} a={a}: NF CL={float(nf['CL'][0]):.3f} CD={float(nf['CD'][0]):.5f}"
                  f" | XFOIL CL={xf['CL'][i]:.3f} CD={xf['CD'][i]:.5f}")
        cla = (float(af.get_aero_from_neuralfoil(alpha=5, Re=3e5)["CL"][0])
               - float(af.get_aero_from_neuralfoil(alpha=0, Re=3e5)["CL"][0])) / 5
        print(f"  {name} CLalpha={cla:.4f}/deg  (thin-airfoil theory 0.110)")


def validate_dtu():
    print("\n=== B. Whole aircraft vs DTU flying-wing (arXiv 2101.05672) ===")
    area, AR = 0.418, 7.35            # published wing area / aspect ratio
    dv = DesignVars(span_m=(AR * area) ** 0.5, aspect_ratio=AR, taper=0.689,
                    sweep_deg=26.5, twist_deg=-2, rotor_radius_m=0.13, airfoil="naca2412")
    inp = DesignInputs(tilt=TiltConfig.FRONT2, n_rotors=3,
                       mission=Mission(payload_kg=1.0, cruise_speed_ms=25.0,
                                       target_endurance_min=71))
    r = evaluate(dv, inp)
    print(f"  L/D:          ours {r.cruise_LD:.1f}  (×drag_margin) | DTU CFD 10.6, XFLR5 26.5")
    print(f"  L/D no-margin ours {r.cruise_LD * inp.drag_margin:.1f} | DTU CFD 10.6")
    print(f"  MTOW:         ours {r.mtow_kg:.1f} kg | DTU 7.0 kg (payload 1 kg)")
    print(f"  wing loading: ours {r.mtow_kg*9.81/area:.0f} N/m2 | DTU 164.9 N/m2")
    print("  NOTE: DTU is a blended flying-wing (lighter, lower drag) vs our"
          " conventional+tail assumption -> our estimate is conservative.")


def validate_quadplane():
    """Vs the wind-tunnel QuadPlane (arXiv 2301.12316): NACA4415, AR 8, Re~94k."""
    print("\n=== C. QuadPlane wing (wind-tunnel, arXiv 2301.12316) ===")
    af = asb.Airfoil("naca4415")
    wing = asb.Wing(name="w", symmetric=True, xsecs=[
        asb.WingXSec(xyz_le=[0, 0, 0], chord=0.1524, airfoil=af),
        asb.WingXSec(xyz_le=[0, 0.6096, 0], chord=0.1524, airfoil=af)])
    ap = asb.Airplane(name="q", wings=[wing])
    op = asb.OperatingPoint(velocity=94000 * 1.5e-5 / 0.1524, alpha=np.linspace(-2, 10, 13))
    aero = asb.AeroBuildup(airplane=ap, op_point=op).run()
    LD = np.array(aero["CL"]) / np.array(aero["CD"])
    print(f"  max L/D (AR8): ours {float(np.max(LD)):.1f}  | paper picked AR8 for a "
          "'reasonable glide ratio'")
    print(f"  CL_max: ours {float(np.max(aero['CL'])):.2f}  | NACA4415 low-Re ~1.2-1.4")


if __name__ == "__main__":
    if (BIN / "xfoil.exe").exists():
        validate_airfoil()
    else:
        print("(skip part A: bin/xfoil.exe missing)")
    validate_dtu()
    validate_quadplane()
