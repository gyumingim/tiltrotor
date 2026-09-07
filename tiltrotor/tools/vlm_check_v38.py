# -*- coding: utf-8 -*-
"""Longitudinal / lateral check of the v38 configuration (tail v2) with AeroSandbox's vortex-lattice method.

Geometry (Fusion frame -> ASB: x aft from the old pod nose, y span, z up): wing SD7062 2000 x 200 at +3 deg (LE 335,
z 31.25), Pi-tail v2: H-stab NACA0012 100/79.3 x 880 (LE 958.5 root / 979.2 tip, chord line z 261.5, +1 deg built in),
fins NACA0012 126 (z -35) / 120 (z 0) / 75.5 (z 259) at y +-420 as end plates. ASB's VLM has no flap model, so a control deflection d is applied as a twist of the surface panel by tau*d
(tau 0.52 for the 25 % aileron, 0.58 for the 30-37 % elevator/rudder). The pod's destabilising moment is added
analytically (Munk, k2-k1 = 0.9). Writes outputs/tests/vlm_v38.json.
"""
import json, math, sys
from pathlib import Path
import numpy as np
import aerosandbox as asb
ROOT = Path(__file__).resolve().parents[1]

V = float(sys.argv[1]) if len(sys.argv) > 1 else 15.0          # cruise speed m/s
XREF = float(sys.argv[2]) / 1e3 if len(sys.argv) > 2 else 0.391  # CG, mm from the old pod nose
RHO, MASS = 1.225, 4.93
S, C, B = 0.4, 0.2, 2.0
CL_CRUISE = MASS * 9.81 / (0.5 * RHO * V**2 * S)
TAU_A, TAU_E, TAU_R = 0.52, 0.58, 0.58
POD_VOL = 5.48e-3                                  # m3 (pod_v5 solid)
CM_A_POD = 2 * 0.9 * POD_VOL / (S * C)             # per rad, Munk slender body (destabilising, +)

def airplane(i_tail_deg, d_elev=0.0, d_ail=0.0, d_rud=0.0):
    wa = asb.Airfoil("sd7062"); sym = asb.Airfoil("naca0012")
    def wx(y, tw): return asb.WingXSec(xyz_le=[0.335, y, 0.03125], chord=0.2, twist=tw, airfoil=wa)
    da = TAU_A * d_ail                       # aileron panel 0.75..0.96 twisted by tau*d (antisymmetric); no coincident sections
    wing = asb.Wing(name="wing", symmetric=False, xsecs=[
        wx(-1.000, 3.0), wx(-0.960, 3.0 - da), wx(-0.750, 3.0 - da), wx(-0.700, 3.0), wx(0.0, 3.0),
        wx(0.700, 3.0), wx(0.750, 3.0 + da), wx(0.960, 3.0 + da), wx(1.000, 3.0)])
    te = i_tail_deg + TAU_E * d_elev
    stab = asb.Wing(name="hstab", symmetric=True, xsecs=[
        asb.WingXSec(xyz_le=[0.9585, 0.0, 0.2623], chord=0.100, twist=te, airfoil=sym),
        asb.WingXSec(xyz_le=[0.9792, 0.440, 0.2619], chord=0.0793, twist=te, airfoil=sym)])
    fins = []
    for s in (1, -1):
        tr = TAU_R * d_rud
        fins.append(asb.Wing(name="fin_%s" % ("R" if s > 0 else "L"), symmetric=False, xsecs=[
            asb.WingXSec(xyz_le=[0.9325, s * 0.420, -0.035], chord=0.126, twist=tr, airfoil=sym),
            asb.WingXSec(xyz_le=[0.9385, s * 0.420, 0.0], chord=0.120, twist=tr, airfoil=sym),
            asb.WingXSec(xyz_le=[0.9830, s * 0.420, 0.259], chord=0.0755, twist=tr, airfoil=sym)]))
    return asb.Airplane(name="recon_v38", xyz_ref=[XREF, 0, 0.02], s_ref=S, c_ref=C, b_ref=B, wings=[wing, stab] + fins)

def run(ap, alpha, beta=0.0, p=0.0, q=0.0, r=0.0):
    op = asb.OperatingPoint(velocity=V, alpha=alpha, beta=beta, p=p, q=q, r=r)
    return asb.VortexLatticeMethod(airplane=ap, op_point=op, spanwise_resolution=8, chordwise_resolution=6).run()

def main():
    out = ROOT / "outputs" / "tests"; out.mkdir(parents=True, exist_ok=True)
    res = {"CL_cruise": CL_CRUISE, "V": V, "mass": MASS, "pod_Cm_alpha_added": CM_A_POD}
    for it in (-2.0, -1.0, 0.0, 1.0):
        ap = airplane(it)
        a0, a1 = run(ap, 0.0), run(ap, 2.0)
        CLa = (a1["CL"] - a0["CL"]) / math.radians(2); Cma = (a1["Cm"] - a0["Cm"]) / math.radians(2) + CM_A_POD
        x_np = XREF - Cma / CLa * C
        e0 = run(airplane(it, d_elev=5.0), 0.0)
        CLde = (e0["CL"] - a0["CL"]) / math.radians(5); Cmde = (e0["Cm"] - a0["Cm"]) / math.radians(5)
        A = np.array([[CLa, CLde], [Cma, Cmde]]); bvec = np.array([CL_CRUISE - a0["CL"], -a0["Cm"]])
        alpha_t, de_t = np.degrees(np.linalg.solve(A, bvec))
        # power-on: pusher thrust below the CG by 34 mm -> nose-up moment; elevator to hold it at cruise thrust (3 N) and climb (12 N)
        q_ = 0.5 * RHO * V**2
        d_power = {T: (T * 0.034) / (q_ * S * C) / Cmde for T in (3.0, 12.0)}
        res["i_tail_%+.0f" % it] = dict(CL0=a0["CL"], Cm0=a0["Cm"], CLa=CLa, Cma=Cma, x_np_mm=x_np * 1e3, SM_pct_at_391=100 * (x_np - XREF) / C,
                                        CLde=CLde, Cmde=Cmde, trim_alpha_deg=alpha_t, trim_elevator_deg=de_t,
                                        elevator_extra_for_thrust_deg={"%gN" % T: math.degrees(v) for T, v in d_power.items()},
                                        SM_pct_at_cg={cg: 100 * (x_np - cg * 1e-3) / C for cg in (371, 391, 411, 431, 457)})
        print("i_tail %+.0f: CLa %.2f Cma %+.3f -> NP %.0f mm, SM %.1f %% at CG 391 | trim: alpha %.2f deg, elevator %+.2f deg (power-on extra %+.1f / %+.1f deg at 3 / 12 N)" % (
            it, CLa, Cma, x_np * 1e3, 100 * (x_np - XREF) / C, alpha_t, de_t, math.degrees(d_power[3.0]), math.degrees(d_power[12.0])))
    ap = airplane(-2.0)
    b0, b5 = run(ap, 2.0), run(ap, 2.0, beta=5.0)
    Cnb = (b5["Cn"] - b0["Cn"]) / math.radians(5); Clb = (b5["Cl"] - b0["Cl"]) / math.radians(5)
    ra = run(airplane(-2.0, d_ail=10.0), 2.0); rr = run(airplane(-2.0, d_rud=10.0), 2.0)
    Clda = (ra["Cl"] - b0["Cl"]) / math.radians(10); Cnda = (ra["Cn"] - b0["Cn"]) / math.radians(10); Cndr = (rr["Cn"] - b0["Cn"]) / math.radians(10)
    pr = run(ap, 2.0, p=1.0); Clp = (pr["Cl"] - b0["Cl"]) / (1.0 * B / (2 * V))
    roll = math.degrees(-Clda * math.radians(20) / Clp * 2 * V / B) if Clp else None
    res["lateral"] = dict(Cnb=Cnb, Clb=Clb, Clda=Clda, Cnda=Cnda, Cndr=Cndr, Clp=Clp, roll_rate_deg_s_20deg=roll)
    print("lateral: Cnb %+.4f (>0 ok), Clb %+.4f (<0 ok), Clda %.3f, Cnda %+.4f, Cndr %+.4f, Clp %+.3f -> roll %.0f deg/s at 20 deg" % (Cnb, Clb, Clda, Cnda, Cndr, Clp, roll))
    (out / ("vlm_v38_V%.0f_cg%.0f.json" % (V, XREF * 1e3))).write_text(json.dumps(res, indent=1), encoding="utf-8")

if __name__ == "__main__":
    main()
