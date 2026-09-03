"""High-fidelity re-check of an optimized design with the REAL XFOIL and AVL.

The optimizer uses fast surrogates (NeuralFoil + AeroBuildup). This module runs
the actual MIT binaries on the final design so you can see how much to trust the
fast numbers:

  - XFOIL  : true 2D viscous airfoil polar (transition, separation, stall).
  - AVL    : true 3D vortex-lattice — CL, induced CD, pitching moment, and the
             neutral point Xnp, which gives a REAL static-margin check on the
             tail sizing (vs the hand-formula used during optimization).

Binaries live in <repo>/bin/ (xfoil.exe, avl.exe). If missing, verify() returns
{"available": False} so the UI can explain how to get them.

NOTE: AVL is inviscid and XFOIL is 2D — neither resolves fillets or junction
flow. That is fundamentally a 3D-RANS (CFD) problem, out of scope here.
"""
from __future__ import annotations

from pathlib import Path

import aerosandbox as asb
import aerosandbox.numpy as np

from .config import DesignInputs, DesignVars
from .geometry import build_airplane, build_wing
from .layout import X_AC_WING, design_cg_mac, main_tail

# How far the analytic neutral point may sit from the VLM's before the two are not
# describing the same aeroplane. 0.02 MAC is under 4 mm on this design and well inside
# the 0.15 static margin it is used to set.
NP_CROSSCHECK_TOL_MAC = 0.02
from .mission import Result

_BIN = Path(__file__).resolve().parents[2] / "bin"
XFOIL_CMD = _BIN / "xfoil.exe"
AVL_CMD = _BIN / "avl.exe"
_NACA0012 = "naca0012"


def binaries_available() -> bool:
    return XFOIL_CMD.exists() and AVL_CMD.exists()


def _full_airplane(dv: DesignVars, inp: DesignInputs, x_cg_mac: float | None = None):
    """Airplane for AVL: main wing (+ H/V tail when the monoplane has one).

    `x_cg_mac` is the moment reference, in fractions of MAC from the wing leading edge.
    It defaults to `X_AC_WING` (0.25), which is where a MONOPLANE's CG lands once the
    tail is sized -- `compute_tail` returns cg_mac = 0.250 for the reference design, so
    the default was right by construction there and wrong nowhere anyone looked.

    It was wrong for a TANDEM. That configuration has no tail, its neutral point sits at
    0.936 MAC, and its CG belongs at 0.786 for a 15% margin -- so pinning the AVL
    reference at 0.25 asked AVL for the moments of an aircraft with a 69% static margin.
    The short-period frequency came back at 64 rad/s against 10 for the same aircraft
    with one wing, which is what sent us looking.
    """
    x_ref = (X_AC_WING if x_cg_mac is None else float(x_cg_mac)) * dv.mean_chord_m
    if not (inp.add_tail and inp.n_wings == 1):
        ap = build_airplane(dv, n_wings=inp.n_wings, material=inp.material)
        ap.xyz_ref = [x_ref, 0, 0]
        # A TANDEM still needs a fin. Without one this geometry has no vertical surface
        # at all and AVL returns Cn_beta +0.001 against +0.060 for the monoplane -- an
        # aircraft that cannot hold a heading, whose lateral modes were nonetheless
        # being reported as "stable" because that check reads eigenvalue signs.
        if inp.add_tail and inp.n_wings == 2:
            from .layout import tandem_fin
            fin = tandem_fin(dv, inp)
            c_v, h_v = fin.c_v_mm / 1000.0, fin.b_v_mm / 1000.0
            fin_af = asb.Airfoil(_NACA0012)
            ap.wings.append(asb.Wing(name="Vtail", symmetric=False, xsecs=[
                asb.WingXSec(xyz_le=[fin.x_le_mm / 1000.0, 0, 0], chord=c_v,
                             airfoil=fin_af),
                asb.WingXSec(xyz_le=[fin.x_le_mm / 1000.0, 0, h_v], chord=c_v,
                             airfoil=fin_af)]))
        return ap

    t = main_tail(dv, inp)
    x_cg = X_AC_WING * dv.mean_chord_m
    arm = t.arm_mm / 1000.0
    wing = build_wing("Main", dv.wing_area_m2, dv)
    fin_af = asb.Airfoil(_NACA0012)

    c_h, b_h = t.c_h_mm / 1000, t.b_h_mm / 1000
    xh = x_cg + arm - 0.25 * c_h
    # TAIL INCIDENCE. The stabiliser was built at zero incidence, so AVL was always
    # shown a tail set exactly along the fuselage datum -- and a tail set at the angle
    # it actually flies at trims the aircraft with zero elevator, while a mis-set one
    # is elevator deflection (and trim drag) carried for the whole cruise. Negative is
    # the usual setting: the tail carries download against a nose-down wing moment.
    _i_t = float(getattr(dv, "tail_incidence_deg", 0.0) or 0.0)
    htail = asb.Wing(name="Htail", symmetric=True, xsecs=[
        asb.WingXSec(xyz_le=[xh, 0, 0], chord=c_h, twist=_i_t, airfoil=fin_af),
        asb.WingXSec(xyz_le=[xh, b_h / 2, 0], chord=c_h, twist=_i_t, airfoil=fin_af)])

    c_v, h_v = t.c_v_mm / 1000, t.b_v_mm / 1000
    xv = x_cg + arm - 0.25 * c_v
    vtail = asb.Wing(name="Vtail", symmetric=False, xsecs=[
        asb.WingXSec(xyz_le=[xv, 0, 0], chord=c_v, airfoil=fin_af),
        asb.WingXSec(xyz_le=[xv, 0, h_v], chord=c_v, airfoil=fin_af)])

    return asb.Airplane(name="tiltrotor", wings=[wing, htail, vtail],
                        xyz_ref=[x_cg, 0, 0])


def _ctrl_airplane(dv: DesignInputs, inp: DesignInputs, elev=0.0, rud=0.0):
    """Lifting surfaces + elevator and rudder, for whichever configuration this is.

    This built one full-area wing plus `main_tail`'s H/V tail unconditionally. On a
    tandem `main_tail` is None -- correctly, the pitch surface is the rear wing -- so
    `t.arm_mm` raised AttributeError and took `control_effectiveness` down with it, and
    with that `control_design.design_pitch_sas` and `control_schedule`. A sweep of all 28
    dossier analyses across both configurations is what surfaced it: two raised for the
    tandem and none for the monoplane.
    """
    from .layout import design_cg_mac, equivalent_tail
    t = equivalent_tail(dv, inp)
    if t is None:
        return _full_airplane(dv, inp)          # nothing to hinge a control surface on
    from .geometry import wing_panels
    n_wings = int(getattr(inp, "n_wings", 1) or 1)
    x_cg = design_cg_mac(dv, inp) * dv.mean_chord_m
    arm = t.arm_mm / 1000.0
    fin = asb.Airfoil(_NACA0012)
    # the FRONT panel for a tandem, the whole wing for a monoplane
    panels = wing_panels(dv, n_wings)
    wing = build_wing("Main", panels[0][0], dv)
    c_h, b_h = t.c_h_mm / 1000, t.b_h_mm / 1000
    if n_wings == 2:
        # The rear wing IS the panel `geometry.build_airplane` builds -- same station,
        # same taper, same section -- with an elevator hinged on it. Deriving it from the
        # equivalent tail's arm instead put it 25 mm aft (0.3651 m against 0.3401),
        # because that arm measures to 0.25 of the AIRCRAFT MAC while the panel's
        # aerodynamic centre is at 0.25 of the PANEL chord; and building it as a
        # constant-chord slab of the panel's MEAN chord gave 0.100 m where the real root
        # is 0.1361. Two AVL models of one aeroplane is what this avoids.
        htail = build_wing("Htail", panels[1][0], dv, x_le=panels[1][1])
        htail.xsecs[0].control_surfaces = [
            asb.ControlSurface(name="elev", symmetric=True, deflection=elev,
                               hinge_point=0.65)]
    else:
        xh = x_cg + arm - 0.25 * c_h
        # Same tail incidence as `_avl_airplane` above. The two AVL models in this file
        # describing different aeroplanes is a defect this repo has already paid for
        # once (2026-08-29, surface positions); incidence must not become the second.
        _i_t = float(getattr(dv, "tail_incidence_deg", 0.0) or 0.0)
        htail = asb.Wing(name="Htail", symmetric=True, xsecs=[
            asb.WingXSec(xyz_le=[xh, 0, 0], chord=c_h, twist=_i_t, airfoil=fin,
                         control_surfaces=[
                             asb.ControlSurface(name="elev", symmetric=True,
                                                deflection=elev, hinge_point=0.65)]),
            asb.WingXSec(xyz_le=[xh, b_h / 2, 0], chord=c_h, twist=_i_t, airfoil=fin)])
    c_v, h_v = t.c_v_mm / 1000, t.b_v_mm / 1000
    if n_wings == 2:
        # the fin goes where `layout.tandem_fin` sizes it and `solid` draws it -- the
        # equivalent tail's arm is the REAR WING's, and using it put the fin at 0.330 m
        # against the 0.676 m the rest of the tool has it at
        from .layout import tandem_fin
        xv = tandem_fin(dv, inp).x_le_mm / 1000.0
    else:
        xv = x_cg + arm - 0.25 * c_v
    vtail = asb.Wing(name="Vtail", symmetric=False, xsecs=[
        asb.WingXSec(xyz_le=[xv, 0, 0], chord=c_v, airfoil=fin, control_surfaces=[
            asb.ControlSurface(name="rud", symmetric=False, deflection=rud, hinge_point=0.60)]),
        asb.WingXSec(xyz_le=[xv, 0, h_v], chord=c_v, airfoil=fin)])
    return asb.Airplane(name="ctrl", wings=[wing, htail, vtail], xyz_ref=[x_cg, 0, 0])


def control_effectiveness(dv: DesignVars, inp: DesignInputs, res: Result = None) -> dict:
    """Real-AVL control power (elevator/rudder) + cruise elevator-to-trim angle.

    Effectiveness via finite difference (deflect 10°, measure ΔCm/ΔCn).
    Trim: solve δe so Cm = 0 at the cruise angle of attack (δe = -Cm_cruise/Cm_δe),
    i.e. the elevator angle that actually holds the nose level in cruise.
    """
    if not binaries_available():
        return {"available": False}
    V = inp.mission.cruise_speed_ms

    def run(alpha=3.0, elev=0.0, rud=0.0):
        op = asb.OperatingPoint(velocity=V, alpha=alpha, beta=0.0)
        return asb.AVL(airplane=_ctrl_airplane(dv, inp, elev, rud), op_point=op,
                       avl_command=str(AVL_CMD), timeout=60).run()

    alphas = [0.0, 3.0, 6.0]
    runs = [run(a) for a in alphas]
    CLs = [r["CL"] for r in runs]
    Cms = [r["Cm"] for r in runs]
    cm_de = (run(3, elev=10)["Cm"] - Cms[1]) / 10.0      # pitch power (should be <0)
    cn_dr = (run(3, rud=10)["Cn"] - runs[1]["Cn"]) / 10.0  # yaw power (should be !=0)

    out = {"available": True, "Cm_de": cm_de, "Cn_dr": cn_dr,
           "elevator_ok": cm_de < -0.002, "rudder_ok": abs(cn_dr) > 0.0005}
    if res is not None and cm_de != 0:
        a_cruise = float(np.interp(res.cruise_CL, CLs, alphas))
        cm_cruise = float(np.interp(a_cruise, alphas, Cms))
        de_trim = -cm_cruise / cm_de
        out.update({"alpha_cruise_deg": a_cruise, "elevator_trim_deg": de_trim,
                    "trim_ok": abs(de_trim) < 20.0})
    return out


def _interp_at(x_target, xs, ys):
    """Interpolate ys at x_target, ignoring NaNs (unconverged XFOIL/AVL points)."""
    xs, ys = np.array(xs), np.array(ys)
    ok = np.isfinite(xs) & np.isfinite(ys)
    xs, ys = xs[ok], ys[ok]
    if len(xs) < 2:
        return float("nan")
    order = np.argsort(xs)
    return float(np.interp(x_target, xs[order], ys[order]))


def verify(dv: DesignVars, inp: DesignInputs, res: Result) -> dict:
    """Run XFOIL + AVL on the optimized design; return a fast-vs-hifi comparison."""
    if not binaries_available():
        return {"available": False,
                "reason": f"xfoil.exe/avl.exe not found in {_BIN}"}

    m = inp.mission
    atmo = asb.Atmosphere(altitude=m.altitude_m)
    rho, mu = atmo.density(), atmo.dynamic_viscosity()
    V, MAC = m.cruise_speed_ms, dv.mean_chord_m
    Re = rho * V * MAC / mu
    target_CL = res.cruise_CL

    # --- XFOIL: real 2D viscous polar, profile CD at the cruise section CL ---
    from .airfoils import resolve
    af = resolve(dv.airfoil)
    xf = asb.XFoil(airfoil=af, Re=Re, mach=V / atmo.speed_of_sound(),
                   xfoil_command=str(XFOIL_CMD), timeout=60)
    xr = xf.alpha(np.arange(-2, 11, 1.0))
    xfoil = {
        "Re": Re,
        "CD_at_cruiseCL": _interp_at(target_CL, xr["CL"], xr["CD"]),
        "CL_max": float(np.nanmax(xr["CL"])) if len(xr["CL"]) else float("nan"),
    }

    # --- AVL: real 3D VLM — induced CD at cruise CL + neutral point / SM ---
    # The CG this CONFIGURATION is designed to. `_full_airplane` defaults to X_AC_WING
    # (0.25 MAC), which is where a monoplane's CG lands by construction but is 0.556 MAC
    # forward of a tandem's -- so the AVL static margin reported below was measured about
    # a point the tandem does not balance at.
    _cg_mac = design_cg_mac(dv, inp)
    ap = _full_airplane(dv, inp, x_cg_mac=_cg_mac)
    alphas = [1.0, 3.0, 5.0]
    CLs, CDs, Xnps = [], [], []
    mid = None
    for a in alphas:
        r = asb.AVL(airplane=ap, op_point=asb.OperatingPoint(atmosphere=atmo, velocity=V, alpha=a),
                    avl_command=str(AVL_CMD), timeout=60).run()
        CLs.append(r["CL"]); CDs.append(r["CD"]); Xnps.append(r["Xnp"])
        if a == 3.0:
            mid = r
    x_cg = _cg_mac * MAC
    xnp_mean = float(np.nanmean(Xnps))
    avl = {
        "CD_ind_at_cruiseCL": _interp_at(target_CL, CLs, CDs),
        "Xnp_m": xnp_mean,
        "static_margin": (xnp_mean - x_cg) / MAC,
        "cg_mac_used": _cg_mac,
    }

    # SUBTRACT the two neutral points. This module computed the VLM one and the tool
    # computed the analytic one, and nothing ever differenced them -- so a tandem whose
    # analytic neutral point sat 0.139 MAC AFT of AVL's (a 0.150 static margin designed
    # against a real 0.011) read as two unremarkable numbers in two dicts. A cross-check
    # that is not differenced is not a cross-check.
    #
    # AVL is given no fuselage body, so the like-for-like comparison is against the
    # analytic result BEFORE its Munk shift; the shift is reported separately so the
    # reader can see which part of any gap is the body and which is the lifting surfaces.
    np_check = {"vlm_np_mac": xnp_mean / MAC}
    try:
        from .layout import compute_layout
        _lay = compute_layout(dv, inp, res)
        np_check["analytic_np_mac"] = float(_lay.np_mac)
        np_check["fuselage_shift_mac"] = float(_lay.np_fuselage_shift_mac)
        # like for like: add the body term back, because AVL has no body
        np_check["analytic_np_clean_mac"] = (np_check["analytic_np_mac"]
                                             - np_check["fuselage_shift_mac"])
        np_check["gap_mac"] = (np_check["analytic_np_clean_mac"]
                               - np_check["vlm_np_mac"])
        np_check["gap_mm"] = np_check["gap_mac"] * MAC * 1000.0
        np_check["gap_with_fuselage_mac"] = (np_check["analytic_np_mac"]
                                             - np_check["vlm_np_mac"])
        np_check["agrees"] = abs(np_check["gap_mac"]) < NP_CROSSCHECK_TOL_MAC
        np_check["optimistic"] = np_check["gap_mac"] > NP_CROSSCHECK_TOL_MAC
        np_check["tolerance_mac"] = NP_CROSSCHECK_TOL_MAC
        np_check["note"] = (
            "analytic minus VLM neutral point, fractions of MAC. POSITIVE means the "
            "analytic model puts the neutral point further aft than the VLM does, i.e. "
            "it OVERSTATES the static margin by that much. AVL carries no fuselage, so "
            "the analytic Munk shift is inside this number.")
    except Exception as _e:
        np_check["error"] = f"{type(_e).__name__}: {_e}"

    return {"available": True, "xfoil": xfoil, "avl": avl,
            "neutral_point_crosscheck": np_check,
            "stability": _dynamic_stability(mid, res.cruise_LD),
            "fast": {"L_over_D": res.cruise_LD, "static_margin": res.static_margin,
                     "cruise_CL": target_CL}}


def _dynamic_stability(avl_run: dict, LD: float) -> dict:
    """3-axis static + dynamic stability from AVL derivatives.

    Static:  pitch Cma<0, yaw Cnb>0, roll(dihedral) Clb<0.
    Damping: pitch Cmq<0, roll Clp<0, yaw Cnr<0.
    Phugoid: zeta ~ 1/(sqrt(2)*L/D)  (Lanchester approximation).
    Spiral:  stable if Clb*Cnr - Clr*Cnb > 0.
    """
    g = lambda k: float(avl_run.get(k, float("nan")))
    Cma, Cmq = g("Cma"), g("Cmq")
    Clb, Clp, Clr = g("Clb"), g("Clp"), g("Clr")
    Cnb, Cnr = g("Cnb"), g("Cnr")
    spiral = Clb * Cnr - Clr * Cnb
    return {
        "Cma": Cma, "Cmq": Cmq, "Clb": Clb, "Clp": Clp, "Cnb": Cnb, "Cnr": Cnr,
        "phugoid_zeta": 1.0 / (2 ** 0.5 * LD) if LD > 0 else float("nan"),
        "pitch_stable": Cma < 0 and Cmq < 0,
        "yaw_stable": Cnb > 0 and Cnr < 0,
        "roll_stable": Clb < 0 and Clp < 0,
        "spiral_stable": spiral > 0,
    }
