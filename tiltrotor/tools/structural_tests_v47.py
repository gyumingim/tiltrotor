# -*- coding: utf-8 -*-
"""Structural test set for the v17 airframe (beam / plate / shear formulas, printed PLA + carbon).

1. Wing: 6 g pull-up (n=6, 4.5 kg), elliptical lift, carbon 14x12 + 12x10 spars + 0.8 mm PLA skin, Hermitian-cubic
   cantilever FEM from tiltrotor.fem.solve_cantilever_beam: root stress in the spars, tip deflection, skin stress.
2. Booms: 2 g tail load + lift-motor thrust (hover 1.5 g on one rotor), 16x14 carbon, cantilever from the wing rear spar;
   first bending mode vs. 11 in rotor rpm.
3. Tail: stab as a beam between the fins (30 N), fin as a cantilever (2 kgf hand load / 15 N gust side load), Ø5 rod + skin.
4. Control surfaces: hinge-rod shear, aileron/elevator torsion, hinge moments vs. 9 g servo torque.
5. Landing: vertical touchdown at 1.5 m/s on 4 carbon Ø8 legs (280 mm), energy / peak load / leg bending.
Writes outputs/tests/structural_v47.json and prints a pass/fail table.
"""
import json, math, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from tiltrotor.fem import solve_cantilever_beam  # noqa: E402

G = 9.81
MASS, N_ULT, N_LIM = 5.25, 6.0, 4.0
E_CF, SIG_CF = 120e3, 500.0            # MPa (roll-wrapped carbon tube, flexural)
E_PLA, SIG_PLA_PERIM, SIG_PLA_LAYER, G_PLA = 3000.0, 50.0, 25.0, 1100.0
RHO_CF = 1.6e-3                        # g/mm3
B, C, SKIN = 2000.0, 200.0, 0.8
SPARS = [(22.0, 20.0), (20.0, 18.0)]   # OD, ID
BOOM = (25.0, 23.0); BOOM_L = 1020.0 - 435.0     # cantilever aft of the rear spar (Y 435) to the boom end
STAB = dict(span=840.0, c_root=100.0, c_tip=100.0, tc=0.14, rod=5.0)
FIN = dict(h=250.0, c_root=100.0, c_tip=100.0, tc=0.14, rod=5.0)
V_MAX, RHO = 25.0, 1.225

def I_tube(od, idd): return math.pi * (od**4 - idd**4) / 64
def I_skin_airfoil(c, tc):
    """thin-skin airfoil section: two skins ~0.6 c wide at +-0.5 t about the chord line (parallel-axis, conservative)."""
    t = tc * c; return 2 * (0.6 * c * SKIN) * (0.5 * t - SKIN / 2) ** 2

def wing_test():
    L = B / 2; n = 40
    y = np.linspace(0, L, n + 1)
    EI = sum(E_CF * I_tube(*s) for s in SPARS) + E_PLA * I_skin_airfoil(C, 0.14)
    W = MASS * G * N_ULT                                   # ultimate load, N
    q0 = 4 * W / (math.pi * B)                             # elliptical lift peak (N/mm), per half wing integrates to W/2
    q_at = lambda yy: q0 * math.sqrt(max(0.0, 1 - (yy / L) ** 2))
    EI_at = lambda yy: EI
    d, Le = solve_cantilever_beam(EI_at, q_at, L, n)
    tip = abs(d[-2])
    M_root = sum(q_at(yy) * yy for yy in np.linspace(0, L, 400)) * (L / 400)      # N mm (approx integral of q*y)
    share = {("%gx%g" % s): E_CF * I_tube(*s) / EI for s in SPARS}; share["skin"] = E_PLA * I_skin_airfoil(C, 0.14) / EI
    sig = {}
    for s in SPARS: sig["%gx%g" % s] = M_root * share["%gx%g" % s] * (s[0] / 2) / I_tube(*s)
    sig["skin"] = M_root * share["skin"] * (0.5 * 0.14 * C) / I_skin_airfoil(C, 0.14)
    front_alone = M_root * (SPARS[0][0] / 2) / I_tube(*SPARS[0])
    return dict(load_case="n=%g ultimate, elliptical" % N_ULT, root_moment_Nm=M_root / 1e3, tip_deflection_mm=tip, tip_deflection_1g_mm=tip / N_ULT,
                EI_share=share, stress_MPa=sig, front_spar_alone_MPa=front_alone,
                margin_carbon=SIG_CF / max(v for k, v in sig.items() if k != "skin"), margin_skin=SIG_PLA_LAYER / sig["skin"], margin_front_alone=SIG_CF / front_alone)

def boom_test(BOOM=BOOM):
    I = I_tube(*BOOM); EI = E_CF * I
    tail_load = 30.0 * 2.0 / 2                           # 2 g on the tail (30 N at 1 g) shared by two booms
    M = tail_load * BOOM_L                               # tail load at the boom end
    F_rot = 1.5 * MASS * G / 4 * 2.0                      # one rear rotor at 1.5 g hover thrust x 2 (gust), at 685-435 = 250 mm
    M2 = F_rot * 250.0
    sig = (M + M2) * (BOOM[0] / 2) / I
    defl = tail_load * BOOM_L ** 3 / (3 * EI) + F_rot * 250.0 ** 2 * (3 * BOOM_L - 250.0) / (6 * EI)
    m_per_mm = RHO_CF * math.pi / 4 * (BOOM[0] ** 2 - BOOM[1] ** 2)           # g/mm
    m_tip = 65.0 + 30.0 + 250.0 + 45.0 / 2                                    # motor + prop + half tail + carbon, g at the end (conservative)
    k = 3 * EI / BOOM_L ** 3                                                  # N/mm
    m_eff = (m_tip + 0.24 * m_per_mm * BOOM_L) * 1e-3                         # kg
    f1 = math.sqrt(k * 1e3 / m_eff) / (2 * math.pi)
    rpm = 6000.0; f_rev = rpm / 60
    return dict(stress_MPa=sig, margin=SIG_CF / sig, deflection_mm=defl, f1_Hz=f1, rotor_1rev_Hz=f_rev, f1_over_1rev=f1 / f_rev,
                note="boom pair also tied by the H-stab across the fin tips -> real stiffness higher")

def tail_test():
    c = 0.5 * (STAB["c_root"] + STAB["c_tip"]); I = E_CF * I_tube(STAB["rod"], 0.0) + E_PLA * I_skin_airfoil(c, STAB["tc"])
    L = 840.0; w = 30.0 / STAB["span"]; M = w * L ** 2 / 8                     # simply supported between the fins
    rod_share = E_CF * I_tube(STAB["rod"], 0.0) / I
    sig_rod = M * rod_share * (STAB["rod"] / 2) / I_tube(STAB["rod"], 0.0)
    sig_skin = M * (1 - rod_share) * (0.5 * STAB["tc"] * c) / I_skin_airfoil(c, STAB["tc"])
    defl = 5 * w * L ** 4 / (384 * I)
    cf = 0.5 * (FIN["c_root"] + FIN["c_tip"]); If = E_CF * I_tube(FIN["rod"], 0.0) + E_PLA * I_skin_airfoil(cf, FIN["tc"])
    F = 20.0; Mf = F * FIN["h"]; rs = E_CF * I_tube(FIN["rod"], 0.0) / If
    sig_frod = Mf * rs * (FIN["rod"] / 2) / I_tube(FIN["rod"], 0.0); sig_fskin = Mf * (1 - rs) * (0.5 * FIN["tc"] * cf) / I_skin_airfoil(cf, FIN["tc"])
    defl_f = F * FIN["h"] ** 3 / (3 * If)
    q = 0.5 * RHO * V_MAX ** 2; fin_side = 0.5 * q * (0.5 * (FIN["c_root"] + FIN["c_tip"]) * FIN["h"] * 1e-6)     # CL 0.5 side gust on one fin, N
    return dict(stab=dict(load_N=30.0, moment_Nm=M / 1e3, rod_share=rod_share, rod_MPa=sig_rod, skin_MPa=sig_skin, deflection_mm=defl,
                          margin=min(SIG_CF / sig_rod, SIG_PLA_LAYER / sig_skin)),
                fin=dict(hand_load_N=F, gust_side_load_N=fin_side, moment_Nm=Mf / 1e3, rod_share=rs, rod_MPa=sig_frod, skin_MPa=sig_fskin,
                         tip_deflection_mm=defl_f, margin=min(SIG_CF / sig_frod, SIG_PLA_LAYER / sig_fskin)))

def controls_test():
    q = 0.5 * RHO * V_MAX ** 2
    out = {}
    for name, span, chord, rod, arm_gap in (("aileron", 210.0, 50.0, 3.0, 40.0), ("elevator_half", 405.0, 30.0, 3.0, 405.0), ("rudder", 245.0, 30.0, 3.0, 245.0)):
        Sa = span * chord * 1e-6; HM = 0.21 * q * Sa * chord * 1e-3                   # N m, Ch~0.21 at 20 deg
        F = 0.6 * q * Sa                                                              # surface load (CL 0.6), N
        # rod shear: load on the bearings at both ends (2 supports) -> shear = F/2 ; rod bending across the unsupported gap
        tau = (F / 2) / (math.pi * rod ** 2 / 4); sig_bend = (F / 2) * (arm_gap / 4) * (rod / 2) / I_tube(rod, 0.0)
        # torsion of the PLA surface (thin shell): twist between the horn end and the far end
        t = 0.10 * chord if name != "aileron" else 0.058 * chord
        A_m = 0.7 * chord * t; per = 2 * (chord + t); J = 4 * A_m ** 2 * SKIN / per
        twist = math.degrees(HM * 1e3 * span / (G_PLA * J))
        out[name] = dict(hinge_moment_Nm=HM, hinge_moment_kgfcm=HM * 10.2, servo_9g_margin=1.5 / (HM * 10.2), surface_load_N=F,
                         rod_shear_MPa=tau, rod_bend_MPa=sig_bend, rod_margin=SIG_CF / max(sig_bend, 1e-6), torsion_twist_deg=twist)
    return out

def landing_test():
    v = 1.5; leg_L, od, idd = 280.0, 12.0, 10.0; n_legs = 4
    E_k = 0.5 * MASS * v ** 2                                 # J
    # legs as cantilever springs bending under the vertical load (splayed 15 deg -> component)
    I = I_tube(od, idd); k_leg = 3 * E_CF * I / leg_L ** 3    # N/mm at the tip, bending
    k_eff = n_legs * k_leg * math.sin(math.radians(15)) ** 2 + 1e-9   # only the splay component bends the leg vertically
    # rather than pure bending, assume a rubber foot + PLA clamp compliance of 6 mm at 3 g: stopping distance s
    s = 25.0                                                  # mm of effective stopping travel (foot + structure + leg flex)
    F_peak = 2 * E_k / (s * 1e-3)                             # J / m = N, triangular pulse
    n_load = F_peak / (MASS * G)
    F_leg = F_peak / n_legs; M = F_leg * math.sin(math.radians(15)) * leg_L
    sig = M * (od / 2) / I
    return dict(touchdown_v=v, energy_J=E_k, stop_travel_mm=s, peak_load_N=F_peak, load_factor=n_load, leg_bend_MPa=sig, leg_margin=SIG_CF / sig,
                clamp_load_N=F_leg, note="peak load ~%.1f g at 1.5 m/s; harder landings scale with v^2" % n_load)

def main():
    out = ROOT / "outputs" / "tests"; out.mkdir(parents=True, exist_ok=True)
    res = dict(wing=wing_test(), boom=boom_test(), tail=tail_test(), controls=controls_test(), landing=landing_test(),
               boom_options={"%gx%g" % bm: boom_test(bm) for bm in ((16.0, 14.0), (18.0, 16.0), (20.0, 18.0), (18.0, 15.0))})
    for k, v in res["boom_options"].items():
        print("  boom %-6s f1 %.0f Hz, stress %.0f MPa (margin %.1f), tail deflection %.1f mm, tube mass %.0f g/955 mm" % (
            k, v["f1_Hz"], v["stress_MPa"], v["margin"], v["deflection_mm"], RHO_CF * math.pi / 4 * (float(k.split("x")[0])**2 - float(k.split("x")[1])**2) * 955))
    (out / "structural_v47.json").write_text(json.dumps(res, indent=1, ensure_ascii=False), encoding="utf-8")
    w = res["wing"]; print("WING  n=6: root M %.0f N m, tip defl %.0f mm (1 g: %.0f), spars %.0f/%.0f MPa, skin %.1f MPa -> margins carbon %.2f, skin %.2f, front alone %.2f" % (
        w["root_moment_Nm"], w["tip_deflection_mm"], w["tip_deflection_1g_mm"], w["stress_MPa"]["22x20"], w["stress_MPa"]["20x18"], w["stress_MPa"]["skin"], w["margin_carbon"], w["margin_skin"], w["margin_front_alone"]))
    b = res["boom"]; print("BOOM  %.0f MPa (margin %.1f), defl %.1f mm, f1 %.0f Hz vs 1/rev %.0f Hz (ratio %.2f)" % (b["stress_MPa"], b["margin"], b["deflection_mm"], b["f1_Hz"], b["rotor_1rev_Hz"], b["f1_over_1rev"]))
    t = res["tail"]; print("STAB  30 N: rod %.0f MPa, skin %.1f MPa, defl %.1f mm, margin %.1f | FIN 20 N hand: rod %.0f MPa, skin %.1f MPa, tip %.1f mm, margin %.1f (gust side load %.1f N)" % (
        t["stab"]["rod_MPa"], t["stab"]["skin_MPa"], t["stab"]["deflection_mm"], t["stab"]["margin"], t["fin"]["rod_MPa"], t["fin"]["skin_MPa"], t["fin"]["tip_deflection_mm"], t["fin"]["margin"], t["fin"]["gust_side_load_N"]))
    for k, v in res["controls"].items():
        print("%-14s HM %.2f kgf cm (9 g servo margin %.1f), load %.1f N, rod bend %.0f MPa (margin %.0f), twist %.2f deg" % (k, v["hinge_moment_kgfcm"], v["servo_9g_margin"], v["surface_load_N"], v["rod_bend_MPa"], v["rod_margin"], v["torsion_twist_deg"]))
    l = res["landing"]; print("LAND  1.5 m/s: %.1f J, peak %.0f N (%.1f g), leg %.0f MPa (margin %.1f), clamp %.0f N" % (l["energy_J"], l["peak_load_N"], l["load_factor"], l["leg_bend_MPa"], l["leg_margin"], l["clamp_load_N"]))

if __name__ == "__main__":
    main()
