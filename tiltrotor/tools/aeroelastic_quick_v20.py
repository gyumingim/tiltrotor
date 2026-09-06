# -*- coding: utf-8 -*-
"""Quick aeroelastic checks for the printed wing (v20): torsional stiffness of the 0.8 mm PLA skin cell + carbon spars,
first bending / torsion frequencies, torsional divergence and aileron reversal dynamic pressures (uniform cantilever
formulas, Bisplinghoff), and the frequency-separation flutter rule of thumb.
"""
import math
RHO = 1.225
L, C, T_MAX = 1.0, 0.2, 0.028                   # half span, chord, max thickness (m)
SKIN, G_PLA, E_PLA, E_CF, G_CF = 0.8e-3, 1.1e9, 3.0e9, 120e9, 5e9
SPARS = [(14e-3, 12e-3, 0.175), (12e-3, 10e-3, 0.50)]
M_PER_L = 0.667                                  # kg/m half-wing (1333 g / 2 m)
A0 = 5.7                                         # lift slope /rad (VLM)
X_AC = 0.24
def main():
    A_m = 0.70 * C * T_MAX; per = 2.05 * C
    J_skin = 4 * A_m**2 * SKIN / per                                   # Bredt-Batho closed cell
    GJ = G_PLA * J_skin + sum(G_CF * math.pi * (od**4 - idd**4) / 32 for od, idd, _ in SPARS)
    EI = sum(E_CF * math.pi * (od**4 - idd**4) / 64 for od, idd, _ in SPARS) + E_PLA * 2 * (0.6 * C * SKIN) * (0.5 * T_MAX)**2
    # elastic axis ~ stiffness-weighted spar position
    EIs = [E_CF * math.pi * (od**4 - idd**4) / 64 for od, idd, _ in SPARS]
    x_ea = sum(ei * x for ei, (_, _, x) in zip(EIs, SPARS)) / sum(EIs)
    e = (x_ea - X_AC) * C                                               # AC ahead of the EA -> divergence possible
    I_p = M_PER_L * (0.25 * C)**2                                       # polar mass moment per length (r_g = 0.25 c)
    f_bend = (1.875**2 / (2 * math.pi)) * math.sqrt(EI / (M_PER_L * L**4))
    f_tors = (1 / (4 * L)) * math.sqrt(GJ / I_p)
    q_div = (math.pi / (2 * L))**2 * GJ / (C * e * A0) if e > 0 else float("inf")
    V_div = math.sqrt(2 * q_div / RHO)
    # aileron reversal (Bisplinghoff, uniform): q_R = GJ (pi/2L)^2 ... approx with control derivatives
    CL_d, Cm_d = 0.52 * A0 * 0.5, -0.45                                  # per rad (25 % flap: dCL/dδ ~ τ a, dCm/dδ ~ -0.45)
    q_rev = (math.pi / (2 * L))**2 * GJ * CL_d / (C * C * (-Cm_d) * A0 * 1.0) / 1.0
    V_rev = math.sqrt(2 * q_rev / RHO)
    print("skin cell J %.2e m4, GJ %.0f N m2 (skin %.0f + spars %.0f), EI %.0f N m2" % (J_skin, GJ, G_PLA * J_skin, GJ - G_PLA * J_skin, EI))
    print("elastic axis %.0f %% c, e = %.1f mm (AC %.0f %%)" % (100 * x_ea, e * 1e3, 100 * X_AC))
    print("first bending %.1f Hz, first torsion %.0f Hz, ratio %.1f (flutter risk rule: ratio < ~2 needs a real flutter analysis)" % (f_bend, f_tors, f_tors / f_bend))
    print("torsional divergence V_D %.0f m/s (q %.0f Pa) | aileron reversal V_R ~%.0f m/s | dash 25 m/s" % (V_div, q_div, V_rev))
    print("wing tip twist under 6 g at 25 m/s: %.2f deg" % math.degrees(0.5 * RHO * 25**2 * C * (-0.09) * C * L**2 / (2 * GJ)))

if __name__ == "__main__":
    main()
