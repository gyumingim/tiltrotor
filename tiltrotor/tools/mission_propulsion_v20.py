# -*- coding: utf-8 -*-
"""Mission / propulsion sanity for the v20 configuration (4.6 kg, S 0.4 m2, AR 10, 6S2P 21700 8.4 Ah).

Drag polar CD = CD0 + CL^2/(pi e AR). CD0 build-up referenced to S = 0.4 m2: wing (SD7062 + 2.5 mm TE), pod, tail,
booms (axial cylinders: skin friction on pi D L), 4 lift motor cans in cross-flow, 4 stopped 13 in props edge-on,
4 vertical Ø8 legs in cross-flow (the big one), misc. Three variants: as modelled / faired legs + nacelles / + folding props.
Cruise electric power = D V / (eta_prop eta_motor) + avionics. Hover by momentum theory (FM 0.65) on 4 x 13 in.
Pusher prop: Ct(J) = Ct0 (1 - J/J0), Cp(J) = Cp0 (1 - 0.35 J/J0) with J0 = 1.05 p/D (APC thin-electric family);
the rpm that gives T = D at each speed is solved, and checked against KV x V_bat and the motor power limit.
"""
import math, json
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
RHO, G = 1.225, 9.81
M, S, AR, E_OSW = 4.6, 0.4, 10.0, 0.80
ETA_M = 0.85
V_BAT, AH, USABLE = 22.2, 8.4, 0.80
P_AVIONICS = 12.0
CF = 0.005
def cd0_items(faired=False, folding=False):
    items = {"wing SD7062 + 2.5 mm TE (Cd 0.0127 x 1.15)": 0.0146, "pod Ø100.6 x 900 (D/q 0.00123 m2)": 0.00123 / S,
             "tail 0.126 m2 wetted-ish x 0.012": 0.126 * 0.012 / S,
             "booms 2 x Ø18 x 955 axial (Cf 0.005 on pi D L, + ends)": (2 * math.pi * 0.018 * 0.955 * CF * 1.3) / S,
             "lift motor cans 4 x Ø44 x 27 cross-flow (Cd %s)" % ("0.15 faired" if faired else "0.6"): 4 * 0.044 * 0.027 * (0.15 if faired else 0.6) / S,
             "stopped 13 in props 4 x (2 blades 0.16 x 0.03), edge-on Cd %s" % ("0.02 folded" if folding else "0.12"): 4 * 2 * 0.16 * 0.03 * (0.02 if folding else 0.12) / S,
             "legs 4 x Ø8 x 245 cross-flow (Cd %s)" % ("0.25 faired" if faired else "1.0"): 4 * 0.008 * 0.245 * (0.25 if faired else 1.0) / S,
             "servo pods, clamps, mounts, misc": 0.0015}
    return items

def cruise(V, CD0, eta_p):
    q = 0.5 * RHO * V**2; CL = M * G / (q * S); CD = CD0 + CL**2 / (math.pi * E_OSW * AR); D = CD * q * S
    return dict(V=V, CL=CL, CD=CD, L_D=CL / CD, D_N=D, P_el_W=D * V / (eta_p * ETA_M) + P_AVIONICS)

def hover():
    A = 4 * math.pi * 0.1651**2; T = M * G; P_ideal = T**1.5 / math.sqrt(2 * RHO * A); P_el = P_ideal / 0.65 / ETA_M + P_AVIONICS
    return dict(T_N=T, disc_area_m2=A, disc_loading=T / A, P_ideal_W=P_ideal, P_el_W=P_el, I_A=P_el / V_BAT, per_motor_W=(P_el - P_AVIONICS) / 4)

def prop_at(D_in, p_in, rpm, V, Ct0=0.11, Cp0=0.050):
    D = D_in * 0.0254; n = rpm / 60.0; J = V / (n * D); J0 = 1.05 * p_in / D_in
    Ct = Ct0 * max(0.0, 1 - J / J0); Cp = Cp0 * max(0.15, 1 - 0.35 * J / J0)
    T = Ct * RHO * n**2 * D**4; P = Cp * RHO * n**3 * D**5
    return dict(J=J, T=T, P=P, eta=(T * V / P) if P > 0 else 0.0)

def rpm_for_thrust(D_in, p_in, V, T_req):
    lo, hi = 500.0, 20000.0
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if prop_at(D_in, p_in, mid, V)["T"] < T_req: lo = mid
        else: hi = mid
    return hi

def main():
    out = ROOT / "outputs" / "tests"; out.mkdir(parents=True, exist_ok=True)
    hv = hover(); E_Wh = V_BAT * AH * USABLE; E_hover = hv["P_el_W"] * 180 / 3600.0
    res = {"hover": hv, "E_Wh_usable": E_Wh, "variants": {}}
    print("hover: T %.0f N, disc loading %.0f N/m2, ideal %.0f W, electric %.0f W = %.1f A (%.0f W/motor); 3 min = %.0f Wh of %.0f usable" % (
        hv["T_N"], hv["disc_loading"], hv["P_ideal_W"], hv["P_el_W"], hv["I_A"], hv["per_motor_W"], E_hover, E_Wh))
    for label, kw in (("as modelled", {}), ("faired legs + nacelles", dict(faired=True)), ("+ folding lift props", dict(faired=True, folding=True))):
        items = cd0_items(**kw); CD0 = sum(items.values())
        print("\n== %s: CD0 %.4f ==" % (label, CD0))
        if label == "as modelled":
            for k, v in items.items(): print("   %-58s %.4f" % (k, v))
        rows = []
        print("   V   CL    CD    L/D   D N  | P_el W (eta_p 0.65) | endurance h  range km | 15x10 rpm for T=D")
        for V in (12, 14, 16, 18, 20, 22, 25):
            c = cruise(V, CD0, 0.65)
            rpm = rpm_for_thrust(15, 10, V, c["D_N"])
            t = (E_Wh - E_hover) / c["P_el_W"]; c.update(rpm_15x10=rpm, endurance_h=t, range_km=t * V * 3.6); rows.append(c)
            print("  %3d  %4.2f %6.4f %5.1f %5.1f  | %8.0f            | %8.2f %10.0f | %6.0f%s" % (V, c["CL"], c["CD"], c["L_D"], c["D_N"], c["P_el_W"], t, t * V * 3.6, rpm, " (>loaded limit)" if rpm > 0.85 * 340 * 22.2 else ""))
        res["variants"][label] = dict(CD0=CD0, items=items, rows=rows)
    print("\npusher motor/prop check (5008 340 KV, 6S 22.2 V -> %.0f rpm no-load, ~%.0f loaded max): thrust = drag as modelled" % (340 * 22.2, 0.85 * 340 * 22.2))
    CD0m = sum(cd0_items().values())
    for prop in ((15, 8), (15, 10), (14, 12)):
        line = []
        for V in (14.0, 18.0, 22.0, 25.0):
            T = cruise(V, CD0m, 0.65)["D_N"]; rpm = rpm_for_thrust(*prop, V, T)
            line.append("V%2.0f: %5.0f rpm%s" % (V, rpm, "*" if rpm > 0.85 * 340 * 22.2 else " "))
        print("  %dx%-2d  " % prop + " | ".join(line) + "   (* = beyond the loaded rpm limit -> not reachable)")
    print("  climb 3 m/s at 16 m/s needs T ~ %.0f N -> 15x10 at %.0f rpm" % (cruise(16, CD0m, 0.65)["D_N"] + M * G * 3 / 16, rpm_for_thrust(15, 10, 16.0, cruise(16, CD0m, 0.65)["D_N"] + M * G * 3 / 16)))
    print("lift 13x4.4 (Ct0 0.11): hover 11.3 N/motor at %.0f rpm, 2:1 (22.6 N) at %.0f rpm, 380 KV no-load %.0f rpm" % (
        rpm_for_thrust(13, 4.4, 0.0, 11.3), rpm_for_thrust(13, 4.4, 0.0, 22.6), 380 * 22.2))
    (out / "mission_v20.json").write_text(json.dumps(res, indent=1, ensure_ascii=False), encoding="utf-8")

if __name__ == "__main__":
    main()
