# -*- coding: utf-8 -*-
"""Mass and CG re-tally of the Fusion v51 configuration (15 in lift props, rear station Y 710) (tail v3 slim).

Printed PLA parts: mass = 1.24 g/cm3 x (skin 0.8 mm x outer area + 5 % of the interior + solid ends), from the body
volumes/areas read out of the Fusion document (outputs/fusion/v50_bodies.json, written by fz_dump_bodies.py).
Non-printed items (carbon, motors, electronics, battery) from the decided/assumed list below. Frame: Fusion Y aft from
the old pod nose (wing LE 335, design CG 391 = 28 % chord), z up.
"""
import json, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
PLA, SKIN, INFILL = 1.24e-3, 0.8, 0.05   # g/mm3, mm, -

# ---- non-printed items: (name, mass g, Y centroid mm, z) — assumptions marked A ----
BATTERY_Y = float(sys.argv[1]) if len(sys.argv) > 1 else 68.0     # battery centre; 6S2P 21700 pack is 140 long -> 0..140 fits from Y 0
ITEMS = [
    ("battery 6S2P 21700 Li-ion 8.4 Ah (850 g)", 850, BATTERY_Y, 0.0),
    ("camera 60x60 gimbal (Y 130-220, belly window)", 100, 175.0, -5.0),
    ("FC + GPS + RX + telemetry (FC Y 380-440 under the wing, IMU near CG)", 150, 410.0, -15.0),
    ("ESC x5 + PDB + wiring (Y 225-285, floor)", 180, 255.0, -25.0),
    ("pusher motor Makeflyeasy 5020 (A: 230 g, spec not found online)", 230, 789.0, 0.0),
    ("pusher prop 17 in + spinner", 60, 830.0, 0.0),
    ("lift motors 4 x 4010 380 KV (80 g)", 320, 403.5, 41.0),   # front 97 / rear 685 symmetric about the CG
    ("lift props 4 x 15 in (28 g)", 112, 403.5, 63.0),
    ("wing spars 22x20 (2 m) + 20x18 (2 m) carbon", 362, 405.0, 25.0),
    ("booms Ø25x23 x 1010 x2 carbon", 244, 570.0, -3.2),
    ("tail carbon: stab 8x6 700, fins 8x6 175 x2, hinge 4 mm 690 + 188 x2", 45, 1010.0, 200.0),
    ("aileron hinge rods 3 mm x 260 x2", 6, 485.0, 28.0),
    ("servos 6 x MG90S 14 g + horns/rods", 100, 850.0, 60.0),
    ("landing legs 4 x carbon 12x10 x 245 + clamps", 100, 403.5, -120.0),
]
TAIL_LW = "--lw" in sys.argv                                        # tail group printed in LW-PLA (x 0.5 mass)

def printed(bodies):
    """PLA mass per printed body: skin 0.8 mm on the outer area + 5 % of the core + ~4 g of solid end layers per part.
    pod_wing_v5 is a joined body (1.2 mm pod shell + solid-modelled wing): split it into the known pod shell
    (292.7 cm3 solid = 363 g at Y 312) and the wing (8 x 250 segments = 1333 g, centroid 42 % chord)."""
    out = []
    NOT_PLA = ("battery_", "camera_", "fc_", "esc_", "clamp_", "leg_FR", "leg_RR", "leg_FL", "leg_RL")   # placeholders of bought parts (counted in ITEMS)
    for b in bodies:
        if not b.get("printed") or b["name"].startswith(NOT_PLA): continue
        if b["name"] == "pod_wing_v5":
            out.append(dict(name="pod wall 5 mm (Ø100 x 900; skins 0.8 x2 + 5 % core; 1.5 kg if printed solid)", g=535.0, y=312.0, z=0.0, solid_cm3=1220.0))
            out.append(dict(name="wing 8 segments (skin 0.8 + 5 %)", g=1333.0, y=419.0, z=33.0, solid_cm3=6656.6))
            continue
        v, a = b["vol_cm3"] * 1000, b["area_cm2"] * 100          # mm3, mm2
        skin = min(a * SKIN, v); core = max(v - skin, 0.0)
        m = PLA * (skin + INFILL * core) + 4.0
        if TAIL_LW and b["name"].split("_")[0] in ("hstab", "fin", "elevator", "rudder"): m *= 0.5   # LW-PLA tail surfaces (servo pods stay PLA)
        out.append(dict(name=b["name"], g=m, y=b["cy"], z=b["cz"], solid_cm3=b["vol_cm3"]))
    return out

def main():
    data = json.loads((ROOT / "outputs" / "fusion" / "v50_bodies.json").read_text(encoding="utf-8"))
    parts = printed(data["bodies"])
    rows = [(p["name"], p["g"], p["y"], p["z"]) for p in parts] + ITEMS
    M = sum(r[1] for r in rows); Y = sum(r[1] * r[2] for r in rows) / M; Z = sum(r[1] * r[3] for r in rows) / M
    pla = sum(p["g"] for p in parts)
    print("printed PLA %.0f g in %d bodies | non-printed %.0f g | total %.0f g" % (pla, len(parts), sum(i[1] for i in ITEMS), M))
    print("CG: Y %.1f mm (design 391, wing LE 335 -> %.1f %% chord), z %.1f" % (Y, 100 * (Y - 335) / 200, Z))
    # what battery position brings the CG back to 391?
    mb, yb = ITEMS[0][1], ITEMS[0][2]
    y_need = yb + (391.0 - Y) * M / mb
    print("battery centre needed for CG 391: Y %.0f (now %.0f) -> battery %s" % (y_need, yb, "moves %+.0f mm" % (y_need - yb)))
    for p in sorted(parts, key=lambda p: -p["g"])[:12]:
        print("  %-26s %6.0f g  Y %6.0f" % (p["name"], p["g"], p["y"]))
    (ROOT / "outputs" / "fusion" / "mass_cg_v51.json").write_text(json.dumps(dict(total_g=M, pla_g=pla, cg_y=Y, cg_z=Z, battery_y_for_391=y_need,
        printed=parts, items=ITEMS), indent=1, ensure_ascii=False), encoding="utf-8")

if __name__ == "__main__":
    main()
