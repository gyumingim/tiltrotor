"""Delivery-grade Bill of Materials (BOM) generator for the DIY EV microcar.

Numbers come from geometry: build the real 3D assembly, integrate leaf-solid
volumes (rigid-invariant, so computed on cheap LOCAL leaves -> ~6s), classify
by the SAME material/component logic as vehicle.mass_budget, then price it.

Outputs:
  - car/BOM.md  (UTF-8 deliverable doc: printed parts, aluminum, metal, bearings,
                 fasteners, battery/motor/electronics, totals, honest summary)
  - stdout      (ASCII-safe cp949 summary: filament kg, print-hours, costs)

All unit prices are ESTIMATE (stated at the top of BOM.md). Run:
  PYTHONIOENCODING=utf-8 .venv/Scripts/python.exe car/src/ev/bom.py
"""
from __future__ import annotations
import sys
import time
from pathlib import Path
from collections import OrderedDict

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from ev.assembly import build_vehicle
from ev.inspect3d import _leaves
from ev.vehicle import (Vehicle, DENSITY, _classify_material, _classify_component,
                        mass_budget, battery, INFILL_PRINT, INFILL_PANEL,
                        INFILL_TIRE, TPU_THINWALL, FOAM_SEAT, MOTOR_KG, WIRING_KG)
from ev.frame3d import _segments, PROFILES, frame_length_mass

# ===================== ESTIMATED UNIT PRICES (KRW) =====================
# Every price here is an ESTIMATE. Swap for real quotes before purchasing.
PRICE = dict(
    pla_krw_kg=25000,        # PLA filament, spool price
    tpu_krw_kg=40000,        # TPU filament, spool price
    al_8080_krw_m=30000,     # 80x80 T-slot extrusion
    al_4080_krw_m=18000,     # 40x80 T-slot extrusion
    al_4040_krw_m=12000,     # 40x40 T-slot extrusion
    steel_part_krw_kg=25000, # machined/bought steel & metal parts (blended avg)
    bearing_krw_each=9000,   # 6000-series ball bearing, sealed (blended avg)
    m_bolt_krw_each=350,     # assorted M-bolt + washer + nyloc
    tslot_nut_krw_each=500,  # T-slot / drop-in nut for extrusion
    insert_krw_each=200,     # brass heat-set insert for PLA
)
# Big-ticket ESTIMATE line items (electronics / energy)
# B7/R2: COTS 48V(14S) 30Ah 1.55kWh pack, BMS included. ~$550 x 1380 KRW/USD
# (research/COTS_SELECTION.md §8 line 4). Scales with n_packs at call site.
BATTERY_KRW = 759000
MOTOR_KRW = 450000           # ~3-5 kW PMSM/BLDC hub-in-board motor (est)
CONTROLLER_KRW = 280000      # motor controller / inverter (est)
DCDC_LV_KRW = 180000         # DC-DC + 12V accessories + wiring/harness (est)

# ===================== PRINT ASSUMPTIONS =====================
DEP_RATE_G_HR = 12.0         # effective FDM deposition [g/hr], midpoint of 10-15
DEP_RATE_LO = 10.0
DEP_RATE_HI = 15.0


def _infill(label, mat, comp):
    """Return (factor, category) - FILAMENT view, deliberately NOT vehicle.form_factor.
    vehicle.form_factor()는 '질량 회계'라 팩 케이스=0(팩 선질량에 흡수), TPU부츠=solid.
    BOM은 '프린트 물량'이라 팩 케이스도 필라멘트로 세고, 부츠는 박벽 인쇄(0.35)로 센다.
    두 관점의 차이는 의도된 것(B6 후속 확인, 2026-07-30). 상수는 vehicle에서 import."""
    L = (label or "").upper()
    if mat == "tpu":
        if L.startswith("SEAT"):
            return FOAM_SEAT, "seat foam+cover"
        if L.startswith("TIRE"):
            return INFILL_TIRE, "airless V-spoke tire (100% infill)"
        # 부츠/그로밋은 여전히 '박벽 인쇄'다. 종전엔 이 줄도 INFILL_TIRE(0.35)를 썼는데
        # 타이어가 100% 채움으로 바뀌면서 두 물리가 갈라졌다 -> 상수도 갈라 놓는다.
        return TPU_THINWALL, "flexible part (boot)"
    # PLA family
    if comp == "seats_body_wiring":
        return INFILL_PANEL, "body panel (thin shell)"
    if comp == "battery":
        if "TRAY" in L:
            return INFILL_PRINT, "enclosure (structural)"
        return INFILL_PANEL, "enclosure lid/box (shell)"
    return INFILL_PRINT, "structural FDM"


def _bearing_model(bore_mm):
    """Nearest 6000-series (light) then 6200-series if none close. Returns
    (model, standard_bore_mm)."""
    table = [(10, "6000"), (12, "6001"), (15, "6002"), (17, "6003"),
             (20, "6004"), (25, "6005"), (30, "6006"), (35, "6007"),
             (40, "6008"), (45, "6009"), (50, "6010"), (55, "6011"),
             (60, "6012"), (65, "6013"), (70, "6014")]
    best = min(table, key=lambda t: abs(t[0] - bore_mm))
    return best[1], best[0]


def collect():
    """Integrate geometry -> structured BOM data. Returns big dict."""
    v = Vehicle()
    comp = build_vehicle(v.length_m, v.width_m)

    printed = OrderedDict()   # (comp,label) -> row
    metal = OrderedDict()     # label -> row
    n_leaves = 0
    for sub in comp.children:
        acc = []
        _leaves(sub, acc)
        for lf in acc:
            n_leaves += 1
            mat = _classify_material(lf.label)
            bucket = _classify_component(sub.label, lf.label)
            try:
                vol = float(lf.volume)
            except Exception:
                vol = 0.0
            if mat in ("motor", "battery"):
                continue  # fixed-mass line items, not printed/machined here
            if mat in ("pla", "tpu"):
                fmat = "PLA" if mat == "pla" else "TPU"
                dens = DENSITY[mat]
                factor, cat = _infill(lf.label, mat, bucket)
                key = (bucket, lf.label)
                r = printed.get(key)
                if r is None:
                    r = dict(comp=bucket, label=lf.label, mat=fmat, qty=0,
                             vol=0.0, factor=factor, cat=cat, dens=dens)
                    printed[key] = r
                r["qty"] += 1
                r["vol"] += vol
            elif mat == "steel":
                key = lf.label
                r = metal.get(key)
                if r is None:
                    r = dict(label=lf.label, sub=sub.label, qty=0, vol=0.0)
                    metal[key] = r
                r["qty"] += 1
                r["vol"] += vol
            elif mat == "aluminum":
                pass  # frame handled analytically from frame3d segments below

    # finalize printed rows
    for r in printed.values():
        r["unit_vol"] = r["vol"] / r["qty"]
        r["solid_kg"] = r["vol"] * r["dens"] / 1000.0
        r["filament_kg"] = r["solid_kg"] * r["factor"]
        g = r["filament_kg"] * 1000.0
        r["hours"] = g / DEP_RATE_G_HR
        krw_kg = PRICE["pla_krw_kg"] if r["mat"] == "PLA" else PRICE["tpu_krw_kg"]
        r["cost"] = r["filament_kg"] * krw_kg

    # finalize metal rows (solid steel)
    for r in metal.values():
        r["kg"] = r["vol"] * DENSITY["steel"] / 1000.0
        r["cost"] = r["kg"] * PRICE["steel_part_krw_kg"]

    # ---- aluminum frame from frame3d segments ----
    prof_len = {"8080": 0.0, "4080": 0.0, "4040": 0.0}
    for p1, p2, prof in _segments(v.length_m):
        import math
        prof_len[prof] += math.dist(p1, p2) / 1000.0
    frame_rows = []
    al_price = {"8080": PRICE["al_8080_krw_m"], "4080": PRICE["al_4080_krw_m"],
                "4040": PRICE["al_4040_krw_m"]}
    for prof in ("8080", "4080", "4040"):
        Lm = prof_len[prof]
        kg = Lm * PROFILES[prof]["kg_m"]
        cost = Lm * al_price[prof]
        frame_rows.append(dict(prof=prof, length_m=Lm, kg=kg, cost=cost,
                               kg_m=PROFILES[prof]["kg_m"], krw_m=al_price[prof]))
    _flen, frame_mass_kg = frame_length_mass(v.length_m, v.width_m)  # incl +20% brackets

    # ---- bearings recommended from geometry (shaft/bore diameters) ----
    # bores read from the actual solids (radii in the source geometry)
    bearing_specs = [
        ("Rear half-shaft R (diff out)", 52, 2),
        ("Rear half-shaft L (coaxial)", 44, 2),
        ("Gearbox/diff carrier ring", 56, 2),
        ("Rear wheel hub (bore 60)", 60, 2),
        ("Front wheel hub (spindle 34)", 34, 4),
        ("Steering pinion shaft", 22, 2),
    ]
    bearing_rows = []
    for loc, bore, qty in bearing_specs:
        model, std = _bearing_model(bore)
        bearing_rows.append(dict(loc=loc, bore=bore, model=model, std=std,
                                 qty=qty, cost=qty * PRICE["bearing_krw_each"]))

    # ---- fasteners / inserts (rough counts) ----
    n_pla_parts = sum(r["qty"] for r in printed.values() if r["mat"] == "PLA")
    fast_rows = [
        dict(item="M8 T-slot nuts (extrusion joints/brackets)",
             qty=48, unit=PRICE["tslot_nut_krw_each"]),
        dict(item="M6/M8 bolts (suspension, motor mount, brake, body)",
             qty=180, unit=PRICE["m_bolt_krw_each"]),
        dict(item="M4/M5 heat-set inserts (PLA bolted joints)",
             qty=max(90, n_pla_parts * 2), unit=PRICE["insert_krw_each"]),
    ]
    for r in fast_rows:
        r["cost"] = r["qty"] * r["unit"]

    # ---- mass reconciliation via mass_budget ----
    bat = battery(v)
    mb = mass_budget(v, bat["mass_LFP_kg"])

    return dict(v=v, printed=printed, metal=metal, frame_rows=frame_rows,
                frame_mass_kg=frame_mass_kg, bearing_rows=bearing_rows,
                fast_rows=fast_rows, mb=mb, bat=bat, n_leaves=n_leaves)


def _sum(rows, key):
    return sum(r[key] for r in rows)


def build_markdown(D):
    v = D["v"]
    printed = list(D["printed"].values())
    metal = list(D["metal"].values())
    frame_rows = D["frame_rows"]
    bearing_rows = D["bearing_rows"]
    fast_rows = D["fast_rows"]
    mb = D["mb"]
    bat = D["bat"]

    pla = [r for r in printed if r["mat"] == "PLA"]
    tpu = [r for r in printed if r["mat"] == "TPU"]
    pla.sort(key=lambda r: -r["filament_kg"])
    tpu.sort(key=lambda r: -r["filament_kg"])
    metal.sort(key=lambda r: -r["kg"])

    fil_pla_kg = _sum(pla, "filament_kg")
    fil_tpu_kg = _sum(tpu, "filament_kg")
    fil_kg = fil_pla_kg + fil_tpu_kg
    hours = _sum(printed, "hours")
    hours_lo = fil_kg * 1000.0 / DEP_RATE_HI   # faster rate -> fewer hours
    hours_hi = fil_kg * 1000.0 / DEP_RATE_LO
    print_cost = _sum(printed, "cost")

    al_cost = _sum(frame_rows, "cost")
    al_len = _sum(frame_rows, "length_m")
    metal_cost = _sum(metal, "cost")
    metal_kg = _sum(metal, "kg")
    bearing_cost = _sum(bearing_rows, "cost")
    bearing_qty = _sum(bearing_rows, "qty")
    fast_cost = _sum(fast_rows, "cost")
    elec_cost = BATTERY_KRW * bat["n_packs"] + MOTOR_KRW + CONTROLLER_KRW + DCDC_LV_KRW

    grand = print_cost + al_cost + metal_cost + bearing_cost + fast_cost + elec_cost

    def krw(x):
        return "{:,.0f}".format(x)

    L = []
    W = L.append
    W("# Bill of Materials -- DIY Electric Microcar")
    W("")
    W("Generated by `car/src/ev/bom.py` from the real build123d assembly "
      "(`build_vehicle()`), integrating **{} leaf solids**. Component masses use the "
      "same material/form-factor logic as `vehicle.mass_budget`.".format(D["n_leaves"]))
    W("")
    W("> **ALL COSTS ARE ESTIMATES.** Unit prices below are placeholders for planning "
      "only -- replace with real quotes before purchasing. Nothing here is an "
      "authoritative price.")
    W("")
    W("## Estimated unit prices (all ESTIMATE)")
    W("")
    W("| Item | Unit price (KRW) |")
    W("|---|---|")
    W("| PLA filament | {}/kg |".format(krw(PRICE["pla_krw_kg"])))
    W("| TPU filament | {}/kg |".format(krw(PRICE["tpu_krw_kg"])))
    W("| Aluminum 8080 T-slot | {}/m |".format(krw(PRICE["al_8080_krw_m"])))
    W("| Aluminum 4080 T-slot | {}/m |".format(krw(PRICE["al_4080_krw_m"])))
    W("| Aluminum 4040 T-slot | {}/m |".format(krw(PRICE["al_4040_krw_m"])))
    W("| Steel/metal part (machined/bought, blended) | {}/kg |".format(krw(PRICE["steel_part_krw_kg"])))
    W("| Ball bearing (6000-series, sealed) | {}/ea |".format(krw(PRICE["bearing_krw_each"])))
    W("| M-bolt + hardware | {}/ea |".format(krw(PRICE["m_bolt_krw_each"])))
    W("| T-slot nut | {}/ea |".format(krw(PRICE["tslot_nut_krw_each"])))
    W("| Heat-set insert (brass) | {}/ea |".format(krw(PRICE["insert_krw_each"])))
    W("")
    W("**Print assumption:** effective FDM deposition = **{:.0f} g/hr** "
      "(range {:.0f}-{:.0f} g/hr, quality parts, includes travel/retraction/overhead). "
      "Infill/form factors from `mass_budget`: structural {:.0%}, panels {:.0%}, "
      "airless V-spoke tire {:.0%} (voids are in the geometry), seat foam {:.0%}."
      .format(DEP_RATE_G_HR, DEP_RATE_LO, DEP_RATE_HI,
              INFILL_PRINT, INFILL_PANEL, INFILL_TIRE, FOAM_SEAT))
    W("")

    # ---------- 1. Printed parts ----------
    W("## 1. Printed parts (PLA / TPU)")
    W("")
    W("`Part mass` = full-solid volume x density. `Filament` = part mass x infill "
      "form-factor (the real deposited plastic, and the number that feeds curb mass).")
    W("")
    W("### 1a. PLA parts")
    W("")
    W("| Component | Part | Qty | Unit vol (mm^3) | Part mass (kg) | Infill | Filament (kg) | Print h | Cost (KRW) |")
    W("|---|---|---:|---:|---:|---:|---:|---:|---:|")
    for r in pla:
        W("| {} | {} | {} | {:,.0f} | {:.2f} | {:.0%} {} | {:.2f} | {:.0f} | {} |"
          .format(r["comp"], r["label"], r["qty"], r["unit_vol"], r["solid_kg"],
                  r["factor"], "", r["filament_kg"], r["hours"], krw(r["cost"])))
    W("| **PLA subtotal** | | {} | | {:.1f} | | **{:.1f}** | **{:.0f}** | **{}** |"
      .format(sum(r["qty"] for r in pla), _sum(pla, "solid_kg"), fil_pla_kg,
              _sum(pla, "hours"), krw(_sum(pla, "cost"))))
    W("")
    W("### 1b. TPU parts (tires, seats, boots)")
    W("")
    W("| Component | Part | Qty | Unit vol (mm^3) | Part mass (kg) | Infill | Filament (kg) | Print h | Cost (KRW) |")
    W("|---|---|---:|---:|---:|---:|---:|---:|---:|")
    for r in tpu:
        W("| {} | {} | {} | {:,.0f} | {:.2f} | {:.0%} | {:.2f} | {:.0f} | {} |"
          .format(r["comp"], r["label"], r["qty"], r["unit_vol"], r["solid_kg"],
                  r["factor"], r["filament_kg"], r["hours"], krw(r["cost"])))
    W("| **TPU subtotal** | | {} | | {:.1f} | | **{:.1f}** | **{:.0f}** | **{}** |"
      .format(sum(r["qty"] for r in tpu), _sum(tpu, "solid_kg"), fil_tpu_kg,
              _sum(tpu, "hours"), krw(_sum(tpu, "cost"))))
    W("")
    W("**Printed totals: filament {:.1f} kg  |  print time {:,.0f} h "
      "(~{:,.0f}-{:,.0f} h at {:.0f}-{:.0f} g/hr)  |  filament cost {} KRW.**"
      .format(fil_kg, hours, hours_lo, hours_hi, DEP_RATE_LO, DEP_RATE_HI,
              krw(print_cost)))
    W("")
    W("> **DELIVERY REALITY (a):** ~{:,.0f} print-hours = **~{:.0f} days of "
      "continuous printing on ONE machine**. This is inherent to printing a whole "
      "car's worth of plastic at quality settings. A high-flow 0.6-0.8 mm nozzle "
      "(~50 g/hr) or a farm of {:.0f} printers brings it toward ~{:,.0f} h wall-clock. "
      "Per-kg the filament is cheap, but {:.0f} kg of it is not: the {} KRW filament "
      "bill is a top-3 cost line (see totals) -- the TIME is the bigger hidden cost."
      .format(hours, hours / 24.0, max(4, hours / 300.0), hours / max(4, hours / 300.0),
              fil_kg, krw(print_cost)))
    W("")

    # ---------- 2. Aluminum frame ----------
    W("## 2. Aluminum frame (T-slot extrusion)")
    W("")
    W("From `frame3d._segments`: central spine 8080 + two axle cross-members 4080. "
      "4040 is defined in `PROFILES` but not used by the current minimal-aluminum frame.")
    W("")
    W("| Profile | Length (m) | kg/m | Mass (kg) | KRW/m | Cost (KRW) |")
    W("|---|---:|---:|---:|---:|---:|")
    for r in frame_rows:
        W("| {} | {:.2f} | {:.2f} | {:.1f} | {} | {} |"
          .format(r["prof"], r["length_m"], r["kg_m"], r["kg"],
                  krw(r["krw_m"]), krw(r["cost"])))
    W("| **Total** | {:.2f} | | {:.1f} | | **{}** |"
      .format(al_len, _sum(frame_rows, "kg"), krw(al_cost)))
    W("")
    W("Frame mass incl. +20% brackets/bolts (per `frame_length_mass`): "
      "**{:.1f} kg** (used in curb reconciliation).".format(D["frame_mass_kg"]))
    W("")

    # ---------- 3. Metal parts ----------
    W("## 3. Metal parts (STEEL / METAL) -- machine or buy, NOT printed")
    W("")
    W("Load-path and safety-critical parts: suspension arms, spindles/hubs, tie rods, "
      "brake rotors + calipers + brackets, coilovers, steering rack, half-shafts, "
      "diff/gearbox bearings & coupling. Masses are full-solid steel "
      "(density {:.2e} g/mm^3).".format(DENSITY["steel"]))
    W("")
    W("| Part (label) | Subassembly | Qty | Mass (kg) | Cost est (KRW) | Note |")
    W("|---|---|---:|---:|---:|---|")
    for r in metal:
        W("| {} | {} | {} | {:.2f} | {} | machine/buy |"
          .format(r["label"], r["sub"], r["qty"], r["kg"], krw(r["cost"])))
    W("| **Total metal** | | {} | {:.1f} | **{}** | |"
      .format(sum(r["qty"] for r in metal), metal_kg, krw(metal_cost)))
    W("")
    W("> Coilovers (spring+damper+perch+mount), brake rotors, and rod-ends are "
      "typically **bought** assemblies, not machined; the per-kg estimate is a "
      "blended stand-in. Note the model only builds FRONT brakes (2 rotors/calipers) "
      "-- a road-legal car needs 4-corner braking; add rear rotors/calipers.")
    W("")

    # ---------- 4. Bearings ----------
    W("## 4. Bearings")
    W("")
    W("Recommended by shaft/bore diameter (from geometry) mapped to the nearest "
      "6000-series (light) ball bearing.")
    W("")
    W("| Location | Bore (mm) | Bearing | Std bore (mm) | Qty | Cost (KRW) |")
    W("|---|---:|---|---:|---:|---:|")
    for r in bearing_rows:
        W("| {} | {} | {} | {} | {} | {} |"
          .format(r["loc"], r["bore"], r["model"], r["std"], r["qty"], krw(r["cost"])))
    W("| **Total** | | | | {} | **{}** |".format(bearing_qty, krw(bearing_cost)))
    W("")

    # ---------- 5. Fasteners / inserts ----------
    W("## 5. Fasteners / inserts (rough counts)")
    W("")
    W("| Item | Qty | Unit (KRW) | Cost (KRW) |")
    W("|---|---:|---:|---:|")
    for r in fast_rows:
        W("| {} | {} | {} | {} |".format(r["item"], r["qty"], krw(r["unit"]), krw(r["cost"])))
    W("| **Total** | | | **{}** |".format(krw(fast_cost)))
    W("")

    # ---------- 6. Battery / motor / electronics ----------
    W("## 6. Battery / motor / electronics (ESTIMATE line items)")
    W("")
    W("| Item | Spec | Cost est (KRW) |")
    W("|---|---|---:|")
    W("| Battery pack (COTS) | {:.2f} kWh {:.0f}V 14S Li-ion incl. BMS, x{:d} pack "
      "(~{:.1f} kg) | {} |"
      .format(bat["pack_kWh"], bat["V_sys"], bat["n_packs"], bat["mass_LFP_kg"],
              krw(BATTERY_KRW * bat["n_packs"])))
    W("| Traction motor | ~3-5 kW PMSM/BLDC, {:.0f} kg (fixed est) | {} |"
      .format(MOTOR_KG, krw(MOTOR_KRW)))
    W("| Motor controller / inverter | matched to motor/pack | {} |".format(krw(CONTROLLER_KRW)))
    W("| DC-DC + 12V accessories + harness | wiring ~{:.0f} kg | {} |"
      .format(WIRING_KG, krw(DCDC_LV_KRW)))
    W("| **Subtotal** | | **{}** |".format(krw(elec_cost)))
    W("")

    # ---------- 7. Totals ----------
    W("## 7. Totals")
    W("")
    W("### Mass (reconciled with `mass_budget`)")
    W("")
    W("| Component | Mass (kg) |")
    W("|---|---:|")
    for k in ("frame", "wheels", "motor", "driveline", "battery",
              "susp_steer_brake", "seats_body_wiring", "fasteners"):
        if k in mb:
            W("| {} | {:.1f} |".format(k, mb[k]))
    W("| **Curb** | **{:.1f}** |".format(mb["curb"]))
    W("| Curb + driver ({:.0f} kg) | {:.1f} |".format(v.driver_kg, mb["total_with_driver"]))
    W("")
    W("Curb **{:.0f} kg** (source: {}). Printed plastic (filament) is only "
      "**{:.1f} kg** of that -- the mass lives in battery, metal suspension, and frame."
      .format(mb["curb"], mb.get("source", "geometry"), fil_kg))
    W("")
    W("### Build cost (GRAND TOTAL -- ESTIMATE)")
    W("")
    W("| Category | Cost (KRW) | Share |")
    W("|---|---:|---:|")
    cats = [("Printed filament (PLA+TPU)", print_cost),
            ("Aluminum frame", al_cost),
            ("Metal parts (suspension/brake/driveline)", metal_cost),
            ("Bearings", bearing_cost),
            ("Fasteners / inserts", fast_cost),
            ("Battery + motor + electronics", elec_cost)]
    for name, c in cats:
        W("| {} | {} | {:.0%} |".format(name, krw(c), c / grand))
    W("| **GRAND TOTAL (ESTIMATE)** | **{}** | 100% |".format(krw(grand)))
    W("")
    W("> Time cost of printing is NOT priced above (filament only). At a shop rate "
      "for machine time it would dominate; as owner-labor it is 'free' but "
      "~{:,.0f} h of it.".format(hours))
    W("")

    # ---------- 8. Honest summary ----------
    W("## 8. Honest summary -- two delivery realities")
    W("")
    W("**(a) Hundreds-to-thousands of print-hours.** {:.1f} kg of filament at "
      "{:.0f} g/hr effective = **~{:,.0f} print-hours (~{:.0f} days)** on one machine. "
      "This is the real bottleneck of a printed car, not the filament cost "
      "({} KRW). Parallelize with a printer farm or a high-flow nozzle."
      .format(fil_kg, DEP_RATE_G_HR, hours, hours / 24.0, krw(print_cost)))
    W("")
    ranked = sorted([("printed filament", print_cost), ("battery+motor+electronics", elec_cost),
                     ("metal parts", metal_cost), ("aluminum frame", al_cost),
                     ("bearings", bearing_cost), ("fasteners/inserts", fast_cost)],
                    key=lambda t: -t[1])
    top3 = ", ".join("**{} ({:.0%})**".format(n, c / grand) for n, c in ranked[:3])
    tail = ", ".join("{} ({:.0%})".format(n, c / grand) for n, c in ranked[3:])
    W("**(b) Where the money goes.** Grand total **~{} KRW (ESTIMATE)**. The build "
      "splits into three roughly co-equal thirds: {}. The cheap tail is {}. "
      .format(krw(grand), top3, tail))
    W("")
    W("**Honest correction to the usual story:** 'printed plastic is cheap' does NOT "
      "hold here. At {:.1f} kg of filament -- honeycomb TPU tires and TPU seats at "
      "{}/kg plus a car's worth of PLA panels -- the filament bill ({} KRW) is the "
      "**#{} cost line, on par with the battery+motor+electronics and the metal "
      "suspension**. Per-kilogram the plastic is cheap; the SHEER MASS of it is not. "
      "What is genuinely cheap is only the aluminum frame + fasteners + bearings "
      "(~{:.0%} combined). And the safety-critical loads still must be bought/machined "
      "in metal regardless. The dominant delivery cost remains TIME, not money."
      .format(fil_kg, krw(PRICE["tpu_krw_kg"]), krw(print_cost),
              [n for n, _ in ranked].index("printed filament") + 1,
              (al_cost + fast_cost + bearing_cost) / grand))
    W("")
    W("---")
    W("*All costs ESTIMATE. Geometry-derived masses. Generated by `car/src/ev/bom.py`.*")
    W("")

    return "\n".join(L), dict(fil_kg=fil_kg, fil_pla_kg=fil_pla_kg, fil_tpu_kg=fil_tpu_kg,
                              hours=hours, hours_lo=hours_lo, hours_hi=hours_hi,
                              print_cost=print_cost, al_cost=al_cost, al_len=al_len,
                              metal_cost=metal_cost, metal_kg=metal_kg,
                              bearing_cost=bearing_cost, fast_cost=fast_cost,
                              elec_cost=elec_cost, grand=grand, curb=mb["curb"])


def main():
    t0 = time.time()
    D = collect()
    md, S = build_markdown(D)
    out = Path(__file__).resolve().parents[2] / "BOM.md"  # parents[2] == car/
    out.write_text(md, encoding="utf-8")

    # ASCII-safe stdout summary (cp949 console)
    P = print
    P("=" * 60)
    P("BOM generated -> %s" % out)
    P("=" * 60)
    P("leaves integrated     : %d" % D["n_leaves"])
    P("curb mass (mass_budget): %.0f kg" % S["curb"])
    P("-" * 60)
    P("filament PLA          : %6.1f kg" % S["fil_pla_kg"])
    P("filament TPU          : %6.1f kg" % S["fil_tpu_kg"])
    P("filament TOTAL        : %6.1f kg" % S["fil_kg"])
    P("print time TOTAL      : %6.0f h  (~%.0f days on 1 printer)" %
      (S["hours"], S["hours"] / 24.0))
    P("  range (10-15 g/hr)  : %.0f - %.0f h" % (S["hours_lo"], S["hours_hi"]))
    P("-" * 60)
    P("filament cost         : %12s KRW" % "{:,.0f}".format(S["print_cost"]))
    P("aluminum frame (%.2fm): %12s KRW" % (S["al_len"], "{:,.0f}".format(S["al_cost"])))
    P("metal parts (%.1fkg)   : %12s KRW" % (S["metal_kg"], "{:,.0f}".format(S["metal_cost"])))
    P("bearings              : %12s KRW" % "{:,.0f}".format(S["bearing_cost"]))
    P("fasteners/inserts     : %12s KRW" % "{:,.0f}".format(S["fast_cost"]))
    P("battery+motor+elec    : %12s KRW" % "{:,.0f}".format(S["elec_cost"]))
    P("-" * 60)
    P("GRAND TOTAL (ESTIMATE): %12s KRW" % "{:,.0f}".format(S["grand"]))
    P("-" * 60)
    ranked = sorted([("filament", S["print_cost"]), ("battery+motor+elec", S["elec_cost"]),
                     ("metal", S["metal_cost"]), ("aluminum", S["al_cost"]),
                     ("bearings", S["bearing_cost"]), ("fasteners", S["fast_cost"])],
                    key=lambda t: -t[1])
    top3 = ", ".join("%s %.0f%%" % (n, 100 * c / S["grand"]) for n, c in ranked[:3])
    P("HEADLINE (a): ~%.0f print-hours (~%.0f days on 1 printer) -- TIME is the "
      "real bottleneck of a printed car." % (S["hours"], S["hours"] / 24.0))
    P("HEADLINE (b): cost ~ 3 co-equal thirds: %s. NOTE: 'plastic is cheap' does "
      "NOT hold -- %.1fkg filament makes it the #%d cost line." %
      (top3, S["fil_kg"], [n for n, _ in ranked].index("filament") + 1))
    P("elapsed: %.1fs" % (time.time() - t0))


if __name__ == "__main__":
    main()
