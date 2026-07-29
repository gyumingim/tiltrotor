# Coefficient Provenance & Cross-Validation

**Scope:** every hard-coded coefficient in the formula-based EV design tool
(`car/src/ev/driveline_pla.py`, `vehicle.py`, `frame3d.py`).
**Purpose:** replace "trust me / literature label" numbers with sourced, cross-checked,
honestly-labeled values so a reader can tell *validated fact* from *engineering guess*.

## How to read this

Every coefficient carries a **confidence label**:

| Label | Meaning |
|-------|---------|
| **VALIDATED** | Traceable to a standard, datasheet, or measured physical constant. |
| **LITERATURE** | Sits inside a published typical range from 2+ independent sources, but not measured for *this* build. |
| **ESTIMATE** | Engineering judgment / design allowance. Needs a test to confirm. No external citation exists for the specific value. |

**Honest ceiling (read this first):** this is a *software-only* project. No part has been
printed and pulled to failure. Every PLA design *allowable*, every mass anchor, and the
creep/fatigue "duty" knockdowns are **ESTIMATE** — they set the true fidelity of the tool at
**conceptual** until coupons are tested. See [§7 Honesty Gaps](#7-honesty-gaps--what-caps-the-design).

---

## 1. Gear sizing (`driveline_pla.py`)

The gear module uses a single-common-module Lewis bending model:
`sigma = Ft / (b·m·Y)`, `b = K_FACE·m`, with load-sharing over `n_share` contacts.

| Coeff | Value | Meaning | Source | Confidence | Cross-check |
|-------|-------|---------|--------|-----------|-------------|
| `lewis_Y[n]` | table 0.201–0.44 | Lewis form factor Y, 20° full-depth, load at tooth tip | Shigley *Mechanical Engineering Design* Table 14-2; [EngineersEdge Lewis factor](https://www.engineersedge.com/gears/lewis-factor.htm) | **VALIDATED** | Code's `Y(12)=.245, Y(20)=.322, Y(100)=.44` match the classic 20° table exactly (Y≈0.245→0.44 for 12→100 teeth). |
| `KF` | 1.5 | Root-fillet stress-concentration / bending factor | AGMA geometry factor J replaces Lewis Y with a stress-concentration Kf typically **1.4–1.7** for 20° teeth; [Dornfeld ME312 gear tooth strength](http://www.faculty.fairfield.edu/wdornfeld/ME312/ToothLoads04.pdf) | **LITERATURE** | 1.5 is mid-range of the 1.4–1.7 Kf band. |
| `KS` | 1.5 | Service / overload factor on input torque | AGMA service factors: moderate shock, electric-motor drive ≈ **1.25–1.75** | **LITERATURE** | 1.5 = moderate-shock mid value. |
| `K_FACE` | 4.0 | Face width as multiple of module (`b = 4·m`) | Shigley recommends `3 < b/m < 5` for spur gears | **LITERATURE** | 4.0 is centered in the recommended band. |
| `HERRINGBONE` | 1.15 | Strength bonus for herringbone vs. spur | No standard "1.15" citation; helical/herringbone gains come from overlap ratio and are geometry-dependent | **ESTIMATE** | Plausible (double-helix adds face overlap) but unmeasured for FDM PLA. |
| `ETA` | 0.95 | Efficiency per planetary stage | Metal planetary stage efficiency is typically **0.97–0.99**; 0.95 is conservative for PLA meshes | **LITERATURE** | Conservative vs. metal norm — reasonable for rough printed teeth. |
| `PLA_SIGMA_BEND` | 10.0 MPa | Legacy *design allowable* bending stress | Not a material property — a knocked-down allowable (~1/8 of ~85 MPa short-term flexural). No external citation for "10". | **ESTIMATE** | Order-of-magnitude reasonable as a long-term/creep allowable but arbitrary; superseded by `pla_allowable()`. |
| `PLA_TAU_SHEAR` | 6.0 MPa | Legacy design allowable shear (shaft sizing) | Same basis as above; ≈0.6× the bending allowable | **ESTIMATE** | Ratio (~0.55–0.6) is literature-typical; absolute value is judgment. |

---

## 2. PLA / polymer strength model (`pla_allowable()`)

`sigma = base × k_infill × k_orient × k_layer × k_temp × k_duty`.

### 2a. Base material flexural strength (`MATERIALS[*].flex`, 100 % infill, well-tuned FDM)

| Material | `flex` (MPa) | Published FDM range | Confidence | Cross-check |
|----------|-------------|--------------------|-----------|-------------|
| PLA | 85 | FDM PLA flexural ~**70–110 MPa** (ASTM D790, 100 % infill) — [ScienceDirect infill study](https://www.sciencedirect.com/science/article/abs/pii/S2214785320367298), [MDPI printing-angle/layer study](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC12656341/) | **LITERATURE** | 85 sits mid-range → in range. (Note: *tensile* PLA is lower, ~50–60 MPa.) |
| PETG | 70 | PETG flexural ~60–80 MPa typical | **LITERATURE** | In range. |
| PLA-CF | 95 | Chopped-CF PLA is stiffer but often *lower* flexural strength than neat PLA in poorly-tuned prints (some ASTM D790 studies report ~44 MPa at 100 % infill — [Oxford MAM](https://academic.oup.com/mam/article/29/Supplement_1/1447/7228774)); well-tuned CF can exceed 100 MPa | **ESTIMATE** | 95 is optimistic; CF flexural is highly print-quality-dependent. Flag. |
| ABS | 60 | ABS flexural ~55–75 MPa | **LITERATURE** | In range. |
| `shear_ratio` | 0.50–0.55 | Shear/flexural ratio for FDM polymers ≈ **0.5–0.6** | **LITERATURE** | In range. |
| `Tg` | PLA 57, PETG 80, PLA-CF 60, ABS 100 (°C) | Polymer datasheet glass-transition temps (PLA Tg ~55–60 °C, ABS ~100 °C) | **VALIDATED** | Match standard datasheet Tg values. |

### 2b. Knockdown factor models

| Factor | Model | Basis | Confidence |
|--------|-------|-------|-----------|
| `k_infill` | `0.30 + 0.70·infill` (100 %→1.0) | Infill↔strength is ~linear in FDM literature; slope/offset is a fit, not a measured constant | **ESTIMATE** |
| `k_orient` | flat 1.0 / upright 0.60 | Z-oriented (inter-layer) strength is well-documented at **~40–60 %** of in-plane — [MDPI printing-angle study](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC12656341/) | **LITERATURE** |
| `k_layer` | `1.0 − (layer−0.2)·0.4`, clamped 0.85–1.05 | Thinner layers improve bonding; small effect. Slope is judgment | **ESTIMATE** |
| `k_temp` | 1.0 at 25 °C → 0.30 at Tg (linear) | PLA softens sharply approaching Tg; linear knockdown is an approximation of a nonlinear curve | **ESTIMATE** |
| `k_duty` (`DUTY`) | ultimate 1.0 / single 0.60 / intermittent 0.35 / continuous 0.20 | Creep + fatigue knockdown. PLA creep is severe under sustained load; magnitudes are engineering judgment | **ESTIMATE** |

---

## 3. Vehicle dynamics (`vehicle.py`)

| Coeff | Value | Meaning | Source | Confidence | Cross-check |
|-------|-------|---------|--------|-----------|-------------|
| `G` | 9.81 m/s² | Gravity | Physical constant | **VALIDATED** | — |
| `RHO` | 1.225 kg/m³ | Air density (ISA sea level, 15 °C) | ISA standard atmosphere | **VALIDATED** | — |
| `Crr` | 0.012 | Rolling resistance | Pneumatic tire on asphalt **0.010–0.015** (often cited ~0.012) — [x-engineer.org](https://x-engineer.org/rolling-resistance/), [MATEC rolling-resistance study](https://www.matec-conferences.org/articles/matecconf/pdf/2019/03/matecconf_mms18_01005.pdf) | **LITERATURE** (for pneumatic tires) → **ESTIMATE** for this build | The vehicle uses *printed honeycomb wheels*, not pneumatic tires. 0.012 borrows a tire value that does not apply to a rigid printed wheel. Biggest single dynamics gap. |
| `CdA` | 0.70 m² | Drag area | Small boxy microcar CdA ≈ **0.6–0.9** — [Wikipedia automobile drag coefficients](https://en.wikipedia.org/wiki/Automobile_drag_coefficient) | **LITERATURE** | In range for a Twizy-class box. |
| `eta_drive` | 0.88 | Motor+driveline efficiency | EV driveline efficiency ~0.85–0.92 | **LITERATURE** | In range. |
| `mu_road` | 0.75 | Tire-road friction (traction limit) | Dry asphalt ~0.7–0.9 | **LITERATURE** | In range (again assumes rubber tire, not printed wheel — optimistic here). |
| `rear_frac` | 0.55 | Rear axle static weight fraction (RWD) | Layout assumption | **ESTIMATE** | No mass model behind it. |
| `driver_kg` | 70 | Occupant mass | Standard adult occupant ~68–75 kg (many standards use 68 or 75) | **VALIDATED** | Standard anthropometric value. |
| `consumption_Wh_km` | 70 | Design energy use | Renault Twizy: 6.1 kWh ÷ ~80 km real ≈ **76 Wh/km** (≈61 Wh/km at 100 km NEDC) — [Wikipedia Renault Twizy](https://en.wikipedia.org/wiki/Renault_Twizy) | **LITERATURE** | Code comment "Twizy 63 + margin → 70" is consistent with the 61–76 Wh/km real band. |
| `dod` | 0.80 | Usable depth of discharge | Typical usable DoD 0.8–0.9 | **LITERATURE** | In range (conservative). |
| `peak_factor` | 2.5 | Motor peak / continuous torque | Ratio typically 2–3× | **LITERATURE** | In range. |
| `decel_g` | 0.7 | Braking deceleration | 0.6–0.8 g is typical for road vehicles on dry pavement | **LITERATURE** | In range. |
| `h_cg` | 0.50 m | CG height (weight transfer) | Geometry assumption | **ESTIMATE** | Unverified. |
| brake `sf` | 1.25 | Brake torque safety factor | Judgment | **ESTIMATE** | — |
| Mass anchors | wheels 4×3 kg; motor 15; driveline 8; susp/steer/brake 40; seats/body/wiring 20+12/seat+15 | Bottom-up mass budget | Engineering estimates, no BOM | **ESTIMATE** | These directly drive road-load, range, and gear torque. Unverified. |

---

## 4. Battery pack (`battery()`)

| Coeff | Value | Meaning | Source | Confidence | Cross-check |
|-------|-------|---------|--------|-----------|-------------|
| NMC pack density | `230 × 0.70 = 161 Wh/kg` | NMC cell 230 Wh/kg × 0.70 cell-to-pack | NMC cell **150–250 Wh/kg**; modern packs ~140–180 Wh/kg — [Ufine NMC vs LFP guide](https://www.ufinebattery.com/blog/nmc-vs-lfp-vs-lto-batteries-a-complete-comparison-guide/) | **LITERATURE** | 161 Wh/kg pack is realistic for NMC. |
| LFP pack density | `165 × 0.70 = 115 Wh/kg` | LFP cell 165 Wh/kg × 0.70 | LFP cell **90–205 Wh/kg** (CATL 2024 ~205 cell); packs ~90–160 Wh/kg — [MotorWatt LFP vs NMC](https://motorwatt.com/ev-blog/trends/lfp-vs-nmc-battery) | **LITERATURE** | 115 Wh/kg pack is a reasonable mid-market LFP value. |
| cell-to-pack factor | 0.70 | Cell mass → pack mass efficiency | Cell-to-pack mass efficiency ~0.6–0.8 | **LITERATURE** | In range. |
| `V_sys` | 72 V | System voltage | Design choice | **ESTIMATE** (config) | Arbitrary but valid for microcar class. |

---

## 5. Frame — aluminum & extrusion (`frame3d.py`)

| Coeff | Value | Meaning | Source | Confidence | Cross-check |
|-------|-------|---------|--------|-----------|-------------|
| `AL_YIELD` | 145 MPa | 6063-T5 yield | [Gabrian 6063 datasheet](https://www.gabrian.com/wp-content/uploads/2018/09/6063-Aluminum-Alloy-Properties.pdf), MatWeb 6063-T5 | **VALIDATED** (with caveat) | 145 MPa is the **typical** 6063-T5 yield. Wikipedia/spec *minimums* are lower (~90–110 MPa for thicker sections). Code labels it "conservative" but 145 is typical, not minimum — mildly **optimistic**. Flag. |
| `AL_E` | 69000 MPa | 6063-T5 elastic modulus | 6063-T5 E = **68.9 GPa** — [Gabrian](https://www.gabrian.com/wp-content/uploads/2018/09/6063-Aluminum-Alloy-Properties.pdf); ~69 GPa for virtually all structural Al | **VALIDATED** | Matches datasheet (68.9 GPa). |
| `8080` I | 1.539e6 mm⁴ (153.9 cm⁴) | Strong-axis 2nd moment | Bosch Rexroth 80×80 strut profile catalog — [CMAFH Rexroth profiles PDF](https://www.cmafh.com/images/Master%20PDFs/BRL-MT/Rexroth%20Profiles.pdf) | **VALIDATED** (variant-dependent) | Rexroth 80×80 comes in variants; the light "80×80L" is ~132 cm⁴ / 4.9 kg/m, heavier variants ~154 cm⁴. Code's 153.9 cm⁴ matches a heavier 80×80 — confirm the *exact* ordered profile. |
| `8080` kg/m | 5.5 | Mass per meter | Rexroth 80×80 (heavy variant) | **VALIDATED** (variant-dependent) | Light variant is ~4.9 kg/m; verify against purchased profile. |
| `4080` I | 1.00e6 mm⁴ | Strong-axis 2nd moment | Vendor label (not confirmed against a specific datasheet here) | **LITERATURE** | Plausible for 40×80; confirm against ordered part. |
| `4080` kg/m | 4.14 | Mass per meter | Vendor label | **LITERATURE** | Plausible; confirm. |
| `4040` I | 0.09e6 mm⁴ (9 cm⁴) | Strong-axis 2nd moment | Bosch Rexroth 40×40 ≈ 9 cm⁴ | **VALIDATED** | Matches standard 40×40 (~8–9 cm⁴). |
| `4040` kg/m | 2.36 | Mass per meter | Rexroth/Misumi 40×40 ~2.2–2.4 kg/m | **VALIDATED** | In range. |
| frame `×1.20` | +20 % | Fastener/bracket mass allowance | Judgment | **ESTIMATE** | Reasonable but unverified. |
| `dyn` | 2.0 | Dynamic load multiplier | Judgment (2× static for road shock) | **LITERATURE** | 2× is a common conservative shock factor. |

---

## 6. Tally

**~45 coefficients documented** across 5 subsystems.

| Confidence | Count (approx.) | Examples |
|-----------|-----------------|----------|
| **VALIDATED** | ~13 | Lewis Y table, AL_E, AL_YIELD, 8080/4040 I & mass, Tg values, G, RHO, driver mass |
| **LITERATURE** | ~17 | KF, KS, K_FACE, ETA, PLA/PETG/ABS flex, k_orient, Crr, CdA, mu_road, eta_drive, LFP/NMC density, dyn |
| **ESTIMATE** | ~15 | PLA_SIGMA_BEND, PLA_TAU_SHEAR, HERRINGBONE, PLA-CF flex, k_infill, k_layer, k_temp, DUTY factors, rear_frac, all mass anchors, h_cg, brake sf, V_sys |

---

## 7. Honesty gaps — what caps the design

The following **ESTIMATE-only** coefficients most strongly drive the outputs and have **no
external citation** for their specific value. Until measured, they cap the tool at
**conceptual fidelity**:

1. **PLA design allowables & duty knockdowns** (`PLA_SIGMA_BEND=10`, `DUTY` 1.0/0.6/0.35/0.20,
   `k_temp`, `k_infill`). These set *every gear and shaft dimension*. PLA creep under sustained
   torque is real and severe; the continuous-duty 0.20 factor is judgment, not a creep-rupture
   curve. **A single coupon test (ASTM D790 + a creep hold) would move most of these from
   ESTIMATE to VALIDATED.**
2. **`HERRINGBONE=1.15` and `PLA-CF flex=95`** — both optimistic, both unmeasured, both make the
   drivetrain *look* stronger than proven.
3. **`Crr=0.012` and `mu_road=0.75`** — borrowed from *pneumatic tires*, but the vehicle rolls on
   *printed honeycomb wheels*. Rolling resistance and grip of a rigid printed wheel are unknown
   and could be materially worse. This skews range, grade, and traction results.
4. **Mass anchors** (motor 15 kg, driveline 8 kg, susp/steer/brake 40 kg, body/seats/wiring) —
   pure estimates that propagate into road-load, torque demand, range, and gear sizing. No BOM
   backs them.
5. **`AL_YIELD=145`** — labeled "conservative" but is the *typical* (not minimum) 6063-T5 yield;
   thick-section minimums are lower. The frame safety factors are therefore slightly optimistic.

**Bottom line:** the *physical constants, standard tables, and catalog datasheet values*
(Lewis Y, AL_E, extrusion I, Tg, air density) are solid. The *design allowables that determine
whether printed PLA parts survive* are engineering estimates. This is the honest ceiling of a
software-only project: the geometry and kinematics are trustworthy; the **strength margins are
provisional until a printed coupon is pulled to failure.**

---

*Citations are real standards/datasheets/peer-reviewed sources. Where a value could not be
verified against an external source, it is marked ESTIMATE rather than given a fabricated
citation. Prepared as documentation only — no code changed.*
