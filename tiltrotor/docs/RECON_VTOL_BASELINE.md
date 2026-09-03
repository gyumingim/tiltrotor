# Recon Quadplane Baseline (2026-09-03)

This is the clean design baseline for the new aircraft. It intentionally does
not inherit the legacy 6--7 kg or centreline-tail configuration. It is a
research-backed preliminary design, not a certification or flight release.

## Fixed requirements

- Quadplane/Lift+Cruise: four fixed lift motors plus one rear pusher.
- 20-minute mission endurance, with VTOL energy and battery reserve included.
- Fixed forward and downward cameras; daylight operation and GPS autonomous
  flight capability.
- 3D-printed parts plus carbon tubes only for the primary airframe.
- Design operating wind: 6 m/s steady, 8 m/s gust. This is a requirement to
  prove in flight test, not a simulation-only claim.
- First-aircraft total procurement cap: KRW 1,000,000.

## Selected initial geometry

| Item | Value | Basis |
|---|---:|---|
| MTOW design point | 3.5 kg | Midpoint of the approved 3--4 kg class; retains mass margin. |
| Span / wing area | 1.800 m / 0.352 m2 | 200 mm chord for 700 mm per side, then 200 mm taper to 160 mm. |
| Airfoil | NACA 4415, root to tip | 15% depth gives 24--30 mm section depth for carbon spar packaging. |
| Cruise speed | 16 m/s (57.6 km/h) | Leaves a 10 m/s ground-speed margin in the 6 m/s design headwind. |
| Wing / tail setting | high wing: +2 deg incidence, +2 deg dihedral, -2 deg washout; H-tail: -3 deg initial incidence | Wing-only 3-D analysis trims near a level body; tail setting counters its nose-down moment. Validate with full aircraft trim. |
| Rotor rectangle | x = -170/+250 mm, y = +/-390 mm | Centred near the 49 mm wing AC/CG target and supported directly by the twin booms. |
| Tail arm | 622 mm, wing AC to H-tail AC | Allows a compact 1.08 m overall airframe without an oversized tail. |
| H-tail | 780 x 85 mm horizontal; two 180 mm-high fins | Gives initial `Vh = 0.60`, `Vv = 0.030` using total twin-fin area. |
| Structure | Paired 10x8 mm carbon spar tubes inboard, 8 mm outer continuation; two 16 mm OD carbon booms | The printed shell carries shape and joints; tubes carry primary bending loads. |
| Landing | four carbon legs with printed feet | Preserves belly-camera and rear-pusher clearance during autonomous landing. |

The tail-volume method is a **first sizing method**, not the proof of stability.
It uses `Vh = Sh Lh / (S cbar)` and `Vv = Sv Lv / (S b)`. The initial values
sit inside the 0.3--0.6 and 0.02--0.05 small-aircraft starting bands reported
by an AIAA DBF design report; final tail area and dihedral must pass the
project's stability analysis and test programme.

## Derived checks

- Mean aerodynamic chord, approximate: `cbar = S / b = 0.1956 m`.
- At 3.5 kg, `W/S = 97.5 N/m2` (9.94 kg/m2).
- With conservative `CLmax = 1.3`, the first stall estimate is
  `Vs = sqrt(2W/(rho S CLmax)) = 11.1 m/s = 39.8 km/h` at sea level.
- At 16 m/s, wing Reynolds number is about 217,000 at the root and 173,000 at
  the tip; at the stall estimate it is about 150,000 and 120,000. These are the
  low-Reynolds-number conditions that the final airfoil validation must model.
- An AeroSandbox AeroBuildup check using the exact three-station planform gives
  `CL = 0.629` at 16 m/s and body alpha 0 deg, against the required `CL = 0.622`.
  It is wing-only and gives `Cm = -0.247`, hence the initial -3 deg H-tail
  setting; full-aircraft trim is still an open verification.
- H-tail areas: horizontal 0.0663 m2; total vertical 0.0306 m2. Its tail arm
  is 0.622 m from the 25% MAC CG target.
- Preliminary energy screen: 2 min hover at 467 W + 18 min cruise at 128 W +
  3 Wh transition allowance is 57 Wh. At 80% depth of discharge it requires
  71 Wh nominal, so a 4S 8 Ah pack (118 Wh nominal, approximately 95 Wh usable)
  is the initial battery class. Motor/propeller bench data must replace these
  power assumptions.
- A single 12x10 mm tube screens at 462 MPa under the conservative 5.25 g root
  load case and is rejected. The selected paired 10x8 mm tubes screen at
  203 MPa against a provisional 250 MPa allowable; this still needs supplier
  data, joint analysis, torsion checks and 3-D FEM.

## CAD output and geometric verification

`tools/generate_recon_vtol.py` exports the editable multi-body STEP to:

`outputs/recon_vtol_baseline/recon_quadplane_refined.step`

The generator writes its exact parameters and checks to JSON. Current enforced
geometry checks are 1.800 m projected span, at least 120 mm from pusher prop
plane to the H-tail leading edge, and at least 35 mm from lift-prop hub plane
to wing upper surface. Its first result is 140 mm and 38 mm respectively.
The exported STEP is re-imported after export; the current refined assembly has 55
independent solids and a 1090 x 1800 x 366 mm bounding box.

## Evidence and verification boundary

- NASA explains that wing position as well as dihedral affects lateral
  stability; therefore the high-wing choice does not justify a final dihedral
  by itself: <https://appel.nasa.gov/wp-content/uploads/2018/08/NASA-SP-367-Intro-to-Aero-of-Flight.pdf>
- NASA defines the horizontal tail volume coefficient in terms of tail area and
  tail arm: <https://ntrs.nasa.gov/api/citations/19810010483/downloads/19810010483.pdf>
- A small-aircraft design report documents the initial `Vh` and `Vv` bands used
  above: <https://aiaa.org/wp-content/uploads/2024/12/2022-aiaa-dbf-top-3-reportsd97c1337115848488c92228e188607c7.pdf>
- The NACA 4415 low-Reynolds-number selection precedent is documented by NASA:
  <https://ntrs.nasa.gov/api/citations/19920010132/downloads/19920010132.pdf>

Before manufacture, the open work is: actual motor/propeller thrust and current
bench testing; mass/BOM and CG closure; 3D structural load cases for the 12 mm
spar and 16 mm booms; stability/control analysis with the twin vertical fins;
and a staged, legal, low-risk flight-test programme.
