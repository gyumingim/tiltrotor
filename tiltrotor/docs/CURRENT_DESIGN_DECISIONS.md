# Current redesign decisions

Status: user-approved concept decisions. This is a new redesign; historical
simulation defaults and earlier MTOW/span choices are not binding inputs.

## Decided

- Configuration: Quadplane / Lift+Cruise. Four dedicated, fixed vertical-lift
  rotors plus one independent cruise propulsion system.
- Cruise propulsion: a single rear pusher propeller.
- Mission equipment: fixed cameras in the forward nose and downward-looking
  position. Camera models, recording quality, and isolation hardware remain
  to be selected within the total budget.
- Wing family: Nimbus-inspired conventional wing. Keep a long straight inboard
  panel for spar, motor-mount, and wiring integration; use only a mild outer
  taper/tip treatment. No sweep. Do not copy Nimbus dimensions, mass,
  airfoil, materials, or hardware values.
- Empennage: twin booms with an H-tail.
- Initial mass class: 3--4 kg MTOW. This is a design class, not an exact
  target weight yet.
- Initial wing-span reference: about 1.8 m. This is an approximate packaging
  and sizing reference, pending a complete wing-area/stall-speed calculation.
- Initial wing-area reference: about 0.35 m^2. At a 3.5 kg mid-class mass,
  this is about 10 kg/m^2 wing loading; validate it against the final mass,
  selected airfoil, and actual stall-speed requirement.
- Initial chord distribution: approximately 200 mm root chord and 160 mm tip
  chord. On each 900 mm semi-span, keep about 700 mm near-constant chord and
  taper only the outermost 200 mm. This gives about 0.35 m^2 planform area
  and intentionally follows the low-taper Nimbus-style reference.
- Airfoil: use one common NACA 4415 section from root to tip (4% camber at
  40% chord, 15% thick). It was selected for low-speed margin and spar-depth
  practicality at the 160--200 mm chord range; this does not copy Cobra's
  NACA 4412 section.
- Wing mounting height: a low-profile high-wing arrangement, inspired by the
  Nimbus layout. The main spar passes through the upper fuselage and the
  fuselage pod hangs below it; this is not a tall parasol wing.
- Initial propulsion candidate: five Leopard LC3536-7T 1100 KV outrunner
  motors on a common 4S electrical system: four for fixed vertical lift and
  one for the rear pusher. The candidate motor is 95 g and is specified by
  the seller for 9--11 inch propellers and about 2 kg maximum static thrust.
- Lift-propeller diameter: 11 inches. Pitch and exact propeller model remain
  open pending the rotor layout and a bench thrust/current test.
- Lift-motor mounting: use short carbon booms structurally tied into the
  primary wing spar/load path, not motor mounts carried only by the wing skin.
  This is not a final propulsion validation: select propellers, ESCs, battery
  discharge capability, and verify current/thrust/temperature on a bench
  before purchase or flight.
- Mission endurance: at least 20 minutes of mission flight, including VTOL
  segments and reserve. This replaces the earlier 10-minute-acceptable
  placeholder; battery capacity must be sized from the final mass budget.
- Construction constraint: 3D-printed parts and carbon tubes only for the
  primary airframe; no foam or composite skin is assumed.
- Operations: daytime GPS-assisted/autonomous flight is required. Initial
  design wind requirement is 6 m/s steady wind and 8 m/s gusts, to be proven
  in later flight testing rather than asserted from simulation alone.
- Budget constraint: total first-aircraft procurement budget must not exceed
  KRW 1,000,000, including propulsion, battery, avionics, cameras, and
  airframe materials.

## Generated preliminary baseline (assistant-derived; validate before freezing)

- Current review output: `outputs/recon_vtol_baseline/recon_quadplane_refined.step`
  and its parameter/check record. This is the refined independent H-tail CAD
  assembly; the original `recon_quadplane_baseline.step` remains as the earlier
  geometry-only comparison, not the historical centreline-tail STEP.
- Initial computed design point: 3.5 kg MTOW, 16 m/s cruise, 2 deg wing
  incidence, 2 deg dihedral, 2 deg washout, and -3 deg initial H-tail
  incidence. The 1.8 m Nimbus-style planform has exactly 0.352 m^2 CAD area.
- H-tail baseline: 622 mm arm, 0.0663 m^2 horizontal stabilizer, and 0.0306 m^2
  total twin-fin area (`Vh` about 0.60, `Vv` about 0.030).
- Structural screen rejects a single 12x10 mm main spar tube. The baseline CAD
  uses paired 10x8 mm carbon tubes over the inboard 700 mm plus an 8 mm outer
  continuation; 3-D structural validation remains open.

## Still open (do not infer from earlier project values)

- Exact MTOW design point within the 3--4 kg class and mass budget
- Incidence, twist, dihedral, and exact fore-aft wing station
- Lift rotor rectangle location and dimensions about the CG, propeller pitch,
  ESC selection, battery discharge capability, and pusher clearance
- Carbon spar architecture, tube dimensions, wing joiner, and motor-load path
- Boom geometry, H-tail dimensions, CG range, and control surfaces
- Battery chemistry/capacity, actual endurance target, cruise speed, and
  operating envelope

## Next design decision

Set the baseline fuselage/boom length and tail moment arm. That is required
before H-tail area, vertical-tail contribution to lateral stability, and the
actual dihedral calculation can be sized.
