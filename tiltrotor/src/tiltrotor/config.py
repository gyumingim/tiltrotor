"""Design inputs, mission, and design-variable definitions.

Everything the user fixes (tilt layout, mission, bounds, objective weights)
lives in `DesignInputs`. Everything the optimizer is free to move lives in
`DesignVars`. Keeping the two apart is what makes the "fixed vs optimized"
split in STATUS.md concrete in code.

Units are SI unless the field name says otherwise (kg, m, m/s, s, W, N).
"""
from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

# --- single source of truth for cross-module geometry constants ---
X_AC_MAC_FRAC = 0.25              # wing aerodynamic centre, fraction of MAC (thin-airfoil)
# Oswald span efficiency, used wherever induced drag is written CL^2/(pi*e*AR).
# It lived in FOUR places: `performance.OSWALD_E`, `sizing.OSWALD_E`,
# `survivability.OSWALD_E` and -- the one the other three said they matched -- a bare
# local `e_osw = 0.8` inside `mission.evaluate`. Three modules pointing at a "single
# source" that was an unnamed literal buried in a function body. All 0.80 today; single
# source so they stay that way.
OSWALD_E = 0.80
# Clean-air tail dynamic-pressure ratio q_t/q (Nelson ch.2). Three copies: slipstream's
# ETA_T_CLEAN, jsbsim_fdm's ETA_T and stability_buildup.buildup's eta_t default -- and
# `slipstream` now computes a POWERED value against it, so they have to share a baseline
# or that comparison means nothing.
ETA_TAIL_CLEAN = 0.9
# Speed of sound at sea level, m/s. Four copies before this: `flight.A_SOUND_MS` 340.0,
# `rotor_phasing.C_SOUND` 340.0, the `a_sound_ms` defaults in prop_forward (x2) and
# propulsion, and `oas_mdo`'s local 340.3 -- and tip Mach is a design LIMIT
# (TIP_MACH_LIMIT), so two aircraft with different sound speeds have different limits.
A_SOUND_MS = 340.0
# V_dive / V_cruise (FAR/CS-23.629). Was defined three times: conversion_corridor,
# flight_envelope and optimize, two of them commented "matches aeroelasticity.py",
# which does not define it.
DIVE_FACTOR = 1.4
# Flutter/divergence clearance factor (FAR/CS 23.629): every aeroelastic speed must
# exceed FLUTTER_MARGIN * V_dive. Was a literal 1.15 in optimize plus four more copies
# in whirl_flutter, whirl_flutter_flap, whirl_delta3 and aeroelasticity.
FLUTTER_MARGIN = 1.15
# Gimbal flap frequency ratio the WHIRL MODELS assume when they are not handed the
# blade's computed one. It was 1.1 in `blade_structure`, described there as "the value
# whirl_flutter_flap.py currently ASSUMES" -- while that function defaulted to 1.05 and
# `whirl_delta3` to 1.1 again. Three values for one quantity, and it is not a small
# lever: measured on the reference design V_flap is 17.98 m/s at 1.05, 25.82 at 1.10 and
# 49.35 at the blade's COMPUTED 1.2548 (which clears, where the other two do not).
# Set to 1.05 because that is the value the optimiser has actually been enforcing;
# whether it should instead use `blade_structure`'s computed ratio is a live question,
# not something to change silently while removing duplicates.
GIMBAL_FREQ_RATIO_ASSUMED = 1.05
# Rear-wing leading edge of a tandem, in root chords of the HALF-area panel. Three files
# placed that wing and each carried its own `2.5`: `geometry.build_airplane` (what AVL
# and the polars see), `export._wings` (what the CAD and the drawings see) and
# `layout` (what the tandem neutral point measures its arm from). Drift between any two
# means the aeroplane being analysed is not the one being drawn, and nothing would raise.
REAR_WING_X_LE_OVER_ROOT = 2.5
CARBON_SPAR_DIAMETER_MM = 8.0     # spanwise carbon spar rod (geometry AND structures)
# Wing-root junction fillet RADIUS as a fraction of root chord. Hoerner, Fluid-Dynamic
# Drag, Ch. VIII §4 "Fairing Of Junctions", p.8-12: "4 to 8% of the wing chord"; 0.06 is
# the band midpoint, verified against the source text 2026-09-03.
# It lives HERE, not in `solid`, because `weights` needs it to charge the fillet's mass
# and importing `solid` from `weights` is a cycle (solid -> mission -> weights). That
# cycle silently swallowed the fillet charge on first attempt: the mass function returned
# early when the fillet was OFF and never hit the import, so the bug only appeared with
# it ON -- as MTOW going DOWN 371 g when a 122 g part was added, because the exception
# dropped `mission` onto its legacy fuselage-fraction path.
WING_FAIRING_FRAC = 0.06


class TiltConfig(str, Enum):
    """Which rotors tilt from hover (vertical) to cruise (horizontal).

    ALL4        : all 4 rotors tilt forward and provide cruise thrust.
    FRONT2      : only the 2 front rotors tilt for cruise thrust; the rear 2
                  stop in cruise. Stopped rotors are still carried as mass and
                  add a small parasite drag (see mission.py).
    LIFT_CRUISE : NO rotor tilts. All 4 lift rotors are fixed vertical and stop
                  in cruise; a separate nose-mounted tractor propeller provides
                  cruise thrust (user decision 2026-08-31 -- the QuadPlane
                  arrangement). The lift rotors must be TWO-BLADED and parked
                  with the blade axis along the free stream: measured on a
                  QuadPlane, four props parked parallel add f = 2.9e-3 m^2 of
                  drag area against 22.3e-3 m^2 parked perpendicular -- 7.7x,
                  comparable to the entire rest of the airframe (Estimation of
                  Drag for a QuadPlane Hybrid, and the NASA lift+cruise
                  reference concepts park exactly this way).
    """
    ALL4 = "all4"       # 4개 전부 틸트
    FRONT2 = "front2"   # 앞 2개만 틸트, 뒤 2개는 순항 시 정지
    LIFT_CRUISE = "lift_cruise"   # 틸트 없음: 리프트 4 고정 + 기수 순항 프롭


@dataclass
class Mission:
    """What the aircraft has to do. Drives sizing and the objective."""
    payload_kg: float = 2.0
    # False = carried inside the fuselage (sizes the pod). True = slung externally
    # under the belly: the pod is NOT enlarged for it, but it adds hanging-load drag.
    payload_external: bool = False
    cruise_speed_ms: float = 20.0
    altitude_m: float = 0.0          # ISA sea level by default
    target_endurance_min: float = 30.0
    hover_time_min: float = 2.0      # total VTOL/hover budget (takeoff+landing)
    transition_time_min: float = 0.5  # tilt hover<->cruise (both directions)
    climb_rate_ms: float = 2.5       # target rate of climb
    reserve_fraction: float = 0.20   # battery reserve kept unused (never land at 0%)


@dataclass
class ObjectiveWeights:
    """Multi-objective weights. Higher = more important. Normalized internally.

    The optimizer minimizes a weighted sum of normalized penalties, so these
    are relative priorities, not physical units.
    """
    hover: float = 1.0    # minimize hover power
    cruise: float = 1.0   # maximize cruise L/D (minimize cruise power)
    weight: float = 1.0   # minimize MTOW


@dataclass
class MaterialSpec:
    """3D-print material + slicer settings used to estimate the printed wing mass.

    Wing mass = shell (n_walls * line_width thick) + gyroid infill fraction of
    the remaining interior. Defaults are the user's setup: PLA, 2 walls, 5%
    gyroid. Set `use_printed=False` to fall back to the areal-density estimate.
    """
    use_printed: bool = True
    name: str = "PLA"
    density_kg_m3: float = 1240.0   # PLA ~1.24 g/cm^3
    n_walls: int = 2
    line_width_mm: float = 0.4      # typical 0.4 mm nozzle line width
    infill_fraction: float = 0.05   # 5% gyroid
    yield_strength_MPa: float = 40.0  # PLA printed tensile yield (conservative)
    youngs_modulus_GPa: float = 3.5   # PLA stiffness


@dataclass
class Bounds:
    """(min, max) search range for each continuous design variable."""
    span_m: tuple[float, float] = (0.8, 3.0)
    aspect_ratio: tuple[float, float] = (5.0, 14.0)
    taper: tuple[float, float] = (0.4, 1.0)
    sweep_deg: tuple[float, float] = (0.0, 15.0)
    twist_deg: tuple[float, float] = (-5.0, 0.0)   # tip washout (negative)
    rotor_radius_m: tuple[float, float] = (0.12, 0.45)
    # Dihedral: 0-6 deg. Above ~6 the roll-yaw coupling starts driving dutch roll the
    # wrong way (more Clb with the same Cnb lowers dutch-roll damping), which is the
    # classic high-dihedral trade; the fin is what has to keep up.
    dihedral_deg: tuple[float, float] = (0.0, 6.0)
    # Incidence: 0-4 deg. Enough to fly the body near zero alpha in cruise.
    incidence_deg: tuple[float, float] = (0.0, 4.0)


# Candidate airfoils tried by the optimizer (outer categorical loop).
# Chosen to span low-Re UAV cambered sections; all resolvable by NeuralFoil.
AIRFOIL_CANDIDATES: list[str] = ["naca2412", "naca4412", "sd7037", "clarky"]


@dataclass
class DesignInputs:
    """The full fixed problem statement the user provides in the UI."""
    tilt: TiltConfig = TiltConfig.ALL4
    n_rotors: int = 4
    n_wings: int = 1                 # 1 = monoplane, 2 = tandem
    mission: Mission = field(default_factory=Mission)
    weights: ObjectiveWeights = field(default_factory=ObjectiveWeights)
    bounds: Bounds = field(default_factory=Bounds)
    material: MaterialSpec = field(default_factory=MaterialSpec)
    add_tail: bool = True                 # size a conventional tail (monoplane only)
    target_static_margin: float = 0.15    # desired pitch stability margin (fraction of MAC)
    enforce_balance: bool = True          # penalize designs the battery cannot trim
    # Calibration: scale printed structural mass to match a measured build.
    # 1.0 = raw model. Raise/lower after weighing a real airframe (see VALIDATION.md).
    structure_calibration: float = 1.0
    # Low-fidelity corrections / rotor model (see IMPROVEMENTS.md)
    drag_margin: float = 1.35             # VLM/AeroBuildup under-predicts drag ~1.3-1.5x vs CFD
    rotor_tip_speed_ms: float = 110.0     # hover blade tip speed (BEMT figure-of-merit)
    # ROTOR HUB: "rigid" (hingeless -- blade bolted to the shaft) or "gimballed".
    #
    # This was an unstated assumption, and the two answers disagree about whether this
    # aircraft clears whirl flutter at all. `whirl_flutter_flap` takes a flap frequency
    # ratio nu; `blade_structure` computes the blade's own first cantilever flap mode
    # (nu = 1.29 on the reference blade) while the models defaulted to an assumed 1.05.
    # The flap-whirl speed is 55 m/s at the former against 18 m/s at the latter --
    # clears with 49% margin, or cannot be cleared at all.
    #
    # The evidence in this repository settles it. The BOM lists "Motor+prop assy" with a
    # commercial "prop 12x8in" and nothing else -- no gimbal, no teeter hub, no flap
    # hinge -- and `bom`, `solid` and `propulsion` contain no such part anywhere. A
    # printed 7 kg quad-tiltrotor with bolted-on props has a HINGELESS rotor, and its
    # flap frequency is the blade's own. So "rigid" is the default: it is what this tool
    # actually draws, costs and tells a builder to make.
    #
    # Set "gimballed" to get the conservative assumed ratio back. `whirl_assessment`
    # reports BOTH cases either way, so the choice stays visible.
    rotor_hub: str = "rigid"
    rotor_solidity: float = 0.10          # blade area / disk area (BEMT)
    # Solidity candidates for the optimiser's OUTER loop, alongside the airfoil sweep.
    # `None` keeps the single `rotor_solidity` above and the original runtime.
    #
    # Why this exists: solidity is not in `DesignVars`, so the optimiser has never been
    # able to choose it -- and measured 2026-08-29 it is the single lever that sets the
    # reliability ceiling. 100% of the infeasible uncertainty samples on the re-optimised
    # design are hover blade stall ("no blade pitch hovers this thrust before the blade
    # stalls"), and a grid over FRONT2 at span 2.0 finds a design with 0.251 hover-stall
    # margin at 6.568 kg against 0.043 at 6.559 kg -- SIX TIMES the margin for NINE
    # GRAMS, bought by going from 0.10 to 0.12 solidity. More blade area means lower
    # blade loading means later stall, and blades weigh 6.5 g each, so the mass barely
    # moves. The tool could not find it because it could not vary it.
    rotor_solidity_candidates: tuple[float, ...] | None = None
    # Tip-speed candidates for the same outer loop, and for the same reason. Measured
    # 2026-08-29 on the FRONT2 re-optimised planform, 110 -> 120 m/s: hover-stall margin
    # 0.082 -> 0.285 (3.5x), hover power 1348 -> 1301 W (LOWER), MTOW +14 g. Below
    # 110 m/s the rotor cannot hover this aircraft at all. So the 110 default is
    # dominated on power and margin together, and -- like solidity -- the optimiser has
    # never been able to see that, because tip speed is an input and not a DesignVar.
    # `None` keeps the single `rotor_tip_speed_ms` and the original runtime.
    rotor_tip_speed_candidates: tuple[float, ...] | None = None
    blade_cd0: float = 0.02               # blade profile drag coefficient (BEMT)
    rotor_blades: int = 2                 # blades per rotor (acoustics / prop spec)
    # Regulatory take-off mass ceiling. This project targets the Korean class-3 band
    # (>2 kg and <=7 kg maximum take-off mass), which every reliability and trade result
    # in this repo is discussed against -- and which, until 2026-08-28, NOTHING enforced.
    # MTOW entered the objective only as `w.weight * mtow / MTOW_NOM`, a soft pull with
    # no ceiling, so a default `generate.py` run returned a 7.23 kg aircraft: over the
    # limit the whole design premise rests on. Set to None to optimise without a ceiling.
    mtow_limit_kg: float | None = 7.0
    # --- Proprotor blade + cruise architecture (prop_forward.py) ------------------
    # Cruise efficiency used to be the constant ETA_PROP_CRUISE = 0.70, which quietly
    # assumed the rotor operates near its peak advance ratio. It does not: these
    # rotors are sized by HOVER and need only ~7% of hover thrust in cruise, so they
    # run at a fifth of the thrust coefficient of a well-matched propeller and their
    # real efficiency is far lower. These inputs make that blade explicit.
    # --- LIFT_CRUISE nose propeller (only read when tilt == LIFT_CRUISE) ---------
    # Propulsive efficiency of the DEDICATED cruise propeller. 0.62, not the 0.70
    # ETA_PROP_CRUISE legacy constant and not the ~0.75 a full-scale prop reaches:
    # UIUC wind-tunnel measurements of 79 small commercial propellers (mostly 9-11 in)
    # at blade-chord Re 50k-100k -- exactly this aircraft's class at 20 m/s -- span
    # peak efficiencies from ~0.28 to ~0.65 (Brandt & Selig, AIAA 2011-1255). A
    # well-chosen matched prop sits near the top of that band; 0.62 leaves a little
    # under the measured ceiling. NOTE the source claims are research-collected and
    # not yet independently verified (verification pass pending); the value is an
    # INPUT so a bench-measured eta can replace it without touching code.
    # For comparison the hover-sized proprotor reused in cruise measured 0.59 here --
    # the dedicated prop buys ~3-6 points of eta, NOT the 16 a naive full-scale
    # assumption suggests. The configuration's real wins are mechanical.
    cruise_prop_eta: float = 0.62
    cruise_prop_radius_m: float = 0.127   # 10 in class; sets omega via the advance ratio
    # Advance ratio J = V/(nD) at which the cruise prop is matched. Small-prop peak
    # efficiency sits near J ~ 0.5-0.7 in the UIUC data; 0.65 with the radius above
    # puts the cruise prop near 7,300 rpm at 20 m/s (tip speed ~97 m/s), keeping the
    # blade-section Re up -- the UIUC volume-2 finding is that efficiency at this
    # scale IMPROVES with rpm because section Re rises.
    cruise_prop_advance_ratio: float = 0.65
    # WHERE the cruise propeller goes: "nose" (tractor) or "tail" (pusher).
    #
    # Both commercial lift+cruise aircraft this project was benchmarked against use a
    # PUSHER -- Vertical Technologies' DeltaQuad and Foxtech's Great Shark 330 (the
    # latter published as four 22-inch lift props plus one 19-inch tail pusher, both
    # verified 3-0 on 2026-09-02). The reason shows up directly in this tool's own
    # numbers: `slipstream.power_on_stability` measures the disk's normal force at
    # -4.49% MAC with the prop AHEAD of the CG, and moving it aft flips that sign.
    #
    # What a pusher gives up is the propwash over the tail (+4.32% MAC of tail
    # effectiveness on the tractor) and prop efficiency, because a tail prop eats the
    # wake of the whole airframe ahead of it. `cruise_prop_eta` is the input that
    # carries that: set it lower for a pusher than for a clean tractor.
    cruise_prop_position: str = "nose"      # "nose" (tractor) | "tail" (pusher)
    # Stopped-blade drag coefficient override (None = mission.STOPPED_BLADE_CD, 0.15,
    # calibrated against a QuadPlane's four props PARKED blade-along-stream:
    # f = 2.9e-3 m^2 measured vs 4.3e-3 modelled at our blade area -- conservative by
    # ~1.5x, the right side to err on given GL-10's conceptual tools overpredicted
    # L/D by 2x on unmodelled nacelle interference). Set ~0.05 to represent FOLDING
    # lift props laid along the booms -- measured on this box it buys back ~1.6 of
    # L/D and ~360 g of MTOW -- but know what is NOT in that number: the folding
    # hinge hardware (+10-20 g x4, uncharged) and the GL-10 flight finding that props
    # would not even fold until ESC brake power was raised. Unvalidated at our scale;
    # a wind-tunnel or glide test is what would move it from an option to a design.
    stopped_blade_cd: float | None = None
    variable_pitch: bool = False          # False = fixed-pitch blade, rpm is the only
    #                                       control (what a printed multirotor has);
    #                                       True = collective pitch (4 pitch mechanisms)
    blade_washout_deg: float = 65.0       # root(0.15R)-to-tip twist DIFFERENCE. The
    #   pitch LEVEL is not an input: it is solved so the blade hovers at
    #   rotor_tip_speed_ms. 65 was 25 until 2026-08-28; 25 gave only 10.3 deg of twist
    #   between 0.30R and the tip, LESS than every one of the six measured propellers
    #   (21.1-32.8 deg) and far less than a real proprotor (XV-15/V-22 ~35-40 deg total).
    #   65 puts 26.8 deg there, mid-band. It was ALSO the mission-energy minimum when it
    #   was chosen -- but that was before the same day's solidity fix widened the blade
    #   ~24%, which moved the minimum to 58 deg. Re-measured 2026-08-28 at three rotor
    #   radii, battery mass (= mission energy at fixed mission) is FLAT from 55 to 65 deg
    #   (1.251-1.257 kg at R=0.15, a 0.5% spread, below this model's own validated
    #   accuracy), so 65 stays: the honest statement is insensitivity, not an optimum.
    #   Hover thrust margin is NOT what washout buys -- that is set by rotor RADIUS and
    #   barely moves with twist (0.17 at R=0.15 across 25-80 deg). See STATUS.md.
    blade_chord_shape: str = "ellipse"    # "ellipse" | "betz" | "linear"
    # BLADE MATERIAL — one input, because it was two incompatible assumptions.
    # `blade_structure` has always sized the blade as a carbon-skin/foam-core COMPOSITE
    # (allowable 200 MPa, E 20 GPa) while `blade_surface_finish` below charged it FDM
    # PRINT roughness. Measured 2026-08-28 on the R=0.15 design, the blade root runs
    # 61.3 MPa: safe as a composite (margin of safety 1.17), but 2.8x over a printed PLA
    # blade's 22 MPa (40 MPa yield x 0.55 FDM knockdown) BEFORE the 1.5 safety factor,
    # and the finding held across the whole assumption band (section fill 0.40-0.68,
    # blade mass fraction 0.15-0.30) at 2.8-5.2x over. So at this solidity the blade
    # cannot be printed, and "composite" is the only assumption the numbers support.
    # `blade_material_consistent()` checks this against the surface finish; the finish
    # is deliberately NOT auto-changed, because which blade to build (printed at higher
    # solidity / moulded composite / catalogue propeller) is an open design decision
    # with different validation standing -- see STATUS.md.
    blade_material: str = "composite"     # "composite" | "printed_pla"
    # Blade SURFACE FINISH. The section model is anchored on injection-moulded UIUC
    # propellers; FDM-printed blades are hydraulically rough at the blade's own Reynolds
    # number (k_s ~ 5 Ra runs 1.4-3.3x the admissible 26 um). This is not cosmetic:
    # measured here, a 0.2 mm-layer PLA blade straight off the bed cannot hover this
    # aircraft. "smoothed" means sanded/filled to commercial-equivalent.
    blade_surface_finish: str = "pla_0.1mm"   # smoothed | petg_0.1mm | pla_0.1mm | pla_0.2mm
    model_cruise_prop: bool = True        # False falls back to the flat ETA_PROP_CRUISE
    # --- Component parasite drag (parasite_drag.py) -------------------------------
    # The booms were charged for MASS and not for DRAG; nacelles, hubs and junction
    # interference were absent entirely. Fairing the four hubs with printed spinners
    # is worth ~14% of the whole airframe drag area, at nearly no mass.
    model_component_drag: bool = True
    # --- Motor sizing (motor.py, Aerospace 2024 11(8) 649 regressions) -------------
    # Electromagnetic shear stress sets motor size, mass AND efficiency at once. It is an
    # OPERATING quantity set by cooling, not a motor property: the paper iterates it
    # upward until the motor reaches 100 C, and finds the NET mass (motor + the battery
    # needed to feed a less efficient motor) minimises near 15 kPa. Its two instrumented
    # motors ran at 4.0 and 10.3 kPa, but those are TEST POINTS, not design values -
    # reading them as a design range sized every motor about twice as heavy as this
    # class actually uses.
    motor_shear_stress_Pa: float = 15.0e3
    motor_aspect_ratio: float = 3.5       # stator diameter / length; teardown span 1.4-9.0
    hub_faired: bool = True               # printed spinner over each rotor hub
    # Battery pack electrical spec (for the discharge-current / C-rate check — a
    # VTOL pack must deliver the hover/takeoff *current*, not just store the energy).
    battery_cells_S: int = 6              # LiPo cells in series (pack voltage = 3.7*S)
    # NUMBER OF PACKS. The tool sized one pack and charged one pack: a single battery
    # is a single point of failure feeding four lift motors, and every commercial
    # aircraft this project was benchmarked against splits it. Two packs in parallel
    # on a diode/ideal-diode bus let one fail without taking the hover down, at the
    # cost of the second pack's connectors, wiring and imbalance margin -- which is
    # what `battery_pack_penalty_frac` charges. 1 keeps every existing result.
    n_battery_packs: int = 1
    # Mass penalty per EXTRA pack, as a fraction of pack mass: connectors, a second
    # BMS/current path, and the capacity you cannot use because the packs never
    # discharge perfectly evenly. 8% is the conceptual-design figure; it is an input
    # because nobody here has weighed one.
    battery_pack_penalty_frac: float = 0.08
    # FLIGHT TERMINATION (parachute). Regulators increasingly expect one for BVLOS in
    # this class. Modelled as mass only -- deployment dynamics are out of scope and
    # saying so is the point. Typical small-UAV ballistic chute: 250-400 g all-in for
    # a 5-8 kg aircraft. 0 = none fitted, which is the current aircraft.
    parachute_kg: float = 0.0
    battery_c_rating: float = 25.0        # available continuous C-rating of the pack
    battery_peak_factor: float = 1.5     # takeoff/gust burst current vs steady hover
    landing_gear: bool = False            # off by default (make your own gear)
    # Blind spar channel + a separate carbon spar rod body. Default ON; the channel
    # is capped at the tips so nothing shows outside, and every part is a separate
    # STEP body you can keep/hide/delete in Fusion. OFF = solid wing, no channel.
    wing_spar_channel: bool = False   # 2026-07-21: default OFF — the CAD shows the pure
    #                                   optimal OML (user direction: no assembly features).
    #                                   The STRUCTURAL model still assumes the carbon spar
    #                                   (structures/fem EI includes I_spar — the real build
    #                                   needs it); set True to cut the channel + emit the
    #                                   rod body for printing.
    # WING-ROOT FILLET. REVERSES the 2026-07-21 "fairing removed" call, and the reversal
    # is deliberate rather than a slip, so both sides are written down:
    #   removed then, because the VLM cannot see a fairing (thin lifting surfaces),
    #     interference drag already rides in the global drag_margin, and the user
    #     preferred the clean junction visually;
    #   re-added now, because the reason is no longer the drag the tool cannot measure.
    #     The wing passes through the pod at an acute included angle, and an acute
    #     printed corner is both a stress concentration at the highest-moment station
    #     and a place the slicer cannot fit two perimeters -- the same manufacturing
    #     argument that opened the trailing edge. No drag benefit is claimed anywhere.
    # [2026-09-03, SAME DAY REVERSAL — on a measurement I did not have that morning.]
    # Default is OFF. Re-adding it was argued on structure and printability; then the
    # mass was actually weighed and the argument does not survive:
    #
    #   net added material   379.7 cm3, 0.0675 m2 of surface
    #   printed (shell+infill, x1.4 non-optimum)          122 g
    #   through the 2.36x mass growth factor        MTOW +288 g
    #   disk loading              245.7 -> 258.0 N/m2, LIMIT 250   <-- busts it
    #
    # against a drag credit of 0.7-3 counts, which is inside the tool's own 1.35
    # drag_margin (105-140 counts) and which nothing here can measure anyway. Buying an
    # unmeasurable benefit with a BINDING constraint is the wrong trade.
    #
    # Two things would change this back. (1) `_wing_root_fairings` offsets the whole
    # section instead of filling the corner, so it uses ~8x the material of a true
    # rolling-ball fillet of the same Hoerner radius (43.7 cm3, ~15 g, MTOW +35 g, disk
    # 247.2 — affordable). A real corner fillet is worth building if OCC will make one.
    # (2) its mass is now charged (weights.printed_fillet_mass_kg), so turning it on is
    # at least honest rather than silent — it was NOT charged when first added, which is
    # this project's oldest defect shape and I reintroduced it.
    wing_root_fillet: bool = False
    airfoils: list[str] = field(default_factory=lambda: list(AIRFOIL_CANDIDATES))


def validate_inputs(inp: "DesignInputs") -> list[str]:
    """Return a list of human-readable problems (empty = valid). Used by the UI
    and the optimizer to fail clearly instead of crashing deep in the physics."""
    p: list[str] = []
    m = inp.mission
    if m.payload_kg < 0:
        p.append("적재량은 0 이상이어야 합니다.")
    if m.cruise_speed_ms <= 3:
        p.append("순항 속도가 너무 낮습니다 (>3 m/s).")
    if m.target_endurance_min <= 0:
        p.append("목표 체공은 0보다 커야 합니다.")
    if m.altitude_m < 0 or m.altitude_m > 6000:
        p.append("고도는 0~6000 m 범위여야 합니다.")
    if inp.n_rotors != 4:
        # The whole layout (2 boom rails, 4 hub positions), tilt configs (ALL4/FRONT2)
        # and download model are built for a quad. Other counts are not implemented.
        p.append("로터 개수는 현재 4만 지원합니다 (쿼드 틸트로터).")
    if inp.n_wings not in (1, 2):
        p.append("날개 개수는 1 또는 2 여야 합니다.")
    if not (0.0 < inp.target_static_margin < 0.5):
        p.append("목표 정적여유는 0~50% 범위여야 합니다.")
    if inp.structure_calibration <= 0:
        p.append("무게 보정계수는 0보다 커야 합니다.")
    b = inp.bounds
    for name, (lo, hi) in [("스팬", b.span_m), ("가로세로비", b.aspect_ratio),
                           ("테이퍼", b.taper), ("로터반지름", b.rotor_radius_m)]:
        # lo == hi PINS the variable, which is a normal thing to ask for -- this
        # project fixes span at 2.0 m. Only an inverted range is an error. Rejecting
        # equality meant the tool could not express its own headline requirement:
        # `Bounds(span_m=(2.0, 2.0))` raised, and a `generate.py span=2.0` run crashed.
        if lo > hi:
            p.append(f"{name} 탐색범위 하한이 상한보다 큽니다.")
        if lo <= 0:
            p.append(f"{name} 하한은 0보다 커야 합니다.")
    if not inp.airfoils:
        p.append("에어포일 후보가 비어 있습니다.")
    return p


@dataclass
class DesignVars:
    """A single candidate design the optimizer evaluates.

    span_m and aspect_ratio together fix planform area (area = span^2 / AR),
    which is more numerically stable to optimize than span + chord directly.
    """
    span_m: float
    aspect_ratio: float
    taper: float
    sweep_deg: float
    twist_deg: float
    rotor_radius_m: float
    airfoil: str
    # DIHEDRAL, per side, degrees. The primary source of roll stability (Clb): a
    # sideslipping aircraft meets more angle of attack on the into-wind panel and rolls
    # away from the slip. It was ABSENT from this tool entirely -- AVL was handed a wing
    # with z = 0 at root and tip -- so every lateral mode this project has reported was
    # for a flat wing held stable by its fin alone. Light aircraft and UAVs in this
    # class run 2-6 deg; 0.0 keeps every existing result reproducible until a search
    # moves it.
    dihedral_deg: float = 0.0
    # WING INCIDENCE, degrees, wing chord relative to the fuselage datum. Sets the
    # fuselage attitude in cruise: at incidence 0 the body flies at the wing's trim
    # alpha, which is body drag and (for a camera) payload pointing. Typical 1-3 deg.
    incidence_deg: float = 0.0
    # WING VERTICAL POSITION as a fraction of fuselage height above the centreline:
    # +0.5 = high wing (on top of the pod), 0 = mid, -0.5 = low. A high wing adds an
    # effective dihedral of roughly 1-2 deg through the body-interference sidewash, and
    # it is what most VTOL UAVs of this class use (it also keeps the wing clear of the
    # ground for a belly landing). Modelled here as geometry only; the interference
    # increment is NOT claimed, it is reported in `stability_buildup` as the thing this
    # tool does not compute.
    wing_z_frac: float = 0.0
    # TAIL INCIDENCE, degrees, stabiliser chord relative to the fuselage datum. A tail
    # set at the angle it actually flies at trims the aircraft with zero elevator, and
    # elevator held against a mis-set tail is trim drag carried for the whole cruise.
    # Negative (leading edge down) is the usual setting on a conventional layout,
    # because the tail carries download to balance a nose-down wing moment.
    tail_incidence_deg: float = 0.0

    @property
    def wing_area_m2(self) -> float:
        return self.span_m ** 2 / self.aspect_ratio

    @property
    def mean_chord_m(self) -> float:
        return self.wing_area_m2 / self.span_m
