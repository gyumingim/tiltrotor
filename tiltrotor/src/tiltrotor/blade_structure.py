"""Proprotor BLADE structural dynamics — rotating flap/lag/torsion frequencies
and the centrifugal + aerodynamic stress/deflection state of a single blade.

The rest of the tool models the WING as a structure (``structures.py``,
``aeroelasticity.py``, ``fem.py``) but the proprotor BLADE — a real, highly
loaded structural component — was never sized on its own. This module fills
that gap analytically for two reasons:

1. **The blade must survive.** A spinning blade carries an enormous root
   TENSION from centrifugal force (``T_cf = 1/2 * m_blade * Omega^2 * R`` — tens
   of kgf on a blade weighing a few tens of grams), plus a flap bending moment
   from thrust. We size those and report a margin against a blade-material
   allowable.

2. **It grounds the whirl-flutter model.** ``whirl_flutter_flap.py`` ASSUMES a
   gimbal flap-frequency ratio ``nu = omega_flap/Omega = 1.1``. That number is
   the single most important rotor-dynamics input to the coupled proprotor
   whirl-flutter screen, yet it was hand-picked. Here we COMPUTE ``nu`` from the
   blade's own structure (a rotating-beam / Southwell estimate), so the whirl
   analysis can later be driven by a real number instead of a guess. We return
   ``gimbal_freq_ratio_computed`` for exactly that comparison. We do NOT modify
   ``whirl_flutter_flap.py``.

MODEL
-----
Rotating FLAP frequency via the **Southwell relation** (Johnson, *Rotorcraft
Aeromechanics*, rotating-beam chapter; Bramwell, *Helicopter Dynamics*):

    omega_flap^2 = omega_nr^2 + K * Omega^2

* ``omega_nr`` — the NON-rotating fundamental flap (out-of-plane) bending
  frequency of the blade treated as a uniform cantilever beam:
  ``omega_nr = (beta1*L)^2 * sqrt(EI_flap / (mu * R^4))`` with
  ``(beta1*L)^2 = 1.875104^2 = 3.5160`` for the first cantilever mode.
* ``K`` — the Southwell coefficient (~1.0-1.15 for the fundamental flap of a
  stiff/hingeless blade; a purely centrifugally-restrained articulated or
  gimballed/teetering blade tends to ``nu -> 1``). We use ``K = 1.1``.
* ``nu = omega_flap / Omega`` — reported per-rev, the natural rotor unit.

FIRST LAG (in-plane / edgewise) uses the same rotating-beam form with the
edgewise section stiffness ``EI_lag`` (much larger — the chord is the tall
dimension) and a weaker in-plane Southwell coefficient (``K_lag ~ 0.2``: in
plane the centrifugal restoring component is small). FIRST TORSION uses the
cantilever torsion mode ``omega_theta = (pi/2R)*sqrt(GJ / j_theta)`` with
``j_theta`` the blade mass polar inertia per unit length about the pitch axis;
the (small) centrifugal "tennis-racket" stiffening is neglected (conservative).

SECTION / MATERIAL — one coherent *smeared* idealization
--------------------------------------------------------
A small-UAV proprotor blade is a carbon-skin / foam-core (or reinforced-polymer)
section, not a solid billet. Rather than model skins and core separately we use
a single smeared structural section: the load-bearing material fills a fraction
``SECTION_FILL`` of the chord x thickness bounding box, with an EFFECTIVE
spanwise modulus and an effective allowable stress. This keeps the stiffness,
area and stress models mutually consistent.

Modulus, allowable and density all come from ``blade_material`` (see
``BLADE_MATERIALS``), not from three independent constants -- they describe one
material and used not to. ``E_BLADE`` below is only the default for callers with
no ``DesignInputs``. That coupling is not cosmetic: modulus sets the flap
frequency ratio, which sets the gimbal whirl-flutter speed, which is the binding
aeroelastic screen on this aircraft (49.4 m/s at 20 GPa against 33.6 at 9 GPa,
requirement 32.2).

``SECTION_FILL`` and ``BLADE_TC_RATIO`` are NOT yet material-driven, and they
should be: a moulded propeller is a solid section, a carbon-skin/foam blade is
not. They are left as single constants deliberately -- the values for a specific
catalogue propeller are not known here, and inventing per-material numbers would
manufacture precision rather than add it. Root bending goes as 1/t^2, so this is
the largest open uncertainty in the blade stress (see
``validation/compare_catalogue_props.py``, which prints the spread).

Both frequencies and stresses are quite sensitive to modulus / ``SECTION_FILL``
(documented in the returned ``idealizations``); the value of the model is the
physics and the trends, not three-significant-figure precision.

Blade planform: chord from the rotor solidity ``c = sigma*pi*R/Nb`` (the same
representative chord ``whirl_flutter`` and ``bemt`` use), thickness
``t = tc*c``. Blade mass from that SAME geometry and the material density
(``blade_mass_kg``), not from a share of the rotor-group mass -- the group mass
receives the blades, not the other way round.

HONEST SCOPE
------------
Analytical rotating-beam estimates on a uniform-ish blade: single fundamental
mode per axis, uncoupled flap / lag / torsion (no elastic flap-lag-torsion
coupling, no pitch-flap ``delta_3``), smeared section properties, quasi-static
aerodynamic (thrust) loading at the hover condition, ideal built-in root. A
conceptual SCREEN — not a comprehensive elastic-blade rotor-dynamics analysis
(CAMRAD / RCAS / DYMORE).

References
----------
* Johnson, W., "Rotorcraft Aeromechanics," Cambridge Univ. Press (2013) —
  rotating-beam flap/lag/torsion, Southwell stiffening, per-rev frequencies.
* Johnson, W., "Helicopter Theory," Princeton (1980) — flap frequency ratio nu.
* Bramwell, A.R.S., "Bramwell's Helicopter Dynamics," 2nd ed. (2001) — rotating
  cantilever blade natural frequencies and centrifugal (Southwell) stiffening.
"""
from __future__ import annotations

import math

# Reuse the SAME blade-mass split and root cut-out the whirl-flutter models use,
# so "how much of the rotor group is blade" is defined in exactly one place.
from .whirl_flutter import ROOT_CUTOUT

# --- section / material assumptions (documented, easy to audit) --------------
E_BLADE = 20.0e9        # DEFAULT effective spanwise modulus, for callers with no
                        # DesignInputs. The live value comes from `blade_material`
                        # (BLADE_MATERIALS[...]["E_Pa"]). Carbon-skin/foam-core sits
                        # between solid carbon (~70-130 GPa) and plastic (~3.5 GPa).
POISSON = 0.3           # -> shear modulus G = E / (2*(1+nu))
BLADE_TC_RATIO = 0.12   # blade section thickness / chord (proprotor airfoil)
SECTION_FILL = 0.5      # structural material fraction of the chord x thickness box
BLADE_ALLOWABLE_MPA = 200.0  # working allowable of the smeared blade material [MPa]

# The blade was TWO parts in one tool: sized here as a composite, charged FDM print
# roughness in prop_forward. One material now drives allowable, modulus and the surface
# finish it implies, so the two cannot disagree unnoticed. Defaults keep the composite
# numbers this module has always used, so nothing moves until the material is changed.
BLADE_MATERIALS = {
    # Carbon-skin / foam-core, moulded. The stiffness this module has always assumed.
    "composite": {"allowable_MPa": 200.0, "E_Pa": 20.0e9,
                  "density_kg_m3": 1500.0, "surface_finish": "smoothed"},
    # A CATALOGUE propeller: APC and its peers are glass-filled nylon, not carbon.
    # This matters more than it looks. Blade modulus sets the flap frequency ratio nu,
    # nu sets the gimbal whirl-flutter speed, and that speed is the binding aeroelastic
    # screen on this aircraft. Measured 2026-08-28 on the re-optimised design against a
    # 32.2 m/s requirement: 49.4 m/s at 20 GPa (clears by 53%), 34.7 m/s at 9 GPa
    # (clears by 7.6%), and it FAILS below about 7 GPa. So "buy the propeller" and
    # "clear whirl flutter" are not independent choices.
    "catalogue_prop": {"allowable_MPa": 90.0, "E_Pa": 9.0e9,
                       "density_kg_m3": 1560.0, "surface_finish": "smoothed"},
    # 40 MPa printed PLA yield x 0.55 FDM interlayer knockdown (structures.py)
    "printed_pla": {"allowable_MPa": 40.0 * 0.55, "E_Pa": 3.5e9,
                    "density_kg_m3": 1240.0, "surface_finish": "pla_0.1mm"},
}


def blade_material_props(inp) -> dict:
    """Allowable / modulus / density / implied surface finish for the blade material."""
    name = getattr(inp, "blade_material", "composite")
    return BLADE_MATERIALS.get(name, BLADE_MATERIALS["composite"])


def blade_material_consistent(inp) -> dict:
    """Do the STRUCTURAL material and the AERODYNAMIC surface finish describe the same
    blade? They did not: the structure was a composite and the surface was a 3-D print.

    This reports rather than repairs. Which blade to build is an open decision (printed
    at higher solidity, moulded composite, or a catalogue propeller) and they do not
    have the same validation standing, so the tool must not pick one silently.
    """
    name = getattr(inp, "blade_material", "composite")
    props = blade_material_props(inp)
    finish = getattr(inp, "blade_surface_finish", "pla_0.1mm")
    implied = props["surface_finish"]
    printed_finishes = {"pla_0.1mm", "pla_0.2mm", "petg_0.1mm"}
    finish_is_printed = finish in printed_finishes
    material_is_printed = name == "printed_pla"
    ok = finish_is_printed == material_is_printed
    return {
        "ok": ok, "blade_material": name, "surface_finish": finish,
        "implied_surface_finish": implied,
        "allowable_MPa": props["allowable_MPa"],
        "reason": "" if ok else (
            f"blade_material={name!r} (allowable {props['allowable_MPa']:.1f} MPa, "
            f"implies {implied!r}) but blade_surface_finish={finish!r}: the structural "
            "model and the aerodynamic model are describing different blades"),
    }
SOUTHWELL_K = 1.1       # fundamental-flap Southwell coefficient (~1.0-1.15)
SOUTHWELL_K_LAG = 0.2   # PICKED: weak in-plane (edgewise) Southwell centrifugal-stiffening
#                         coefficient. Edgewise stiffening is genuinely small (chordwise EI
#                         >> flap), so the value is low; the ground-resonance conclusion is
#                         stiff-inplane and robust to it. See PROVENANCE_AUDIT.md.
CANTILEVER_B1L2 = 1.875104 ** 2   # (beta1*L)^2 = 3.5160, first cantilever mode
SF_ULT = 1.5            # ultimate safety factor applied to the combined stress
GRAVITY = 9.81

# The value the whirl models assume when not handed the blade's computed ratio.
# This said "the value whirl_flutter_flap.py currently ASSUMES" and was 1.1, while that
# function defaulted to 1.05 -- so `gimbal_ratio_delta` below reported the gap against a
# number nothing used. One source now, in config.
from .config import GIMBAL_FREQ_RATIO_ASSUMED



def blade_mass_kg(dv, inp, root: float = ROOT_CUTOUT) -> float:
    """ONE blade's mass, from its OWN geometry and material.

    It used to be ``BLADE_MASS_FRACTION * rotor_group_mass / Nb``. That fraction was
    calibrated when the group mass was a ROTOR mass (``propulsion.rotor_mass_kg``, a
    disk-area law), and it was never revisited when the group became motor-dominated --
    so three different blade masses were in circulation at the same design point:
    10.12 g here, 29.93 g from the motor-derived group, and 6.4 g from the blade itself.

    The blade's geometry was already known to this module (chord from solidity, thickness
    from t/c, span from the root cut-out) and its density is now known too, from
    ``blade_material``. So the mass comes from the part:

        m_blade = SECTION_FILL * rho * c * t * (1 - root) * R

    Sanity anchor: an APC 12x6E (R = 0.152 m, glass-filled nylon) is 19-22 g for the
    whole two-bladed prop INCLUDING the hub, i.e. about 7 g of blade each. This gives
    6.4 g at R = 0.15 m -- the right part. The old 10.12 g was 1.6x heavy, and that
    mattered: it is what made the flap-whirl margin look like 3% when it is 27%.
    """
    Nb = int(getattr(inp, "rotor_blades", 2))
    sigma = float(getattr(inp, "rotor_solidity", 0.10))
    R = float(dv.rotor_radius_m)
    c = sigma * math.pi * R / Nb                    # representative chord (solidity)
    t = BLADE_TC_RATIO * c
    rho = blade_material_props(inp)["density_kg_m3"]
    return SECTION_FILL * rho * c * t * (1.0 - root) * R


def rotor_blades_mass_kg(dv, inp, root: float = ROOT_CUTOUT) -> float:
    """All blades on ONE rotor — what the whirl models need for polar inertia."""
    return blade_mass_kg(dv, inp, root) * int(getattr(inp, "rotor_blades", 2))

def blade_dynamics(dv, inp, res) -> dict:
    """Rotating blade flap/lag/torsion frequencies + centrifugal/aero stress state.

    Parameters
    ----------
    dv  : DesignVars   (rotor_radius_m)
    inp : DesignInputs (rotor_tip_speed_ms, rotor_solidity, rotor_blades, n_rotors)
    res : mission Result (mtow_kg -> hover thrust)

    Returns a dict of per-rev frequencies (flap ``nu``, lag, torsion), the root
    centrifugal tension & stress, the flap bending stress & combined margin, blade
    tip deflection, ``gimbal_freq_ratio_computed`` (= flap ``nu``, for comparison
    to ``whirl_flutter_flap`` 's assumed 1.1) and a ``blade_safe`` flag.
    """

    # --- operating point ----------------------------------------------------
    R = float(dv.rotor_radius_m)
    Nb = int(getattr(inp, "rotor_blades", 2))
    sigma = float(getattr(inp, "rotor_solidity", 0.10))
    v_tip = float(getattr(inp, "rotor_tip_speed_ms", 110.0))
    n_rotors = int(getattr(inp, "n_rotors", 4))
    Omega = v_tip / R                      # proprotor speed [rad/s]
    rpm = Omega * 60.0 / (2.0 * math.pi)

    # --- blade geometry & mass ---------------------------------------------
    c = sigma * math.pi * R / Nb           # representative blade chord (solidity)
    t = BLADE_TC_RATIO * c                 # section thickness
    m_blade = blade_mass_kg(dv, inp)       # from the blade's own geometry + material
    mu = m_blade / R                       # running mass, uniform blade 0->R [kg/m]

    # --- smeared section properties ----------------------------------------
    # Modulus from the MATERIAL, not the module constant. E_BLADE stays as the default
    # for callers with no inputs, but a blade whose density and allowable come from
    # `blade_material` must take its stiffness from there too -- the three are one
    # material. Leaving E hardcoded is how the whirl margin came to be quoted at +53%
    # on a carbon-skin assumption while the mass model was anchored on a glass-nylon
    # propeller that clears by 7.6%.
    _mat = blade_material_props(inp)
    E_b = float(_mat.get("E_Pa", E_BLADE))
    A_sec = SECTION_FILL * c * t                    # structural x-section area [m^2]
    I_flap = SECTION_FILL * c * t ** 3 / 12.0       # out-of-plane 2nd moment [m^4]
    I_lag = SECTION_FILL * t * c ** 3 / 12.0        # in-plane (edgewise) 2nd moment
    J_tor = SECTION_FILL * c * t ** 3 / 3.0         # thin-section torsion constant
    G_BLADE = E_b / (2.0 * (1.0 + POISSON))
    EI_flap = E_b * I_flap
    EI_lag = E_b * I_lag
    GJ = G_BLADE * J_tor

    # ======================================================================
    # 1) ROTATING FLAP FREQUENCY  (Southwell:  w_flap^2 = w_nr^2 + K*Omega^2)
    # ======================================================================
    omega_nr = CANTILEVER_B1L2 * math.sqrt(EI_flap / (mu * R ** 4))   # non-rotating
    omega_flap = math.sqrt(omega_nr ** 2 + SOUTHWELL_K * Omega ** 2)  # rotating
    nu_flap = omega_flap / Omega                                      # per-rev

    # first LAG (edgewise) — same rotating-beam form, weak in-plane stiffening
    omega_lag_nr = CANTILEVER_B1L2 * math.sqrt(EI_lag / (mu * R ** 4))
    omega_lag = math.sqrt(omega_lag_nr ** 2 + SOUTHWELL_K_LAG * Omega ** 2)
    nu_lag = omega_lag / Omega

    # first TORSION — cantilever torsion mode (mass polar inertia per length about
    # the pitch axis, chordwise-dominated ~ mu*c^2/12); centrifugal stiffening
    # (tennis-racket effect) neglected -> conservative (lower) frequency.
    j_theta = mu * c ** 2 / 12.0
    omega_tor = (math.pi / (2.0 * R)) * math.sqrt(GJ / j_theta)
    nu_tor = omega_tor / Omega

    # ======================================================================
    # 2) CENTRIFUGAL LOAD  (the dominant blade load)
    # ======================================================================
    # T_cf = integral_0^R mu*Omega^2*r dr = 1/2 * mu*Omega^2*R^2 = 1/2 m_blade Omega^2 R
    T_cf = 0.5 * m_blade * Omega ** 2 * R                 # root tension [N]
    sigma_cf = T_cf / A_sec                               # root centrifugal stress [Pa]

    # ======================================================================
    # 3) FLAP BENDING FROM THRUST  (M_flap = (T_rotor/Nb)*(2R/3))
    # ======================================================================
    thrust_total = float(res.mtow_kg) * GRAVITY          # hover thrust ~ weight
    T_rotor = thrust_total / n_rotors                    # per rotor
    T_blade = T_rotor / Nb                                # per blade
    M_flap = T_blade * (2.0 * R / 3.0)                   # root flap moment [N*m]
    sigma_bend = M_flap * (t / 2.0) / I_flap             # extreme-fibre bending [Pa]

    # combined root stress (CF tension + bending add on the tension fibre)
    sigma_comb = sigma_cf + sigma_bend
    allow_Pa = blade_material_props(inp)["allowable_MPa"] * 1e6
    margin_of_safety = allow_Pa / (SF_ULT * sigma_comb) - 1.0 if sigma_comb > 0 else float("inf")
    blade_safe = bool(sigma_comb > 0 and (allow_Pa / (SF_ULT * sigma_comb)) >= 1.0)

    # ======================================================================
    # 4) BLADE TIP DEFLECTION  (cantilever + centrifugal stiffening)
    # ======================================================================
    w_dist = T_blade / R                                 # uniform lift [N/m]
    delta_nr = w_dist * R ** 4 / (8.0 * EI_flap)         # non-rotating cantilever tip
    # centrifugal stiffening scales flap stiffness by (w_flap/w_nr)^2 -> reduces defl.
    stiffen = (omega_nr / omega_flap) ** 2
    delta_rot = delta_nr * stiffen                       # rotating tip deflection [m]

    # ======================================================================
    # 5) RESONANCE — flap per-rev vs the low integer/blade harmonics
    # ======================================================================
    harmonics = sorted({1, 2, 3, Nb})
    res_margin = min(abs(nu_flap - h) for h in harmonics)
    near_resonance = res_margin < 0.10

    return {
        # --- per-rev frequencies (the rotor-natural unit) -------------------
        "flap_freq_per_rev": nu_flap,
        "lag_freq_per_rev": nu_lag,
        "torsion_freq_per_rev": nu_tor,
        "flap_freq_nonrot_per_rev": omega_nr / Omega,
        "flap_freq_rotating_rad_s": omega_flap,
        "flap_freq_nonrot_rad_s": omega_nr,
        "flap_freq_rotating_Hz": omega_flap / (2.0 * math.pi),
        "lag_freq_rad_s": omega_lag,
        "torsion_freq_rad_s": omega_tor,
        "southwell_stiffened": bool(omega_flap > omega_nr),   # rotating > non-rotating
        "southwell_K": SOUTHWELL_K,
        # --- the whirl-flutter tie-in --------------------------------------
        "gimbal_freq_ratio_computed": nu_flap,
        "gimbal_freq_ratio_assumed": GIMBAL_FREQ_RATIO_ASSUMED,
        "gimbal_ratio_delta": nu_flap - GIMBAL_FREQ_RATIO_ASSUMED,
        # --- centrifugal / stress state ------------------------------------
        "root_tension_N": T_cf,
        "root_cf_stress_MPa": sigma_cf / 1e6,
        "flap_bending_moment_Nm": M_flap,
        "flap_bending_stress_MPa": sigma_bend / 1e6,
        "combined_root_stress_MPa": sigma_comb / 1e6,
        "blade_allowable_MPa": blade_material_props(inp)["allowable_MPa"],
        "blade_material": getattr(inp, "blade_material", "composite"),
        "material_consistent": blade_material_consistent(inp),
        "safety_factor_ult": SF_ULT,
        "margin_of_safety": margin_of_safety,
        "blade_safe": blade_safe,
        # --- deflection ----------------------------------------------------
        "tip_deflection_mm": delta_rot * 1e3,
        "tip_deflection_nonrot_mm": delta_nr * 1e3,
        "tip_deflection_frac_R": delta_rot / R,
        "cf_stiffening_factor": stiffen,
        # --- resonance -----------------------------------------------------
        "resonance_margin_per_rev": res_margin,
        "near_resonance": near_resonance,
        # --- operating point / geometry (diagnostics) ----------------------
        "Omega_rad_s": Omega,
        "rpm": rpm,
        "blade_mass_kg": m_blade,
        "blade_chord_m": c,
        "blade_thickness_m": t,
        "EI_flap_Nm2": EI_flap,
        "EI_lag_Nm2": EI_lag,
        "GJ_Nm2": GJ,
        "n_blades": Nb,
        "method": ("Rotating-beam blade dynamics: Southwell flap "
                   "(w_flap^2 = w_nr^2 + K*Omega^2) from a cantilever EI estimate, "
                   "edgewise lag & cantilever torsion; centrifugal root tension "
                   "1/2 m Omega^2 R + thrust flap bending; smeared carbon/foam section"),
        "idealizations": [
            "single fundamental mode per axis; uncoupled flap/lag/torsion "
            "(no elastic flap-lag-torsion coupling, no delta_3 pitch-flap)",
            "uniform-ish blade (constant chord from solidity, mass spread 0->R)",
            f"smeared section: effective E={E_b/1e9:.0f} GPa, fill={SECTION_FILL}, "
            f"t/c={BLADE_TC_RATIO} — frequencies & stresses are sensitive to these",
            f"Southwell K={SOUTHWELL_K} (flap), {SOUTHWELL_K_LAG} (lag); "
            "torsion centrifugal (tennis-racket) stiffening neglected",
            "quasi-static thrust load at hover (thrust ~ weight); ideal built-in root",
            "conceptual SCREEN — not an elastic-blade rotor-dynamics code (CAMRAD/RCAS)",
        ],
        "references": [
            "Johnson, Rotorcraft Aeromechanics (2013); Helicopter Theory (1980)",
            "Bramwell's Helicopter Dynamics, 2nd ed. (2001)",
        ],
    }
