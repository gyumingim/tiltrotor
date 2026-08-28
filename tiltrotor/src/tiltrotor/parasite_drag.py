"""Parasite drag of the parts the buildup forgot: booms, nacelles, hubs, junctions.

The cruise drag buildup accounted for the wing (VLM), the fuselage pod (form factor),
the tail (wetted flat plate), stopped rotor blades and a slung payload. It did NOT
account for:

  * the two carbon BOOMS that carry the four rotors — their mass was charged
    (`weights.printed_boom_mass_kg`, sized from the same rotor spacing) but their
    drag was not. The tool knew the booms existed and how long they were, and only
    billed them for weight.
  * the four NACELLES / motor pods at the boom ends.
  * the four rotor HUBS. Literature: a rotor hub assembly is up to **30% of a
    helicopter's parasite drag**, hub+pylon up to **40%** (LITERATURE_2020s.md §57).
  * JUNCTION interference, which conceptual practice puts at **6-10% of parasite
    drag even on a well-designed airframe** (§60).

The helicopter 30% figure is NOT applied directly, and that matters: it is measured
on a big articulated hub in EDGEWISE flow, while these nacelles sit at 0 deg tilt in
cruise so their hubs are in AXIAL flow behind a spinner. Importing the number would
overstate the drag badly. Instead every component is built from its own geometry and
the literature range is used only as a plausibility BAND, reported by
`check_against_literature` — if the geometric buildup lands far outside it, that is a
signal to go look, not a licence to rescale.

Method (standard conceptual buildup, e.g. Raymer ch.12 / Hoerner):
    Cf  = 0.455 / (log10(Re))^2.58                 Prandtl-Schlichting, turbulent
    FF  = 1 + 60/f^3 + f/400                       body of revolution, f = l/d
    CDA = Cf * FF * S_wet  (+ Cd_nose * A_frontal for a bluff, unfaired hub)
"""
from __future__ import annotations

import math

NU_AIR = 1.46e-5

# Hub nose treatment. This is a real build decision with a real number attached:
# a printed spinner over the hub is nearly free in mass and removes most of the
# bluff-body term; leaving the hub and blade roots exposed does not.
CD_NOSE_SPINNER = 0.05        # faired spinner, attached flow
CD_NOSE_EXPOSED = 0.35        # bare hub + blade roots, separated
# Junction interference, as a fraction of the summed component parasite drag. The
# conceptual-design band is 6-10% and it is not a coin flip which end applies: it is
# "rarely less than 5-6% for a well-designed, clean airplane" and "can be much higher"
# for a poorly designed one. A wing-root fillet of 4-8% of chord is what buys the low
# end, and it cuts junction drag by ~10% or more against an un-faired joint.
#
# This used to sit at the 0.08 midpoint no matter what the aircraft looked like — while
# the CAD had already built a proper multi-section cosine-blend wing-root fairing at 6%
# of root chord (`solid.WING_FAIRING_FRAC`), squarely inside the optimal band, whose
# docstring says "geometry only, no drag number claimed". The geometry knew something
# the drag build-up refused to use. It uses it now.
JUNCTION_FRACTION_FAIRED = 0.06      # fillet inside the 4-8%-of-chord optimum
JUNCTION_FRACTION_UNFAIRED = 0.10    # square joints, top of the band
JUNCTION_FILLET_OPTIMUM = (0.04, 0.08)   # fraction of chord


def junction_fraction(fairing_frac_of_chord: float | None = None) -> float:
    """Interference fraction for a junction with this fillet size (fraction of chord)."""
    if fairing_frac_of_chord is None:
        return JUNCTION_FRACTION_UNFAIRED
    lo, hi = JUNCTION_FILLET_OPTIMUM
    if fairing_frac_of_chord >= lo:
        return JUNCTION_FRACTION_FAIRED
    # partially faired: interpolate between square and optimal
    t = max(0.0, fairing_frac_of_chord / lo)
    return JUNCTION_FRACTION_UNFAIRED + t * (JUNCTION_FRACTION_FAIRED
                                             - JUNCTION_FRACTION_UNFAIRED)


JUNCTION_FRACTION = JUNCTION_FRACTION_FAIRED   # this airframe is faired; see above

# Motor/nacelle size scaling. A 0.168 m-radius (13 in) proprotor is driven by a
# 2814/3110-class outrunner, ~35 mm can diameter -> ~0.21 * R. The nacelle adds a
# wall and the tilt bearing around it.
MOTOR_D_OVER_R = 0.21
NACELLE_WALL_M = 0.008
NACELLE_FINENESS = 2.6        # length / diameter of the motor pod


def _cf_turbulent(re: float) -> float:
    return 0.455 / (math.log10(max(re, 1e4)) ** 2.58)


def _form_factor_slender(fineness: float) -> float:
    """Raymer's FUSELAGE/boom form factor. Valid for long slender bodies (f ~ 5-20);
    it diverges below that (f = 2.6 gives 4.4, which is nonsense for a motor pod)."""
    f = max(fineness, 4.0)
    return 1.0 + 60.0 / f ** 3 + f / 400.0


def _form_factor_nacelle(fineness: float) -> float:
    """Raymer's NACELLE form factor, the right one for a short pod: FF = 1 + 0.35/f.

    Using the slender-body formula here was a real error caught by
    `check_against_literature`, which reported the hub+nacelle share at 60% of
    parasite drag against a published ceiling of 40%. The guard was written to catch
    exactly this and did."""
    return 1.0 + 0.35 / max(fineness, 1.0)


def _body_CDA(length_m: float, diameter_m: float, V_ms: float,
              wetted_fraction: float = 1.0, kind: str = "slender") -> float:
    """Skin friction + form drag of a streamwise body of revolution."""
    if length_m <= 0 or diameter_m <= 0:
        return 0.0
    re = V_ms * length_m / NU_AIR
    s_wet = math.pi * diameter_m * length_m * wetted_fraction
    f = length_m / diameter_m
    ff = _form_factor_nacelle(f) if kind == "nacelle" else _form_factor_slender(f)
    return _cf_turbulent(re) * ff * s_wet


def boom_length_m(dv, fus_width_m: float, cg_mac: float | None = None) -> float:
    """Fore/aft boom length from the rotor stations — the SAME number the mass model
    uses, so a boom cannot be heavy and dragless at the same time."""
    from .layout import rotor_positions_m
    xs = [x for x, _ in rotor_positions_m(dv, fus_width_m, cg_mac)]
    return (max(xs) - min(xs)) + 0.10 if len(xs) > 1 else 0.0


def buildup(dv, inp, V_ms: float, fus_width_m: float,
            hub_faired: bool = True, cg_mac: float | None = None) -> dict:
    """Per-component drag areas (m^2) for the parts the old buildup omitted."""
    from .weights import BOOM_CARBON_OD_MM, BOOM_WALL_MM

    n_rotors = inp.n_rotors
    R = dv.rotor_radius_m

    # --- booms: two streamwise tubes, printed sleeve over a carbon tube ----------
    d_boom = (BOOM_CARBON_OD_MM + 2.0 * BOOM_WALL_MM) / 1000.0
    l_boom = boom_length_m(dv, fus_width_m, cg_mac)
    n_booms = 2
    cda_boom = n_booms * _body_CDA(l_boom, d_boom, V_ms)

    # --- nacelles: one motor pod per rotor, streamwise at 0 deg tilt in cruise ----
    d_nac = MOTOR_D_OVER_R * R + 2.0 * NACELLE_WALL_M
    l_nac = NACELLE_FINENESS * d_nac
    cda_nac = n_rotors * _body_CDA(l_nac, d_nac, V_ms, kind="nacelle")

    # --- hubs: the nose of each nacelle. Faired = spinner, else bare hub + roots --
    cd_nose = CD_NOSE_SPINNER if hub_faired else CD_NOSE_EXPOSED
    a_front = math.pi * (0.5 * d_nac) ** 2
    cda_hub = n_rotors * cd_nose * a_front

    subtotal = cda_boom + cda_nac + cda_hub
    try:                                   # credit the fairing the CAD actually builds
        from .solid import WING_FAIRING_FRAC as _ff
    except Exception:
        _ff = None
    j_frac = junction_fraction(_ff)
    cda_junction = j_frac * subtotal
    return {
        "boom_CDA": cda_boom, "nacelle_CDA": cda_nac, "hub_CDA": cda_hub,
        "junction_CDA": cda_junction, "junction_fraction": j_frac,
        "wing_fairing_frac_of_chord": _ff,
        "total_CDA": subtotal + cda_junction,
        "boom_length_m": l_boom, "boom_diameter_m": d_boom,
        "nacelle_diameter_m": d_nac, "hub_faired": hub_faired,
        "cd_nose": cd_nose,
    }


def check_against_literature(comp: dict, parasite_CDA_total: float) -> dict:
    """Is the hub+nacelle share plausible next to the published rotorcraft range?

    `parasite_CDA_total` must be the WHOLE airframe parasite drag area including the
    wing's profile drag, not just the extra-component total — comparing against a
    partial denominator inflates the share and would fire this check spuriously.

    Published: hub alone up to 30% of parasite drag, hub+pylon up to 40%, measured on
    helicopters in EDGEWISE flow. A tiltrotor cruising at 0 deg nacelle has its hubs in
    AXIAL flow behind spinners, so a share well BELOW that ceiling is the expected
    answer and is not a defect. A share ABOVE it would mean the geometry or the nose
    treatment is wrong. Reported, never used to rescale.
    """
    if parasite_CDA_total <= 0:
        return {"share": 0.0, "verdict": "no parasite drag to compare against"}
    share = (comp["hub_CDA"] + comp["nacelle_CDA"]) / parasite_CDA_total
    if share > 0.40:
        verdict = ("ABOVE the published hub+pylon ceiling (40%) — check the nacelle "
                   "size or the nose treatment")
    elif share > 0.30:
        verdict = "inside the published hub..hub+pylon band (30-40%)"
    else:
        verdict = ("below the published edgewise-flow ceiling, as expected for axial "
                   "flow behind a spinner")
    return {"share": share, "verdict": verdict,
            "published_hub_share": 0.30, "published_hub_pylon_share": 0.40}
