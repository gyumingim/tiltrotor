"""Load-derived sizing of the removable wing-to-fuselage joint.

The printed plug-in wing (carbon spar at 30% chord + rear anti-rotation pin + an
underside M3 retention bolt) used to carry PICKED dimensions in ``solid.py``
(engagement lengths, pin/bolt size).  This module derives those three dimensions
from the actual wing-root loads instead, so the joint is sized by formula and the
CAD can consume the numbers rather than guessing them.

The root loads come straight from ``structures.compute_structures``' own relations,
at the maneuver load factor:

    L_half  = n_z * MTOW * g / 2                         half-wing lift            [N]
    M_root  = L_half * ELLIPTIC_CENTROID * (b/2)         root bending moment       [N*m]
    T_root  = L_half * (x_ea - x_ac) * c_root            root torsion (Bredt axis) [N*m]

Three checks, each a standard fitting/bearing relation:

1. **Carbon-spar socket engagement L_spar** — the root BENDING moment is reacted by
   the fuselage socket as a bearing couple on the printed wall.  For a (near-rigid)
   rod of diameter D gripped over length L with an applied moment M, the reaction
   pressure is triangular and peaks at

       p_max = 6 M / (D L^2)                     (embedded-post / pin-in-socket, Roark)

   Requiring ``p_max <= sigma_bearing`` gives the minimum engagement

       L_spar >= sqrt( 6 * M_root * SF / (D * sigma_bearing) ).

2. **Anti-rotation pin** — a round spar in a round socket gives NO torsional restraint,
   so the pin reacts the whole root TORSION at its chordwise offset ``d`` from the spar:

       F_pin = T_root / d ,   d = (pin_frac - spar_frac) * c_root

   checked for pin double... single-shear ``tau = F_pin / (pi D_pin^2 / 4) <= tau_carbon``
   and PLA hole bearing ``F_pin / (D_pin * L_pin) <= sigma_bearing``.

3. **Retention bolt** — holds the panel on against the worst pop-off (negative-g)
   normal load ``F_ret = |n_neg| * MTOW * g / 2 * k_share``; an M3 (tensile capacity
   ~ proof-stress * stress-area) is checked in tension.

``sigma_bearing`` is the printed-PLA bearing allowable = tensile yield * FDM
interlayer knockdown (same knockdown ``structures`` uses).  Where the structural
requirement is tiny (pin, bolt) a HANDLING / printing minimum governs, and the
function says so explicitly — no dimension is left as an unexplained pick.

References:
  Roark's Formulas for Stress and Strain (bearing pressure, embedded members);
  Bruhn, *Analysis and Design of Flight Vehicle Structures* (lug / fitting bearing);
  Niu, *Airframe Structural Design* (mechanical joints).
"""
from __future__ import annotations

import math

from .config import DesignInputs, DesignVars
from .geometry import _trapezoid_chords
from .mission import Result
from . import structures as _st

G = 9.81

# --- material allowables (documented, single source) ---------------------------
CARBON_PIN_SHEAR_MPA = 90.0     # pultruded carbon rod, transverse single-shear (conservative;
#                                 tensile is ~600 but a pin fails in transverse shear)
M3_PROOF_TENSION_N = 3400.0     # M3 class-8.8 steel: stress area 5.03 mm^2 * ~640 MPa proof
BOLT_POPOFF_G = 1.5             # negative-g / hard-landing normal load the retainer holds
BOLT_LOAD_SHARE = 0.5           # share of that half-panel load taken at the single root bolt

# handling / printing minimums (govern where the load requirement is tiny) ------
PIN_HANDLING_MIN_DIAMETER_MM = 3.0    # below this a carbon pin bends during assembly
PIN_HANDLING_MIN_ENGAGE_MM = 12.0     # enough length to locate the panel by hand
SPAR_SOCKET_MIN_MM = 20.0             # a socket shorter than this is fiddly to seat

# locating-precision criterion for the pin engagement (usually governs the length):
# a pin of clearance ``cl`` engaged length ``L`` allows an angular incidence play
# theta ~ cl / L.  Requiring theta <= PIN_MAX_PLAY gives L >= cl / tan(theta_max).
PIN_MAX_PLAY_DEG = 0.5                 # max incidence/rotation slop from the pin fit
PIN_FIT_CLEARANCE_MM = 0.20            # printed pin in a printed hole. NOT the same as
#                                      solid.SPAR_SOCKET_CLEARANCE_MM (0.25), which is
#                                      the gap around a BOUGHT carbon tube. The comment
#                                      here used to claim it matched a constant
#                                      `solid.ALIGNMENT_PIN_CLEARANCE_MM` that has never
#                                      existed under that name.


def wing_joint_sizing(dv: DesignVars, inp: DesignInputs, res: Result,
                      load_factor: float | None = None, sf: float = 1.5,
                      spar_frac: float = 0.30, pin_frac: float = 0.68) -> dict:
    """Derive the plug-in wing-joint dimensions from the wing-root loads.

    Returns the root loads, the load-required and finally-chosen dimensions for the
    spar socket / pin / bolt, and a safety factor for each element.  ``sf`` is the
    extra factor applied on top of the ``load_factor`` maneuver load.
    """
    from .loadcases import MANOEUVRE_LIMIT_N
    load_factor = MANOEUVRE_LIMIT_N if load_factor is None else float(load_factor)
    mat = inp.material
    b = dv.span_m
    half = b / 2.0
    # ONE PANEL, not the whole planform: a tandem splits its area between two full-span
    # wings, each carrying half the lift (see geometry.panel_chords).
    from .geometry import panel_chords, panel_half_lift_N
    _n_panels = max(1, int(getattr(inp, "n_wings", 1) or 1))
    c_root = panel_chords(dv, _n_panels)[0]

    # --- root loads (identical relations to structures.compute_structures) ------
    L_half = panel_half_lift_N(res.mtow_kg, load_factor, _n_panels, G)
    M_root = L_half * _st.ELLIPTIC_CENTROID * half
    T_root = abs(L_half * (_st.ELASTIC_AXIS_FRAC - _st.AERO_CENTER_FRAC) * c_root)

    # --- allowables -------------------------------------------------------------
    sigma_bearing = mat.yield_strength_MPa * 1e6 * _st.FDM_STRENGTH_KNOCKDOWN   # Pa
    tau_carbon = CARBON_PIN_SHEAR_MPA * 1e6
    D_spar = _st.CARBON_SPAR_D_MM / 1000.0

    # --- 1. spar socket engagement from bending: L = sqrt(6 M SF / (D sigma)) ----
    L_spar_req = math.sqrt(6.0 * M_root * sf / (D_spar * sigma_bearing))        # m
    L_spar = max(L_spar_req, SPAR_SOCKET_MIN_MM / 1000.0)
    spar_governed_by = "bending load" if L_spar_req > SPAR_SOCKET_MIN_MM / 1000.0 else "handling minimum"
    # SF actually delivered at the chosen (or as-built, if larger) length:
    spar_sf = (D_spar * sigma_bearing * L_spar ** 2) / (6.0 * M_root) if M_root > 0 else float("inf")

    # --- 2. anti-rotation pin from torsion --------------------------------------
    d_lever = (pin_frac - spar_frac) * c_root                                   # m
    F_pin = T_root / d_lever if d_lever > 0 else 0.0
    D_pin_shear_req = math.sqrt(4.0 * F_pin * sf / (math.pi * tau_carbon)) if F_pin > 0 else 0.0
    D_pin = max(D_pin_shear_req, PIN_HANDLING_MIN_DIAMETER_MM / 1000.0)
    L_pin_bearing_req = F_pin * sf / (D_pin * sigma_bearing) if F_pin > 0 else 0.0
    # locating-precision length: L >= clearance / tan(play_max)  (usually governs)
    L_pin_locate = (PIN_FIT_CLEARANCE_MM / 1000.0) / math.tan(math.radians(PIN_MAX_PLAY_DEG))
    L_pin = max(L_pin_bearing_req, L_pin_locate, PIN_HANDLING_MIN_ENGAGE_MM / 1000.0)
    pin_shear_sf = (math.pi * D_pin ** 2 / 4.0 * tau_carbon) / F_pin if F_pin > 0 else float("inf")
    pin_governed_by = ("torsion load" if D_pin_shear_req >= PIN_HANDLING_MIN_DIAMETER_MM / 1000.0
                       else "handling minimum")
    pin_engage_governed_by = ("locating precision" if L_pin_locate >= max(L_pin_bearing_req, PIN_HANDLING_MIN_ENGAGE_MM / 1000.0)
                              else ("bearing load" if L_pin_bearing_req >= PIN_HANDLING_MIN_ENGAGE_MM / 1000.0 else "handling minimum"))

    # --- 3. retention bolt (tension) --------------------------------------------
    F_ret = BOLT_POPOFF_G * res.mtow_kg * G / 2.0 * BOLT_LOAD_SHARE
    bolt_sf = M3_PROOF_TENSION_N / F_ret if F_ret > 0 else float("inf")

    return {
        "load_factor": load_factor, "extra_sf": sf,
        "M_root_Nm": M_root, "T_root_Nm": T_root, "L_half_N": L_half,
        "sigma_bearing_MPa": sigma_bearing / 1e6,
        # spar socket
        "spar_diameter_mm": D_spar * 1000.0,
        "spar_engage_required_mm": L_spar_req * 1000.0,
        "spar_engage_chosen_mm": L_spar * 1000.0,
        "spar_governed_by": spar_governed_by,
        "spar_bearing_SF": spar_sf,
        # pin
        "pin_lever_mm": d_lever * 1000.0, "pin_force_N": F_pin,
        "pin_diameter_required_mm": D_pin_shear_req * 1000.0,
        "pin_diameter_chosen_mm": D_pin * 1000.0,
        "pin_engage_required_mm": L_pin_bearing_req * 1000.0,
        "pin_engage_locate_mm": L_pin_locate * 1000.0,
        "pin_engage_chosen_mm": L_pin * 1000.0,
        "pin_shear_SF": pin_shear_sf,
        "pin_governed_by": pin_governed_by,
        "pin_engage_governed_by": pin_engage_governed_by,
        # bolt
        "bolt_retention_N": F_ret, "bolt_tension_SF": bolt_sf,
        "bolt_size": "M3",
        "method": ("joint dimensions derived from wing-root loads: spar engagement from "
                   "bearing-couple p=6M/(D L^2) (Roark), pin from torsion shear/bearing, "
                   "bolt from negative-g retention; PLA bearing = yield*FDM knockdown"),
    }


if __name__ == "__main__":   # pragma: no cover
    from .mission import evaluate
    dv = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                    twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")
    inp = DesignInputs()
    s = wing_joint_sizing(dv, inp, evaluate(dv, inp))
    print(f"M_root={s['M_root_Nm']:.1f} Nm  T_root={s['T_root_Nm']:.2f} Nm")
    print(f"spar socket: need {s['spar_engage_required_mm']:.1f} mm ({s['spar_governed_by']}), "
          f"chosen {s['spar_engage_chosen_mm']:.1f} mm, SF {s['spar_bearing_SF']:.1f}")
    print(f"pin: {s['pin_diameter_chosen_mm']:.1f} mm ({s['pin_governed_by']}), "
          f"shear SF {s['pin_shear_SF']:.1f}, engage {s['pin_engage_chosen_mm']:.1f} mm")
    print(f"bolt {s['bolt_size']}: retention {s['bolt_retention_N']:.0f} N, tension SF {s['bolt_tension_SF']:.0f}")
