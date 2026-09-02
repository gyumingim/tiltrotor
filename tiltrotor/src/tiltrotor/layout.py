"""Constraint-driven layout: fuselage box, rotor positions, boom length.

These are NOT aerodynamically optimized — they are geometric/packaging rules:
  - Fuselage: a box sized to hold payload + battery + avionics (with margin).
  - CG: placed at 25% of the mean chord (standard subsonic neutral-point margin).
  - Rotors: longitudinally symmetric about the CG so hover thrust balances, and
            far enough fore/aft to clear the wing; laterally clear of the fuselage.
  - Booms: two side rails spanning the front-to-rear rotor pair.

All outputs in mm. Coordinate frame for the assembly: x = aft (downstream) from
the wing-root leading edge, y = lateral from the centreline.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .config import X_AC_MAC_FRAC, DesignInputs, DesignVars
from .mission import Result
from .weights import (BATTERY_PACK_DENSITY_KG_M3, BATTERY_SPECIFIC_ENERGY_WH_KG,
                      BATTERY_USABLE_FRACTION)

MM = 1000.0
# Packaging assumptions (conceptual; first thing to tune against real hardware).
PAYLOAD_DENSITY = 700.0        # kg/m^3, mixed payload/electronics packing
BATTERY_DENSITY = BATTERY_PACK_DENSITY_KG_M3   # single source in weights.py
AVIONICS_VOLUME_M3 = 5.0e-4    # 0.5 L for FC/GPS/radio/wiring
PACKING_MARGIN = 1.4           # empty space inside the fuselage
CLEARANCE_MM = 25.0            # prop-tip to structure clearance
# Fuselage box proportions: length : width : height.
# The L/H ratio is OPTIMIZED (not guessed): for a body holding a fixed volume,
# fuselage drag ∝ FF(f)·f^(1/3) with fineness f = L/D_eq and Raymer form factor
# FF = 1 + 60/f³ + f/400. Adding a structure-weight term (∝ wetted area ∝ f^(1/3))
# and minimizing gives f ≈ 6.7 (drag+structure balance; real fuselages are 5-7),
# i.e. L/H = f·(W/H + 1)/2. This replaces the old stubby f≈2.6 (63% more drag).
# width:height = 1.0 (circular). For a given cross-sectional area a circle has the
# minimum perimeter -> minimum wetted area -> minimum skin-friction drag, and it makes
# the Haack-profile fuselage a true body of revolution.
FUS_W_TO_H = 1.0


def _optimal_fuselage_L_to_H(w_to_h: float = FUS_W_TO_H, struct_weight: float = 0.5) -> float:
    best_f, best_cost, f = 6.0, 1e18, 3.0
    while f <= 10.0:
        ff = 1 + 60 / f ** 3 + f / 400
        cost = (ff + struct_weight) * f ** (1 / 3)
        if cost < best_cost:
            best_cost, best_f = cost, f
        f += 0.02
    return best_f * (w_to_h + 1) / 2     # L/H from the optimal fineness L/D_eq


FUS_LEN_TO_H = _optimal_fuselage_L_to_H()   # ~6.74 (= optimal fineness, since W/H=1)

# ---------------------------------------------------------------------------
# Fuselage OUTER PROFILE — single source. solid.py imports these; nothing else
# may re-declare them, because the volume sizing below integrates this exact
# profile and the two must never drift apart.
#
# Haack series with C = 1/3 (LV-Haack): minimum drag for a given VOLUME, which is
# the right objective for a pod that must hold payload+battery. Applied as a Haack
# nose over the front FUS_NOSE_FRAC, a cylindrical mid, then a Haack boat-tail
# closing to FUS_BASE_SCALE where the tail cone emerges.
FUS_NOSE_FRAC = 0.30
FUS_TAIL_FRAC = 0.55
FUS_BASE_SCALE = 0.10


def haack(u: float, C: float = 1.0 / 3.0) -> float:
    """Haack-series radius r/R at u in [0,1] (tip u=0 -> base r=R at u=1)."""
    th = math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * u)))
    return math.sqrt(max(0.0, th - math.sin(2 * th) / 2.0
                         + C * math.sin(th) ** 3)) / math.sqrt(math.pi)


def fus_scale(xi: float) -> float:
    """Cross-section scale (0..1) along the fuselage fraction xi (0 nose, 1 tail)."""
    if xi <= FUS_NOSE_FRAC:
        return haack(xi / FUS_NOSE_FRAC)
    if xi >= FUS_TAIL_FRAC:
        return FUS_BASE_SCALE + (1.0 - FUS_BASE_SCALE) * haack((1.0 - xi) / (1.0 - FUS_TAIL_FRAC))
    return 1.0


def _fuselage_shape_factor(n: int = 20000) -> float:
    """Solid volume / (L x W x H) for the profile above.

    [2026-08-07 DEFECT FIX] The sizing used to solve for a BOX of the required
    internal volume, but the body that gets built is this slender ellipse-section
    body of revolution, which fills only ~54% of that box. With the old
    PACKING_MARGIN=1.4 the pod therefore held 1.4 x 0.538 = 0.75 of what it had
    to carry — i.e. **the fuselage could not physically contain its own payload,
    battery and avionics, and was 25% short.** Dividing by this factor is the fix;
    it also happens to bring the pod's proportions closer to the airframe, which
    is how the defect was noticed at all (see proportions.py).
    """
    return sum((math.pi / 4.0) * fus_scale((i + 0.5) / n) ** 2 for i in range(n)) / n


FUS_SHAPE_FACTOR = _fuselage_shape_factor()   # ~0.538

# Tail sizing (conceptual, tail-volume method). H-tail is sized to hit the
# target static margin; V-tail uses a standard volume coefficient.
X_AC_WING = X_AC_MAC_FRAC   # single source in config; used as the CG target too
from .config import REAR_WING_X_LE_OVER_ROOT   # single source; three files place this wing
TAIL_ARM_FACTOR = 3.0  # tail moment arm L = factor * MAC
from .config import ETA_TAIL_CLEAN as TAIL_EFF   # tail dynamic-pressure ratio eta_t;
                                                # single source in config (slipstream and
                                                # jsbsim_fdm read the same one, and
                                                # slipstream computes a POWERED value
                                                # against it)
V_TAIL_VOLUME = 0.04   # vertical-tail volume coefficient (central in the 0.03-0.08
                       # range for this class; a touch more yaw-stability margin)
# [2026-08-07] EMPENNAGE PROPORTION. The stabiliser and the fin had their aspect
# ratios picked independently (4.0 and 1.5) with nothing checking them against each
# other, and the fin came out 0.85 of the stabiliser span — a tall fin on a small
# tailplane, which is most of why the empennage read as mismatched.
#
# The tail AREA is set by V_H (stability); only the ASPECT RATIOS decide how that
# area is distributed, so fixing the proportion this way is essentially free —
# unlike growing V_H, which was tried and measured and is NOT free (below).
AR_HTAIL = 6.0   # sailplane/UAV tailplanes run 5-7; higher AR also lowers the
                 # tail's own induced drag for the same download
AR_VTAIL = 1.0   # UAV fins run 1.0-2.0; the low end is what keeps the fin from
                 # towering over a high-aspect-ratio aircraft's small tailplane

# Horizontal-tail volume floor. TRIED AND REJECTED, kept at 0 with the evidence:
#
# The tail is sized purely to hit the static-margin target, giving V_H ~ 0.23 —
# less than half the published 0.5-1.0 convention. Forcing V_H >= 0.50 was
# implemented and measured on this airframe (2026-08-07, budget=fast):
#     MTOW      5.106 -> 5.217 kg   (+2.2%)
#     cruise L/D 14.7 -> 13.8       (-6%)
#     CAP       25.8  -> 34.6       WORSE, and Level 3 either way
# The usual argument for the convention floor - more tail buys pitch damping and
# rescues handling - runs backwards here: this airframe's problem is that CAP is
# already too HIGH (over-sensitive pitch, the known small-UAV failure mode), and a
# bigger tail raises it further. The other classic driver, takeoff rotation, does
# not exist for a VTOL. So the convention floor is not applicable to this aircraft
# and is not applied; V_H stays stability-driven and the cruise L/D stays.
# Re-open this if elevator authority against gusts is ever actually computed.
V_H_MIN = 0.0

# Rotor lateral station as a fraction of semi-span (see rotor_positions_m). Low
# end of the 0.30-0.40 wing-nacelle convention because whirl-flutter margin here
# is only 1.21x and pylon mass outboard erodes it.
BOOM_Y_SEMISPAN_FRAC = 0.32


@dataclass
class Tail:
    arm_mm: float          # moment arm, wing AC -> tail AC
    S_h_m2: float; b_h_mm: float; c_h_mm: float    # horizontal stab
    S_v_m2: float; b_v_mm: float; c_v_mm: float    # vertical stab
    V_H: float; V_V: float                          # volume coefficients achieved
    static_margin: float   # fraction of MAC (CG ahead of neutral point)
    np_mac: float          # neutral point, fraction of MAC
    cg_mac: float = X_AC_MAC_FRAC   # CG station that holds sm_target for this tail


@dataclass
class TandemFin:
    """Vertical fin on an aft boom, for the tandem. There is no horizontal tail: the
    rear wing is the pitch surface (see `stability_buildup.tandem_neutral_point`)."""
    S_v_m2: float; b_v_mm: float; c_v_mm: float
    x_le_mm: float          # fin LE, from the front wing LE
    arm_mm: float           # CG -> fin AC
    boom_len_mm: float      # aft of the rear wing's trailing edge
    V_V: float
    fin_mass_kg: float; boom_mass_kg: float
    x_rear_te_mm: float = 0.0   # rear-wing TE the boom is measured from


# Battery mass to assume when a caller has no `res` yet. The tandem CG barely depends
# on it -- measured, 0.8 -> 3.2 kg moves the CG 155.1 -> 153.6 mm, 1.5 mm, well inside
# the 10 mm station grid `compute_tandem_fin` sweeps -- which is what lets `mission`
# charge the fin before the battery has converged. `test_tandem_fin_is_one_aeroplane`
# holds that insensitivity rather than leaving it as an assumption.
BATTERY_KG_FOR_CG_SEED = 1.6


def nominal_fuselage_m(dv: DesignVars, inp: DesignInputs,
                       battery_kg: float | None = None):
    """(L, W, H, solid volume, fineness) of the pod, from a battery mass.

    The tail and the tandem neutral point both need the fuselage BEFORE the battery has
    converged -- tail area sets drag, drag sets power, power sets the battery -- so they
    size against a nominal one. `BATTERY_KG_FOR_CG_SEED` is that nominal. What matters
    is that every consumer uses the same one; the error against the converged battery is
    measured in `test_tail_is_one_tail`.
    """
    bk = BATTERY_KG_FOR_CG_SEED if battery_kg is None else float(battery_kg)
    v_pay = 0.0 if inp.mission.payload_external else inp.mission.payload_kg / PAYLOAD_DENSITY
    L, W, H = fuselage_dims_m((v_pay + bk / BATTERY_DENSITY + AVIONICS_VOLUME_M3) * PACKING_MARGIN)
    return L, W, H, L * W * H * FUS_SHAPE_FACTOR, L / max(1e-6, 0.5 * (W + H))


def main_tail(dv: DesignVars, inp: DesignInputs, battery_kg: float | None = None):
    """THE monoplane tail. Everyone who touches a tail gets this one.

    `compute_tail` takes OPTIONAL fuselage arguments and six call sites split into two
    camps over whether to pass them. Measured on the reference monoplane:

        without the fuselage (mission, bom, verify, jsbsim, slipstream)   S_h 321.3 cm2
        with it (compute_layout, and so solid and the drawings)           S_h 379.7 cm2

    18% of the primary stabiliser. The fuselage Munk couple is destabilising, so a tail
    sized without it is sized against the wrong opposing moment -- and it was the SMALL
    one that `mission` charged mass and drag for, that AVL was handed to produce every
    stability derivative, that `jsbsim` read Cmq and Cm_de off, and that the BOM told the
    builder to make, while `solid` drew the big one.

    Returns None when the configuration has no tail (tandem, or `add_tail` off).
    """
    if not (inp.add_tail and inp.n_wings == 1):
        return None
    _, _, _, vol, fine = nominal_fuselage_m(dv, inp, battery_kg)
    return compute_tail(dv, inp.target_static_margin, fus_volume_m3=vol,
                        fus_fineness=fine)


def tandem_np_mac(dv: DesignVars, inp: DesignInputs, battery_kg: float | None = None) -> float:
    """Neutral point of a TANDEM, as a fraction of MAC."""
    from .config import REAR_WING_X_LE_OVER_ROOT
    from .geometry import _trapezoid_chords
    from .stability_buildup import tandem_neutral_point
    _, _, _, vol, fine = nominal_fuselage_m(dv, inp, battery_kg)
    c_root_half, _ = _trapezoid_chords(dv.wing_area_m2 / 2.0, dv.span_m, dv.taper)
    return tandem_neutral_point(
        dv, x_le_rear_over_mac=REAR_WING_X_LE_OVER_ROOT * c_root_half / dv.mean_chord_m,
        fus_volume_m3=vol, fus_fineness=fine)["np_mac"]


def tandem_np_full(dv: DesignVars, inp: DesignInputs,
                   battery_kg: float | None = None) -> dict:
    """The whole `tandem_neutral_point` result, not just its `np_mac`."""
    from .config import REAR_WING_X_LE_OVER_ROOT
    from .geometry import _trapezoid_chords
    from .stability_buildup import tandem_neutral_point
    _, _, _, vol, fine = nominal_fuselage_m(dv, inp, battery_kg)
    c_root_half, _ = _trapezoid_chords(dv.wing_area_m2 / 2.0, dv.span_m, dv.taper)
    return tandem_neutral_point(
        dv, x_le_rear_over_mac=REAR_WING_X_LE_OVER_ROOT * c_root_half / dv.mean_chord_m,
        fus_volume_m3=vol, fus_fineness=fine)


def tandem_cg_mac(dv: DesignVars, inp: DesignInputs, battery_kg: float | None = None) -> float:
    """The CG a tandem is designed to, fraction of MAC: neutral point minus the margin."""
    return tandem_np_mac(dv, inp, battery_kg) - inp.target_static_margin


def tandem_fin(dv: DesignVars, inp: DesignInputs, battery_kg: float | None = None,
               mat=None) -> TandemFin:
    """THE tandem's fin -- sized AND placed, from the design alone.

    `compute_tandem_fin` needs a CG and a rear-wing trailing edge, and seven call sites
    were each working those out for themselves. They disagreed. Measured on the
    reference tandem before this existed:

        mission (assumed CG 0.25 MAC = 47.9 mm)   fin LE 576.5 mm   116.1 + 26.3 = 142.4 g
        layout / solid / bom (real CG 154.7 mm)   fin LE 686.6 mm   115.4 + 50.4 = 165.8 g

    So the sizing loop charged 142 g for a part the CAD drew 110 mm further aft and the
    BOM listed at 166 g -- and with a mass growth factor of ~2.4 the airframe carried
    about 56 g of MTOW nobody had budgeted. The single-wing 0.25-MAC assumption is simply
    not where a tandem's CG is: half the lifting area is at the back, so the neutral
    point sits near 0.95 MAC and the CG a margin ahead of it.

    Every caller uses this. Nobody invents a CG.
    """
    from .config import REAR_WING_X_LE_OVER_ROOT
    from .geometry import _trapezoid_chords
    c_root, _ = _trapezoid_chords(dv.wing_area_m2 / 2.0, dv.span_m, dv.taper)
    return compute_tandem_fin(dv, tandem_cg_mac(dv, inp, battery_kg) * dv.mean_chord_m,
                              REAR_WING_X_LE_OVER_ROOT * c_root + c_root,
                              inp.material if mat is None else mat)


def compute_tandem_fin(dv: DesignVars, x_cg_m: float, x_rear_te_m: float,
                       mat, v_v_target: float = V_TAIL_VOLUME) -> TandemFin:
    """Size a tandem's fin AND choose where to put it, by minimising fin + boom mass.

    A tandem has no tail, so nothing was sizing a fin -- and measured 2026-08-29 the
    geometry had no vertical surface at all: Cn_beta +0.00103 against +0.0605 for the
    monoplane, yaw damping essentially absent. The reliability and mass numbers the
    tandem was winning on were measured on an aircraft that cannot hold a heading.

    Where the fin goes is a real trade and it has an interior optimum, because the two
    costs pull opposite ways: a fin further aft has a longer arm and needs LESS area
    (S_v = V_V*S*b/arm), but the boom carrying it gets heavier. Measured on the
    reference tandem, fin LE from the front wing:

        0.40 m (at the rear wing)   S_v 0.125 m^2   fin 250 g + boom   6 g = 256 g
        0.70 m                      S_v 0.056 m^2   fin 113 g + boom  71 g = 184 g
        1.00 m                      S_v 0.036 m^2   fin  73 g + boom 137 g = 210 g

    So it is swept rather than asserted. `V_V` defaults to the same coefficient the
    monoplane's fin is sized to, so the two configurations are asked for the same
    directional stiffness rather than being compared at different ones.
    """
    from . import weights
    S, b = dv.wing_area_m2, dv.span_m
    best = None
    x = max(x_rear_te_m, x_cg_m + 0.05)
    while x <= x_cg_m + 1.2:
        arm = x - x_cg_m
        S_v = v_v_target * S * b / arm
        m_fin = weights.tail_mass_kg(S_v)
        boom_len = max(0.0, x - x_rear_te_m)
        m_boom = weights.printed_boom_mass_kg(boom_len, 1, mat) if boom_len > 0 else 0.0
        tot = m_fin + m_boom
        if best is None or tot < best[0]:
            best = (tot, x, arm, S_v, m_fin, m_boom, boom_len)
        x += 0.01
    tot, x, arm, S_v, m_fin, m_boom, boom_len = best
    b_v = math.sqrt(AR_VTAIL * S_v)
    return TandemFin(S_v_m2=S_v, b_v_mm=b_v * MM, c_v_mm=(S_v / b_v) * MM,
                     x_le_mm=x * MM, arm_mm=arm * MM, boom_len_mm=boom_len * MM,
                     V_V=v_v_target, fin_mass_kg=m_fin, boom_mass_kg=m_boom,
                     x_rear_te_mm=x_rear_te_m * MM)


def compute_tail(dv: DesignVars, sm_target: float,
                 fus_volume_m3: float | None = None,
                 fus_fineness: float | None = None) -> Tail:
    """Size the tail by the tail-volume method to reach `sm_target`.

    With CG at the wing AC (25% MAC, set by compute_layout), the static margin
    equals V_H * k where k = eta_t * (1 - de/da). So the required horizontal
    tail volume is V_H = sm_target / k. Verified numerically: AR=9 -> k=0.573,
    sm=0.15 -> V_H=0.262, S_HT=0.031 m^2 (355 x 89 mm). (Nelson, Flight Stability)
    """
    S_w, MAC, b, AR = dv.wing_area_m2, dv.mean_chord_m, dv.span_m, dv.aspect_ratio
    CLa_w = 2 * math.pi * AR / (AR + 2)      # finite-wing lift-curve slope, /rad
    L = TAIL_ARM_FACTOR * MAC

    # [2026-08-28] Downwash from USAF DATCOM instead of the far-field limit
    # 2*CL_alpha/(pi*AR). The old form did not know where the tail was, so moving
    # the tail could not change the downwash it flew in — which is the one thing
    # tail placement is for. See stability_buildup.downwash_gradient.
    from .stability_buildup import (downwash_gradient, fuselage_Cm_alpha,
                                    tail_term_vlm_ratio)
    de_da = downwash_gradient(AR, dv.taper, L, b, tail_height_m=0.0,
                              sweep_c4_deg=dv.sweep_deg)
    # ... times what the VLM says the tail ACTUALLY delivers of that term. The product
    # below is a design TARGET; AVL delivers 0.80-0.99 of it over AR 8-13 / taper
    # 0.35-0.70, so a tail sized against the uncalibrated k comes up short of the margin
    # it was sized for (0.867 of it on the reference design). See
    # `stability_buildup.tail_term_vlm_ratio`.
    k = TAIL_EFF * (1 - de_da) * tail_term_vlm_ratio(AR, dv.taper)

    # [2026-08-28] The FUSELAGE is now in the balance. A body at incidence carries
    # a destabilising couple (Munk, NACA TR-184) that moves the neutral point
    # FORWARD, and it was missing entirely: the tool sized the tail against a
    # wing+tail neutral point and then reported that as the aircraft's margin. On
    # the reference airframe the body eats ~3.5% MAC, so a "15%" margin was really
    # ~11.5%. The tail is now sized so the target margin survives the body.
    fus_shift = 0.0
    if fus_volume_m3:
        cm_fus = fuselage_Cm_alpha(fus_volume_m3, S_w, MAC, fus_fineness or 6.7)
        fus_shift = cm_fus / CLa_w
    V_H = max((sm_target + fus_shift) / k, V_H_MIN)
    S_h = V_H * S_w * MAC / L
    b_h = math.sqrt(AR_HTAIL * S_h); c_h = S_h / b_h

    V_V = V_TAIL_VOLUME
    S_v = V_V * S_w * b / L
    b_v = math.sqrt(AR_VTAIL * S_v); c_v = S_v / b_v

    # TRUE neutral point: wing AC + tail - fuselage couple (not wing+tail alone)
    np_mac = X_AC_WING + V_H * k - fus_shift
    # CG target: put the CG wherever it must sit to hold sm_target against THIS
    # tail. With the old stability-only sizing that was always X_AC_WING; with the
    # floor active the tail is bigger, the neutral point is further aft, and the CG
    # follows it (the wing effectively moves forward on the body — which is what a
    # real aircraft does, not a fudge).
    cg_mac = np_mac - sm_target
    return Tail(arm_mm=L * MM, S_h_m2=S_h, b_h_mm=b_h * MM, c_h_mm=c_h * MM,
                S_v_m2=S_v, b_v_mm=b_v * MM, c_v_mm=c_v * MM, V_H=V_H, V_V=V_V,
                static_margin=np_mac - cg_mac, np_mac=np_mac, cg_mac=cg_mac)


@dataclass
class Layout:
    x_cg_mm: float                      # aft of wing-root LE
    fus_len_mm: float
    fus_width_mm: float
    fus_height_mm: float
    rotor_radius_mm: float
    rotor_long_sep_mm: float            # front-to-rear rotor spacing (2*Lx)
    rotor_lat_sep_mm: float             # left-to-right spacing (2*boom_y)
    boom_len_mm: float
    boom_y_mm: float
    rotors_xy_mm: list                  # [(x, y), ...] 4 rotor hub centres
    total_length_mm: float              # nose (front prop) to tail (rear prop/stab)
    tail: Tail | None = None            # None for tandem (rear wing is the stabiliser)
    tail_x_ac_mm: float = 0.0           # tail aerodynamic centre, aft of wing LE
    # Weight & balance (real CG from component masses; battery placed to trim).
    cg_target_mm: float = 0.0           # desired CG (25% MAC)
    cg_actual_mm: float = 0.0           # achieved CG after placing the battery
    battery_x_mm: float = 0.0           # required battery longitudinal position
    balance_ok: bool = True             # battery fits inside the fuselage?
    static_margin_actual: float = 0.0   # from the achieved CG (fraction of MAC)
    # Neutral point of THIS configuration (monoplane tail-sized, or tandem). Carried
    # so `cg_envelope` does not have to re-derive it and get 0.25 for a tandem.
    np_mac: float = X_AC_MAC_FRAC
    # The Munk fuselage couple's share of `np_mac` (negative = forward = destabilising).
    # Carried so a VLM cross-check can compare LIKE FOR LIKE: AVL is given no body, so
    # its neutral point is the lifting-surface one and the analytic result has to have
    # this added back before the two are differenced.
    np_fuselage_shift_mac: float = 0.0



def fuselage_dims_m(internal_volume_m3: float):
    """(L, W, H) in metres of the BOUNDING BOX for a required internal volume.

    The body built inside this box is the Haack body of revolution defined above,
    which fills only FUS_SHAPE_FACTOR (~0.538) of the box — so the box must be
    inflated by 1/FUS_SHAPE_FACTOR for the *solid* to actually hold the volume.
    Omitting that was a real defect (see _fuselage_shape_factor).

    Single source for the volume->box sizing (layout, fuselage-drag estimate and
    hover download all call this)."""
    box_v = internal_volume_m3 / FUS_SHAPE_FACTOR
    h = (box_v / (FUS_LEN_TO_H * FUS_W_TO_H)) ** (1 / 3)
    return FUS_LEN_TO_H * h, FUS_W_TO_H * h, h


def rotor_positions_m(dv: DesignVars, fus_width_m: float, cg_mac: float | None = None) -> list:
    """4 rotor hub (x, y) in metres: longitudinally symmetric about the CG so hover
    thrust balances, clear of the wing fore/aft and of the fuselage side. Single
    source for the quad layout (compute_layout AND the hover-download overlap).

    LATERAL STATION [2026-08-07]: `by` used to be exactly the fuselage-clearance
    bound, i.e. a CONSTRAINT used as a DESIGN VALUE — nothing chose 26% semi-span,
    the pod width did. It is now a designed station with the clearance kept as a
    floor:

      * wing-mounted nacelles on transports sit around 0.30-0.40 semi-span, which
        is the proportion the eye expects and which buys roll authority in hover
        (control moment scales with y);
      * but pylon mass on a more flexible wing station COSTS whirl-flutter margin,
        and this design's margin is only 1.21x (whirl_flutter.py) — so the station
        is set at the LOW end of that convention, not the middle.

    Any change here must be re-checked against whirl_flutter, not just proportions.
    """
    clr = CLEARANCE_MM / MM
    MAC, R = dv.mean_chord_m, dv.rotor_radius_m
    x_cg = (X_AC_WING if cg_mac is None else cg_mac) * MAC
    lx = 0.5 * MAC + R + clr
    by_clear = fus_width_m / 2 + R + clr          # floor: tip clear of the pod
    by = max(by_clear, BOOM_Y_SEMISPAN_FRAC * dv.span_m / 2)
    return [(x_cg - lx, by), (x_cg - lx, -by), (x_cg + lx, by), (x_cg + lx, -by)]


def equivalent_tail(dv: DesignVars, inp: DesignInputs, lay=None, battery_kg=None):
    """A tail-shaped object for whichever configuration this is, or None if there is none.

    A monoplane has `lay.tail`. A TANDEM does not -- its pitch surface is the rear wing
    and its yaw surface is the fin on the aft boom -- so anything that only needs a few
    numbers off a tail (arm, areas, volumes) had to build one for itself. `flight` did;
    `jsbsim_fdm` did not, and simply crashed on a tandem with
    `AttributeError: 'NoneType' object has no attribute 'arm_mm'` the moment `main_tail`
    started (correctly) returning None for it. One adapter, so the next consumer inherits
    the tandem instead of discovering it.
    """
    from types import SimpleNamespace
    from .config import REAR_WING_X_LE_OVER_ROOT
    from .geometry import _trapezoid_chords
    t = getattr(lay, "tail", None) if lay is not None else None
    if t is not None:
        return t
    if lay is None and inp.add_tail and int(getattr(inp, "n_wings", 1) or 1) == 1:
        return main_tail(dv, inp, battery_kg)      # no Layout needed for a monoplane
    if not (inp.add_tail and int(getattr(inp, "n_wings", 1) or 1) == 2):
        return None
    S_rear = dv.wing_area_m2 / 2.0
    c_root, _ = _trapezoid_chords(S_rear, dv.span_m, dv.taper)
    MAC = dv.mean_chord_m
    # `lay` is optional: without one, the CG is the station this configuration is
    # DESIGNED to, which is what `_weight_balance` then trims the battery to reach.
    x_cg = (lay.x_cg_mm / 1000.0 if lay is not None
            else design_cg_mac(dv, inp, battery_kg) * MAC)
    arm_h = REAR_WING_X_LE_OVER_ROOT * c_root + 0.25 * MAC - x_cg
    fin = tandem_fin(dv, inp, battery_kg)
    c_rear = S_rear / dv.span_m
    return SimpleNamespace(
        S_h_m2=S_rear, b_h_mm=dv.span_m * 1000.0, c_h_mm=c_rear * 1000.0,
        S_v_m2=fin.S_v_m2, b_v_mm=fin.b_v_mm, c_v_mm=fin.c_v_mm,
        V_H=S_rear * arm_h / (dv.wing_area_m2 * MAC),
        V_V=fin.V_V, arm_mm=arm_h * 1000.0,
        np_mac=getattr(lay, "np_mac", X_AC_WING) if lay is not None else X_AC_WING,
        static_margin=(getattr(lay, "static_margin_actual", inp.target_static_margin)
                       if lay is not None else inp.target_static_margin),
        cg_mac=x_cg / MAC)


def design_cg_mac(dv: DesignVars, inp: DesignInputs,
                  battery_kg: float | None = None) -> float:
    """The CG station this configuration is designed to, fraction of MAC.

    0.25 for a monoplane (`compute_tail` puts the CG at the wing AC by construction),
    but 0.806 for a tandem -- half the lifting area is behind. `rotor_positions_m` takes
    this as an OPTIONAL argument and six call sites left it out, which put the tandem's
    rotors 107 mm from where the aircraft has them.
    """
    t = main_tail(dv, inp, battery_kg)
    if t is not None:
        return t.cg_mac
    if inp.n_wings == 2 and inp.add_tail:
        return tandem_cg_mac(dv, inp, battery_kg)
    return X_AC_WING


def rotor_positions(dv: DesignVars, inp: DesignInputs,
                    battery_kg: float | None = None) -> list:
    """THE four rotor hubs, (x, y) in metres. Nobody invents a fuselage width or a CG.

    `rotor_positions_m` needs both, and its callers were splitting three ways: a
    hard-coded 0.5 L battery for the pod (mission, propulsion, rotor_phasing), and the
    single-wing 0.25 MAC for the CG (six of eight sites). On a tandem that is a 107 mm
    longitudinal error, and the rotors' longitudinal station is what decides how much of
    the wing sits in the hover wake.
    """
    _, fus_w, _, _, _ = nominal_fuselage_m(dv, inp, battery_kg)
    return rotor_positions_m(dv, fus_w, design_cg_mac(dv, inp, battery_kg))


def compute_layout(dv: DesignVars, inp: DesignInputs, res: Result) -> Layout:
    mean_chord_mm = dv.mean_chord_m * MM
    R = dv.rotor_radius_m * MM

    # --- fuselage box from internal volume (shared sizing helper) ---
    energy_Wh = res.battery_kg * BATTERY_SPECIFIC_ENERGY_WH_KG * BATTERY_USABLE_FRACTION
    # externally slung payload does not take up internal pod volume
    v_payload = 0.0 if inp.mission.payload_external else inp.mission.payload_kg / PAYLOAD_DENSITY
    v_batt = res.battery_kg / BATTERY_DENSITY
    v_int = (v_payload + v_batt + AVIONICS_VOLUME_M3) * PACKING_MARGIN  # m^3
    L_m, W_m, H_m = fuselage_dims_m(v_int)
    fus_h, fus_w, fus_len = H_m * MM, W_m * MM, L_m * MM

    # --- tail FIRST: it sets where the CG has to be (see compute_tail.cg_mac) ---
    # `main_tail` sizes against the SOLID pod volume (not its bounding box), so the tail
    # meets the destabilising body couple it actually has to overcome -- and against the
    # NOMINAL battery, because `mission` must charge this same tail before the battery
    # exists. One tail, one aeroplane.
    tail = main_tail(dv, inp)
    # A TANDEM has no tail because the rear wing is the stabiliser -- but until
    # 2026-08-29 that meant it had no static margin either: `cg_mac` fell through to
    # X_AC_WING, the single-wing aerodynamic centre, which is not a margin, it is the
    # absence of one. (The tell was a short-period frequency of 68 rad/s against 10 for
    # the same aircraft with one wing.) The tandem neutral point is a standard
    # area-weighted result and `stability_buildup` already had every piece of it.
    tandem_np = None
    if tail is None and inp.n_wings == 2:
        tandem_np = tandem_np_full(dv, inp)

    if tail is not None:
        cg_mac = tail.cg_mac
    elif tandem_np is not None:
        cg_mac = tandem_cg_mac(dv, inp)
    else:
        cg_mac = X_AC_WING

    # --- CG, then rotors symmetric about it (shared quad-layout helper) ---
    x_cg = cg_mac * mean_chord_mm
    rotors = [(x * MM, y * MM) for x, y in rotor_positions_m(dv, W_m, cg_mac)]
    x_front, x_rear = rotors[0][0], rotors[2][0]
    boom_y = rotors[0][1]
    # boom ends just past the hubs to carry the nacelles (disks sweep beyond it).
    boom_len = (x_rear - x_front) + 4 * CLEARANCE_MM

    tail_x_ac = 0.0
    aft_extent = x_rear + R
    if tail is not None:
        tail_x_ac = x_cg + tail.arm_mm
        tail_te = tail_x_ac + 0.75 * tail.c_h_mm      # tail AC at 25% tail chord
        aft_extent = max(aft_extent, tail_te)

    total_len = aft_extent - (x_front - R)

    # --- weight & balance: real CG from component masses; place battery to trim ---
    np_mac_cfg = (tail.np_mac if tail is not None
                  else (tandem_np["np_mac"] if tandem_np is not None else X_AC_WING))
    if tandem_np is not None:
        _fus_shift = float(tandem_np.get("fuselage_shift_mac", 0.0))
    elif tail is not None:
        from .stability_buildup import fuselage_Cm_alpha
        _, _, _, _v, _f = nominal_fuselage_m(dv, inp)
        _cla = 2 * math.pi * dv.aspect_ratio / (dv.aspect_ratio + 2.0)
        _fus_shift = -fuselage_Cm_alpha(_v, dv.wing_area_m2, dv.mean_chord_m, _f) / _cla
    else:
        _fus_shift = 0.0
    wb = _weight_balance(dv, inp, res, mean_chord_mm, x_cg, fus_len,
                         rotors, tail, tail_x_ac, np_mac=np_mac_cfg)

    return Layout(
        x_cg_mm=x_cg, fus_len_mm=fus_len, fus_width_mm=fus_w, fus_height_mm=fus_h,
        rotor_radius_mm=R, rotor_long_sep_mm=x_rear - x_front, rotor_lat_sep_mm=2 * boom_y,
        boom_len_mm=boom_len, boom_y_mm=boom_y, rotors_xy_mm=rotors,
        total_length_mm=total_len, tail=tail, tail_x_ac_mm=tail_x_ac,
        cg_target_mm=x_cg, cg_actual_mm=wb["cg_actual"], battery_x_mm=wb["battery_x"],
        np_mac=np_mac_cfg,
        np_fuselage_shift_mac=_fus_shift,
        balance_ok=wb["ok"], static_margin_actual=wb["sm_actual"],
    )


def _weight_balance(dv: DesignVars, inp: DesignInputs, res: Result, MAC: float,
                    x_target: float, fus_len: float, rotors, tail, tail_x_ac,
                    np_mac: float | None = None) -> dict:
    """Solve for the battery position that trims CG to 25% MAC; check feasibility.

    Moment balance about the wing-root LE: sum(m_i * x_i) = M_total * x_cg.
    The battery is the movable ballast; if it must sit outside the fuselage the
    design has a balance problem and the achieved CG (battery clamped) is reported.
    """
    from . import propulsion, weights
    mat, cal = inp.material, inp.structure_calibration
    m_wing = weights.wing_mass_kg(dv, mat, int(getattr(inp, 'n_wings', 1))) * cal
    # Tail mass, or -- for a TANDEM -- the fin and its boom. `mission` charges those to
    # MTOW, and until 2026-08-29 the balance did not place them: 165 g sitting 690-990 mm
    # aft of a CG at 155 mm is a large moment, and leaving it out puts the trimming
    # battery in the wrong place. Charged in one file and unplaced in another is the
    # defect this session kept finding; here it is in code written the same session.
    m_tail = (weights.tail_mass_kg(tail.S_h_m2 + tail.S_v_m2) * cal) if tail else 0.0
    x_fin = None
    if tail is None and int(getattr(inp, "n_wings", 1)) == 2 and inp.add_tail:
        _fin = tandem_fin(dv, inp)
        m_tail = (_fin.fin_mass_kg + _fin.boom_mass_kg) * cal
        # fin at its quarter chord; boom mass at its own mid-length
        x_fin = ((_fin.fin_mass_kg * (_fin.x_le_mm + 0.25 * _fin.c_v_mm)
                  + _fin.boom_mass_kg * (_fin.x_rear_te_mm + 0.5 * _fin.boom_len_mm))
                 / max(_fin.fin_mass_kg + _fin.boom_mass_kg, 1e-9))
    # The SIZED motor+prop group -- CG and balance_ok ride on this: a rotor group 3x light moves the
    # centre of gravity and can call an unbalanceable aircraft balanced.
    m_rotor = (propulsion.rotor_group_mass_per_rotor(inp, res, dv.rotor_radius_m)
               * inp.n_rotors)
    # LIFT_CRUISE: the nose cruise motor+prop group is REAL MASS AT THE NOSE. Leaving
    # it out of this solve (or letting it ride at the lift-rotor centroid, where
    # mission's rotor_kg bookkeeping happens to carry it) puts ~185 g a third of a
    # metre from where it actually bolts on -- enough to move the CG several percent
    # of MAC on an aircraft balanced to a 15% static margin.
    m_cruise = float((getattr(res, "prop_info", None) or {})
                     .get("cruise_motor_group_kg") or 0.0)
    m_fus = weights.FUSELAGE_MASS_FRACTION * res.mtow_kg * cal
    m_av = weights.AVIONICS_MASS_KG
    m_batt = max(res.battery_kg, 1e-3)
    m_pay = inp.mission.payload_kg

    x_rotor = sum(x for x, _ in rotors) / len(rotors)   # motor group centroid
    x_wing = 0.42 * MAC                                 # wing structural CG aft of LE
    x_fus = x_av = x_target                             # pod centred on 1/4 chord
    # DROPPABLE / variable payload goes AT the CG — the standard stores practice
    # (external ordnance hangs at the CG for exactly this reason): at up to ~46% of
    # MTOW, ANY offset makes releasing it swing the CG outside the stability band.
    # (The old -0.08*fus_len forward offset made the optimized design statically
    # UNSTABLE after payload drop, SM -0.13 — caught by cg_envelope.) The battery
    # then trims only the small residual imbalance.
    x_pay = x_target
    x_tail = tail_x_ac if tail else (x_fin if x_fin is not None else x_target)
    # WHERE the cruise group sits. A pusher puts ~140 g at the tail instead of the
    # nose, which is a ~0.7 m swing of arm on this aircraft -- the battery has to move
    # forward to trim it, and `balance_ok` is what catches it if it cannot.
    if str(getattr(inp, "cruise_prop_position", "nose")).lower().startswith("tail"):
        x_cruise = (tail_x_ac if tail else x_fus + fus_len / 2.0) + 50.0
    else:
        x_cruise = x_fus - fus_len / 2.0  # the front face of the pod: the nose

    fixed_m = m_wing + m_tail + m_rotor + m_fus + m_av + m_pay + m_cruise
    fixed_mx = (m_wing * x_wing + m_tail * x_tail + m_rotor * x_rotor
                + m_fus * x_fus + m_av * x_av + m_pay * x_pay
                + m_cruise * x_cruise)
    M = fixed_m + m_batt
    x_batt = (M * x_target - fixed_mx) / m_batt         # battery x for CG=target

    fx0, fx1 = x_fus - fus_len / 2, x_fus + fus_len / 2
    ok = fx0 <= x_batt <= fx1
    x_batt_c = min(max(x_batt, fx0), fx1)
    cg_actual = (fixed_mx + m_batt * x_batt_c) / M
    # The neutral point, PASSED IN when the caller knows it. `tail.np_mac if tail else
    # X_AC_WING` was the whole story while only a monoplane could reach here; a tandem
    # has no tail and its neutral point is at 0.94 MAC, so the fallback made
    # `cg_envelope` report a static margin of -0.62 and an envelope that does not close.
    if np_mac is None:
        np_mac = (tail.np_mac if tail else X_AC_WING)
    return {"cg_actual": cg_actual, "battery_x": x_batt_c, "ok": ok,
            "sm_actual": np_mac - cg_actual / MAC,
            # component (mass_kg, x_mm) breakdown — consumed by cg_envelope.py to sweep
            # loading states (payload on/off, position tolerances) with the battery FROZEN
            # at its as-built position. Single source: same masses/arms as the trim solve.
            "components": {
                "cruise_motor": (m_cruise, x_cruise),
                "wing": (m_wing, x_wing), "tail": (m_tail, x_tail),
                "rotor_group": (m_rotor, x_rotor), "fuselage": (m_fus, x_fus),
                "avionics": (m_av, x_av), "payload": (m_pay, x_pay),
                "battery": (m_batt, x_batt_c),
            },
            "np_mac": np_mac, "fus_x_range": (fx0, fx1)}
