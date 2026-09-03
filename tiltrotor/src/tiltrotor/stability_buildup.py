"""Wing + FUSELAGE + tail neutral point — the combination, not the parts.

WHY THIS EXISTS
---------------
The tail was sized, and the static margin reported, from

    np/MAC = x_ac_wing + V_H * eta_t * (1 - de/da)

which is the WING-plus-TAIL neutral point. The fuselage was never in it. A
fuselage is **destabilising** in pitch, so the real neutral point sits FORWARD of
that number and the aircraft is less stable than the report claims. For this
airframe the shift is ~5% MAC, i.e. a nominal 15% margin is really ~10% — still
positive, but a third of the margin was being reported that did not exist.

Two combination effects are built here, both from the classical literature that
conceptual design has used for eighty years:

1. FUSELAGE PITCHING MOMENT (Munk).
   Munk, "The Aerodynamic Forces on Airship Hulls", NACA TR-184 (1924), showed a
   slender body at incidence in potential flow carries no net force but a pure
   couple, destabilising, proportional to its VOLUME:

       Cm_alpha_fus = (k2 - k1) * 2 * Vol_f / (S * MAC)          [per radian]

   (k2-k1) is the apparent-mass factor difference, ~0.9-0.95 for the fineness
   ratios of an aircraft fuselage; it tends to 1 for an infinitely slender body.
   The neutral point moves forward by Cm_alpha_fus / CL_alpha_wing.

   This is deliberately the CONSERVATIVE form. Multhopp's refinement (1942, used
   by DATCOM and Roskam) integrates the local body width against the local
   upwash/downwash, and the aft body — sitting in the wing's downwash — recovers
   some stability that plain Munk gives away. Over-predicting the destabilising
   term is the safe direction for a margin, so plain Munk is what is used, and
   the fact that it is conservative is stated rather than hidden.

2. DOWNWASH GRADIENT AT THE TAIL (USAF DATCOM).
   The tool used de/da = 2*CL_alpha/(pi*AR), the classical FAR-FIELD limit, which
   knows nothing about where the tail actually is. Two aircraft with the same wing
   and different tail positions got the same downwash, which cannot be right — the
   whole point of tail placement is that it changes. The DATCOM low-speed estimate

       de/da = 4.44 * [K_A * K_lambda * K_H * sqrt(cos(sweep_c/4))]^1.19

   carries aspect ratio, taper, tail arm AND tail height, so moving the tail
   changes the answer. K_H in particular grows as the tail approaches the wing
   plane, which is exactly the physical trend (deepest downwash on the wake
   centreline).

Both corrections REDUCE the reported stability. That is the point: they are being
added because their absence was flattering the design.
"""
from __future__ import annotations

import math

# Apparent-mass factor difference (k2 - k1) vs fuselage fineness ratio L/D.
# Munk's slender-body couple scales with this; it approaches 1 for very slender
# bodies. Tabulated in Munk NACA TR-184 and reproduced in DATCOM 4.2.1.1 and
# Roskam Part VI; the short table below is the usual conceptual-design digest.
_K2K1 = [(4.0, 0.85), (6.0, 0.92), (8.0, 0.95), (10.0, 0.965), (14.0, 0.98), (20.0, 0.99)]


def apparent_mass_factor(fineness: float) -> float:
    """(k2 - k1) for a body of revolution of the given length/diameter ratio."""
    f = max(2.0, float(fineness))
    if f <= _K2K1[0][0]:
        return _K2K1[0][1]
    if f >= _K2K1[-1][0]:
        return _K2K1[-1][1]
    for (f0, v0), (f1, v1) in zip(_K2K1[:-1], _K2K1[1:]):
        if f0 <= f <= f1:
            return v0 + (v1 - v0) * (f - f0) / (f1 - f0)
    return 0.95


def fuselage_Cm_alpha(fus_volume_m3: float, wing_area_m2: float, mac_m: float,
                      fineness: float) -> float:
    """Munk destabilising pitch derivative of the body, per radian (POSITIVE).

    Cm_alpha_fus = (k2-k1) * 2 * Vol / (S * MAC).  Positive = destabilising, so it
    is SUBTRACTED from the wing+tail stability when the neutral point is built.
    """
    if wing_area_m2 <= 0 or mac_m <= 0:
        return 0.0
    return apparent_mass_factor(fineness) * 2.0 * max(0.0, fus_volume_m3) / (wing_area_m2 * mac_m)


# --- Multhopp strip method (NACA TM-1036, Gilruth translation) -----------------------
# VERIFIED 2026-09-01 (adversarial 3-0, with source quotes) against the NASA scan:
#
#   (1/q) dM_R/dalpha = -(pi/2) * INTEGRAL b_R(x)^2 (dbeta/dalpha) dx        [eq 3.7]
#
# where b_R is the local fuselage WIDTH and dbeta/dalpha is the local flow-inclination
# gradient the body actually sits in. Multhopp's prescription, quoted:
#
#   "The flow in the region of the wing is practically parallel to the wing chord;
#    hence d-beta/d-alpha = 0. Behind the wing the downwash reduces the yawed flow;
#    at the fuselage stern ... d-beta/d-alpha = 1 - d-alpha_w/d-alpha ... Before the
#    wing d-beta/d-alpha is always greater than 1 because of the prevalent uprush"
#
# and, decisively for us:
#
#   "the actual value for the correction factor is likely to be far closer to 1 than
#    Munk's quantity (K_2 - K_1). So far the check on a large number of measurements
#    has shown small need for such a correction factor"
#
# i.e. the apparent-mass reduction `apparent_mass_factor` applies to an ISOLATED body,
# and stacking it on top of a wing-flow-corrected integral double-counts a correction.
# Multhopp's Table I validates the method on seven aircraft: measured fuselage neutral-
# point shifts of 1.4-9.2% chord against 1.5-9.4% computed, agreeing within ~0.3% of
# chord -- i.e. inside wind-tunnel instrument accuracy, from formulas only.
#
# The forebody upwash is the one piece that is a CHART in the source. The digest below
# is the standard conceptual form (upwash gradient decaying with distance ahead of the
# wing leading edge, normalised by root chord); it is stated as a table rather than
# hidden in an expression so it can be replaced by the chart when someone reads it off.
_UPWASH_AHEAD = [(0.0, 2.60), (0.25, 1.75), (0.50, 1.38), (0.75, 1.20),
                 (1.00, 1.12), (1.50, 1.05), (2.50, 1.02)]


def _upwash_ahead(u_chords: float) -> float:
    """dbeta/dalpha at `u_chords` root-chords AHEAD of the wing leading edge (> 1)."""
    tab = _UPWASH_AHEAD
    if u_chords <= tab[0][0]:
        return tab[0][1]
    if u_chords >= tab[-1][0]:
        return tab[-1][1]
    for (u0, v0), (u1, v1) in zip(tab[:-1], tab[1:]):
        if u0 <= u_chords <= u1:
            return v0 + (v1 - v0) * (u_chords - u0) / (u1 - u0)
    return 1.0


def fuselage_Cm_alpha_multhopp(fus_len_m: float, fus_width_m: float,
                               x_le_on_body_m: float, c_root_m: float,
                               wing_area_m2: float, mac_m: float,
                               de_da: float, n: int = 400) -> float:
    """Multhopp's destabilising body derivative, per radian (POSITIVE), by strip integral.

    Uses `layout.fus_scale` for the width distribution -- the SAME profile the solid,
    the volume and the drag build-up use, so the stability model cannot be describing a
    different body from the one that gets printed.

    Returns Cm_alpha_fus on the wing reference (S*MAC), directly comparable with
    `fuselage_Cm_alpha` (the Munk form) so the two can be differenced.
    """
    if wing_area_m2 <= 0 or mac_m <= 0 or fus_len_m <= 0 or fus_width_m <= 0:
        return 0.0
    from .layout import fus_scale
    x_te = x_le_on_body_m + c_root_m
    dx = fus_len_m / n
    total = 0.0
    for i in range(n):
        x = (i + 0.5) * dx
        b = fus_width_m * fus_scale(x / fus_len_m)          # local WIDTH
        if x_le_on_body_m <= x <= x_te:
            g = 0.0
        elif x < x_le_on_body_m:
            g = _upwash_ahead((x_le_on_body_m - x) / max(c_root_m, 1e-6))
        else:
            # linear rise from the trailing edge to (1 - de/da) at the stern
            frac = (x - x_te) / max(fus_len_m - x_te, 1e-6)
            g = max(0.0, 1.0 - de_da) * min(1.0, frac)
        total += b * b * g * dx
    # M/q = -(pi/2) * integral  ->  Cm_alpha = (pi/2) * integral / (S * MAC), positive
    # because this module's convention is POSITIVE = destabilising (subtracted later).
    return (math.pi / 2.0) * total / (wing_area_m2 * mac_m)


def stall_progression(dv, inp, res, n_stations: int = 21) -> dict:
    """Where the wing stalls FIRST, root or tip -- and by how much margin.

    The difference is not academic. A wing that stalls at the ROOT loses lift inboard
    where the ailerons are not, so it drops its nose with the roll control still
    working: recoverable, and what every certification-minded designer aims for. A wing
    that stalls at the TIP loses the aileron first and drops a WING. At 5.8 kg and
    50 m that is the difference between a go-around and a write-off, and this tool had
    no opinion on it: `CLmax` was a single number for the whole wing.

    Method, and it is deliberately simple because the fidelity does not support more.
    A VLM cannot see past stall, so this does not predict the stall -- it compares each
    section's LOCAL lift coefficient against the section CLmax and reports which runs
    out first:

        cl(y) ~ CL * (elliptic loading) / (local chord / mean chord)
        margin(y) = cl_max_section / cl(y)

    Taper is what drives it: a tapered wing carries the same elliptic-ish load on a
    smaller tip chord, so the tip section works harder. Washout (`twist_deg`, negative)
    is the classic fix -- it takes angle of attack out of the tip -- and it is a design
    variable here, so this function is what makes it MEAN something. Sweep adds an
    outboard load shift that is NOT modelled (it needs a real spanwise solve), and it
    is stated rather than approximated: on this aircraft sweep is ~2 deg and negligible;
    on a swept wing this function would be optimistic and should not be trusted.
    """
    import numpy as np
    from .geometry import _trapezoid_chords

    b = float(dv.span_m)
    S = float(dv.wing_area_m2)
    lam = float(dv.taper)
    c_root, c_tip = _trapezoid_chords(S, b, lam)
    c_mean = S / b
    CL = float(res.cruise_CL)
    twist_tip = float(dv.twist_deg)          # negative = washout
    CLa_2d = 2.0 * np.pi                     # per rad, thin-airfoil (section slope)
    AR_eff = float(dv.aspect_ratio)

    # section CLmax: the wing CLmax the rest of the tool uses, referred to a section.
    # A 3-D wing reaches less than its section does; using the wing value as the
    # SECTION limit is therefore conservative in the safe direction (it says the
    # sections are closer to stalling than they are).
    from .aero import cruise_polar
    from .geometry import build_airplane
    try:
        pol = cruise_polar(build_airplane(dv, inp.n_wings, material=inp.material),
                           inp.mission.cruise_speed_ms, inp.mission.altitude_m)
        cl_max_section = float(np.max(pol["CL"]))
    except Exception:
        cl_max_section = 1.2

    # STATIONS STOP AT 0.90 SPAN, and that is a statement about the model rather than
    # a convenience. Right at the tip the elliptic load goes to zero while the washout
    # term does not, so the simple superposition used here drives cl negative there --
    # measured -0.07 at eta 0.98 on the confirmed aircraft. A real wing does not carry
    # download at the tip in level cruise; what is missing is the induced angle, which
    # needs a spanwise circulation solve (lifting line at minimum). The last 10% of
    # span is therefore OUTSIDE this method, and the aileron -- the reason tip stall
    # matters -- lives inboard of it anyway.
    eta = np.linspace(0.0, 0.90, n_stations)          # 0 root .. 0.90 span
    chord = c_root + (c_tip - c_root) * eta
    ell = np.sqrt(np.clip(1.0 - eta ** 2, 0.0, None))  # elliptic spanload shape
    ell = ell / np.trapezoid(ell, eta)                 # normalise to unit area

    # WASHOUT ACTS ON ANGLE OF ATTACK, NOT ON THE LIFT COEFFICIENT. The first version
    # subtracted CLa*twist*eta straight off `cl_local`, which drove the tip to
    # cl = -0.21 -- a wing carrying DOWNforce at the tip in level cruise, which it is
    # not. The washout is a twist distribution the aircraft then trims around: the
    # whole wing flies at a higher alpha so the total still integrates to CL, and what
    # washout really does is REDISTRIBUTE load inboard.
    #
    # So apply it as a shape change and re-normalise to conserve CL. The relative
    # incidence deficit at each station is twist*eta; converting to a load shape with
    # the section slope and re-scaling keeps the total lift the aircraft actually needs.
    # The wing trims to a root angle of attack alpha_r; each station flies at
    # alpha_r + twist*eta and carries cl = CLa_3d * (alpha_r + twist*eta) * (induced
    # shape). Solving for alpha_r from the required CL is what keeps the tip positive:
    # washout does not remove lift from the aeroplane, it moves the aeroplane to a
    # higher alpha and moves the LOAD inboard. Scaling `shape` by 1/CL (the first fix)
    # made the washout term explode at low CL and clipped the tip to exactly zero --
    # a wing that carries nothing at the tip in level cruise, which it does not.
    CLa_3d = CLa_2d * AR_eff / (AR_eff + 2.0)
    base_shape = ell * (c_mean / chord)                    # induced load distribution
    d_alpha = np.radians(twist_tip) * eta                  # negative outboard
    # alpha_r such that the area-weighted local lift integrates back to CL
    num = np.trapezoid((base_shape * 0.0 + 1.0) * CLa_3d * d_alpha * chord / c_mean, eta)
    den = np.trapezoid(CLa_3d * base_shape * chord / c_mean, eta)
    alpha_r = (CL - num) / max(den, 1e-9)
    cl_local = CLa_3d * (base_shape * alpha_r + d_alpha)

    margin = np.where(cl_local > 1e-6, cl_max_section / cl_local, np.inf)
    i_first = int(np.argmin(margin))
    eta_first = float(eta[i_first])
    return {
        "eta": eta.tolist(), "cl_local": cl_local.tolist(), "margin": margin.tolist(),
        "cl_max_section": cl_max_section,
        "first_stall_eta": eta_first,
        "first_stall_margin": float(margin[i_first]),
        "root_margin": float(margin[0]), "tip_margin": float(margin[-1]),
        "outboard_station_limit": 0.90,
        "root_first": bool(eta_first < 0.5),
        "washout_deg": twist_tip,
        "note": ("elliptic spanload over the real chord distribution plus linear "
                 "washout; a VLM cannot see past stall so this compares MARGINS, it "
                 "does not predict the stall. Sweep's outboard load shift is NOT "
                 "modelled -- on a swept wing this is optimistic."),
    }


def downwash_gradient(aspect_ratio: float, taper: float, tail_arm_m: float,
                      span_m: float, tail_height_m: float = 0.0,
                      sweep_c4_deg: float = 0.0) -> float:
    """de/da at the tail — USAF DATCOM low-speed method.

    Unlike the far-field 2*CL_alpha/(pi*AR) it responds to WHERE the tail is:
    a tail further aft or further out of the wake plane sees less downwash.
    """
    AR = max(1e-3, float(aspect_ratio))
    lam = min(1.0, max(0.0, float(taper)))
    b = max(1e-6, float(span_m))
    l_h = max(1e-6, float(tail_arm_m))
    h_h = abs(float(tail_height_m))

    K_A = 1.0 / AR - 1.0 / (1.0 + AR ** 1.7)
    K_lambda = (10.0 - 3.0 * lam) / 7.0
    K_H = (1.0 - h_h / b) / (2.0 * l_h / b) ** (1.0 / 3.0)
    core = K_A * K_lambda * K_H * math.sqrt(math.cos(math.radians(sweep_c4_deg)))
    if core <= 0:
        return 0.0
    return min(0.95, 4.44 * core ** 1.19)


def neutral_point(*, x_ac_wing: float, V_H: float, eta_t: float, de_da: float,
                  CL_alpha_wing: float, Cm_alpha_fus: float) -> dict:
    """Assemble the wing + fuselage + tail neutral point, in fractions of MAC."""
    tail_term = V_H * eta_t * (1.0 - de_da)
    fus_shift = Cm_alpha_fus / CL_alpha_wing if CL_alpha_wing > 0 else 0.0
    np_wing_tail = x_ac_wing + tail_term
    np_total = np_wing_tail - fus_shift
    return {
        "np_wing_tail_mac": np_wing_tail,
        "np_mac": np_total,
        "tail_contribution": tail_term,
        "fuselage_shift_mac": -fus_shift,       # negative = forward = destabilising
        "Cm_alpha_fus_per_rad": Cm_alpha_fus,
        "de_da": de_da,
    }


# --- VLM calibration of the tandem's rear-panel downwash ----------------------------
# The DATCOM correlation `downwash_gradient` is for a small horizontal TAIL well behind a
# wing. A tandem's rear panel is the same size as the front and about 1.7 MAC behind, so
# the correlation is being extrapolated -- and the analytic model also gives the FRONT
# panel clean air, omitting the upwash the rear one induces on it. Both errors push the
# neutral point aft.
#
# Measured against AVL on 9 tandem geometries (panel AR 16-26, arm l/b 0.10-0.30, taper
# 0.47, span 2 m, sweep 0.9 deg), the effective downwash the VLM implies is 1.78-2.51x
# the DATCOM value, and the ratio moves systematically with both variables:
#
#     ratio = 0.8933 * AR_panel^0.1231 * (l/b)^-0.2766      max err 1.5%, rms 0.8%
#
# With it the analytic neutral point tracks AVL to ~0.005 MAC across that box; without
# it, it sits 0.13-0.15 MAC AFT of the VLM -- which on the reference tandem meant a
# static margin of 0.150 designed against a real 0.011. This is an EFFECTIVE downwash: it
# absorbs the front-panel upwash and the unequal effective panel slopes as well as the
# rear-panel downwash proper, because those are what the single term has to stand in for.
# Outside the sampled box the ratio is clamped to the range that was measured.
TANDEM_DOWNWASH_VLM_A = 0.8933
TANDEM_DOWNWASH_VLM_P_AR = 0.1231
TANDEM_DOWNWASH_VLM_P_ARM = -0.2766
TANDEM_DOWNWASH_RATIO_BOUNDS = (1.70, 2.60)


# --- VLM calibration of the MONOPLANE's tail term -----------------------------------
# `compute_tail` sizes the tail so that V_H * eta_t * (1 - de/da) equals the target static
# margin -- so that product is a TARGET, not a prediction, and whether the tail actually
# delivers it is a separate question nobody had asked. Measured against AVL on 9
# monoplane geometries (AR 8-13, taper 0.35-0.70), the VLM delivers 0.80-0.99 of it:
#
#     ratio = 1.6760 * AR^-0.3073 * taper^-0.0937        max err 1.8%, rms 0.9%
#
# i.e. the DATCOM downwash is under-read here too, by less than for a tandem (the tail is
# small and far) but enough to matter: on the reference monoplane the achieved margin was
# 0.867 of the 0.150 designed, and the shortfall was hidden because the analytic Munk
# fuselage shift (-0.028 MAC) happened to offset it almost exactly against AVL's
# body-less neutral point. Two errors cancelling is not two errors absent.
#
# Sizing now uses the calibrated term, so the tail is built to deliver the margin it is
# designed to. Outside the sampled box the ratio is clamped, not extrapolated.
TAIL_TERM_VLM_A = 1.6760
TAIL_TERM_VLM_P_AR = -0.3073
TAIL_TERM_VLM_P_TAPER = -0.0937
TAIL_TERM_RATIO_BOUNDS = (0.78, 1.00)


def tail_term_vlm_ratio(aspect_ratio: float, taper: float) -> float:
    """VLM/analytic ratio of the horizontal-tail stability term (see above)."""
    ar = max(1e-6, float(aspect_ratio))
    lam = min(1.0, max(1e-6, float(taper)))
    r = TAIL_TERM_VLM_A * ar ** TAIL_TERM_VLM_P_AR * lam ** TAIL_TERM_VLM_P_TAPER
    lo, hi = TAIL_TERM_RATIO_BOUNDS
    return min(hi, max(lo, r))


def tandem_downwash_ratio(ar_panel: float, arm_over_span: float) -> float:
    """VLM/DATCOM effective-downwash ratio for a tandem's rear panel (see above)."""
    ar = max(1e-6, float(ar_panel))
    lb = max(1e-6, float(arm_over_span))
    r = (TANDEM_DOWNWASH_VLM_A * ar ** TANDEM_DOWNWASH_VLM_P_AR
         * lb ** TANDEM_DOWNWASH_VLM_P_ARM)
    lo, hi = TANDEM_DOWNWASH_RATIO_BOUNDS
    return min(hi, max(lo, r))


def tandem_neutral_point(dv, *, x_le_rear_over_mac: float, eta_rear: float = 0.95,
                         x_ac_frac: float | None = None,
                         fus_volume_m3: float | None = None,
                         fus_fineness: float | None = None) -> dict:
    """Neutral point of a TANDEM, where the rear wing is the stabiliser.

    `layout.compute_tail` sizes a tail against a target static margin and only runs for
    `n_wings == 1`. A tandem has no tail: the rear wing does that job, and until this
    existed nothing computed where its neutral point sat. The tandem was structurally
    and aerodynamically evaluated with its CG parked at the single-wing aerodynamic
    centre, which is not a static margin, it is the absence of one. (The tell was a
    short-period frequency of 68 rad/s against 10 for the same aircraft with one wing.)

    Standard tandem result: each surface contributes its area x lift-curve slope x arm,
    the rear one discounted by the downwash it flies in and its dynamic-pressure ratio,

        np = SUM(S_i * CLa_i * eta_i * (1 - de/da_i) * x_i) / SUM(S_i * CLa_i * eta_i *
             (1 - de/da_i))

    with the fuselage's destabilising Munk couple subtracted exactly as in
    `neutral_point`. `build_airplane` splits the same total planform evenly, so both
    surfaces have the same area, aspect ratio and section; only the arm and the downwash
    differ. The front wing sees no downwash from anything ahead of it.

    Returns fractions of MAC measured from the FRONT wing's leading edge.
    """
    from .config import X_AC_MAC_FRAC
    x_ac_frac = X_AC_MAC_FRAC if x_ac_frac is None else float(x_ac_frac)
    S_half = dv.wing_area_m2 / 2.0
    ar_half = dv.span_m ** 2 / S_half            # each panel keeps the full span
    CLa = 2.0 * math.pi * ar_half / (ar_half + 2.0)
    mac = dv.mean_chord_m

    x_front = x_ac_frac                                   # MAC from the front LE
    x_rear = x_le_rear_over_mac + x_ac_frac

    de_da_datcom = downwash_gradient(ar_half, dv.taper, (x_rear - x_front) * mac,
                                     dv.span_m, tail_height_m=0.0,
                                     sweep_c4_deg=dv.sweep_deg)
    _ratio = tandem_downwash_ratio(ar_half, (x_rear - x_front) * mac / dv.span_m)
    de_da = min(0.95, de_da_datcom * _ratio)

    w_front = S_half * CLa * 1.0 * 1.0                    # clean air, full q
    w_rear = S_half * CLa * eta_rear * (1.0 - de_da)
    np_clean = (w_front * x_front + w_rear * x_rear) / (w_front + w_rear)

    fus_shift = 0.0
    if fus_volume_m3:
        cm_fus = fuselage_Cm_alpha(fus_volume_m3, dv.wing_area_m2, mac,
                                   fus_fineness or 6.7)
        fus_shift = cm_fus / CLa
    return {
        "np_mac": np_clean - fus_shift,
        "np_clean_mac": np_clean,
        "fuselage_shift_mac": -fus_shift,
        "de_da_rear": de_da,
        "de_da_rear_datcom": de_da_datcom,
        "de_da_vlm_ratio": _ratio,
        "rear_weight_fraction": w_rear / (w_front + w_rear),
        "x_ac_front_mac": x_front, "x_ac_rear_mac": x_rear,
        "CL_alpha_panel": CLa, "panel_aspect_ratio": ar_half,
        "method": ("tandem neutral point: area-weighted AC with the rear panel "
                   "discounted by an EFFECTIVE downwash and eta_rear, minus the Munk "
                   "fuselage couple (Nelson ch.2; Etkin & Reid ch.2). The downwash is "
                   "the DATCOM value scaled by `tandem_downwash_ratio`, a VLM "
                   "calibration over panel AR 16-26 and arm/span 0.10-0.30 -- DATCOM "
                   "alone is a small-tail correlation and put the neutral point "
                   "0.13-0.15 MAC aft of AVL on this class of geometry"),
    }


def buildup(dv, lay, *, eta_t: float | None = None, x_ac_wing: float | None = None,
            fus_shape_factor: float | None = None) -> dict:
    """Full buildup straight from the design variables and the computed layout."""
    from .config import ETA_TAIL_CLEAN, X_AC_MAC_FRAC
    from .layout import FUS_SHAPE_FACTOR
    eta_t = ETA_TAIL_CLEAN if eta_t is None else float(eta_t)
    x_ac_wing = X_AC_MAC_FRAC if x_ac_wing is None else float(x_ac_wing)
    sf = FUS_SHAPE_FACTOR if fus_shape_factor is None else fus_shape_factor
    t = getattr(lay, "tail", None)
    S, MAC, b, AR = dv.wing_area_m2, dv.mean_chord_m, dv.span_m, dv.aspect_ratio

    L = lay.fus_len_mm / 1000.0
    W = lay.fus_width_mm / 1000.0
    H = lay.fus_height_mm / 1000.0
    vol = L * W * H * sf                       # the SOLID pod, not its bounding box
    fineness = L / max(1e-6, 0.5 * (W + H))

    CLa_w = 2 * math.pi * AR / (AR + 2)
    cm_fus = fuselage_Cm_alpha(vol, S, MAC, fineness)

    arm = (t.arm_mm / 1000.0) if t is not None else 3.0 * MAC
    de_da_datcom = downwash_gradient(AR, dv.taper, arm, b,
                                     tail_height_m=0.0, sweep_c4_deg=dv.sweep_deg)
    de_da_farfield = 2.0 * CLa_w / (math.pi * AR)
    V_H = t.V_H if t is not None else 0.0

    out = neutral_point(x_ac_wing=x_ac_wing, V_H=V_H, eta_t=eta_t,
                        de_da=de_da_datcom, CL_alpha_wing=CLa_w,
                        Cm_alpha_fus=cm_fus)
    out.update({
        "fus_volume_m3": vol, "fus_fineness": fineness,
        "apparent_mass_factor": apparent_mass_factor(fineness),
        "de_da_farfield_old": de_da_farfield,
        "CL_alpha_wing": CLa_w,
        "method": "Munk NACA TR-184 body couple + USAF DATCOM downwash",
        "conservative_note": (
            "plain Munk over-predicts the destabilising couple because the aft body "
            "sits in the wing downwash (Multhopp 1942 recovers part of it); the "
            "over-prediction is retained deliberately so the margin errs safe"),
    })
    return out


def report(dv, lay, sm_claimed: float | None = None, **kw) -> str:
    d = buildup(dv, lay, **kw)
    lines = [
        "NEUTRAL POINT BUILDUP (wing + fuselage + tail)",
        "=" * 70,
        f"  wing AC                       {0.25:8.4f} MAC",
        f"  + tail  V_H {d['de_da']:.3f} de/da        {d['tail_contribution']:+8.4f}",
        f"  + fuselage (Munk couple)      {d['fuselage_shift_mac']:+8.4f}"
        f"   [vol {d['fus_volume_m3']*1e3:.2f} L, f {d['fus_fineness']:.1f}, "
        f"k2-k1 {d['apparent_mass_factor']:.3f}]",
        f"  = neutral point               {d['np_mac']:8.4f} MAC"
        f"   (wing+tail alone was {d['np_wing_tail_mac']:.4f})",
        f"  downwash de/da  DATCOM {d['de_da']:.4f}  vs far-field {d['de_da_farfield_old']:.4f}",
    ]
    if sm_claimed is not None:
        real = d["np_mac"] - (d["np_wing_tail_mac"] - sm_claimed)
        lines.append(f"  static margin claimed {sm_claimed:.3f} -> WITH fuselage {real:.3f}")
        if real < 0.05:
            lines.append("  ** WARNING: margin below 5% MAC once the body is counted **")
    lines.append(f"  method: {d['method']}")
    return "\n".join(lines)
