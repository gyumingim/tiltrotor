"""Propeller slipstream over the wing and tail — sized, then judged.

In cruise the powered rotors sit AHEAD of the wing (a tractor arrangement), so their
slipstream washes part of the span. The tool models the hover case — rotor wake pressing
down on the wing (`propulsion.hover_download_factor`) — but nothing in forward flight.

The wake geometry is the forward-flight one (`wake_at`). It used to be the HOVER far-wake
contraction R/sqrt(2), which does not carry over: at Tc = 0.16 and 20 m/s the wake only
narrows to 0.98 R, so the old constant understated its radius by 28% and with it every
span and clearance below. The hover value is exactly the V -> 0 limit of the formula now
used, which is how that is checked.

This module answers two questions and is meant to be read as much as run:

1. **How big is it on the wing?**  Small, on this aircraft, and that is the useful
   result. The slipstream reaches V_s = V*sqrt(1 + T/(q A)) and, at the quarter chord,
   has expanded to 148 mm — about 30% of the span at 1.16x dynamic pressure. Trimming at
   the same weight then needs less CL, which cuts induced drag while raising profile drag
   on the washed strip. Against this aircraft's induced/profile split those nearly
   cancel: the net is +0.45% of total drag, two orders below the `drag_margin = 1.35`
   already carried for VLM under-prediction. Not modelling it is defensible — but that
   is now a measured statement instead of an omission.

2. **Does it hit the TAIL?**  YES, on this design, and that answer matters more than its
   size because a washed tail changes stability rather than drag. The tail sits 847 mm
   behind the front disks, where the wake spans y = 172-468 mm; the stabiliser reaches
   y = +/-239 mm, so 28% of its span flies in propwash at 1.166x dynamic pressure.
   Tail effectiveness scales with the dynamic pressure it flies in, so eta_t goes 0.90 ->
   0.942 and the neutral point moves 1.6 mm aft: the POWERED static margin is 0.159 MAC
   against the 0.151 the tail is sized to.

   The tail is still sized in clean air, deliberately. Propwash is a bonus that
   disappears the moment the props do, and the aircraft has to stay stable in the glide
   — so the margin is set by the power-off case and the powered case is reported, not
   banked. (This module previously reported the tail as clear by 17 mm. It was reading a
   tail sized without the fuselage, 18% small in area, against a hover-contracted wake.)

Honest scope: axial slipstream, uniform over the local wake radius, no swirl. Swirl tilts
the local angle of attack up on one side of each disk and down on the other; with
counter-rotating pairs the first order cancels across the aircraft, which is why it is
left out here rather than guessed at.
"""
from __future__ import annotations

import math

CONTRACTION = 1.0 / math.sqrt(2.0)    # momentum-theory far-wake radius ratio, HOVER only
                                      # (`wake_at` is the forward-flight form; this is
                                      # its V -> 0 limit)
from .config import ETA_TAIL_CLEAN as ETA_T_CLEAN   # one baseline, shared with
                                                   # stability_buildup and jsbsim_fdm


def disk_geometry(dv, inp, res) -> dict:
    """WHICH disk propels this configuration, how big, and where -- one source.

    This module was written for the wing-mounted tractor arrangement, where the
    powered rotors are the tilting ones out on the booms. LIFT_CRUISE propels with a
    SINGLE NOSE PROP on the centreline, of its own (smaller) radius, and every
    geometric answer below changes with it: measured 2026-09-02 on the confirmed
    aircraft, the old code put the wake in two annuli at y = 0.19-0.45 m and called
    21% of the tail washed, when the real wake is one disk centred on y = 0 covering
    the tail's inboard half. Same aeroplane, wake on the wrong side of the tail.

    Returns radius, longitudinal station (in the layout's wing-LE frame), the lateral
    centres of the disks, and how many there are.
    """
    from .config import TiltConfig
    from .layout import nominal_fuselage_m, rotor_positions_m, compute_layout
    from .mission import _n_stopped_rotors
    _, fus_w, _, _, _ = nominal_fuselage_m(dv, inp)
    if getattr(inp, "tilt", None) == TiltConfig.LIFT_CRUISE:
        lay = compute_layout(dv, inp, res)
        pusher = str(getattr(inp, "cruise_prop_position", "nose")).lower().startswith("tail")
        if pusher:
            # A pusher's wake goes AFT of everything, so nothing downstream is washed.
            # `x_disk_m` is still reported (the normal-force arm needs it) but every
            # "how far behind the disk" question below returns a negative distance,
            # which `wake_at` clamps to zero -- i.e. no wing wash, no tail wash. That
            # is the physically right answer and it is why the pusher gives up the
            # tail-effectiveness gain the tractor buys.
            x_disk = lay.tail_x_ac_mm / 1000.0 + 0.05
        else:
            x_disk = lay.x_cg_mm / 1000.0 - lay.fus_len_mm / 2000.0     # the nose
        return {"radius_m": float(getattr(inp, "cruise_prop_radius_m", 0.127)),
                "x_disk_m": x_disk, "y_centres_m": [0.0], "n_disks": 1,
                "pusher": pusher,
                "source": "tail cruise pusher" if pusher else "nose cruise propeller"}
    rotors = rotor_positions_m(dv, fus_w)
    powered = max(1, inp.n_rotors - _n_stopped_rotors(inp))
    xs = sorted(set(round(x, 6) for x, _ in rotors))
    x_front = xs[0] if xs else 0.0
    ys = sorted(set(y for x, y in rotors if abs(x - x_front) < 1e-6))
    return {"radius_m": dv.rotor_radius_m, "x_disk_m": x_front,
            "y_centres_m": ys, "n_disks": powered,
            "source": "wing/boom-mounted tilting rotors"}


def slipstream_state(dv, inp, res, n_powered: int | None = None,
                     rho: float = 1.225) -> dict:
    """Speed ratio, contracted radius and spanwise reach of the cruise slipstream."""
    V = inp.mission.cruise_speed_ms
    _g = disk_geometry(dv, inp, res)
    R = _g["radius_m"]
    A = math.pi * R * R
    if n_powered is None:
        n_powered = _g["n_disks"]
    thrust_total = res.mtow_kg * 9.81 / max(res.cruise_LD, 1e-6)
    t_per = thrust_total / n_powered
    tc = t_per / (0.5 * rho * A * V * V)
    v_ratio = math.sqrt(max(1.0 + tc, 0.0))
    r_c = R * CONTRACTION
    return {"thrust_per_powered_rotor_N": t_per, "thrust_coefficient": tc,
            "speed_ratio": v_ratio, "dynamic_pressure_ratio": v_ratio ** 2,
            "contracted_radius_m": r_c, "n_powered": n_powered}


def wake_at(dv, inp, res, x_downstream_m: float, rho: float = 1.225) -> dict:
    """Slipstream radius and dynamic-pressure ratio a distance x BEHIND the disk.

    `CONTRACTION = 1/sqrt(2)` is the momentum-theory far-wake ratio in HOVER, and it was
    being applied to the cruise slipstream. It does not carry over: in forward flight the
    wake only has to accelerate from V to V + w, so it barely narrows. Continuity through
    the disk and the far wake,

        (V + w_d) R^2 = (V + w_f) r_f^2,      w_f = 2 w_d = 2 V (sqrt(1 + Tc) - 1) / 2

    gives r_f/R = sqrt((V + w_d)/(V + w_f)) -- which is 1/sqrt(2) at V = 0 (the hover
    constant falls out as the limit) but 0.98 at Tc = 0.18 and 20 m/s. The old value
    understated the wake radius by 28%, and with it the washed span and the wake's
    lateral reach.

    Between disk and far wake the axial velocity develops as the standard vortex-cylinder
    on-axis result (Glauert; Johnson *Helicopter Theory* 4-25),

        w(x) = w_d * (1 + x / sqrt(x^2 + R^2))

    which is w_d at the disk and w_f far downstream, with the radius following from the
    same continuity relation at each station. Both limits are exact, which is what makes
    this checkable without CFD.
    """
    V = inp.mission.cruise_speed_ms
    R = dv.rotor_radius_m
    st = slipstream_state(dv, inp, res, rho=rho)
    R = disk_geometry(dv, inp, res)["radius_m"]
    w_far = V * (math.sqrt(max(1.0 + st["thrust_coefficient"], 0.0)) - 1.0)
    w_d = 0.5 * w_far
    x = max(0.0, float(x_downstream_m))
    w_x = w_d * (1.0 + x / math.sqrt(x * x + R * R)) if R > 0 else w_far
    r_x = R * math.sqrt((V + w_d) / (V + w_x)) if (V + w_x) > 0 else R
    return {"radius_m": r_x, "dynamic_pressure_ratio": ((V + w_x) / V) ** 2 if V > 0 else 1.0,
            "speed_ratio": (V + w_x) / V if V > 0 else 1.0,
            "induced_far_ms": w_far, "induced_disk_ms": w_d, "induced_local_ms": w_x,
            "x_downstream_m": x, "far_wake_radius_m": R * math.sqrt((V + w_d) / (V + w_far))
            if (V + w_far) > 0 else R * CONTRACTION}


def wing_effect(dv, inp, res, oswald_e: float | None = None) -> dict:
    """Net drag change from the slipstream washing part of the wing.

    Trimming the same weight through a strip of higher dynamic pressure lets the
    aircraft fly at lower CL (induced drag falls as CL^2) while the washed strip pays
    more profile drag. The two are reported separately because they nearly cancel, and a
    single net number would hide that.
    """
    from .config import OSWALD_E
    oswald_e = OSWALD_E if oswald_e is None else float(oswald_e)
    st = slipstream_state(dv, inp, res)
    g = disk_geometry(dv, inp, res)
    # The wake AT THE WING, not the hover far wake: at the quarter chord it has expanded
    # to 148 mm, not the 107 mm the hover contraction gave, so the washed span is 30% of
    # the span rather than 21%. Both the radius and the dynamic pressure are still
    # developing this close behind the disk.
    x_wing = 0.25 * dv.mean_chord_m - g["x_disk_m"]
    wk = wake_at(dv, inp, res, x_wing)
    washed_span = 2.0 * wk["radius_m"] * g["n_disks"]
    frac = min(1.0, washed_span / dv.span_m)
    dq = wk["dynamic_pressure_ratio"] - 1.0

    cl_factor = 1.0 / (1.0 + dq * frac)          # same lift, higher q over `frac`
    d_profile = dq * frac                         # profile drag on the washed strip
    d_induced = cl_factor ** 2 - 1.0              # induced drag follows CL^2

    cl = res.cruise_CL
    cd_total = cl / res.cruise_LD if res.cruise_LD > 0 else 0.0
    cd_ind = cl * cl / (math.pi * dv.aspect_ratio * oswald_e)
    cd_prof = max(cd_total - cd_ind, 1e-6)
    net = (d_profile * cd_prof + d_induced * cd_ind) / cd_total if cd_total > 0 else 0.0
    return {
        **st,
        "washed_span_m": washed_span, "washed_span_fraction": frac,
        "cl_change": cl_factor - 1.0,
        "profile_drag_change": d_profile, "induced_drag_change": d_induced,
        "net_drag_change": net,
        "drag_margin_carried": getattr(inp, "drag_margin", 1.35) - 1.0,
        "negligible_vs_drag_margin": abs(net) < 0.1 * (getattr(inp, "drag_margin", 1.35) - 1.0),
        "disk": g,
    }


def tail_in_slipstream(dv, inp, res) -> dict:
    """Is the horizontal tail inside the powered rotors' wake?

    This is a stability question, not a drag one, and the clearance on this layout is
    small — so it is measured rather than assumed. The tail sits inboard of the booms,
    and the slipstream is an annulus around each boom, so the two can pass each other by
    a couple of centimetres.
    """
    from .layout import AR_HTAIL, main_tail
    st = slipstream_state(dv, inp, res)
    g = disk_geometry(dv, inp, res)
    # Lateral centre of the wake. A boom-mounted pair sits at +/-by, so the wake is an
    # annulus the tail can pass INSIDE of; a nose tractor sits at y = 0, so its wake
    # covers the tail's ROOT and cannot be missed at all.
    by = max((abs(y) for y in g["y_centres_m"]), default=0.0)

    tail = main_tail(dv, inp)
    if tail is None:
        return {"washed": False, "clearance_m": float("inf"), "overlap_m": 0.0,
                "tail_span_m": 0.0, "tail_semi_span_m": 0.0,
                "overlap_fraction_of_tail": 0.0, "eta_t_powered": ETA_T_CLEAN,
                "eta_t_clean": ETA_T_CLEAN,
                "note": "no horizontal tail on this configuration"}

    from .layout import compute_layout
    lay = compute_layout(dv, inp, res)
    x_tail = lay.tail_x_ac_mm / 1000.0 - g["x_disk_m"]
    if x_tail <= 0.0:
        # The tail is AHEAD of the disk -- a pusher. Nothing downstream of the prop is
        # airframe, so there is no wash to have. `wake_at` clamps negative distances to
        # zero, which would report the tail as sitting IN the disk plane and maximally
        # washed: the opposite of the truth, and it credited a pusher with +0.022 MAC of
        # tail effectiveness it cannot have (caught 2026-09-02 by checking the A/B rather
        # than reporting it).
        return {"slipstream_inner_y_m": 0.0, "slipstream_outer_y_m": 0.0,
                "wake_radius_at_tail_m": 0.0, "x_tail_behind_disk_m": x_tail,
                "q_ratio_at_tail": 1.0, "tail_semi_span_m": 0.0, "tail_span_m": 0.0,
                "overlap_m": 0.0, "overlap_fraction_of_tail": 0.0,
                "clearance_m": float("inf"), "washed": False,
                "eta_t_clean": ETA_T_CLEAN, "eta_t_powered": ETA_T_CLEAN,
                "eta_t_gain": 0.0,
                "note": ("pusher: the propeller is BEHIND the tail, so its wake leaves "
                         "the aircraft and washes nothing. The tail flies in clean air "
                         "power-on and power-off alike -- which is the pusher's other "
                         "advantage: its stability does not change with throttle.")}
    wk = wake_at(dv, inp, res, x_tail)
    r_c = wk["radius_m"]
    inner, outer = max(0.0, by - r_c), by + r_c

    b_h = math.sqrt(max(AR_HTAIL * tail.S_h_m2, 0.0))
    tip = b_h / 2.0
    overlap = max(0.0, min(tip, outer) - max(0.0, inner))
    frac = (2.0 * overlap / b_h) if b_h > 0 else 0.0
    # Tail effectiveness scales with the dynamic pressure it flies in. Over the washed
    # strip that is q_ratio; over the rest it is the clean-air value. Area-weighted on a
    # constant-chord stabiliser this is just the span-fraction average.
    eta_powered = ETA_T_CLEAN * (1.0 + (wk["dynamic_pressure_ratio"] - 1.0) * frac)
    return {
        "slipstream_inner_y_m": inner, "slipstream_outer_y_m": outer,
        "wake_radius_at_tail_m": r_c, "x_tail_behind_disk_m": x_tail,
        "q_ratio_at_tail": wk["dynamic_pressure_ratio"],
        "tail_semi_span_m": tip, "tail_span_m": b_h,
        "overlap_m": overlap,
        "overlap_fraction_of_tail": frac,
        "clearance_m": inner - tip,
        "washed": overlap > 1e-9,
        "eta_t_clean": ETA_T_CLEAN, "eta_t_powered": eta_powered,
        "eta_t_gain": eta_powered / ETA_T_CLEAN - 1.0,
        "note": ("the tail IS in the wake on this design. Propwash RAISES tail "
                 "effectiveness, so the powered static margin is larger than the "
                 "clean-air one the tail is sized to -- the tail is deliberately sized "
                 "power-off, because that is the case it must still stabilise in."),
    }


# --- POWER-ON longitudinal stability: the two effects, and they oppose ---------------
# A tractor propeller does two things to static margin and this module used to report
# only the flattering one.
#
#   STABILISING   the wake washes the tail, which flies in higher dynamic pressure, so
#                 eta_t rises (measured on the confirmed aircraft: 0.90 -> 1.09, a 21%
#                 gain in tail effectiveness, because a NOSE prop's wake lands on the
#                 tail ROOT and cannot be missed).
#   DESTABILISING the disk itself carries a normal force ahead of the CG. NACA TR-711
#                 (VERIFIED 3-0, 2026-09-01) folds this into its conceptual stability
#                 equation as an empirical term built from propeller dimensions -- the
#                 same shape as its fuselage term -- with the coefficient K_p = 0.65,
#                 and the report explicitly warns 0.65 "was derived for conventional
#                 tractor arrangements and may not hold for pusher or unconventional
#                 layouts". A nose tractor is exactly the conventional case.
#
# HONEST SCOPE, and it is the reason this is REPORTED and not wired into tail sizing:
# the verification confirmed the COEFFICIENT and the term's existence from a summary of
# TR-711's equation, not the equation's exact algebraic form. The normalisation used
# below (divide by the wing lift-curve slope, mirroring how this repo already turns
# `fuselage_Cm_alpha` into a neutral-point shift) is the consistent reading, and it puts
# the answer at a few percent of MAC -- the same order as the body couple. Read as a
# raw dCm/dCL contribution instead it would be ~24% of MAC, which would make every
# nose-prop model aeroplane of this proportion statically unstable, and they demonstrably
# fly. That disagreement is the check that says which reading is right; anyone wiring
# this into sizing should read TR-711's equation itself first.
PROP_NORMAL_FORCE_K_P = 0.65        # NACA TR-711, tractor propellers


def power_on_stability(dv, inp, res) -> dict:
    """Both propeller effects on the neutral point, netted, in fractions of MAC."""
    from .layout import compute_layout, main_tail, TAIL_ARM_FACTOR
    from .stability_buildup import downwash_gradient

    g = disk_geometry(dv, inp, res)
    lay = compute_layout(dv, inp, res)
    S, MAC, AR = dv.wing_area_m2, dv.mean_chord_m, dv.aspect_ratio
    # `gust.aircraft_lift_slope`, NOT a fourth inline copy of 2*pi*AR/(AR+2).
    # `test_no_fourth_lift_slope_formula_appears` caught exactly that here on
    # 2026-09-02: this repo already carries three formulas for one wing's CL_alpha
    # that disagree by ~6%, and a fourth would make that disagreement unmeasurable
    # as well as unresolved. It also makes this term TANDEM-correct for free.
    from .gust import aircraft_lift_slope
    CLa_w = aircraft_lift_slope(dv, inp)

    # (1) prop-plane normal force. The disk carries a normal force proportional to
    # angle of attack; whether that is stabilising depends ENTIRELY on which side of
    # the CG it acts. Ahead (tractor) it moves the neutral point forward; behind
    # (pusher) it moves it aft, exactly like a small extra fin does in pitch. Both
    # commercial lift+cruise analogues put it behind.
    D = 2.0 * g["radius_m"]
    x_cg_m = lay.x_cg_mm / 1000.0
    l_p = abs(x_cg_m - g["x_disk_m"])                     # CG to prop plane
    ahead = g["x_disk_m"] < x_cg_m
    mag = (g["n_disks"] * PROP_NORMAL_FORCE_K_P * D * D * l_p / (S * MAC * CLa_w))
    shift_prop = -mag if ahead else +mag

    # (2) slipstream on the tail: stabilising, through the tail term it multiplies
    tail = main_tail(dv, inp)
    shift_wash = 0.0
    if tail is not None:
        t = tail_in_slipstream(dv, inp, res)
        de_da = downwash_gradient(AR, dv.taper, TAIL_ARM_FACTOR * MAC, dv.span_m,
                                  tail_height_m=0.0, sweep_c4_deg=dv.sweep_deg)
        V_H = tail.V_H if hasattr(tail, "V_H") else 0.0
        clean = V_H * t["eta_t_clean"] * (1.0 - de_da)
        powered = V_H * t["eta_t_powered"] * (1.0 - de_da)
        shift_wash = powered - clean                      # positive = aft = stabilising

    net = shift_prop + shift_wash
    return {
        "prop_normal_force_shift_mac": shift_prop,
        "slipstream_tail_shift_mac": shift_wash,
        "net_power_on_shift_mac": net,
        "prop_arm_m": l_p, "prop_diameter_m": D, "n_disks": g["n_disks"],
        "prop_ahead_of_cg": bool(ahead), "disk_source": g["source"],
        "note": ("power-ON neutral-point shift against the power-off design point. "
                 "The tail is sized POWER-OFF (it must stabilise the glide), so a "
                 "negative net here is margin the aircraft loses only while thrusting "
                 "-- report it, do not bank it. K_p normalisation is the consistent "
                 "reading of TR-711's summary, not its equation read directly."),
    }
