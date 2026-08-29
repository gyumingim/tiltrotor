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


def slipstream_state(dv, inp, res, n_powered: int | None = None,
                     rho: float = 1.225) -> dict:
    """Speed ratio, contracted radius and spanwise reach of the cruise slipstream."""
    from .mission import _n_stopped_rotors
    V = inp.mission.cruise_speed_ms
    R = dv.rotor_radius_m
    A = math.pi * R * R
    if n_powered is None:
        n_powered = max(1, inp.n_rotors - _n_stopped_rotors(inp))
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
    from .layout import nominal_fuselage_m, rotor_positions_m
    oswald_e = OSWALD_E if oswald_e is None else float(oswald_e)
    st = slipstream_state(dv, inp, res)
    # The pod width the aircraft actually has, not one from a hard-coded 0.5 L battery:
    # it sets the boom lateral station, which is what decides wake/tail overlap.
    _, fus_w, _, _, _ = nominal_fuselage_m(dv, inp)
    rotors = rotor_positions_m(dv, fus_w)
    # The wake AT THE WING, not the hover far wake: at the quarter chord it has expanded
    # to 148 mm, not the 107 mm the hover contraction gave, so the washed span is 30% of
    # the span rather than 21%. Both the radius and the dynamic pressure are still
    # developing this close behind the disk.
    x_wing = 0.25 * dv.mean_chord_m - min(x for x, _ in rotors)
    wk = wake_at(dv, inp, res, x_wing)
    washed_span = 2.0 * wk["radius_m"] * st["n_powered"]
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
        "rotor_positions": rotors,
    }


def tail_in_slipstream(dv, inp, res) -> dict:
    """Is the horizontal tail inside the powered rotors' wake?

    This is a stability question, not a drag one, and the clearance on this layout is
    small — so it is measured rather than assumed. The tail sits inboard of the booms,
    and the slipstream is an annulus around each boom, so the two can pass each other by
    a couple of centimetres.
    """
    from .layout import AR_HTAIL, main_tail, nominal_fuselage_m, rotor_positions_m
    st = slipstream_state(dv, inp, res)
    # The pod width the aircraft actually has, not one from a hard-coded 0.5 L battery:
    # it sets the boom lateral station, which is what decides wake/tail overlap.
    _, fus_w, _, _, _ = nominal_fuselage_m(dv, inp)
    rotors = rotor_positions_m(dv, fus_w)
    by = max(abs(y) for _, y in rotors) if rotors else 0.0

    tail = main_tail(dv, inp)
    if tail is None:
        return {"washed": False, "clearance_m": float("inf"), "overlap_m": 0.0,
                "tail_span_m": 0.0, "tail_semi_span_m": 0.0,
                "overlap_fraction_of_tail": 0.0, "eta_t_powered": ETA_T_CLEAN,
                "eta_t_clean": ETA_T_CLEAN,
                "note": "no horizontal tail on this configuration"}

    from .layout import compute_layout
    lay = compute_layout(dv, inp, res)
    x_tail = lay.tail_x_ac_mm / 1000.0 - min(x for x, _ in rotors)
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
