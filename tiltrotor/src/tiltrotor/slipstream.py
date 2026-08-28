"""Propeller slipstream over the wing and tail — sized, then judged.

In cruise the powered rotors sit AHEAD of the wing (a tractor arrangement), so their
slipstream washes part of the span. The tool models the hover case — rotor wake pressing
down on the wing (`propulsion.hover_download_factor`) — but nothing in forward flight.

This module answers two questions and is meant to be read as much as run:

1. **How big is it on the wing?**  Small, on this aircraft, and that is the useful
   result. The slipstream reaches V_s = V*sqrt(1 + T/(q A)) and contracts to R/sqrt(2),
   so it covers about 23% of the span at 1.14x dynamic pressure. Trimming at the same
   weight then needs ~3% less CL, which cuts induced drag ~6% while raising profile drag
   on the washed strip ~3%. Against this aircraft's induced/profile split those nearly
   cancel: the net is under 1% of total drag, two orders below the `drag_margin = 1.35`
   already carried for VLM under-prediction. Not modelling it is defensible — but that
   is now a measured statement instead of an omission.

2. **Does it hit the TAIL?**  Here the answer matters more than its size, because a
   washed tail changes stability rather than drag, and the clearance is thin. Measured
   on the current design the slipstream spans y = 207-433 mm while the horizontal tail
   reaches y = +/-190 mm: clear by 17 mm per side. A slightly larger tail, or booms moved
   inboard, puts the tail inside the wake — so this is checked, not assumed.

Honest scope: fully-developed axial slipstream, uniform over the contracted disk, no
swirl. Swirl tilts the local angle of attack up on one side of each disk and down on the
other; with counter-rotating pairs the first order cancels across the aircraft, which is
why it is left out here rather than guessed at.
"""
from __future__ import annotations

import math

CONTRACTION = 1.0 / math.sqrt(2.0)    # momentum-theory far-wake radius ratio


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


def wing_effect(dv, inp, res, oswald_e: float = 0.8) -> dict:
    """Net drag change from the slipstream washing part of the wing.

    Trimming the same weight through a strip of higher dynamic pressure lets the
    aircraft fly at lower CL (induced drag falls as CL^2) while the washed strip pays
    more profile drag. The two are reported separately because they nearly cancel, and a
    single net number would hide that.
    """
    from .layout import (AVIONICS_VOLUME_M3, PACKING_MARGIN, PAYLOAD_DENSITY,
                         fuselage_dims_m, rotor_positions_m)
    st = slipstream_state(dv, inp, res)
    v_pay = 0.0 if inp.mission.payload_external else inp.mission.payload_kg / PAYLOAD_DENSITY
    _, fus_w, _ = fuselage_dims_m((v_pay + 5e-4 + AVIONICS_VOLUME_M3) * PACKING_MARGIN)
    rotors = rotor_positions_m(dv, fus_w)
    washed_span = 2.0 * st["contracted_radius_m"] * st["n_powered"]
    frac = min(1.0, washed_span / dv.span_m)
    dq = st["dynamic_pressure_ratio"] - 1.0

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
    from .layout import (AVIONICS_VOLUME_M3, PACKING_MARGIN, PAYLOAD_DENSITY, AR_HTAIL,
                         compute_tail, fuselage_dims_m, rotor_positions_m)
    st = slipstream_state(dv, inp, res)
    v_pay = 0.0 if inp.mission.payload_external else inp.mission.payload_kg / PAYLOAD_DENSITY
    _, fus_w, _ = fuselage_dims_m((v_pay + 5e-4 + AVIONICS_VOLUME_M3) * PACKING_MARGIN)
    rotors = rotor_positions_m(dv, fus_w)
    by = max(abs(y) for _, y in rotors) if rotors else 0.0
    r_c = st["contracted_radius_m"]
    inner, outer = max(0.0, by - r_c), by + r_c

    tail = compute_tail(dv, inp.target_static_margin)
    b_h = math.sqrt(max(AR_HTAIL * tail.S_h_m2, 0.0))
    tip = b_h / 2.0
    overlap = max(0.0, min(tip, outer) - max(0.0, inner))
    return {
        "slipstream_inner_y_m": inner, "slipstream_outer_y_m": outer,
        "tail_semi_span_m": tip, "tail_span_m": b_h,
        "overlap_m": overlap,
        "overlap_fraction_of_tail": (2.0 * overlap / b_h) if b_h > 0 else 0.0,
        "clearance_m": inner - tip,
        "washed": overlap > 1e-9,
        "note": ("a washed tail changes tail effectiveness and therefore the static "
                 "margin; the clearance here is thin enough that a bigger tail or "
                 "inboard booms would put it in the wake"),
    }
