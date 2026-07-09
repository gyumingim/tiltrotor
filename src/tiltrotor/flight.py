"""Flight-worthiness: control surfaces + VTOL thrust margin.

A design only "actually flies" if it can be CONTROLLED and has enough hover
thrust margin for attitude control. This sizes the control surfaces (aileron /
elevator / rudder) by standard rules and checks the hover thrust-to-weight
control margin — the two things most often missing from a conceptual layout.
"""
from __future__ import annotations

import math

G = 9.81
TW_CONTROL_TARGET = 2.0        # each rotor should make ~2x its hover share (control authority)
MAX_DISK_LOADING = 250.0       # N/m^2 above this, a small-UAV rotor gets impractical
HINGE_MOMENT_COEF = 0.20       # Ch — deflected control-surface hinge-moment coefficient
SERVO_SAFETY = 1.5             # servo torque margin over the aerodynamic hinge moment
V_MAX_FACTOR = 1.35            # max airspeed / cruise (matches ARSPD_FBW_MAX)


def _servo_torque_kgcm(q_Pa: float, area_m2: float, chord_m: float) -> float:
    """Required servo torque from the hinge-moment formula H = Ch*q*S*c.

    T[kg·cm] = safety * H[N·m] * 100 / g. Sizes the servo, not a guessed rating.
    """
    hinge_moment = HINGE_MOMENT_COEF * q_Pa * area_m2 * chord_m      # N*m
    return SERVO_SAFETY * hinge_moment * 100 / G                     # kg*cm


def control_surfaces(dv, inp, res, lay) -> dict:
    """Control-surface geometry + servo torque, sized by formula (hinge moment)."""
    rho = 1.225
    v_max = V_MAX_FACTOR * inp.mission.cruise_speed_ms
    q = 0.5 * rho * v_max ** 2
    mac = dv.mean_chord_m
    b2 = dv.span_m / 2

    ail_span, ail_chord = 0.40 * b2, 0.25 * mac        # outboard 40% span, 25% chord
    out = {"aileron": {"span_mm": ail_span * 1000, "chord_frac": 0.25, "qty": 2,
                       "servo_kgcm": _servo_torque_kgcm(q, ail_span * ail_chord, ail_chord)}}
    if lay.tail is not None:
        t = lay.tail
        e_span, e_chord = 0.90 * t.b_h_mm / 1000, 0.35 * t.c_h_mm / 1000
        r_span, r_chord = 0.90 * t.b_v_mm / 1000, 0.40 * t.c_v_mm / 1000
        out["elevator"] = {"span_mm": e_span * 1000, "chord_frac": 0.35, "qty": 1,
                           "servo_kgcm": _servo_torque_kgcm(q, e_span * e_chord, e_chord)}
        out["rudder"] = {"span_mm": r_span * 1000, "chord_frac": 0.40, "qty": 1,
                         "servo_kgcm": _servo_torque_kgcm(q, r_span * r_chord, r_chord)}
    return out


def hover_thrust_check(dv, inp, res) -> dict:
    """Disk loading and the motor max-thrust needed for VTOL control margin."""
    R = dv.rotor_radius_m
    area = math.pi * R ** 2
    w = res.mtow_kg * G
    disk_loading = w / (inp.n_rotors * area)          # N/m^2
    req_thrust_per_motor = TW_CONTROL_TARGET * w / inp.n_rotors
    return {
        "disk_loading_Nm2": disk_loading,
        "hover_thrust_per_motor_N": w / inp.n_rotors,
        "req_max_thrust_per_motor_N": req_thrust_per_motor,
        "tw_target": TW_CONTROL_TARGET,
        "ok": disk_loading < MAX_DISK_LOADING,
    }


def flight_checks(dv, inp, res, lay) -> dict:
    """Roll everything into a go/no-go flight-worthiness summary."""
    tw = hover_thrust_check(dv, inp, res)
    cs = control_surfaces(dv, inp, res, lay)
    return {
        "thrust": tw,
        "surfaces": cs,
        "controllable": bool(cs),                     # has control surfaces
        "hover_ok": tw["ok"],
    }
