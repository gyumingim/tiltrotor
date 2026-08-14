"""Failure-mode / redundancy analysis — survivability after a single failure.

A military UAV must have an answer for a single motor / battery / control failure.
For a quad-tiltrotor the key cases, all from the sized thrust and energy:

  * Motor-out in HOVER: the remaining rotors' thrust vs weight. A quad cannot hold
    hover ATTITUDE on 3 coplanar rotors, so the survivable recovery is to transition
    to wing-borne flight (the quadplane advantage) — we report both the lift margin
    and that recovery path.
  * One-engine-inoperative (OEI) in CRUISE: the wing carries lift, so only drag must
    be overcome. Remaining thrust vs drag is huge; the limiter is the yaw moment from
    asymmetric thrust (needs rudder), which we flag.
  * Battery reserve: energy margin left after the design mission.

Installed thrust is TW_CONTROL_TARGET * W total (each rotor ~2x its hover share).
"""
from __future__ import annotations

from .flight import G, TW_CONTROL_TARGET


def _cruise_rotor_count(inp) -> int:
    """Rotors producing thrust in cruise (FRONT2 stops all but 2; else all)."""
    from .mission import _n_stopped_rotors
    return inp.n_rotors - _n_stopped_rotors(inp)


# ADJUDICATED 2026-07-19 (control_allocation.py audit): the margins below are
# THRUST-only. Rank analysis shows one-out hover attitude trim exists but sits ON
# the actuator boundary (diagonal rotor 0, survivors exactly at T_max), and YAW is
# uncontrollable (unavoidable ~2.4-3.4 N*m spin moment, ~2.8 rad/s^2 spin-up).
# "survivable" is therefore defensible ONLY as the wing-borne ESCAPE, whose
# feasibility while spinning/drifting is an UNTESTED assumption. See
# control_allocation.one_rotor_out_allocation for the honest breakdown.
def motor_out_analysis(dv, inp, res) -> dict:
    n = inp.n_rotors
    W = res.mtow_kg * G
    t_per_rotor = TW_CONTROL_TARGET * W / n                 # installed thrust per rotor

    # --- hover, one motor out ---
    t_hover_remaining = (n - 1) * t_per_rotor
    hover_margin = t_hover_remaining / W                    # >1 means it can still lift
    # a quad can't trim hover attitude on 3 rotors -> must go wing-borne
    hover_recovery = "transition to wing-borne flight" if n == 4 else "reconfigure remaining rotors"

    # --- cruise, one motor out (OEI) ---
    drag = W / res.cruise_LD if res.cruise_LD > 0 else W
    n_cruise = _cruise_rotor_count(inp)
    t_oei_cruise = max(0, n_cruise - 1) * t_per_rotor
    oei_cruise_margin = t_oei_cruise / drag if drag > 0 else 0.0
    oei_ok = oei_cruise_margin >= 1.0

    # --- battery reserve after the design mission (the fraction sized to stay unused) ---
    reserve_frac = inp.mission.reserve_fraction

    return {
        "n_rotors": n, "n_cruise_rotors": n_cruise,
        "thrust_per_rotor_N": float(t_per_rotor),
        "hover_motor_out_margin": float(hover_margin),
        "hover_can_lift": bool(hover_margin >= 1.0),
        "hover_recovery": hover_recovery,
        "oei_cruise_margin": float(oei_cruise_margin),
        "oei_cruise_ok": bool(oei_ok),
        "oei_note": "asymmetric thrust yaw -> rudder trim required",
        "battery_reserve_frac": reserve_frac,
        # overall: survivable if it can lift (hover) AND sustain OEI cruise
        "single_motor_survivable": bool(hover_margin >= 1.0 and oei_ok),
    }
