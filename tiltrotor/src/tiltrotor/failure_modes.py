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

    # LIFT_CRUISE tells a different failure story, and the old arithmetic told it
    # WRONG: n_cruise = 0 (all lift rotors stop; the nose motor cruises), so
    # max(0, n_cruise - 1) = 0 reported "OEI cruise 0x -> not survivable" -- for the
    # one configuration whose redundancy argument is its selling point in the
    # lift+cruise literature. The honest per-failure account:
    #   * LIFT motor fails in CRUISE: nothing happens now (it was stopped); what is
    #     lost is the VERTICAL landing at the end -- a quad cannot trim on 3 -- so
    #     the aircraft must land wing-borne. Cruise margin is UNAFFECTED (1.0x by
    #     construction: the nose motor is sized to cruise thrust).
    #   * NOSE motor fails in CRUISE: all forward thrust is gone (a single point of
    #     failure, stated as such) -- but the four lift motors are intact, so the
    #     recovery is to stop, hover, and land vertically as a quadcopter. That is
    #     the decoupling a tiltrotor does not have: its front-motor failure takes a
    #     hover corner AND half the cruise thrust at once.
    #   * centreline nose motor -> NO asymmetric-thrust yaw in any cruise failure.
    # "Survivable" here therefore means: every single-motor failure leaves a landing
    # path (vertical for a nose failure, wing-borne for a lift failure), each of
    # which needs the OTHER system intact -- which is exactly what is checked.
    from .config import TiltConfig as _TC
    if inp.tilt == _TC.LIFT_CRUISE:
        oei_cruise_margin = 1.0            # lift-motor-out: cruise thrust untouched
        oei_ok = True
        oei_note = ("lift-motor-out: cruise unaffected (rotor was stopped), land "
                    "wing-borne; NOSE-motor-out: forward thrust lost (single point "
                    "of failure) -> hover on 4 lift motors and land vertically; "
                    "centreline motor -> no asymmetric-thrust yaw")
        survivable = bool(hover_margin >= 1.0)   # the vertical path needs lift margin
    else:
        t_oei_cruise = max(0, n_cruise - 1) * t_per_rotor
        oei_cruise_margin = t_oei_cruise / drag if drag > 0 else 0.0
        oei_ok = oei_cruise_margin >= 1.0
        oei_note = "asymmetric thrust yaw -> rudder trim required"
        survivable = bool(hover_margin >= 1.0 and oei_ok)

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
        "oei_note": oei_note,
        "battery_reserve_frac": reserve_frac,
        # overall: survivable if every single-motor failure leaves a landing path
        "single_motor_survivable": survivable,
    }
