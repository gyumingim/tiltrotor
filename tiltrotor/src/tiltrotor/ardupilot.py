"""Generate a starter ArduPilot (QuadPlane/tiltrotor) parameter file.

Bridges the conceptual design to a real flight controller: derives the
airspeed, frame, tilt and battery parameters from the optimized design. This is
a STARTING POINT to load in Mission Planner, then tune in flight (as in the DTU
workflow, arXiv 2101.05672) — not a flight-ready tune.
"""
from __future__ import annotations

import aerosandbox.numpy as np

from . import aero
from .config import DesignInputs, DesignVars, TiltConfig
from .geometry import build_airplane
from .mission import _cruise_extra_CDA
from .bom import compute_bom

G = 9.81
_FRAME_CLASS = {3: 7, 4: 1, 6: 2}   # ArduPilot Q_FRAME_CLASS: Tri/Quad/Hexa


def _stall_speed(dv: DesignVars, inp: DesignInputs, res) -> float:
    ap = build_airplane(dv, n_wings=inp.n_wings, material=inp.material)
    polar = aero.cruise_polar(ap, inp.mission.cruise_speed_ms, inp.mission.altitude_m,
                              _cruise_extra_CDA(dv, inp))
    clmax = float(np.max(polar["CL"]))
    rho = aero._atmosphere(inp.mission.altitude_m).density()
    return float(np.sqrt(2 * res.mtow_kg * G / (rho * polar["s_ref"] * clmax)))


def build_param_file(dv: DesignVars, inp: DesignInputs, res) -> str:
    m = inp.mission
    v_stall = _stall_speed(dv, inp, res)
    # battery capacity from the BOM battery row spec (…mAh…)
    batt_mah = 0
    for r in compute_bom(dv, inp, res):
        if "mAh" in r.spec:
            try:
                batt_mah = int(r.spec.split("~")[1].split("mAh")[0])
            except (IndexError, ValueError):
                pass
    n_tilt = (0 if inp.tilt == TiltConfig.LIFT_CRUISE
              else inp.n_rotors if inp.tilt == TiltConfig.ALL4 else 2)

    lines = [
        "# ArduPlane QuadPlane/tiltrotor STARTER params (tune in flight!)",
        f"# Generated for a {inp.n_rotors}-rotor {inp.tilt.value} "
        f"{'QuadPlane (lift+cruise)' if n_tilt == 0 else 'tiltrotor'},"
        f" MTOW {res.mtow_kg:.1f} kg, cruise {m.cruise_speed_ms:.0f} m/s",
        "Q_ENABLE,1",
        f"Q_FRAME_CLASS,{_FRAME_CLASS.get(inp.n_rotors, 1)}",
        "Q_FRAME_TYPE,1",
        # The tilt group exists only when something tilts. LIFT_CRUISE is a PURE
        # QuadPlane -- Q_TILT_ENABLE,1 on a no-tilt airframe (what this emitted until
        # 2026-09-01) tells the autopilot to drive a servo that does not exist.
        *(["Q_TILT_ENABLE,1",
           "Q_TILT_TYPE,0",                  # 0 = continuous tilt servos
           f"Q_TILT_MOTOR_MASK,{(1 << n_tilt) - 1}",  # front tilting motors; match wiring!
           "Q_TILT_RATE_UP,40",
           "Q_TILT_RATE_DN,30"]
          if n_tilt > 0 else
          ["# no Q_TILT_*: lift rotors are fixed; cruise thrust is the nose motor",
           "# REQUIRED: ESC parks the lift props blade-along-stream (2-blade);",
           "#   unparked is measured ~7.7x the stopped-prop drag"]),
        f"ARSPD_FBW_MIN,{max(1.2 * v_stall, 8):.0f}",
        f"ARSPD_FBW_MAX,{1.35 * m.cruise_speed_ms:.0f}",
        f"TRIM_ARSPD_CM,{m.cruise_speed_ms * 100:.0f}",
        f"Q_ASSIST_SPEED,{1.3 * v_stall:.0f}",
        "Q_RTL_MODE,1",
        f"BATT_CAPACITY,{batt_mah}",
        "BATT_LOW_MAH,%d" % int(batt_mah * m.reserve_fraction),
        "Q_M_SPIN_ARM,0.10",
        "Q_M_SPIN_MIN,0.15",
        "Q_WP_SPEED,500",
        "WP_LOITER_RAD,60",
        "# control-surface servo outputs (adjust channels to your wiring)",
        "SERVO7_FUNCTION,4",       # aileron
        "SERVO8_FUNCTION,19",      # elevator
        "SERVO9_FUNCTION,21",      # rudder
        "# --- derived ---",
        f"# stall speed ~ {v_stall:.1f} m/s, tilting motors = {n_tilt}",
        f"# reserve fraction {m.reserve_fraction*100:.0f}% -> BATT_LOW_MAH",
    ]
    return "\n".join(lines) + "\n"
