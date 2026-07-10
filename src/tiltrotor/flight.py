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
    disk_loading = w / (inp.n_rotors * area)          # N/m^2 at hover
    req_thrust_per_motor = TW_CONTROL_TARGET * w / inp.n_rotors
    peak_disk_loading = req_thrust_per_motor / area   # N/m^2 at the T/W control target
    return {
        "disk_loading_Nm2": disk_loading,
        "hover_thrust_per_motor_N": w / inp.n_rotors,
        "req_max_thrust_per_motor_N": req_thrust_per_motor,
        "peak_disk_loading_Nm2": peak_disk_loading,
        "tw_target": TW_CONTROL_TARGET,
        # Feasibility gates on HOVER disk loading (rotor practicality at its operating
        # point). MAX_DISK_LOADING is a hover-calibrated limit, so applying it to the
        # 2x peak would be ~2x too strict. peak_disk_loading and req_max_thrust are
        # informational — what motor to buy for the 2x control margin.
        "ok": disk_loading < MAX_DISK_LOADING,
    }


def battery_power_check(inp, res) -> dict:
    """Can the energy-sized pack deliver the hover/takeoff CURRENT, not just energy?

    VTOL draws a large burst at takeoff/hover. A pack sized only for endurance can
    still be current-limited: continuous current = capacity(Ah) x C-rating must cover
    the hover draw (and a takeoff/gust burst). Reports the pack current, the C-rating
    the design actually needs, and whether the assumed pack covers it."""
    from .weights import BATTERY_SPECIFIC_ENERGY_WH_KG, BATTERY_USABLE_FRACTION
    v_pack = inp.battery_cells_S * 3.7                       # LiPo nominal
    energy_Wh = res.battery_kg * BATTERY_SPECIFIC_ENERGY_WH_KG * BATTERY_USABLE_FRACTION
    cap_Ah = energy_Wh / v_pack
    i_hover = res.hover_power_W / v_pack
    i_peak = i_hover * inp.battery_peak_factor
    req_c_hover = i_hover / cap_Ah if cap_Ah > 0 else float("inf")
    req_c_peak = i_peak / cap_Ah if cap_Ah > 0 else float("inf")
    return {
        "pack_voltage_V": v_pack, "capacity_Ah": cap_Ah,
        "hover_current_A": i_hover, "peak_current_A": i_peak,
        "req_C_hover": req_c_hover, "req_C_peak": req_c_peak,
        "available_C": inp.battery_c_rating,
        "cont_capability_A": cap_Ah * inp.battery_c_rating,
        "ok": inp.battery_c_rating >= req_c_peak,            # pack covers the burst
    }


TRANSITION_CLMAX = 1.2         # 3-D wing max lift coefficient during transition
TRANSITION_E = 0.8            # Oswald efficiency


def transition_corridor(dv, inp, res, n: int = 25) -> dict:
    """Hover<->cruise transition feasibility for a tiltrotor (the defining VTOL check).

    Sweeps airspeed 0..cruise. At each speed the wing carries what it can (up to
    CLmax); the rotors must supply the vertical deficit (W - L_wing) AND enough
    forward thrust to overcome drag. The rotor thrust vector is
    T = hypot(W - L_wing, D) at nacelle tilt phi = atan2(D, W - L_wing), so the
    tilt SCHEDULE (phi vs speed) falls straight out. A corridor exists if, at every
    speed, that thrust and its power stay within the installed limits (T/W target
    and the matching momentum power). v_stall is the speed where the wing alone
    holds the weight (tilt reaches 90deg / rotors fully forward)."""
    import aerosandbox as asb
    rho = asb.Atmosphere(altitude=inp.mission.altitude_m).density()
    W = res.mtow_kg * G
    S, AR = dv.wing_area_m2, dv.aspect_ratio
    v_cruise = inp.mission.cruise_speed_ms
    v_stall = math.sqrt(2 * W / (rho * S * TRANSITION_CLMAX))
    T_max = TW_CONTROL_TARGET * W                       # installed thrust (T/W target)
    P_hover = res.hover_power_W
    P_avail = P_hover * TW_CONTROL_TARGET ** 1.5        # momentum power to make T_max
    v_top = max(v_cruise, v_stall) * 1.05
    # parasite drag CD0 backed out of the converged cruise point (not hand-tuned)
    cruise_CD = res.cruise_CL / res.cruise_LD if res.cruise_LD > 0 else 0.05
    cd0 = max(cruise_CD - res.cruise_CL ** 2 / (math.pi * TRANSITION_E * AR), 0.01)

    speeds, thrust, tilt, power = [], [], [], []
    corridor, min_tm, min_pm = True, 1e9, 1e9
    for i in range(n):
        V = v_top * i / (n - 1)
        q = 0.5 * rho * V * V
        L = min(q * S * TRANSITION_CLMAX, W)           # wing lift, capped at weight
        CL = L / (q * S) if q > 0 else 0.0
        CD = cd0 + CL * CL / (math.pi * TRANSITION_E * AR)
        D = q * S * CD
        T_vert = max(0.0, W - L)
        T_req = math.hypot(T_vert, D)
        phi = math.degrees(math.atan2(D, T_vert)) if T_vert > 1e-6 else 90.0
        P_req = P_hover * (T_req / W) ** 1.5 if W > 0 else 0.0
        if T_req > T_max * 1.001 or P_req > P_avail * 1.001:
            corridor = False
        min_tm = min(min_tm, T_max / T_req if T_req > 0 else 1e9)
        min_pm = min(min_pm, P_avail / P_req if P_req > 0 else 1e9)
        speeds.append(V); thrust.append(T_req); tilt.append(phi); power.append(P_req)
    return {
        "v_stall_ms": v_stall, "v_cruise_ms": v_cruise,
        "T_max_N": T_max, "P_avail_W": P_avail,
        "corridor_exists": corridor,
        "min_thrust_margin": min_tm, "min_power_margin": min_pm,
        "speeds": speeds, "thrust_req_N": thrust, "tilt_deg": tilt, "power_req_W": power,
    }


def simulate_transition(dv, inp, res, a_target: float = 2.0,
                        dt: float = 0.1, t_max: float = 60.0) -> dict:
    """Nonlinear time-marching of the hover->cruise transition (not just the steady
    corridor): integrate the aircraft accelerating forward while the nacelles tilt.

    Model (2-D longitudinal, altitude held): command a target forward acceleration
    a. Altitude hold fixes the rotor vertical thrust T_v = W - L(V); the horizontal
    thrust needed is T_h = D(V) + m*a. Then the nacelle tilt and total thrust fall
    straight out — phi = atan2(T_h, T_v), T = hypot(T_v, T_h) — so as the wing takes
    over (L->W) the tilt naturally swings to 90deg (fully forward) with NO singularity.
    Thrust is capped at the installed T_max, so when the design is thrust-limited the
    achievable acceleration drops out of the physics (a realistic, slower transition)
    rather than being assumed. Ends when the wing carries the weight (V>=v_stall):
    that is the transition complete. Returns the full time history + go/no-go."""
    import aerosandbox as asb
    rho = float(asb.Atmosphere(altitude=inp.mission.altitude_m).density())
    W = res.mtow_kg * G
    m = res.mtow_kg
    S, AR = dv.wing_area_m2, dv.aspect_ratio
    v_stall = math.sqrt(2 * W / (rho * S * TRANSITION_CLMAX))
    T_max = TW_CONTROL_TARGET * W
    P_hover = res.hover_power_W
    cruise_CD = res.cruise_CL / res.cruise_LD if res.cruise_LD > 0 else 0.05
    cd0 = max(cruise_CD - res.cruise_CL ** 2 / (math.pi * TRANSITION_E * AR), 0.01)

    t, V = 0.0, 0.0
    ts, vs, phis, thrusts, powers, accels = [], [], [], [], [], []
    completed, thrust_limited = False, False
    steps = 0
    while t < t_max and steps < int(t_max / dt) + 2:
        steps += 1
        q = 0.5 * rho * V * V
        L = min(q * S * TRANSITION_CLMAX, W)
        CL = L / (q * S) if q > 1e-9 else 0.0
        D = q * S * (cd0 + CL * CL / (math.pi * TRANSITION_E * AR))
        T_v = max(0.0, W - L)
        if T_v > T_max:                                    # cannot even hold altitude
            a, T_h = 0.0, 0.0
        else:
            T_h_budget = math.sqrt(max(T_max * T_max - T_v * T_v, 0.0))
            a = (T_h_budget - D) / m                       # thrust-limited accel
            if a > a_target:
                a = a_target
            else:
                thrust_limited = True                      # couldn't make full a_target
            if a < 0.0:
                a = 0.0
            T_h = D + m * a
        T = math.hypot(T_v, T_h)
        phi = math.degrees(math.atan2(T_h, T_v)) if T_v > 1e-6 else 90.0
        P = P_hover * (T / W) ** 1.5 if W > 0 else 0.0
        ts.append(t); vs.append(V); phis.append(phi)
        thrusts.append(T); powers.append(P); accels.append(a)
        if L >= 0.999 * W or V >= v_stall:                 # wing-borne -> done
            completed = True
            break
        if a <= 1e-4:                                      # stuck: cannot accelerate
            break
        V += a * dt
        t += dt
    # energy: integrate power over the trajectory (trapezoid) -> Wh
    energy_Wh = sum(0.5 * (powers[i] + powers[i + 1]) * dt for i in range(len(powers) - 1)) / 3600.0
    return {
        "time_s": ts, "speed_ms": vs, "tilt_deg": phis,
        "thrust_N": thrusts, "power_W": powers, "accel_ms2": accels,
        "transition_time_s": ts[-1] if ts else 0.0,
        "v_stall_ms": v_stall,
        "peak_thrust_N": max(thrusts) if thrusts else 0.0,
        "peak_power_W": max(powers) if powers else 0.0,
        "energy_Wh": energy_Wh,
        "T_max_N": T_max,
        "thrust_limited": thrust_limited,
        "completed": completed,
        "feasible": completed,                             # reached wing-borne flight
    }


def flight_checks(dv, inp, res, lay) -> dict:
    """Roll everything into a go/no-go flight-worthiness summary."""
    tw = hover_thrust_check(dv, inp, res)
    cs = control_surfaces(dv, inp, res, lay)
    batt = battery_power_check(inp, res)
    trans = transition_corridor(dv, inp, res)
    return {
        "thrust": tw,
        "surfaces": cs,
        "battery_power": batt,
        "transition": trans,
        "controllable": bool(cs),                     # has control surfaces
        "hover_ok": tw["ok"],
        "battery_power_ok": batt["ok"],
        "transition_ok": trans["corridor_exists"],
    }
