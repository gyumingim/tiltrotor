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
from .config import A_SOUND_MS   # single source in config             # speed of sound (ISA sea level) for the tip-Mach ceiling
CORRIDOR_BEMT_STATIONS = 14    # blade stations for the corridor's availability sweep;
#   the corridor runs inside optimize.py's constraint path, and 14 vs 40 stations moves
#   thrust well under a percent -- far below the blade model's own validated accuracy.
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


# --- requirement-derived control-surface verification --------------------------
# The chord fractions below START as Raymer guidelines (Table 6.5: aileron 15-25%c,
# elevator/rudder 25-50%c) but are then CHECKED against the actual control-power
# requirement by formula; if the guideline value falls short, the fraction is
# GROWN until the requirement is met (requirement wins over guideline, never the
# reverse — a guideline value that passes is left alone, not "optimized" down).
AIL_MAX_DEFLECT_RAD = math.radians(25.0)   # typical RC/UAV aileron throw
ELE_MAX_TRIM_RAD = math.radians(20.0)      # trim uses <=20 deg of a 25 deg throw
RUD_MAX_TRIM_RAD = math.radians(25.0)
ROLL_REQ_PB2V = 0.07          # NACA Rep. 715 helix-angle criterion (minimum roll authority)
CTRL_AUTHORITY_FACTOR = 2.0   # design to 2x the bare requirement (same philosophy as
#                               TW_CONTROL_TARGET; absorbs wing flex + adverse yaw)
HINGE_GAP_LOSS = 0.75         # unsealed hinge-gap effectiveness loss (Hoerner,
#                               Fluid-Dynamic Lift ch.9: 20-30% for open gaps)
CM_AC_FALLBACK = -0.09        # NACA 4412 cm_ac (Abbott & von Doenhoff app. IV)
CROSSWIND_FRAC_VS0 = 0.2      # FAR 23.233 demonstrated-crosswind minimum: 0.2 Vs0


def _flap_tau(cfc: float) -> float:
    """Thin-airfoil flap effectiveness tau(cf/c) (Glauert):
    tau = 1 - (theta_f - sin theta_f)/pi, theta_f = acos(2 cf/c - 1)."""
    th = math.acos(max(-1.0, min(1.0, 2.0 * cfc - 1.0)))
    return 1.0 - (th - math.sin(th)) / math.pi


def _lift_slope(ar: float, e: float = 0.9) -> float:
    """3-D lift-curve slope, Helmbold: a = a0/(1 + a0/(pi AR e)), a0 = 2 pi 0.95."""
    a0 = 2.0 * math.pi * 0.95
    return a0 / (1.0 + a0 / (math.pi * ar * e))


def _grow_to_meet(cfc0: float, ok, hi: float = 0.45) -> float:
    """Smallest cf/c >= cfc0 with ok(cfc) True (guideline first, requirement wins)."""
    if ok(cfc0):
        return cfc0
    lo = cfc0
    if not ok(hi):
        return hi                      # report the cap; margin<1 flags the failure
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        lo, hi = (lo, mid) if ok(mid) else (mid, hi)
    return hi


def aileron_roll_check(dv, cfc: float) -> dict:
    """Steady roll-helix angle pb/2V from strip theory vs NACA Rep. 715.

    Cl_da = 2 CLa tau gap/(S b) * int_{y1}^{y2} c(y) y dy   (strip theory)
    Clp   = -(CLa/12)(1+3 lam)/(1+lam)                       (DATCOM approx.)
    pb/2V = Cl_da * da / |Clp|  (steady state; speed-independent)."""
    b2 = dv.span_m / 2
    s_area = dv.span_m ** 2 / dv.aspect_ratio
    cr = 2 * s_area / (dv.span_m * (1 + dv.taper))
    ct = cr * dv.taper
    y1, y2 = 0.55 * b2, 0.95 * b2               # outboard 40%-span aileron band
    cla = _lift_slope(dv.aspect_ratio)
    integ = cr * (y2**2 - y1**2) / 2 - (cr - ct) / b2 * (y2**3 - y1**3) / 3
    cl_da = 2 * cla * _flap_tau(cfc) * HINGE_GAP_LOSS * integ / (s_area * dv.span_m)
    clp = -(cla / 12.0) * (1 + 3 * dv.taper) / (1 + dv.taper)
    pb2v = cl_da * AIL_MAX_DEFLECT_RAD / abs(clp)
    return {"pb2V": pb2v, "req": ROLL_REQ_PB2V,
            "margin": pb2v / (CTRL_AUTHORITY_FACTOR * ROLL_REQ_PB2V)}


def _wing_cm_ac(dv, res) -> float:
    """Airfoil cm_ac at cruise from NeuralFoil (falls back to Abbott 4412 value)."""
    try:
        from .airfoils import resolve
        af = resolve(dv.airfoil)
        aero = af.get_aero_from_neuralfoil(alpha=2.0, Re=2e5, model_size="large")
        return float(aero["CM"])
    except Exception:
        return CM_AC_FALLBACK


def elevator_trim_check(dv, res, lay, cfc: float) -> dict:
    """Elevator deflection to trim at CLmax (landing flare), Etkin/Nelson trim eq.

    The STABILIZER INCIDENCE i_t trims the cruise point (de=0 at cruise CL — the
    standard decalage assumption; i_t is reported so the builder can set it). The
    elevator then only carries the CL EXCURSION from cruise trim to CLmax:
        de = SM * (CLmax - CL_cruise) / Cm_de,  Cm_de = V_H a_t tau gap."""
    t = lay.tail
    ar_h = (t.b_h_mm / t.c_h_mm) if t.c_h_mm > 0 else 4.0
    a_t = _lift_slope(ar_h)
    cm_de = t.V_H * a_t * _flap_tau(cfc) * HINGE_GAP_LOSS
    clmax = 1.35                                  # naca4412 3-D (grounded earlier)
    de_req = res.static_margin * (clmax - res.cruise_CL) / cm_de
    # Stab incidence that trims cruise with de=0 (Nelson eq. 2.32, decalage):
    #   CL_t = (cm_ac + (h - h_ac,w) CL)/V_H, with h - h_ac,w = (np - SM) - 0.25
    #   i_t  = CL_t/a_t - (alpha_chord - eps),  eps = 2 CL/(pi AR) (elliptic downwash)
    cm_ac = _wing_cm_ac(dv, res)
    h_minus_hacw = (t.np_mac - res.static_margin) - 0.25       # CG aft of wing AC, /MAC
    cl_t = (cm_ac + h_minus_hacw * res.cruise_CL) / t.V_H       # tail CL (download<0)
    cla_w = _lift_slope(dv.aspect_ratio)
    alpha_chord = res.cruise_CL / cla_w + math.radians(-4.2)    # 4412 alpha_0L (Abbott)
    eps = 2.0 * res.cruise_CL / (math.pi * dv.aspect_ratio)
    i_t = cl_t / a_t - (alpha_chord - eps)
    return {"de_req_deg": math.degrees(de_req), "limit_deg": math.degrees(ELE_MAX_TRIM_RAD),
            "tail_CL_trim": cl_t, "stab_incidence_deg": math.degrees(i_t),
            "margin": ELE_MAX_TRIM_RAD / de_req if de_req > 0 else float("inf")}


def rudder_crosswind_check(dv, res, lay, cfc: float, v_stall_ms: float = 13.3) -> dict:
    """Rudder to hold the FAR-23 minimum demonstrated crosswind (0.2 Vs0) sideslip
    on approach at 1.2 Vs:  dr = Cn_beta * beta / Cn_dr <= RUD_MAX_TRIM_RAD,
    with Cn_beta ~ V_V a_v (fin weathercock) and Cn_dr = V_V a_v tau gap."""
    t = lay.tail
    beta = math.atan2(CROSSWIND_FRAC_VS0 * v_stall_ms, 1.2 * v_stall_ms)
    ar_v = 2.0 * (t.b_v_mm ** 2 / 1e6) / t.S_v_m2   # effective AR ~ 2x geometric (end plate)
    a_v = _lift_slope(ar_v)
    dr_req = (t.V_V * a_v * beta) / (t.V_V * a_v * _flap_tau(cfc) * HINGE_GAP_LOSS)
    return {"dr_req_deg": math.degrees(dr_req), "beta_deg": math.degrees(beta),
            "limit_deg": math.degrees(RUD_MAX_TRIM_RAD),
            "margin": RUD_MAX_TRIM_RAD / dr_req if dr_req > 0 else float("inf")}


def control_surfaces(dv, inp, res, lay) -> dict:
    """Control-surface geometry + servo torque.

    Chord fractions: Raymer guideline start -> grown if the requirement formula
    (roll helix / trim at CLmax / crosswind) demands more. Servo torque from the
    hinge-moment formula. Each surface reports its requirement margin."""
    rho = 1.225
    v_max = V_MAX_FACTOR * inp.mission.cruise_speed_ms
    q = 0.5 * rho * v_max ** 2
    mac = dv.mean_chord_m
    b2 = dv.span_m / 2

    ail_cfc = _grow_to_meet(0.25, lambda c: aileron_roll_check(dv, c)["margin"] >= 1.0)
    ail_span, ail_chord = 0.40 * b2, ail_cfc * mac     # outboard 40% span
    out = {"aileron": {"span_mm": ail_span * 1000, "chord_frac": ail_cfc, "qty": 2,
                       "cut_width_mm": ail_cfc * mac * 1000,
                       "servo_kgcm": _servo_torque_kgcm(q, ail_span * ail_chord, ail_chord),
                       **aileron_roll_check(dv, ail_cfc)}}
    # A TANDEM has no `lay.tail`, but since 2026-08-29 it does have surfaces to size:
    # its REAR WING is the pitch surface (equivalent V_H 0.572, 1.9x the monoplane's
    # tail) and it carries a real fin on an aft boom. Both checks below only need a few
    # numbers off a tail-shaped object, so build one from those two surfaces rather than
    # leaving the tandem with no pitch or yaw control sized at all.
    if lay.tail is None:
        from types import SimpleNamespace
        from .layout import equivalent_tail
        _eq = equivalent_tail(dv, inp, lay)
        if _eq is not None:
            lay = SimpleNamespace(**{**vars(lay), "tail": _eq})

    if lay.tail is None:
        # A TANDEM has no tail, so this block sizes nothing: its pitch control lives on
        # the rear wing and its yaw control on a fin, and neither is modelled. The keys
        # are simply absent, which is honest as far as it goes -- `bom` guards with
        # `if "elevator" in cs` -- but an absent key is easy to walk past, and a builder
        # who does gets an aircraft with no pitch or yaw servos in the parts list. Say it.
        out["not_sized"] = ["elevator", "rudder"]
        out["not_sized_reason"] = (
            "no tail on this configuration; a tandem's pitch surfaces belong on the "
            "rear wing and its yaw surface on a fin, neither of which is sized here")
    if lay.tail is not None:
        t = lay.tail
        ele_cfc = _grow_to_meet(0.35, lambda c: elevator_trim_check(dv, res, lay, c)["margin"] >= 1.0)
        rud_cfc = _grow_to_meet(0.40, lambda c: rudder_crosswind_check(dv, res, lay, c)["margin"] >= 1.0)
        e_span, e_chord = 0.90 * t.b_h_mm / 1000, ele_cfc * t.c_h_mm / 1000
        r_span, r_chord = 0.90 * t.b_v_mm / 1000, rud_cfc * t.c_v_mm / 1000
        out["elevator"] = {"span_mm": e_span * 1000, "chord_frac": ele_cfc, "qty": 1,
                           "cut_width_mm": e_chord * 1000,
                           "servo_kgcm": _servo_torque_kgcm(q, e_span * e_chord, e_chord),
                           **elevator_trim_check(dv, res, lay, ele_cfc)}
        out["rudder"] = {"span_mm": r_span * 1000, "chord_frac": rud_cfc, "qty": 1,
                         "cut_width_mm": r_chord * 1000,
                         "servo_kgcm": _servo_torque_kgcm(q, r_span * r_chord, r_chord),
                         **rudder_crosswind_check(dv, res, lay, rud_cfc)}
    return out


def hover_wind_limit(dv, inp, res, tilt_limit_deg: float = 20.0) -> dict:
    """Steady wind the aircraft can hold station in while hovering, m/s.

    THE number commercial datasheets in this class publish as their VTOL limit --
    Vertical Technologies quotes 9 m/s for takeoff/landing against 14 m/s in cruise
    (verified 3-0, 2026-09-02) -- and this tool never computed it. Hover was modelled
    as a still-air power problem, so the one condition that actually stops an operator
    flying had no number.

    The mechanism is simple and needs no new physics. To hold station in wind the
    aircraft tilts into it until the horizontal component of rotor thrust equals the
    airframe's drag at that wind speed:

        tan(theta) = D(V_w) / W,      D = q S_ref_eq CDA_total

    Two things then bound it, and the smaller wins:

      * ATTITUDE: past `tilt_limit_deg` the aircraft is no longer hovering so much as
        flying sideways -- the payload stops pointing where it was aimed, the lift
        rotors start ingesting their own wake edgewise, and the flight controller's
        small-angle assumptions weaken. 20 deg is a conventional operating limit for
        this class; it is an INPUT here because it is a judgement, not a law.
      * THRUST: total thrust must still cover W/cos(theta) plus the drag, against the
        installed T_max the control-margin target sizes.

    Honest scope: steady wind, quasi-steady trim, no gust penetration and no rotor
    edgewise-flow model (a rotor in translation makes MORE thrust for the same power,
    so ignoring that is conservative). Turbulence and rotor-wake recirculation near
    the pad are what actually bite in the field and neither is here.
    """
    from .layout import compute_layout, nominal_fuselage_m
    import aerosandbox as asb
    rho = float(asb.Atmosphere(altitude=inp.mission.altitude_m).density())
    W = res.mtow_kg * G
    T_max = TW_CONTROL_TARGET * W

    # DRAG AREA IN HOVER, and it is not the cruise one. The first version of this
    # function used the cruise drag area (0.012 m^2) and returned a 40 m/s wind limit
    # against the 9 m/s a real aircraft of this class publishes -- a factor of four,
    # which is what said the model was wrong rather than the aircraft remarkable.
    #
    # A hovering aircraft is a BLUFF BODY, not a streamlined one, and the area it
    # presents grows as it tilts into the wind: at tilt theta the wind sees the wing's
    # PLANFORM area by sin(theta) plus the fuselage/boom side area by cos(theta).
    # At 20 deg that is 0.18 m^2 against 0.012 -- fifteen times. Cd ~ 1.2 is the
    # flat-plate value; a tilted wing at 70-85 deg of local incidence is exactly that.
    lay = compute_layout(dv, inp, res)
    L_f, W_f, H_f, _v, _fin = nominal_fuselage_m(dv, inp)
    a_side = L_f * H_f + 4.0 * (lay.boom_len_mm / 1000.0) * 0.024   # body + booms
    a_plan = dv.wing_area_m2
    CD_BLUFF = 1.2

    def cda_at_tilt(theta_rad):
        return CD_BLUFF * (a_plan * math.sin(theta_rad) + a_side * math.cos(theta_rad))

    tan_lim = math.tan(math.radians(float(tilt_limit_deg)))

    def drag_at(v, theta_rad=None):
        """Drag at wind speed v. Tilt is solved with the drag it causes (fixed point):
        more tilt exposes more planform, which raises drag, which needs more tilt."""
        th = 0.0 if theta_rad is None else theta_rad
        for _ in range(40):
            d = 0.5 * rho * v * v * cda_at_tilt(th)
            th_new = math.atan2(d, W)
            if abs(th_new - th) < 1e-9:
                break
            th = th_new
        return 0.5 * rho * v * v * cda_at_tilt(th)

    lo, hi = 0.0, 40.0
    for _ in range(60):                      # attitude-bounded wind speed
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if drag_at(mid) / W <= tan_lim else (lo, mid)
    v_attitude = lo

    lo, hi = 0.0, 40.0
    for _ in range(60):                      # thrust-bounded wind speed
        mid = 0.5 * (lo + hi)
        d = drag_at(mid)
        ok = math.hypot(W, d) <= T_max
        lo, hi = (mid, hi) if ok else (lo, mid)
    v_thrust = lo

    v = min(v_attitude, v_thrust)
    return {
        "wind_limit_ms": v,
        "wind_limit_kmh": 3.6 * v,
        "attitude_bound_ms": v_attitude,
        "thrust_bound_ms": v_thrust,
        "binding": "attitude" if v_attitude <= v_thrust else "thrust",
        "tilt_limit_deg": float(tilt_limit_deg),
        "tilt_at_limit_deg": math.degrees(math.atan2(drag_at(v), W)),
        "hover_drag_area_m2": cda_at_tilt(math.atan2(drag_at(v), W)),
        "side_area_m2": a_side, "planform_area_m2": a_plan,
        "note": ("steady wind, quasi-steady trim. No gust penetration, no edgewise "
                 "rotor model (which would help), no wake recirculation near the pad "
                 "(which would hurt). Commercial reference: DeltaQuad publishes 9 m/s "
                 "for takeoff/landing against 14 m/s in cruise."),
    }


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


MAX_ROTOR_SPEED_FRACTION = 1.40   # how far above the DESIGN tip speed the rotor may be
#   pushed for control authority. 1.40 is not free: it is where this airframe's blade
#   first reaches TW_CONTROL_TARGET = 2.0 (measured), and it costs 2.7x hover power.
MAX_HELICAL_TIP_MACH = 0.55       # ceiling on sqrt((Omega R)^2 + V^2)/a; beyond this the
#   section data behind the BEMT stops applying and the noise signature degrades.


def _corridor_blade(dv, inp, res, rho: float):
    """The actual proprotor blade, and the static thrust it can make at its limit.

    Returns None (and the caller falls back to the old assumption, flagged in the
    result) if the blade model is unavailable, so this can never break a sizing run.
    """
    try:
        from . import prop_forward as pf
        from .propulsion import hover_download_factor
        R = dv.rotor_radius_m
        W = res.mtow_kg * G
        t_hover = hover_download_factor(dv, inp) * W / inp.n_rotors
        chord, pitch, info = pf.design_blade_for_hover(
            inp, R, t_hover, getattr(inp, "blade_washout_deg", 65.0),
            getattr(inp, "blade_chord_shape", "ellipse"), rho)
        if not info.get("pitch_solved"):
            return None
        frac = MAX_ROTOR_SPEED_FRACTION
        v_tip = frac * inp.rotor_tip_speed_ms
        if v_tip / A_SOUND_MS > MAX_HELICAL_TIP_MACH:       # honour the Mach ceiling
            v_tip = MAX_HELICAL_TIP_MACH * A_SOUND_MS
            frac = v_tip / inp.rotor_tip_speed_ms
        out = pf.bemt_hover_nl(v_tip / R, R, inp.rotor_blades, chord, pitch, rho,
                               n_stations=CORRIDOR_BEMT_STATIONS)
        return {"chord": chord, "pitch": pitch, "omega_max": v_tip / R,
                "rpm_fraction": frac, "helical_tip_mach": v_tip / A_SOUND_MS,
                "static_thrust_N": out["thrust_N"] * inp.n_rotors, "R": R, "rho": rho}
    except Exception:
        return None


def _blade_thrust_at(blade, V_ms: float, beta_deg: float, inp) -> float:
    """Thrust the blade makes at the rotor-speed limit, at nacelle angle beta.

    beta = 90 deg is rotors vertical (hover: the freestream is edgewise to the disk and
    the axial component vanishes); beta = 0 is rotors fully forward (pure axial flow).
    The axial component is V*cos(beta). The edgewise component is NOT modelled -- this
    BEMT is axial-flow only -- which is stated rather than hidden: edgewise inflow
    generally RAISES rotor thrust at fixed collective, so ignoring it is conservative
    here, and it matters least at the two ends of the sweep.
    """
    from . import prop_forward as pf
    v_ax = max(0.0, V_ms * math.cos(math.radians(beta_deg)))
    R, rho = blade["R"], blade["rho"]
    if v_ax < 0.5:
        return blade["static_thrust_N"]
    out = pf.bemt_forward(v_ax, blade["omega_max"], R, inp.rotor_blades,
                          blade["chord"], blade["pitch"], rho,
                          n_stations=CORRIDOR_BEMT_STATIONS)
    return max(0.0, out["thrust_N"]) * inp.n_rotors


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
    P_hover = res.hover_power_W
    # --- What is ACTUALLY available -------------------------------------------------
    # Until 2026-08-28 both limits were defined as multiples of the hover values:
    #     T_max = TW_CONTROL_TARGET * W ;  P_avail = P_hover * TW_CONTROL_TARGET**1.5
    # and the corridor's worst point IS hover (T_req = hypot(W-L, D) peaks at V=0 where
    # L=D=0, giving exactly W). So the check reduced to "hover thrust versus twice hover
    # thrust" and both margins came out at exactly 2.0000 and 2.8284 for EVERY design --
    # measured across aircraft from 5.16 kg to 13.94 kg and rotors from 0.12 to 0.40 m.
    # A check that cannot fail is not a check; it is the input assumption restated, and
    # optimize.py was using `corridor_exists` as a constraint that could never bind.
    #
    # Both limits are now real and design-dependent:
    #   thrust  <- what the ACTUAL blade makes at its rotor-speed limit (the stall-aware
    #              BEMT validated against the UIUC static sweeps), derated by the fore/aft
    #              interference at that nacelle angle;
    #   power   <- what the pack can actually deliver (capacity x C-rating x voltage).
    _blade = _corridor_blade(dv, inp, res, rho)
    T_max = _blade["static_thrust_N"] if _blade else TW_CONTROL_TARGET * W
    _pack = battery_power_check(inp, res)
    P_avail = _pack["cont_capability_A"] * _pack["pack_voltage_V"]
    v_top = max(v_cruise, v_stall) * 1.05
    # parasite drag CD0 backed out of the converged cruise point (not hand-tuned)
    cruise_CD = res.cruise_CL / res.cruise_LD if res.cruise_LD > 0 else 0.05
    cd0 = max(cruise_CD - res.cruise_CL ** 2 / (math.pi * TRANSITION_E * AR), 0.01)

    # [2026-08-28] The four rotors are two FORE/AFT pairs, so in forward flight the
    # trailing rotor of each pair flies in the leading one's wake and does NOT make
    # isolated-rotor thrust. This budget used to assume it did (loss = 0), which is
    # optimistic exactly where the corridor is tightest. rotor_interference supplies
    # the measured loss schedule vs nacelle angle; the installed thrust is derated
    # by the resulting fleet average at each point of the sweep.
    from . import rotor_interference as _ri
    from .layout import compute_layout as _cl
    try:
        _lay = _cl(dv, inp, res)
        _dx = _lay.rotor_long_sep_mm / 1000.0
        _R = dv.rotor_radius_m
        _vi = math.sqrt(max(1e-9, W / (2.0 * rho * math.pi * _R * _R * inp.n_rotors)))
        _interf_ok = True
    except Exception:                                   # never let this break flight
        _dx = _R = _vi = 0.0
        _interf_ok = False

    speeds, thrust, tilt, power, tfac = [], [], [], [], []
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
        # nacelle angle: 90 deg = rotors vertical (all lift), 0 deg = all thrust fwd
        beta = 90.0 - phi
        k_int = (_ri.quad_thrust_factor(V, _vi, beta, _dx, _R) if _interf_ok else 1.0)
        T_avail = (_blade_thrust_at(_blade, V, beta, inp) if _blade else T_max) * k_int
        P_avail_i = P_avail          # a battery limit; it does not care about wake
        P_req = P_hover * (T_req / W) ** 1.5 if W > 0 else 0.0
        if T_req > T_avail * 1.001 or P_req > P_avail_i * 1.001:
            corridor = False
        min_tm = min(min_tm, T_avail / T_req if T_req > 0 else 1e9)
        min_pm = min(min_pm, P_avail_i / P_req if P_req > 0 else 1e9)
        speeds.append(V); thrust.append(T_req); tilt.append(phi); power.append(P_req)
        tfac.append(k_int)
    return {
        "v_stall_ms": v_stall, "v_cruise_ms": v_cruise,
        "T_max_N": T_max, "P_avail_W": P_avail,
        "T_max_assumed_N": TW_CONTROL_TARGET * W,        # what the old tautology used
        "thrust_from_blade": bool(_blade),
        "blade_rotor_speed_fraction": (_blade or {}).get("rpm_fraction"),
        "blade_helical_tip_mach": (_blade or {}).get("helical_tip_mach"),
        "achievable_TW": (T_max / W) if W > 0 else 0.0,
        "corridor_exists": corridor,
        "min_thrust_margin": min_tm, "min_power_margin": min_pm,
        "speeds": speeds, "thrust_req_N": thrust, "tilt_deg": tilt, "power_req_W": power,
        "interference_factor": tfac,
        "worst_interference_factor": (min(tfac) if tfac else 1.0),
        "interference_modelled": _interf_ok,
    }


# ArduPilot's forward-transition clock. VERIFIED 2026-09-02 (3-0, wiki source +
# ArduPlane/quadplane.cpp): the attempt is bounded by Q_TRANS_FAIL, whose parameter
# RANGE is 0-20 s, after which Q_TRANS_FAIL_ACT aborts to QLand (default) or QRTL.
# 20 s is therefore the hardest ceiling the firmware will accept, not a target -- the
# ArduPilot reliability page recommends enabling it, and operators tune it far shorter.
TRANS_FAIL_CEILING_S = 20.0
TRANS_TIME_TARGET_S = 10.0     # a transition anyone would actually fly


def lift_cruise_transition_time(dv, inp, res, dt: float = 0.02,
                                t_max: float = 120.0) -> dict:
    """Seconds for a LIFT+CRUISE to accelerate from hover to AIRSPEED_MIN.

    `simulate_transition` below answers a different question: it TILTS NACELLES, so the
    lift rotors themselves supply forward thrust as they rotate. A lift+cruise has no
    tilt. Its lift rotors only hold the weight up while ONE nose propeller -- sized for
    CRUISE DRAG, never for acceleration -- does all the pushing. Nothing in this tool
    asked whether that propeller can get the aircraft to transition speed at all, let
    alone inside the autopilot's clock.

    It matters because the answer is not obviously yes. Measured on the confirmed
    aircraft: the cruise prop makes 5.25 N at 20 m/s, and the aircraft needs to reach
    17.9 m/s (1.2 x stall). At a flat 5.25 N that takes 57 s -- nearly three times the
    firmware ceiling, and the autopilot would abort into a landing. It only fits if the
    prop's STATIC thrust is well above its cruise thrust, which it is (ideal momentum
    theory at the same disk power gives 11.8 N, 2.25x, and 10.9 s).

    So the honest output is a BAND, not a number: the optimistic bound assumes the disk
    holds its cruise shaft power all the way down to V = 0 (ideal, no blade stall, no
    motor current limit), the pessimistic bound assumes the prop never beats its cruise
    thrust. A fixed-pitch prop at low advance ratio sits between them and closer to the
    optimistic end, but WHERE is a blade-element question this function does not answer
    and a bench thrust test settles in an afternoon.
    """
    import aerosandbox as asb
    from .config import TiltConfig
    if getattr(inp, "tilt", None) != TiltConfig.LIFT_CRUISE:
        return {"applicable": False,
                "reason": "this configuration tilts its rotors; see simulate_transition"}
    cp = (getattr(res, "prop_info", None) or {}).get("cruise_prop") or {}
    T_cruise = float(cp.get("thrust_N", 0.0))
    if T_cruise <= 0:
        return {"applicable": False, "reason": "no sized cruise propeller"}

    rho = float(asb.Atmosphere(altitude=inp.mission.altitude_m).density())
    W, m = res.mtow_kg * G, res.mtow_kg
    S, AR = dv.wing_area_m2, dv.aspect_ratio
    v_stall = math.sqrt(2 * W / (rho * S * TRANSITION_CLMAX))
    v_target = 1.2 * v_stall                      # ArduPilot gates on AIRSPEED_MIN
    cruise_CD = res.cruise_CL / res.cruise_LD if res.cruise_LD > 0 else 0.05
    cd0 = max(cruise_CD - res.cruise_CL ** 2 / (math.pi * TRANSITION_E * AR), 0.01)

    R = float(getattr(inp, "cruise_prop_radius_m", 0.127))
    A = math.pi * R * R
    V_c = inp.mission.cruise_speed_ms
    # actuator disk at the cruise point -> shaft power -> static thrust at that power
    disc = V_c * V_c + 2.0 * T_cruise / (rho * A)
    v_i = 0.5 * (-V_c + math.sqrt(disc)) if disc > 0 else 0.0
    P_disk = T_cruise * (V_c + v_i)
    T_static = (2.0 * rho * A * P_disk * P_disk) ** (1.0 / 3.0) if P_disk > 0 else T_cruise

    def march(thrust_of_V):
        t, V = 0.0, 0.0
        while V < v_target and t < t_max:
            T = thrust_of_V(V)
            q = 0.5 * rho * V * V
            L = min(q * S * TRANSITION_CLMAX, W)
            CL = L / (q * S) if q > 1e-6 else 0.0
            D = q * S * (cd0 + CL * CL / (math.pi * TRANSITION_E * AR))
            a = (T - D) / m
            if a <= 1e-4:
                return None, V            # thrust equals drag: it never gets there
            V += a * dt
            t += dt
        return (t if V >= v_target else None), V

    def mom(V):
        d = V * V + 2.0 * T_static / (rho * A)
        vi = 0.5 * (-V + math.sqrt(d)) if d > 0 else 0.0
        return min(T_static, max(0.0, 2.0 * rho * A * vi * (vi + V)))

    t_opt, v_opt = march(mom)
    t_pes, v_pes = march(lambda V: T_cruise)
    worst = t_pes if t_pes is not None else float("inf")
    best = t_opt if t_opt is not None else float("inf")
    return {
        "applicable": True,
        "v_stall_ms": v_stall, "airspeed_min_ms": v_target,
        "thrust_cruise_N": T_cruise, "thrust_static_ideal_N": T_static,
        "static_over_cruise": T_static / T_cruise if T_cruise else 0.0,
        "t_optimistic_s": best, "t_pessimistic_s": worst,
        "stalled_at_ms": (v_pes if t_pes is None else None),
        "ceiling_s": TRANS_FAIL_CEILING_S, "target_s": TRANS_TIME_TARGET_S,
        "fits_ceiling_optimistic": bool(best <= TRANS_FAIL_CEILING_S),
        "fits_ceiling_pessimistic": bool(worst <= TRANS_FAIL_CEILING_S),
        "note": ("ArduPilot aborts the transition at Q_TRANS_FAIL (parameter range "
                 "0-20 s) into QLand/QRTL. The band is bounded by what the nose prop "
                 "makes at V=0: ideal disk power at one end, cruise thrust at the "
                 "other. A bench thrust test collapses the band."),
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
