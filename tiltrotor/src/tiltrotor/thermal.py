"""Lumped-parameter (0-D) thermal model for the motor / ESC / battery in hover.

WHY THIS MATTERS
----------------
In hover a VTOL draws its largest sustained current: each motor turns ~230 W of
electrical power into thrust at ~85% efficiency, so ~15% (tens of watts) becomes
heat in a can the size of a shot glass. The battery pushes ~40 A through its
internal resistance (I^2*R). The steady-state temperature these reach — not the
stored energy — is what most often caps hover endurance: motor magnets
de-magnetise near ~120 C and a LiPo is unsafe past ~60 C. This module estimates
the steady-state temperature rise and, using each part's thermal mass, the TIME
to reach a limit, and flags the hover thermal limit.

MODEL SCOPE (honest)
--------------------
This is a lumped-capacitance 0-D model: each component is one isothermal node at
a single temperature, cooled by convection off an estimated exposed area,
    steady-state:  dT = P_loss / (h * A)              (heat in = heat out)
    transient:     T(t) = T_amb + dT_ss*(1 - e^(-t/tau)),  tau = m*cp/(h*A)
It is NOT a 3-D thermal FEM and ignores internal conduction gradients,
radiation, cell-to-cell spreading and the airframe heat path. It is deliberately
CONSERVATIVE (worst-case steady state, natural convection where forced flow is
uncertain), so it is a screening / go-no-go tool, not a qualification analysis.

All electrical and propulsion numbers are REUSED from the rest of the tool
(res.hover_power_W, flight.battery_power_check, propulsion.ETA_MOTOR) so this
stays consistent with the sizing loop rather than reinventing currents.
"""
from __future__ import annotations

import math

import numpy as np

from . import propulsion

# --- Ambient / air properties (ISA-ish sea-level air; used for forced convection) ---
T_AMBIENT_C = 25.0          # assumed ambient (warm day). ISA-15C would be cooler => this is conservative.
_AIR_K = 0.026              # air thermal conductivity        [W/m.K]
_AIR_NU = 1.6e-5            # air kinematic viscosity          [m^2/s]
_AIR_PR = 0.71             # air Prandtl number

# --- Convection coefficients [W/m^2.K] ------------------------------------------------
H_NATURAL = 7.0             # natural convection off a warm body in still air (5-10 typical)
H_FORCED_MIN = 15.0         # floor for prop-wash forced convection on the motor
H_FORCED_MAX = 60.0         # cap (Hilpert can run high; keep in the physically-stated band)

# --- Motor assumptions ----------------------------------------------------------------
R_MOTOR_OHM = 0.10          # ASSUMPTION: per-motor winding (phase) resistance, small-UAV BLDC (0.05-0.2 ohm)
MOTOR_MASS_FRAC = 0.55      # motor is ~55% of the motor+ESC+prop group mass (propulsion.rotor_mass_kg)
MOTOR_DENSITY = 3500.0      # effective can density (copper+steel+magnet+air) [kg/m^3]
CP_MOTOR = 450.0            # specific heat, copper/steel dominated              [J/kg.K]
MOTOR_LIMIT_C = 120.0       # magnet Curie / insulation derating onset

# --- ESC assumptions ------------------------------------------------------------------
R_DS_ON_OHM = 0.005         # ASSUMPTION: effective MOSFET on-resistance (several FETs in parallel) [ohm]
ESC_SWITCHING_FRAC = 0.5    # switching loss ~ 0.5x conduction loss (rough, gate/deadtime dependent)
ESC_MASS_FRAC = 0.10        # ESC is ~10% of the motor+ESC+prop group mass
ESC_DENSITY = 1500.0        # board + heatshrink effective density               [kg/m^3]
CP_ESC = 800.0             # FR4 / potting / aluminium mix                      [J/kg.K]
ESC_LIMIT_C = 100.0         # FET junction-derated case limit

# --- Battery assumptions --------------------------------------------------------------
R_CELL_OHM = 0.005          # ASSUMPTION: per-cell internal resistance, a few mOhm LiPo
CELL_CAPACITY_AH = 3.0      # nominal single-cell capacity, to infer parallel count from pack Ah
from .weights import BATTERY_PACK_DENSITY_KG_M3
BATTERY_DENSITY = BATTERY_PACK_DENSITY_KG_M3   # single source in weights.py; was 1800
#                           here and 1900 in layout, and this one was derived from a
#                           250 Wh/kg pack the tool never sizes.
CP_BATTERY = 1000.0         # LiPo cell specific heat                            [J/kg.K]
BATTERY_LIMIT_C = 60.0      # safe upper cell temperature (LiPo)

# Shape factor mapping a component volume to an exposed surface area. A cube of
# volume V has area 6*V^(2/3); real bricks/cans are a bit more, but 6.0 is a
# clean, slightly-low (conservative -> less cooling area) convex-body estimate.
_AREA_SHAPE_K = 6.0


def _surface_area_m2(mass_kg: float, density_kg_m3: float) -> float:
    """Exposed convective area from mass via volume^(2/3) cube-equivalent scaling."""
    volume = mass_kg / density_kg_m3
    return _AREA_SHAPE_K * volume ** (2.0 / 3.0)


def _forced_h_cylinder(velocity_ms: float, diameter_m: float) -> float:
    """Forced-convection coefficient for prop-wash over the motor can (crossflow cylinder).

    Hilpert correlation Nu = C*Re^m*Pr^(1/3) (Incropera, *Fundamentals of Heat and
    Mass Transfer*): for Re 4e3-4e4, C=0.193, m=0.618. h = Nu*k/D. Clamped to the
    stated forced-convection band so a wild Re can't produce an unphysical h.
    """
    re = velocity_ms * diameter_m / _AIR_NU
    nu = 0.193 * re ** 0.618 * _AIR_PR ** (1.0 / 3.0)
    h = nu * _AIR_K / diameter_m
    return float(min(max(h, H_FORCED_MIN), H_FORCED_MAX))


def _time_to_limit_min(dt_ss_C: float, margin_from_ambient_C: float,
                       tau_s: float) -> float:
    """Minutes for a first-order body to heat from ambient to its limit.

    T(t)=T_amb+dT_ss*(1-e^(-t/tau)); solve for the t where the rise equals
    (limit-ambient). Returns +inf if the steady state never reaches the limit.
    """
    if dt_ss_C <= margin_from_ambient_C:          # steady state stays under the limit
        return float("inf")
    ratio = 1.0 - margin_from_ambient_C / dt_ss_C
    return float(-tau_s * math.log(ratio) / 60.0)


def thermal_analysis(dv, inp, res) -> dict:
    """Steady-state + transient hover thermal check for motor, ESC and battery.

    Returns per-component steady temperatures and margins, the limiting
    component, the `hover_thermal_limit_min` (minutes of continuous hover before
    the first component reaches its limit, or +inf if steady-state safe) and a
    `thermal_ok` bool (safe for the mission's required hover time).
    """
    from .flight import battery_power_check

    n = inp.n_rotors
    bp = battery_power_check(inp, res)
    v_pack = float(bp["pack_voltage_V"])
    i_pack_hover = float(bp["hover_current_A"])            # sustained pack current in hover
    cap_Ah = float(bp["capacity_Ah"])
    i_motor = i_pack_hover / n                             # sustained per-motor current
    p_elec_motor = res.hover_power_W / n                   # electrical W per motor

    # Air density for the prop-wash induced velocity (altitude-consistent if available).
    try:
        from . import aero
        rho = float(aero._atmosphere(inp.mission.altitude_m).density())
    except Exception:
        rho = 1.225

    # ---------------- MOTOR ----------------
    # ETA_MOTOR is the TOTAL motor efficiency, so the total heat is (1-eta)*P_elec —
    # this ALREADY includes copper. Modelling copper as an extra I^2*R on top would
    # double-count it. So take the total from eta, and split copper out for reporting
    # (iron/mechanical = the remainder). If the explicit copper estimate exceeds the
    # eta-implied total, use it as the floor (the resistance estimate then dominates).
    # Prefer the SIZED motor over the two assumptions this used to rest on. The sizing
    # chain (motor.py, Aerospace 11(8) 649) gives the figure of merit km directly from
    # geometry, and km = kt/sqrt(Rm) makes the copper loss exactly M^2/km^2 — so neither
    # a guessed winding resistance (R_MOTOR_OHM was an outright ASSUMPTION at 0.10 ohm,
    # against a stated 0.05-0.2 spread) nor a flat efficiency is needed. Both fall back
    # if no sized motor is available.
    _sized = None
    try:
        _sized = (res.prop_info or {}).get("motor")
    except Exception:
        _sized = None
    if _sized and _sized.get("ok"):
        eta_motor = _sized["efficiency"]
        p_copper = _sized["loss_joule_W"]
        r_motor_used = None            # not used: copper comes from km, not from I^2 R
    else:
        eta_motor = propulsion.ETA_MOTOR
        p_copper = i_motor ** 2 * R_MOTOR_OHM
        r_motor_used = R_MOTOR_OHM
    p_loss_motor = max((1.0 - eta_motor) * p_elec_motor, p_copper)
    p_iron = p_loss_motor - p_copper

    # Per-rotor motor+ESC+prop. Take the PEAK TORQUE the sizing loop already solved for
    # this blade when it is available: motor mass follows torque, and the fallback
    # disk-area law is 2-3x light, which would give this model a motor with far too
    # little thermal mass and cooling area — it would then report an overheat that is an
    # artifact of the mass model rather than a property of the aircraft.
    # Prefer the motor the sizing loop actually SIZED (motor.size_motor, measured
    # regressions). Falling back to the peak-torque shear-stress law here would put a
    # different motor in this model than the one the aircraft was weighed with — the
    # BOM once missed MTOW by 0.84 kg for exactly that reason.
    _q = _grp = None
    try:
        _pi = res.prop_info or {}
        _grp = (_pi.get("motor") or {}).get("group_mass_kg")
        _q = _pi.get("peak_torque_Nm")
    except Exception:
        _q = _grp = None
    group_kg = propulsion.rotor_mass_kg(dv.rotor_radius_m, n, _q, group_mass_kg=_grp) / n
    m_motor = MOTOR_MASS_FRAC * group_kg
    a_motor = _surface_area_m2(m_motor, MOTOR_DENSITY)
    # Equivalent can diameter from the same volume (cylinder h=0.6*d) -> characteristic length.
    vol_motor = m_motor / MOTOR_DENSITY
    d_motor = (vol_motor / (0.471)) ** (1.0 / 3.0)         # V = 0.471*d^3 for h=0.6d cylinder
    # Prop-wash: momentum-theory induced velocity over the motor sitting under the disk.
    disk_area = math.pi * dv.rotor_radius_m ** 2
    thrust_per_rotor = res.mtow_kg * 9.81 / n
    v_induced = math.sqrt(max(thrust_per_rotor, 0.0) / (2.0 * rho * disk_area))
    h_motor = _forced_h_cylinder(v_induced, d_motor)       # motor IS cooled by its own wake in hover
    dt_motor = p_loss_motor / (h_motor * a_motor)
    tau_motor = m_motor * CP_MOTOR / (h_motor * a_motor)

    # ---------------- ESC ----------------
    # One ESC per motor: conduction (I^2*Rds_on) + a rough switching term. ESCs are
    # usually tucked on the boom/fuselage with modest airflow -> natural convection (conservative).
    p_esc = i_motor ** 2 * R_DS_ON_OHM * (1.0 + ESC_SWITCHING_FRAC)
    m_esc = ESC_MASS_FRAC * group_kg
    a_esc = _surface_area_m2(m_esc, ESC_DENSITY)
    dt_esc = p_esc / (H_NATURAL * a_esc)
    tau_esc = m_esc * CP_ESC / (H_NATURAL * a_esc)

    # ---------------- BATTERY ----------------
    # Ohmic heating of the whole pack: I_pack^2 * R_pack, R_pack = R_cell*S/P.
    # Parallel count P inferred from pack capacity / single-cell capacity.
    s_cells = inp.battery_cells_S
    p_parallel = max(1.0, cap_Ah / CELL_CAPACITY_AH)
    r_pack = R_CELL_OHM * s_cells / p_parallel
    p_batt = i_pack_hover ** 2 * r_pack
    m_batt = res.battery_kg
    a_batt = _surface_area_m2(m_batt, BATTERY_DENSITY)
    dt_batt = p_batt / (H_NATURAL * a_batt)               # buried in fuselage -> natural convection
    tau_batt = m_batt * CP_BATTERY / (H_NATURAL * a_batt)

    # ---------------- assemble per-component results ----------------
    def _row(p_loss, dt, tau, limit, h, area):
        t_steady = T_AMBIENT_C + dt
        margin_ambient = limit - T_AMBIENT_C
        return {
            "P_loss_W": float(p_loss),
            "h_W_m2K": float(h),
            "area_m2": float(area),
            "dT_C": float(dt),
            "T_steady_C": float(t_steady),
            "limit_C": float(limit),
            "margin_C": float(limit - t_steady),          # +ve = below limit at steady state
            "exceeds_limit": bool(t_steady > limit),
            "tau_min": float(tau / 60.0),
            "time_to_limit_min": _time_to_limit_min(dt, margin_ambient, tau),
        }

    comps = {
        "motor": _row(p_loss_motor, dt_motor, tau_motor, MOTOR_LIMIT_C, h_motor, a_motor),
        "esc": _row(p_esc, dt_esc, tau_esc, ESC_LIMIT_C, H_NATURAL, a_esc),
        "battery": _row(p_batt, dt_batt, tau_batt, BATTERY_LIMIT_C, H_NATURAL, a_batt),
    }
    comps["motor"]["P_copper_W"] = float(p_copper)
    comps["motor"]["P_iron_W"] = float(p_iron)
    comps["battery"]["R_pack_ohm"] = float(r_pack)
    comps["battery"]["cells_parallel_est"] = float(p_parallel)

    # Limiting component = the first to reach its limit in a sustained hover. If none
    # exceed steady-state, the limiter is just the smallest-margin part (all safe).
    steady_state_safe = all(not c["exceeds_limit"] for c in comps.values())
    if steady_state_safe:
        limiting = min(comps, key=lambda k: comps[k]["margin_C"])
        hover_thermal_limit_min = float("inf")
    else:
        # among components that will exceed, the soonest one governs
        exceeding = {k: v for k, v in comps.items() if v["exceeds_limit"]}
        limiting = min(exceeding, key=lambda k: exceeding[k]["time_to_limit_min"])
        hover_thermal_limit_min = comps[limiting]["time_to_limit_min"]

    mission_hover_min = inp.mission.hover_time_min
    # OK if steady-state is safe, OR the transient limit is not reached within the
    # required hover budget (short VTOL bursts are survived on thermal mass alone).
    thermal_ok = bool(steady_state_safe or hover_thermal_limit_min >= mission_hover_min)

    return {
        "ambient_C": T_AMBIENT_C,
        "components": comps,
        "limiting_component": limiting,
        "limiting_T_steady_C": comps[limiting]["T_steady_C"],
        "steady_state_safe": bool(steady_state_safe),
        "hover_thermal_limit_min": hover_thermal_limit_min,
        "hover_thermal_limit_desc": ("steady-state safe" if steady_state_safe
                                     else f"{hover_thermal_limit_min:.1f} min ({limiting})"),
        "mission_hover_min": float(mission_hover_min),
        "thermal_ok": thermal_ok,
        "assumptions": {
            "R_motor_ohm": r_motor_used, "eta_motor": eta_motor,
            "copper_loss_source": ("sized motor km (M^2/km^2)" if r_motor_used is None
                                   else "assumed winding resistance"),
            "R_cell_ohm": R_CELL_OHM, "R_ds_on_ohm": R_DS_ON_OHM,
            "h_natural_W_m2K": H_NATURAL, "h_motor_forced_W_m2K": float(h_motor),
            "T_ambient_C": T_AMBIENT_C,
            "limits_C": {"motor": MOTOR_LIMIT_C, "esc": ESC_LIMIT_C, "battery": BATTERY_LIMIT_C},
        },
        "note": ("lumped 0-D thermal model (single-node/component), natural+prop-wash "
                 "convection only; no 3-D conduction/radiation. Conservative screening tool."),
    }
