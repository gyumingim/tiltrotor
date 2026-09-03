"""Full-design evaluation: hover + cruise, weight closure, feasibility.

`evaluate` is the single entry point the optimizer calls. It:
  1. builds the airplane,
  2. iterates MTOW to convergence (battery mass <-> power <-> weight loop),
  3. sizes the battery to *meet* the target endurance, so the design's cost
     shows up as weight rather than as shortfall,
  4. returns metrics + a feasibility flag.

Tilt config enters cruise drag: FRONT2 leaves the rear rotors stopped, adding
parasite drag; ALL4 has none stopped. Hover applies a download penalty because
the rotor wake presses on the wing in a tiltrotor.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from . import aero, propulsion, weights
from .config import DesignInputs, DesignVars, TiltConfig
from .config import OSWALD_E as _OSWALD_E
from .geometry import build_airplane

G = 9.81
STOPPED_BLADE_CD = 0.15              # feathered/folded blade drag coeff (drag = Cd*sigma*A_disk)
TAIL_CF = 0.010                      # skin-friction coeff for tail wetted-area drag
MIN_CLIMB_HEIGHT_M = 50.0            # climb at least to a safe altitude
CRUISE_BEMT_STATIONS = 24            # blade stations for the cruise BEMT on the sizing
#                                      path. 24 vs 40 moves eta by 0.0005 -- two orders
#                                      below the model's validated 0.052 MAE -- and the
#                                      optimizer calls this thousands of times.
ETA_OUTER_TOL = 0.003                # cruise-efficiency outer-loop convergence


@dataclass
class Result:
    feasible: bool
    mtow_kg: float
    hover_power_W: float
    cruise_power_W: float
    cruise_LD: float
    battery_kg: float
    cruise_CL: float
    static_margin: float = 0.0   # 0 = no tail (neutral, FC-stabilized)
    transition_power_W: float = 0.0
    climb_power_W: float = 0.0
    cruise_prop_eta: float = 0.0     # 0 = the flat ETA_PROP_CRUISE was used
    prop_info: dict = field(default_factory=dict)
    reason: str = ""


def _n_stopped_rotors(inp: DesignInputs) -> int:
    if inp.tilt == TiltConfig.ALL4:
        return 0
    if inp.tilt == TiltConfig.LIFT_CRUISE:
        return inp.n_rotors            # every lift rotor stops; the nose prop cruises
    # FRONT2: the two front rotors tilt, the rest stop in cruise.
    return max(0, inp.n_rotors - 2)


FUS_SKIN_CF = 0.0045   # turbulent skin-friction coefficient (small-UAV Re)


def _fuselage_form_drag_CDA(inp: DesignInputs) -> float:
    """Streamlined-fuselage drag area from fineness ratio (no CFD).

    Sizes a pod from payload volume, then uses the Raymer form factor
    FF = 1 + 60/f^3 + f/400 (f = length/diameter) and wetted-area skin friction:
        CDA = Cf * FF * S_wet.
    This rewards slender (streamlined) bodies — the reason a real optimizer
    tapers the fuselage instead of leaving a box.
    """
    from .layout import (AVIONICS_VOLUME_M3, PACKING_MARGIN, PAYLOAD_DENSITY,
                         fuselage_dims_m)
    v_pay = 0.0 if inp.mission.payload_external else inp.mission.payload_kg / PAYLOAD_DENSITY
    v = (v_pay + 5e-4 + AVIONICS_VOLUME_M3) * PACKING_MARGIN
    L, W, H = fuselage_dims_m(v)                    # shared volume->box sizing
    d_eq = 0.5 * (W + H)                       # equivalent diameter
    f = L / d_eq                               # fineness ratio
    FF = 1 + 60 / f ** 3 + f / 400             # Raymer form factor
    s_wet = math.pi * d_eq * L * 0.7           # streamlined-body wetted area
    return FUS_SKIN_CF * FF * s_wet


SLUNG_PAYLOAD_CD = 0.9        # bluff hanging body (box/pod); fair it to lower this


def _slung_payload_CDA(inp: DesignInputs) -> float:
    """Drag area of an externally slung payload (0 if carried inside).

    The mass gives a volume (payload density); a compact body's frontal area is
    ~volume^(2/3); a hanging bluff body has Cd~0.9. This is an ESTIMATE that scales
    with payload size — refine with the real payload's frontal area if known. It is
    large (often ~the whole airframe's parasitic drag), which is the real penalty of
    carrying a load in the airstream instead of inside a streamlined pod."""
    if not inp.mission.payload_external:
        return 0.0
    from .layout import PAYLOAD_DENSITY
    vol = inp.mission.payload_kg / PAYLOAD_DENSITY
    frontal_area = vol ** (2 / 3)
    return SLUNG_PAYLOAD_CD * frontal_area


def _component_CDA(dv: DesignVars, inp: DesignInputs) -> float:
    """Booms, nacelles, hubs and junction interference — see parasite_drag.py.

    The booms were already being charged for MASS from the same rotor spacing; only
    their drag was missing. Nacelles, hubs and junction interference were absent
    outright."""
    # Read the field, do not re-default it. `getattr(inp, "model_component_drag", False)`
    # stood here while the dataclass default is True, so the two disagreed about what an
    # unspecified input means and this file was the one that said "no component drag".
    if not inp.model_component_drag:
        return 0.0

    # No `except Exception: return 0.0` here, on purpose. Swallowing a failure and
    # returning ZERO drag does not fail safe -- it fails FLATTERING: the design that
    # broke the build-up comes back as the one with no boom, nacelle, hub or junction
    # drag at all, and the optimiser is actively drawn to it. A modelling error must
    # never be an advantage.
    #
    # Removing the guard is safe by measurement, not by hope: `parasite_drag.buildup`
    # was exercised over the FULL optimiser bound box on 2026-08-28 -- a 5x5x5x3x3 grid
    # plus 400 random draws across four aerofoils, 1525 designs -- with zero exceptions
    # and zero non-positive areas. `test_component_drag_never_silently_returns_zero`
    # keeps that true.
    from . import parasite_drag
    from .layout import (AVIONICS_VOLUME_M3, PACKING_MARGIN, PAYLOAD_DENSITY,
                         fuselage_dims_m)
    v_pay = 0.0 if inp.mission.payload_external else inp.mission.payload_kg / PAYLOAD_DENSITY
    _, fus_w, _ = fuselage_dims_m((v_pay + 5e-4 + AVIONICS_VOLUME_M3) * PACKING_MARGIN)
    comp = parasite_drag.buildup(dv, inp, inp.mission.cruise_speed_ms, fus_w,
                                 hub_faired=inp.hub_faired)
    return comp["total_CDA"]


def _cruise_extra_CDA(dv: DesignVars, inp: DesignInputs) -> float:
    # stopped-rotor drag from blade-area theory: CDA = Cd * solidity * disk area
    n_stopped = _n_stopped_rotors(inp)
    disk = math.pi * dv.rotor_radius_m ** 2
    _cd_stop = getattr(inp, "stopped_blade_cd", None) or STOPPED_BLADE_CD
    stopped = n_stopped * _cd_stop * inp.rotor_solidity * disk
    return (_fuselage_form_drag_CDA(inp) + stopped + _slung_payload_CDA(inp)
            + _component_CDA(dv, inp))



def _cruise_interference_factor(dv, inp, weight_N: float, rho: float, V_ms: float) -> float:
    """Fleet thrust factor from fore/aft rotor-pair interference IN CRUISE.

    Only applies when the trailing rotors are actually turning. With the rear pair
    stopped (FRONT2) nothing sits in a powered rotor's wake, so the 24% cruise loss
    that rotor_interference measures simply does not occur — which is one of the two
    reasons that architecture wins, the other being disk loading (see
    `_cruise_prop_efficiency`).
    """
    if _n_stopped_rotors(inp) > 0:
        return 1.0
    # Same rule as `_component_CDA`: no `except Exception: return 1.0` here. A factor of
    # 1.0 is "no interference at all", so swallowing a failure would hand the design that
    # broke the model the full 24% cruise thrust back as a gift. Measured 2026-08-28 over
    # 720 cases spanning the optimiser bounds x V 0-35 m/s x weight 40-120 N: zero
    # exceptions.
    from . import rotor_interference as _ri
    from .layout import CLEARANCE_MM as _CLR
    R = dv.rotor_radius_m
    dx = 2.0 * (0.5 * dv.mean_chord_m + R + _CLR / 1000.0)
    vi = math.sqrt(max(1e-9, weight_N / (2.0 * rho * math.pi * R * R * inp.n_rotors)))
    return _ri.quad_thrust_factor(V_ms, vi, 0.0, dx, R)


def _motor_operating(sized: dict, torque_Nm: float, omega_rad_s: float) -> dict:
    from . import motor as _m
    return _m.operating_efficiency(sized, torque_Nm, omega_rad_s)


_PROP_CACHE: dict = {}
PROP_CACHE_MAX = 4096


def _prop_cache_put(key, eta, info):
    if len(_PROP_CACHE) < PROP_CACHE_MAX:
        _PROP_CACHE[key] = (eta, info)
    return eta, info


def _cruise_prop_efficiency(dv, inp, weight_N: float, drag_N: float, rho: float,
                            download: float) -> tuple[float | None, dict]:
    """Propulsive efficiency of THIS blade at THIS cruise point.

    Replaces the flat ETA_PROP_CRUISE. The blade is not free-floating: its pitch
    level is solved so it hovers at the design tip speed (`design_blade_for_hover`),
    which is the same rotor speed whirl_flutter, acoustics and blade_structure all
    read. The cruise point is then whatever that blade does when asked for the cruise
    thrust, split over the rotors that are still turning.

    Returns (eta, info); eta is None when the blade cannot make the cruise thrust at
    all, in which case the caller keeps the constant and the reason is in info.
    """
    from . import prop_forward as pf
    R = dv.rotor_radius_m
    n_powered = max(1, inp.n_rotors - _n_stopped_rotors(inp))
    t_hover = download * weight_N / inp.n_rotors
    t_cruise = drag_N / n_powered
    if t_hover <= 0 or t_cruise <= 0:
        return None, {"reason": "non-positive thrust"}
    # Same reasoning as prop_forward's blade cache: the weight closure and the
    # optimizer re-ask this with barely different thrust. Key on 0.1%-rounded inputs,
    # far below the model's validated accuracy, so repeats cost nothing.
    # The MOTOR sizing inputs belong in this key too: `info["motor"]` (the sized
    # motor) rides in the cached value, so a key that omits them returns the FIRST
    # motor for every later value. Measured 2026-08-31: sweeping motor_shear_stress_Pa
    # 15 kPa -> 4 kPa through mission.evaluate returned nine bit-identical aircraft --
    # the input had never worked in any process that evaluated twice. (Same defect
    # class as the polar-cache trap: the cache key IS the input list.)
    from . import motor as _motor_defaults
    key = (round(R, 6), n_powered, float(f"{t_hover:.4g}"), float(f"{t_cruise:.4g}"),
           round(inp.mission.cruise_speed_ms, 4), round(inp.blade_washout_deg, 3),
           inp.blade_chord_shape, inp.rotor_blades, round(inp.rotor_solidity, 5),
           round(inp.rotor_tip_speed_ms, 4), round(rho, 5), bool(inp.variable_pitch),
           getattr(inp, "blade_surface_finish", "pla_0.1mm"),
           round(getattr(inp, "motor_shear_stress_Pa",
                         _motor_defaults.DEFAULT_SHEAR_STRESS_PA), 1),
           round(getattr(inp, "motor_aspect_ratio",
                         _motor_defaults.DEFAULT_STATOR_ASPECT_RATIO), 4),
           # the LIFT_CRUISE branch returns a different animal (dedicated cruise
           # prop + its motor) from the same inputs, so the configuration is part
           # of the key -- the cache-key lesson of 2026-08-31 applied on arrival
           inp.tilt.value,
           round(float(getattr(inp, "cruise_prop_eta", 0.62)), 4),
           round(float(getattr(inp, "cruise_prop_radius_m", 0.127)), 4),
           round(float(getattr(inp, "cruise_prop_advance_ratio", 0.65)), 4),
           round(float(getattr(inp, "stopped_blade_cd", None) or -1.0), 4),
           str(getattr(inp, "cruise_prop_position", "nose")),
           int(inp.n_battery_packs), round(float(inp.parachute_kg), 4))
    hit = _PROP_CACHE.get(key)
    if hit is not None:
        return hit
    try:
        # Section corrected for the blade's actual printed surface finish.
        _sec = pf.section_for_finish(getattr(inp, "blade_surface_finish", "pla_0.1mm"),
                                     chord_m=0.75 * 2.0 * R * inp.rotor_solidity
                                     * math.pi / max(1, inp.rotor_blades),
                                     reynolds=1.0e5)
        chord, pitch, info = pf.design_blade_for_hover(
            inp, R, t_hover, inp.blade_washout_deg, inp.blade_chord_shape, rho,
            section=_sec)
        info["surface_finish"] = getattr(inp, "blade_surface_finish", "pla_0.1mm")
        info["section_cd0"] = _sec.cd0
        if not info["pitch_solved"]:
            return _prop_cache_put(key, None, {
                "physically_infeasible": True,
                "reason": info.get("reason", "no blade pitch hovers this thrust")})
        # MOTOR SIZING — both architectures. This block used to sit AFTER the
        # variable-pitch early return, so a variable-pitch design never got a sized
        # motor at all: `rotor_group_mass_per_rotor` found no `info["motor"]` and fell
        # back to the 0.12*(R/0.20)^2 disk-area law that its own docstring calls "2-3x
        # light". Measured 2026-08-29 on the same planform: 279.3 g per rotor group
        # sized against 68.1 g from the fallback, a factor of 4.1, and MTOW 7.187 kg
        # (fixed) against 6.391 kg (variable). Four rotors x 211 g = 845 g of motor that
        # was simply absent -- and the architecture trade, which is an OPEN USER
        # DECISION with a stated break-even of ~96 g per pitch mechanism, was being read
        # off that difference. An unmodelled mass is not a saving.
        #
        # CONTINUOUS (hover) torque is what sizes the motor: the shear stress in the
        # sizing regressions is steady-state and thermally limited, so feeding it the
        # control-authority PEAK over-sizes the machine. Hover torque is architecture-
        # independent -- both trim to the same hover thrust at the same rotor speed --
        # so the sizing call is shared.
        omega_h = inp.rotor_tip_speed_ms / R
        try:
            info["hover_torque_Nm"] = pf.bemt_hover_nl(
                omega_h, R, inp.rotor_blades, chord, pitch, rho,
                n_stations=CRUISE_BEMT_STATIONS)["torque_Nm"]
            from . import motor as _motor
            sized = _motor.size_motor(info["hover_torque_Nm"], omega_h,
                                      getattr(inp, "motor_shear_stress_Pa",
                                              _motor.DEFAULT_SHEAR_STRESS_PA),
                                      getattr(inp, "motor_aspect_ratio",
                                              _motor.DEFAULT_STATOR_ASPECT_RATIO))
            if sized.get("ok"):
                info["motor"] = sized
        except Exception:
            info["hover_torque_Nm"] = None

        # HOVER-STALL CEILING — both architectures. The blade stalls whatever trims it,
        # so the distance to saturation is architecture-independent: the maximum of the
        # thrust-vs-collective curve at hover rotor speed, against the hover thrust.
        # This sat below the variable-pitch early return, so `hover_thrust_margin` was
        # None for variable pitch -- and `optimize._robust_penalty` reads it as
        # `if tm is not None`, which means ROBUST mode skipped the flyable-window
        # penalty entirely for that architecture. Fixed pitch paid it; variable pitch did
        # not. Third instance of the same bias in one function, all of it favouring the
        # branch that returned early.
        try:
            sat = pf.max_static_thrust(inp.rotor_tip_speed_ms / R, R, inp.rotor_blades,
                                       chord, pitch, rho,
                                       n_stations=CRUISE_BEMT_STATIONS, section=_sec)
            info["hover_thrust_margin"] = sat["max_thrust_N"] / t_hover - 1.0
            info["max_static_thrust_N"] = sat["max_thrust_N"]
            # ONSET of saturation, not an argmax: the curve plateaus rather than peaks,
            # so the argmax was decided by float ties (see max_static_thrust).
            info["thrust_peak_collective_deg"] = sat["at_collective_deg"]
            info["thrust_saturation_onset_deg"] = sat["saturation_onset_deg"]
            info["thrust_plateau_flatness"] = sat["plateau_flatness"]
        except Exception:
            info["hover_thrust_margin"] = None

        if inp.tilt == TiltConfig.LIFT_CRUISE:
            # LIFT+CRUISE: the lift blade never cruises, so everything above (hover
            # pitch solve, lift-motor sizing at hover torque, hover-stall ceiling)
            # stands and everything below (cruise rpm schedule, windmill check,
            # fixed-pitch overspeed burst) does NOT apply to it -- the lift rotors
            # are parked blade-along-stream in cruise (see TiltConfig.LIFT_CRUISE).
            #
            # Cruise thrust comes from ONE dedicated nose propeller, modelled at the
            # matched-prop efficiency `inp.cruise_prop_eta` (UIUC-measured band; see
            # config) with its rotation speed set by the matched advance ratio:
            # J = V/(nD)  =>  omega = 2*pi*n = pi*V/(J*R_cp). Its motor is sized by
            # the same Aerospace-2024 regressions as the lift motors, at the CRUISE
            # torque and at the DEFAULT 15 kPa shear stress -- a ~200 W continuous
            # motor in a 20 m/s freestream is nowhere near the hover thermal wall
            # that pushes the lift motors soft, and 15 kPa is the net-mass optimum.
            V_c = inp.mission.cruise_speed_ms
            eta_cp = float(getattr(inp, "cruise_prop_eta", 0.62))
            R_cp = float(getattr(inp, "cruise_prop_radius_m", 0.127))
            J_cp = float(getattr(inp, "cruise_prop_advance_ratio", 0.65))
            omega_cp = math.pi * V_c / (J_cp * R_cp)
            p_shaft_cp = drag_N * V_c / eta_cp        # one prop carries ALL cruise drag
            tau_cp = p_shaft_cp / omega_cp
            try:
                from . import motor as _motor_c
                mc = _motor_c.size_motor(tau_cp, omega_cp,
                                         _motor_c.DEFAULT_SHEAR_STRESS_PA,
                                         getattr(inp, "motor_aspect_ratio",
                                                 _motor_c.DEFAULT_STATOR_ASPECT_RATIO))
                if mc.get("ok"):
                    info["motor_cruise"] = mc
                    info["cruise_motor_group_kg"] = mc["group_mass_kg"]
            except Exception:
                pass
            info.update({
                "eta": eta_cp,
                "architecture": "lift+cruise",
                "peak_torque_Nm": info.get("hover_torque_Nm"),
                "cruise_prop": {
                    "radius_m": R_cp, "advance_ratio": J_cp,
                    "omega_rad_s": omega_cp, "rpm": omega_cp * 60.0 / (2 * math.pi),
                    "thrust_N": drag_N, "shaft_power_W": p_shaft_cp,
                    "torque_Nm": tau_cp,
                    "eta_source": ("input cruise_prop_eta -- UIUC 79-prop measured "
                                   "band 0.28-0.65 at Re 50k-100k (Brandt & Selig "
                                   "AIAA 2011-1255; research-collected, verification "
                                   "pending)")},
                "lift_rotor_note": ("lift rotors 2-blade, parked blade-along-stream "
                                    "in cruise; unparked is measured 7.7x the drag")})
            return _prop_cache_put(key, eta_cp, info)

        if inp.variable_pitch:
            sch = pf.cruise_rpm_schedule(dv, inp, drag_N, inp.mission.cruise_speed_ms,
                                         rho)
            if not sch["ok"]:
                return _prop_cache_put(key, None, {"reason": sch["reason"]})
            # No burst check here yet: a variable-pitch rotor gets control authority
            # from COLLECTIVE, not from the rotor overspeed the fixed-pitch peak below
            # assumes, so that peak does not describe it. Stated rather than borrowed.
            # Carry what the schedule MEASURED about its own optimum. Dropping these
            # is how the cruise-rpm choice looked free: the model's best point sits at
            # 40% of hover rpm, which is 64% of the ratio the XV-15 and V-22 actually
            # fly, and getting there costs a +25.7 deg collective offset against +10.2
            # deg at the flown ratio. Measured 2026-08-29, motor efficiency does NOT
            # explain the gap -- it rises with rpm (0.818 at 0.35 to 0.888 at 1.00) while
            # propeller efficiency falls faster, so the combined optimum is still 0.400.
            # What is missing is a collective TRAVEL limit, which is part of the same
            # unmodelled mechanism as its mass.
            info.update({"eta": sch["eta"], "rpm_fraction": sch["rpm_fraction"],
                         "cruise_collective_deg": sch.get("collective_deg"),
                         "rpm_ratio_vs_flown": sch.get("rpm_ratio_vs_flown"),
                         "in_literature_band": sch.get("in_literature_band"),
                         "rpm_bound_driven": sch.get("bound_driven"),
                         "architecture": "variable pitch",
                         "peak_torque_Nm": None,
                         "burst_note": "collective-authority peak torque not modelled",
                         # Nothing in `weights`, `propulsion` or `bom` charges for the
                         # four collective mechanisms this architecture needs, so the
                         # mass below is what the model actually carries: zero. It is
                         # reported rather than guessed -- the provenance audit records
                         # that comparable variable-pitch quads all use ONE motor plus a
                         # transmission (collective and per-rotor rpm control are
                         # substitutes), so their published mechanism masses do not
                         # transfer to a four-motor layout. Any fixed-vs-variable
                         # comparison is optimistic for variable by exactly this amount.
                         "pitch_mechanism_mass_kg": 0.0,
                         "pitch_mechanism_note":
                             "collective mechanism mass NOT modelled (4 needed); any "
                             "fixed-vs-variable mass comparison is optimistic for "
                             "variable pitch by 4x this unknown"})
            return _prop_cache_put(key, sch["eta"], info)

        # Peak shaft torque one FIXED-pitch motor must deliver, at the rotor-speed limit
        # the control-authority target needs -- fixed pitch has no other control.
        try:
            from .flight import MAX_ROTOR_SPEED_FRACTION as _ovs
            info["peak_torque_Nm"] = pf.bemt_hover_nl(
                _ovs * omega_h, R, inp.rotor_blades, chord, pitch, rho,
                n_stations=CRUISE_BEMT_STATIONS)["torque_Nm"]
            if info.get("motor"):
                from . import motor as _motor
                info["burst"] = _motor.burst_margin(info["motor"],
                                                    info["peak_torque_Nm"])
        except Exception:
            info["peak_torque_Nm"] = None
        cr = pf.fixed_pitch_cruise(inp, R, t_cruise, inp.mission.cruise_speed_ms,
                                   chord, pitch, rho, n_stations=CRUISE_BEMT_STATIONS,
                                   section=_sec)
        info["blade_FM"] = info["hover_FM"]
        if not cr["feasible"]:
            return _prop_cache_put(key, None, {
                "physically_infeasible": True, "reason": cr["reason"]})
        # How far this design sits from the two edges of the flyable window. A design
        # pressed against either edge is feasible but not ROBUST: ordinary variation in
        # payload, drag or build weight pushes it out entirely.
        #   floor  — the blade's thrust SATURATES past stall. Computed ABOVE the
        #            variable-pitch branch now (`hover_thrust_margin`), because a blade
        #            stalls whatever trims it and the robust penalty was skipping the
        #            check entirely for variable pitch.
        #   ceiling— the blade windmills in cruise once its tip angle drops below the
        #            cruise inflow angle atan(V_cruise / V_tip). Fixed-pitch only: a
        #            variable-pitch rotor answers that with collective, not rpm.
        # Distance to the CEILING. The naive form -- tip blade angle minus
        # atan(V_cruise / V_tip_hover) -- is wrong, and measurably so: it reports a
        # negative margin for designs that cruise perfectly well, because cruise trims
        # the ROTOR SPEED and a faster rotor sees a smaller inflow angle. What actually
        # runs out is rotor-speed headroom, so measure that directly: how far the
        # trimmed cruise rpm sits below the limit it is allowed to use.
        from .prop_forward import FIXED_PITCH_MAX_RPM_FRACTION as cap
        info["cruise_rpm_headroom"] = (cap - cr["rpm_fraction"]) / cap
        info["tip_pitch_margin_deg"] = info["tip_pitch_deg"] - math.degrees(
            math.atan2(inp.mission.cruise_speed_ms, cap * inp.rotor_tip_speed_ms))
        # The SAME motor at the CRUISE operating point. Copper loss is M^2/km^2 with km
        # fixed by the hardware, so cruise efficiency is not the hover efficiency. This
        # is also where the electrical cost of a slow rotor really lives: slowing a
        # proprotor lowers power but lowers omega faster, so TORQUE rises — and both
        # motor and ESC lose efficiency with torque, not with speed (Cal Poly MS thesis
        # 2015 measures ESC efficiency falling with torque and bus voltage and hardly
        # varying with speed).
        mot = info.get("motor")
        if mot and mot.get("ok") and cr.get("rpm_fraction"):
            om_cr = cr["rpm_fraction"] * inp.rotor_tip_speed_ms / R
            q_cr = cr["power_W"] / om_cr if om_cr > 0 else 0.0
            if q_cr > 0:
                info["motor_cruise"] = _motor_operating(mot, q_cr, om_cr)
        info.update({"eta": cr["eta"], "rpm_fraction": cr["rpm_fraction"],
                     "J": cr["J"], "n_powered": n_powered,
                     "architecture": "fixed pitch"})
        return _prop_cache_put(key, cr["eta"], info)
    except Exception as exc:                      # never let the model break a sizing run
        return None, {"reason": f"prop model failed: {exc}"}


def payload_growth_margin(dv, inp, hi_kg: float = 1.0, tol_kg: float = 0.002) -> dict:
    """How much MORE payload this design can carry before it stops closing.

    The sharpest single number for a mass trade, and nothing reported it. Measured
    2026-08-29 on FRONT2 at span 2.0 m:

        monoplane sigma 0.10 (the current baseline)     219 g
        monoplane sigma 0.12                            941 g
        tandem    sigma 0.10                            357 g
        ALL4      monoplane sigma 0.10                   59 g

    Seventy-three grams of extra blade area takes the baseline's growth margin from
    219 g to 941 g -- a factor of 4.3 -- because the binding edge is hover blade stall
    and solidity is what moves it. That is a plainer argument for sigma 0.12 than any
    reliability figure: it buys ROOM, and room is what a conceptual design is short of.

    The ALL4 row is the warning: 59 g. That design is one small accessory from not
    closing at all.

    Bisected on `feasible`, so the answer is "the design still exists here and not
    there" rather than any margin's own threshold. `hi_kg` caps the search; a result
    equal to it means the margin is at least that, not exactly that.
    """
    from dataclasses import replace as _replace
    base = evaluate(dv, inp)
    if not base.feasible:
        return {"available": False, "reason": "baseline design does not close"}

    def closes(d: float) -> bool:
        try:
            pert = _replace(inp, mission=_replace(inp.mission,
                                                  payload_kg=inp.mission.payload_kg + d))
            return bool(evaluate(dv, pert).feasible)
        except Exception:
            return False

    if closes(hi_kg):
        return {"available": True, "margin_kg": hi_kg, "at_search_cap": True,
                "baseline_payload_kg": float(inp.mission.payload_kg),
                "note": f"at least {hi_kg:.2f} kg; the search stops there"}
    lo, hi = 0.0, hi_kg
    while hi - lo > tol_kg:
        mid = 0.5 * (lo + hi)
        if closes(mid):
            lo = mid
        else:
            hi = mid
    return {
        "available": True, "margin_kg": lo, "at_search_cap": False,
        "baseline_payload_kg": float(inp.mission.payload_kg),
        "note": ("extra payload this design still closes with. Bisected on `feasible`, "
                 "so it is bounded by whichever limit bites first -- on this aircraft "
                 "that is hover blade stall."),
    }


def mass_growth_factor(dv, inp, deltas=(0.05, 0.10, 0.20)) -> dict:
    """dMTOW per kg ADDED — the number every mass trade needs first.

    Adding mass to a battery-sized aircraft costs more than the mass: heavier means more
    hover power means a bigger pack means heavier again. Nothing here reported that, and
    on 2026-08-29 the omission produced a wrong answer in this repo's own analysis --
    a tandem fin was priced at 184 g and its MTOW cost hand-computed as 184 g. The
    measured cost was 319 g.

    Reported at SEVERAL deltas on purpose, because the factor is not a constant:

        FRONT2 monoplane   2.29 / 2.47 / 2.61   at +50 / +100 / +200 g
        FRONT2 tandem      2.15 / 1.97 / 1.96   -- less mass-sensitive
        ALL4   monoplane   3.06 / INFEASIBLE / INFEASIBLE

    The ALL4 row is the useful one. That design absorbs about FIFTY GRAMS of extra
    payload and then stops closing -- its hover-stall margin is 0.024 at the baseline
    and 0.003 at +50 g. A growth factor is only defined while the design still exists,
    so infeasible points are reported as such rather than as a number. (An earlier
    version of this docstring quoted 3.06 / 2.34 / 1.23 for ALL4. Those last two came
    from designs that do not close; the exploratory script that produced them did not
    check `feasible`, and the function below always did.)

    Perturbs PAYLOAD, which is the question a designer actually asks ("what does another
    100 g of kit cost me?"). Note that `payload_kg` is one of `uq.UNCERTAIN`'s variables,
    so this is the right tool for a DETERMINISTIC trade and the wrong one for probing a
    reliability analysis -- the sampler would overwrite it.
    """
    from dataclasses import replace as _replace
    base = evaluate(dv, inp)
    if not base.feasible:
        return {"available": False, "reason": "baseline design does not close"}
    rows = []
    for d in deltas:
        try:
            pert = _replace(inp, mission=_replace(inp.mission,
                                                  payload_kg=inp.mission.payload_kg + d))
            r = evaluate(dv, pert)
            if not r.feasible:
                rows.append({"delta_kg": d, "feasible": False})
                continue
            rows.append({"delta_kg": d, "feasible": True,
                         "mtow_kg": float(r.mtow_kg),
                         "growth_factor": float((r.mtow_kg - base.mtow_kg) / d)})
        except Exception:
            rows.append({"delta_kg": d, "feasible": False})
    usable = [r for r in rows if r.get("feasible")]
    return {
        "available": bool(usable),
        "baseline_mtow_kg": float(base.mtow_kg),
        "points": rows,
        "growth_factor_small": usable[0]["growth_factor"] if usable else None,
        "growth_factor_range": ((min(r["growth_factor"] for r in usable),
                                 max(r["growth_factor"] for r in usable))
                                if usable else None),
        "note": ("dMTOW per kg of payload added. NOT a constant -- quoted per delta "
                 "because it varies by a factor of two across the sampled range on some "
                 "configurations. Use the point nearest the mass you are trading."),
    }


def evaluate(dv: DesignVars, inp: DesignInputs, max_iter: int = 40,
             tol: float = 1e-3) -> Result:
    ap = build_airplane(dv, n_wings=inp.n_wings, material=inp.material)
    m = inp.mission
    atmo = aero._atmosphere(m.altitude_m)
    rho = atmo.density()
    extra_CDA = _cruise_extra_CDA(dv, inp)
    # SEED ONLY -- the disk-area fallback, used for the first pass before any torque
    # exists to size a motor with. The loop below replaces it with the sized group
    # the moment `motor.size_motor` returns one; it survives only on the path where
    # no blade could be designed, which is reported infeasible anyway.
    rotor_kg = propulsion.rotor_mass_kg(dv.rotor_radius_m, inp.n_rotors)  # noqa: rotor-seed
    download = propulsion.hover_download_factor(dv, inp)   # rotor wake on wing

    # Tail (lazy import avoids the layout<->mission import cycle). Adds mass,
    # parasite drag, and sets the static margin. None for tandem / disabled.
    tail_kg, static_margin = 0.0, 0.0
    if inp.add_tail and inp.n_wings == 1:
        from .layout import main_tail
        tail = main_tail(dv, inp)
        tail_kg = weights.tail_mass_kg(tail.S_h_m2 + tail.S_v_m2)
        extra_CDA += TAIL_CF * 2 * (tail.S_h_m2 + tail.S_v_m2)  # flat-plate wetted drag
        static_margin = tail.static_margin
    elif inp.add_tail and inp.n_wings == 2:
        # A TANDEM has a static margin too -- `compute_layout` places its CG at
        # (neutral point - target) and trims the battery to reach it. This stayed 0.0,
        # and five consumers read it: the dossier printed "Static margin 0% MAC",
        # `flight` computed a zero elevator-to-trim requirement from it, `jsbsim` floored
        # it at 0.05, and `substantiation` and `verify` reported it. Derived rather than
        # asserted, so it follows if the CG rule changes.
        from .layout import tandem_cg_mac, tandem_np_mac
        static_margin = tandem_np_mac(dv, inp) - tandem_cg_mac(dv, inp)

        # A TANDEM needs a fin on an aft boom -- the rear wing is the pitch surface but
        # nothing gives it directional stability, and without one AVL returns Cn_beta
        # +0.001 against +0.060 for the monoplane. Sized to the SAME V_V the monoplane's
        # fin is, so the two are asked for the same directional stiffness; the boom
        # station is swept because fin area falls with arm while boom mass rises, and
        # the total has an interior minimum (166 g on the reference tandem).
        #
        # Charging it here is the point. Until 2026-08-29 the tandem's mass and
        # reliability advantages were measured on an aircraft carrying no fin at all.
        # `layout.tandem_fin` places it, because a CG assumed here is a CG that
        # disagrees with the one the aircraft actually has: this used to pass the
        # single-wing 0.25 MAC and so charged 142 g for the 166 g part the CAD draws.
        from .layout import tandem_fin
        _fin = tandem_fin(dv, inp)
        tail_kg = _fin.fin_mass_kg + _fin.boom_mass_kg
        extra_CDA += TAIL_CF * 2 * _fin.S_v_m2
        # boom parasite area: a slender tube, wetted pi*d*L against the same flat-plate cf
        extra_CDA += TAIL_CF * math.pi * (weights.BOOM_CARBON_OD_MM / 1000.0)                      * (_fin.boom_len_mm / 1000.0)

    # The drag polar depends only on geometry and speed, not on weight, so
    # compute it once. The weight loop below just re-reads CD at the new
    # trim CL — this is what keeps the optimizer fast (1 AeroBuildup / eval).
    polar = aero.cruise_polar(ap, m.cruise_speed_ms, m.altitude_m, extra_CDA)
    s_ref = polar["s_ref"]
    q = 0.5 * rho * m.cruise_speed_ms ** 2
    clmax = float(max(polar["CL"]))

    def hover_P_of(thrust_N, fm_override=None):
        """Hover power. `fm_override` is the figure of merit of the ACTUAL blade,
        from the stall-aware BEMT validated against the UIUC static sweeps. The
        lumped `figure_of_merit_bemt` it replaces has no stall model and reads ~11%
        high for this blade (0.73 against a validated 0.66) -- and up to +66% for
        blades that really are stalled in hover. One blade, one figure of merit."""
        if fm_override and fm_override > 0.05:
            per = thrust_N / inp.n_rotors
            disk = math.pi * dv.rotor_radius_m ** 2
            p_ideal = per ** 1.5 / math.sqrt(2 * rho * disk)
            _em = eta_motor or propulsion.ETA_MOTOR
            return inp.n_rotors * (p_ideal / fm_override) / _em
        return propulsion.hover_power_W(
            thrust_N, dv.rotor_radius_m, inp.n_rotors, rho,
            tip_speed_ms=inp.rotor_tip_speed_ms, solidity=inp.rotor_solidity,
            blade_cd0=inp.blade_cd0, eta_motor=eta_motor)

    endurance_h, hover_h = m.target_endurance_min / 60, m.hover_time_min / 60
    trans_h = m.transition_time_min / 60
    climb_height = max(m.altitude_m, MIN_CLIMB_HEIGHT_M)
    climb_h = (climb_height / m.climb_rate_ms) / 3600

    # Physical fuselage-GROUP mass (printed pod + carbon-boom sleeves) — geometry
    # derived and MTOW-INDEPENDENT (pod from payload volume, booms from rotor spacing),
    # so it breaks the old circular FUSELAGE_MASS_FRACTION*MTOW closure. Falls back to
    # the statistical fraction if the geometry can't be sized.
    try:
        from .layout import nominal_fuselage_m, rotor_positions
        fL, fW, fH, _, _ = nominal_fuselage_m(dv, inp)   # the SAME pod the tail is sized to
        rx = [x for x, _ in rotor_positions(dv, inp)]
        boom_len_m = (max(rx) - min(rx)) + 0.10 if len(rx) > 1 else fL
        fuselage_kg = weights.fuselage_group_mass_kg(fL, fW, fH, boom_len_m, 2, inp.material)
        # The wing-root fillets ride with the pod group. They are DRAWN by `solid` and
        # were charged nowhere until 2026-09-03 -- 122 g of printed structure that
        # becomes +288 g of MTOW at this design's 2.36x growth, enough on its own to
        # take disk loading past its limit. A part that is drawn and not weighed is this
        # project's oldest defect shape.
        fuselage_kg += weights.root_fillet_mass_kg(dv, inp)
    except Exception:
        fuselage_kg = None

    # Fixed-point on MTOW. Seed with a light guess and let it grow.
    mtow = m.payload_kg * 2.0 + 1.0
    batt_kg = 0.0
    hover_P = cruise_P = trans_P = climb_P = cruise_CL = cruise_CD = 0.0

    # Cruise propulsive efficiency is a property of the blade at the cruise point, and
    # the blade is sized by the HOVER thrust, which depends on MTOW, which depends on
    # cruise power. So eta sits in an OUTER loop around the weight closure: converge
    # the weight at the current eta, recompute eta for the resulting blade, repeat.
    # `None` means "use the flat ETA_PROP_CRUISE" and is also the fallback whenever
    # the blade model cannot produce an answer.
    eta_prop = None
    eta_motor = None            # hover point; None = the flat propulsion.ETA_MOTOR
    eta_motor_cruise = None     # the SAME motor at cruise torque (copper loss ~ M^2)
    blade_FM = None
    prop_info: dict = {}
    converged = False
    # The outer loop used to exit on ETA alone, over at most 4 passes -- but the big
    # mover across passes is the SIZED ROTOR GROUP, and eta can settle while that is
    # still climbing. Traced on the AR-9 / R-0.18 design the passes ran
    # 0.389 -> 0.855 -> 1.243 kg of rotor group with MTOW 6.36 -> 9.97 -> 8.14 kg: the
    # sequence OSCILLATES, so the answer depended on which pass the eta test happened to
    # stop on. A 100 g change in pod mass moved the stop from pass 3 to pass 2 and the
    # reported MTOW from 8.14 kg to 10.61 kg -- a 30% swing with no physics in it.
    # Both eta AND MTOW must settle now, and a design that will not settle is reported
    # as such instead of returning whichever pass we stopped on.
    OUTER_MAX = 12
    OUTER_MTOW_TOL = 5e-3           # kg; tighter than any decision made downstream
    OUTER_ROTOR_STEP = 0.45         # max fractional rotor-group change per outer pass
    OUTER_ROTOR_TOL = 2e-3          # kg; the sized rotor group must have settled too
    mtow_prev_outer = None
    rotor_prev_outer = None
    outer_settled = False
    _outer_step = float("inf")
    for _outer in range(OUTER_MAX):
      for _ in range(max_iter):
          weight_N = mtow * G
          cruise_CL = weight_N / (q * s_ref)
          cruise_CD = aero.cd_at_cl(polar, cruise_CL) * inp.drag_margin  # (4) VLM under-predict
          if not math.isfinite(cruise_CD) or cruise_CD <= 0:
              return Result(False, mtow, 0.0, 0.0, 0.0, 0.0, cruise_CL,
                            reason="cruise stalled (required CL exceeds CLmax)")

          hover_P = hover_P_of(download * weight_N, blade_FM)
          drag_N = q * s_ref * cruise_CD
          # Fore/aft rotor-pair interference in cruise (rotor_interference). The
          # longitudinal hub separation follows from the same rule the layout uses
          # (lx = MAC/2 + R + clearance) and needs no fuselage, so it is available here
          # without a layout call.
          k_int = _cruise_interference_factor(dv, inp, weight_N, rho, m.cruise_speed_ms)
          cruise_P = propulsion.cruise_power_W(drag_N, m.cruise_speed_ms, k_int,
                                             eta_prop, eta_motor_cruise or eta_motor)

          # (8) climb: extra power to gain height at ROC
          climb_P = cruise_P + weight_N * m.climb_rate_ms / (
              propulsion.ETA_PROP_CRUISE * propulsion.ETA_MOTOR)

          # (2) transition: sweep the hover->cruise tilt corridor. At each airspeed the
          # rotors must supply the thrust VECTOR T = hypot(W - L_wing, D) the wing can't
          # yet carry; the momentum power follows from that thrust. The worst point sets
          # the segment power. No hand-tuned factors -- clmax is the wing's, the drag
          # polar CD0 is backed out of the converged cruise point, e is the Oswald value.
          v_stall = math.sqrt(2 * weight_N / (rho * s_ref * clmax))
          e_osw = _OSWALD_E   # config.OSWALD_E; this was the bare literal the other
                              # three modules said they were matching
          cd0 = max(cruise_CD - cruise_CL ** 2 / (math.pi * e_osw * dv.aspect_ratio), 0.01)
          trans_P = 0.0
          for k in range(1, 13):
              V = v_stall * k / 12.0
              q_t = 0.5 * rho * V * V
              lift_wing = min(q_t * s_ref * clmax, weight_N)
              CL = lift_wing / (q_t * s_ref)
              drag = q_t * s_ref * (cd0 + CL ** 2 / (math.pi * e_osw * dv.aspect_ratio))
              thrust = math.hypot(weight_N - lift_wing, drag)
              trans_P = max(trans_P, hover_P_of(download * thrust, blade_FM))

          energy_Wh = (cruise_P * endurance_h + hover_P * hover_h
                       + trans_P * trans_h + climb_P * climb_h)
          batt_kg = weights.battery_mass_kg(                                  # (8) reserve
              energy_Wh / (1 - m.reserve_fraction),
              n_packs=int(inp.n_battery_packs),
              pack_penalty_frac=float(inp.battery_pack_penalty_frac))
          # The pod has to hold the battery it actually carries, so its group mass is
          # part of THIS fixed point rather than a number chosen before it. It used to
          # be sized once, from a hard-coded 0.5 L battery volume -- a pod far too small
          # for the 1.37 kg pack this aircraft converges to. (The tail and the tandem CG
          # genuinely cannot wait for the battery -- they set the drag that sizes it --
          # so those keep the nominal seed; the fuselage group has no such excuse.)
          if fuselage_kg is not None:
              try:
                  from .layout import nominal_fuselage_m, rotor_positions
                  _fL, _fW, _fH, _, _ = nominal_fuselage_m(dv, inp, batt_kg)
                  _rx = [x for x, _ in rotor_positions(dv, inp, batt_kg)]
                  _bl = (max(_rx) - min(_rx)) + 0.10 if len(_rx) > 1 else _fL
                  fuselage_kg = (weights.fuselage_group_mass_kg(_fL, _fW, _fH, _bl, 2,
                                                                inp.material)
                                 + weights.root_fillet_mass_kg(dv, inp))
              except Exception:
                  pass
          new_mtow = weights.mtow_kg(dv, m.payload_kg, batt_kg, rotor_kg,
                                     inp.material, tail_kg, inp.structure_calibration,
                                     fuselage_kg=fuselage_kg, n_wings=inp.n_wings,
                                     parachute_kg=float(inp.parachute_kg))

          if abs(new_mtow - mtow) < tol:
              mtow = new_mtow
              break
          mtow = new_mtow
      else:
          return Result(False, mtow, hover_P, cruise_P,
                        cruise_CL / cruise_CD if cruise_CD else 0.0,
                        batt_kg, cruise_CL, reason="weight loop did not converge")
      converged = True

      if not inp.model_cruise_prop:
          break
      new_eta, info = _cruise_prop_efficiency(dv, inp, mtow * G, drag_N, rho, download)
      if new_eta is None:
          if info.get("physically_infeasible"):
              # The blade CANNOT do the job — it stalls before making hover thrust, or
              # it windmills instead of making cruise thrust. Falling back to the flat
              # ETA_PROP_CRUISE here would report a comfortable aircraft that cannot
              # fly, which is exactly what the constant was hiding. This is a real
              # design window: too small a rotor stalls in hover (disk loading too
              # high), too large a rotor ends up with a hover-trimmed blade angle below
              # the cruise inflow angle atan(V_cruise / V_tip) and windmills. The window
              # therefore depends on cruise speed and rotor tip speed, so the reason
              # says which limit was hit rather than just "infeasible".
              return Result(False, mtow, hover_P, cruise_P,
                            cruise_CL / cruise_CD if cruise_CD else 0.0,
                            batt_kg, cruise_CL, prop_info=info,
                            reason=f"proprotor cannot fly this design: {info['reason']}")
          prop_info = {"eta": propulsion.ETA_PROP_CRUISE, "fallback": True, **info}
          break
      prop_info = info
      blade_FM = info.get("hover_FM")
      _mot = info.get("motor") or {}
      if _mot.get("group_mass_kg"):
          _rk_new = propulsion.rotor_mass_kg(
              dv.rotor_radius_m, inp.n_rotors,
              group_mass_kg=_mot["group_mass_kg"])
          # LIFT_CRUISE: the nose cruise motor+prop group rides in rotor_kg so the
          # weight closure, the BOM and the CG all see the same aircraft.
          if info.get("cruise_motor_group_kg"):
              _rk_new += float(info["cruise_motor_group_kg"])
          # UNDER-RELAX the rotor group. It is the term that moves most between outer
          # passes and the undamped sequence overshoots hard: traced on the AR-9/R-0.18
          # design it went 0.389 -> 0.851 -> 1.757 -> 1.247 -> 1.208 -> 1.215 kg, and the
          # 1.757 overshoot is enough to push an intermediate pass past what the blade can
          # hover -- so a design that settles at 8.29 kg was being reported infeasible on
          # the strength of a pass it never had to visit. Damping keeps the path inside
          # the flyable region; the fixed point is unchanged because at convergence
          # new == old and the relaxation term vanishes.
          # TRUST REGION rather than a fixed relaxation: cap how far the sized rotor
          # group may move in one pass. Near the fixed point the cap is inactive, so
          # convergence keeps its undamped rate (this runs inside the optimiser's inner
          # loop and a blanket 0.5 relaxation tripled the pass count); far from it the
          # cap is what stops the 0.389 -> 1.757 kg overshoot that pushed intermediate
          # passes past what the blade can hover.
          rotor_kg = min(max(_rk_new, rotor_kg * (1.0 - OUTER_ROTOR_STEP)),
                         rotor_kg * (1.0 + OUTER_ROTOR_STEP))
          eta_motor = _mot.get("efficiency")
          eta_motor_cruise = (info.get("motor_cruise") or {}).get("efficiency")
      elif info.get("peak_torque_Nm"):
          rotor_kg = propulsion.rotor_mass_kg(dv.rotor_radius_m, inp.n_rotors,
                                              info["peak_torque_Nm"])
      eta_settled = (eta_prop is not None
                     and abs(new_eta - eta_prop) < ETA_OUTER_TOL)
      _outer_step = (abs(mtow - mtow_prev_outer) if mtow_prev_outer is not None
                     else float("inf"))
      mass_settled = _outer_step < OUTER_MTOW_TOL
      # The ROTOR GROUP has to have settled too. `rotor_kg` is updated just above, after
      # the inner loop that produced `mtow`, so breaking on MTOW alone returns a weight
      # computed with the PREVIOUS pass's rotor group -- and while the trust region is
      # still clamping, that lags badly: measured on the R-0.160 candidate the loop
      # stopped with 0.646 kg charged against a sized 0.911, a 265 g under-charge that
      # showed up as the BOM out-totalling MTOW by 3.8%.
      rotor_settled = (rotor_prev_outer is not None
                       and abs(rotor_kg - rotor_prev_outer) < OUTER_ROTOR_TOL)
      mtow_prev_outer = mtow
      rotor_prev_outer = rotor_kg
      eta_prop = new_eta
      if eta_settled and mass_settled and rotor_settled:
          outer_settled = True
          break
    else:
      if not converged:
          pass
      elif not outer_settled:
          return Result(False, mtow, hover_P, cruise_P,
                        cruise_CL / cruise_CD if cruise_CD else 0.0,
                        batt_kg, cruise_CL,
                        reason=(f"weight/efficiency outer loop did not settle in "
                                f"{OUTER_MAX} passes (last MTOW step "
                                f"{_outer_step*1000:.0f} g) -- "
                                "the sized rotor group and the battery are chasing each "
                                "other, which is a design that does not close"))

    return Result(
        feasible=True,
        mtow_kg=mtow,
        hover_power_W=hover_P,
        cruise_power_W=cruise_P,
        cruise_LD=cruise_CL / cruise_CD,
        battery_kg=batt_kg,
        cruise_CL=cruise_CL,
        static_margin=static_margin,
        transition_power_W=trans_P,
        climb_power_W=climb_P,
        cruise_prop_eta=eta_prop or 0.0,
        prop_info=prop_info,
    )
