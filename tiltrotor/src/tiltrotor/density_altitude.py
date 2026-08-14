"""Hot-day / density-altitude hover performance (PIRT §6 gap closure).

WHY THIS MATTERS
----------------
The sizing loop (``mission.evaluate``) evaluates the design at ONE atmosphere:
whatever ``inp.mission.altitude_m`` says, on an ISA day (15 C at sea level).
Real operations are not ISA-SL. A Korean summer field is 35 C+; an inland or
mountain site adds altitude. Both DROP the air density, and hover is the
density-sensitive flight phase:

    * momentum theory  P_hover ~ T^1.5 / sqrt(rho)   -> thinner air, MORE power
    * a fixed installed power then makes LESS thrust  -> the hover control margin
      (T/W the motors can produce) shrinks toward 1.0 (can't even hold weight)
    * more electrical power -> more pack current -> higher C-rate demand
    * more loss power AND a hotter ambient -> the thermal limit is reached sooner

Every real flight manual carries hover/climb charts vs DENSITY ALTITUDE for
exactly this reason. This module reproduces that chart for the sized design.

THE DENSITY-ALTITUDE RELATION (documented, from ISA + ideal gas)
----------------------------------------------------------------
ISA troposphere (ICAO Doc 7488): temperature falls linearly with a 6.5 K/km
lapse,

    T_ISA(h) = 288.15 - 0.0065 * h        [K, h in m, valid to 11 km]

and ``rho_ISA(h)`` is the standard density at that altitude (taken from the same
AeroSandbox ISA model the sizing loop uses, so the two agree exactly). On a
NON-standard day the pressure at altitude h is still the ISA pressure (a hot day
does not change the column weight above you), but the gas is hotter, so by the
ideal gas law p = rho R T at fixed p:

    rho_actual(T, h) = rho_ISA(h) * T_ISA(h) / T_actual        (T_actual in K)

This IS the density-altitude relation: raising T at fixed h lowers rho exactly as
if you had climbed. Worked example (docstring test): 35 C at sea level,

    rho = 1.225 * 288.15 / (35 + 273.15) = 1.225 * 288.15 / 308.15 = 1.1455 kg/m^3

HOVER MODEL — standard density-altitude scaling (documented choice)
-------------------------------------------------------------------
Hover power required is scaled by momentum theory at FIXED figure of merit:

    P_hover(rho) = P_hover,sized * sqrt(rho_sized / rho)      (P ~ 1/sqrt(rho))

anchored to the sized design's ``res.hover_power_W`` (so the ISA sizing point is
reproduced EXACTLY) and evaluated by reusing ``propulsion.hover_power_W`` at each
density. This is the classic flight-manual hover density-altitude relation
(constant rotor efficiency). The BEMT figure-of-merit-vs-C_T coupling — which for
a lightly loaded rotor can even REVERSE the trend as thinner air raises C_T and
nudges FM up — is a second-order refinement deliberately NOT applied here: the
performance chart uses the standard fixed-FM momentum law, which is why hover
power rises monotonically with temperature and altitude (as flight manuals show).

REUSE (not duplicate)
---------------------
Density -> hover power reuses ``propulsion.hover_power_W`` (momentum path). The
installed-thrust basis is ``flight.TW_CONTROL_TARGET`` (the same 2x
control-authority target the hover-thrust / transition checks use). Pack current
/ C-rate reuses ``flight.battery_power_check``. The thermal coupling reuses the
ISA-baseline ``thermal.thermal_analysis`` result and scales it (documented proxy;
thermal_analysis has no ambient argument to re-drive).

REFERENCES
----------
* ICAO Standard Atmosphere, Doc 7488/3 (1993) — ISA T/p/rho, 6.5 K/km lapse.
* Density-altitude: FAA Pilot's Handbook of Aeronautical Knowledge
  (FAA-H-8083-25B, ch. 4) — standard hot/high performance-chart practice.
* Leishman, *Principles of Helicopter Aerodynamics* — hover momentum theory.
"""
from __future__ import annotations

import math
from functools import lru_cache

from . import propulsion
from .flight import TW_CONTROL_TARGET, battery_power_check

G = 9.81
ISA_T0_K = 288.15            # ISA sea-level temperature [K] (15 C)
ISA_LAPSE_K_M = 0.0065       # ISA tropospheric lapse rate [K/m]
# Density-altitude barometric exponent g/(L*R) - 1 (g=9.80665, R=287.05, L=0.0065).
_RHO_ALT_EXP = 9.80665 / (ISA_LAPSE_K_M * 287.05) - 1.0     # ~4.256
DESIGN_TEMP_C = 35.0         # stated design hot-day temperature (Korean summer)
DESIGN_ALT_M = 500.0         # stated design field elevation (inland Korean field)


def _T_ISA_K(altitude_m: float) -> float:
    """ISA temperature at altitude [K] — the documented linear lapse relation."""
    return ISA_T0_K - ISA_LAPSE_K_M * altitude_m


@lru_cache(maxsize=64)
def _rho_ISA(altitude_m: float) -> float:
    """Standard (ISA) air density at altitude, from the SAME model the sizing
    loop uses, so the ISA-SL grid point reproduces ``res.hover_power_W`` exactly."""
    from . import aero
    return float(aero._atmosphere(altitude_m).density())


def density_actual(temp_C: float, altitude_m: float) -> float:
    """Air density on a non-standard day via the ideal-gas / density-altitude
    correction  rho = rho_ISA(h) * T_ISA(h) / T_actual  (see module docstring)."""
    T_actual = temp_C + 273.15
    return _rho_ISA(altitude_m) * _T_ISA_K(altitude_m) / T_actual


def density_altitude_m(rho_actual: float) -> float:
    """Density altitude: the ISA altitude whose standard density equals rho_actual
    (what the rotor 'feels'), via the ISA barometric density formula
        rho/rho0 = (1 - L*h/T0)^(g/(L*R)-1)  ->  h = (T0/L)(1 - (rho/rho0)^(1/exp)).
    """
    rho0 = _rho_ISA(0.0)
    return (ISA_T0_K / ISA_LAPSE_K_M) * (1.0 - (rho_actual / rho0) ** (1.0 / _RHO_ALT_EXP))


def _hp_fixed_fm(dv, inp, thrust_total_N: float, rho: float) -> float:
    """Hover power via the momentum path at FIXED figure of merit (no tip_speed ->
    propulsion.FIGURE_OF_MERIT), so it carries the pure P ~ T^1.5/sqrt(rho) density
    law used to scale the sized design. Reuses propulsion.hover_power_W."""
    return propulsion.hover_power_W(thrust_total_N, dv.rotor_radius_m, inp.n_rotors, rho)


def _max_thrust_for_power(dv, inp, rho: float, p_installed_W: float,
                          thrust_hi_N: float) -> float:
    """Invert _hp_fixed_fm: the max total thrust the INSTALLED power can make at
    this density. Power is monotone increasing in thrust, so bisect."""
    lo, hi = 0.0, thrust_hi_N
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if _hp_fixed_fm(dv, inp, mid, rho) < p_installed_W:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def _row(dv, inp, res, T_C, h, ctx) -> dict:
    """One (T, h) point: density correction + hover power, thrust margin, C-rate,
    thermal proxy. ``ctx`` holds the anchor / installed-power / pack constants."""
    rho = density_actual(T_C, h)
    # Standard density-altitude hover scaling, anchored EXACTLY to the sized power.
    ratio = _hp_fixed_fm(dv, inp, ctx["thrust_eff_N"], rho) / ctx["p_anchor_W"]
    p_hover = res.hover_power_W * ratio

    t_max = _max_thrust_for_power(dv, inp, rho, ctx["p_installed_W"], ctx["thrust_hi_N"])
    margin = t_max / ctx["thrust_eff_N"] if ctx["thrust_eff_N"] > 0 else 0.0

    i_hover = p_hover / ctx["v_pack"]
    req_C_peak = (i_hover * ctx["peak_factor"]) / ctx["cap_Ah"] if ctx["cap_Ah"] > 0 else float("inf")

    # Thermal proxy (informational, NOT a gate): dT_ss ~ P_loss ~ P_hover, so the
    # limiting component's steady rise scales with the power ratio and the actual
    # ambient adds on top.  T_est = T_actual + dT_ss_ISA * ratio.
    t_limit_est = (T_C + ctx["dT_ss_ISA"] * ratio) if ctx["thermal_ok_avail"] else float("nan")

    hover_ok = margin >= 1.0
    c_rate_ok = req_C_peak <= ctx["available_C"]
    return {
        "temp_C": float(T_C), "altitude_m": float(h),
        "rho": float(rho), "rho_ISA": float(_rho_ISA(h)),
        "density_altitude_m": float(density_altitude_m(rho)),
        "hover_power_W": float(p_hover), "hover_power_ratio": float(ratio),
        "hover_margin": float(margin), "req_C_peak": float(req_C_peak),
        "thermal_limiting": ctx["lim_comp"],
        "thermal_T_limit_est_C": float(t_limit_est),
        "thermal_limit_C": float(ctx["lim_C"]),
        "hover_ok": bool(hover_ok), "c_rate_ok": bool(c_rate_ok),
        # point verdict gates on the two hard limits the flight-manual chart uses:
        # hover margin >= 1 (can lift off) and pack C-rate within the pack rating.
        "point_ok": bool(hover_ok and c_rate_ok),
    }


def hot_day_performance(dv, inp, res,
                        temps_C=(15, 25, 35, 45),
                        altitudes_m=(0, 500, 1000, 1500)) -> dict:
    """Hover performance across a (temperature, altitude) density-altitude grid.

    For each (T, h): correct the density (``density_actual``), then reuse the
    sizing physics to get (a) hover electrical power (momentum density scaling
    anchored to ``res.hover_power_W``), (b) the hover THRUST MARGIN vs the
    installed thrust the motors can make, and (c) a thermal-stress proxy.

    hover thrust margin (TW_CONTROL_TARGET basis)
        The motors are sized for a 2x control-authority target (flight.py's
        ``hover_thrust_check``: installed thrust = TW_CONTROL_TARGET * hover
        thrust). The power to make that thrust at the sizing density is the fixed
        installed power; at each density we invert the momentum power law to get
        the max thrust it can produce, divided by the effective hover thrust
        (weight * wake-download). At the sizing (ISA) point the margin equals
        TW_CONTROL_TARGET (~2.0); it falls toward 1.0 (bare hover, no control
        authority) as the air thins.  margin < 1.0 = cannot hover.

    Returns the grid, the limiting condition (first point violating margin<1 or
    C-rate), a design-condition verdict (DESIGN_TEMP_C / DESIGN_ALT_M) and the
    method/references.
    """
    download = propulsion.hover_download_factor(dv, inp)   # wake-on-wing (reused)
    W = res.mtow_kg * G
    thrust_eff_N = download * W                            # effective hover thrust
    rho_anchor = _rho_ISA(inp.mission.altitude_m)          # density res was sized at

    # Installed thrust = TW * hover thrust (flight.hover_thrust_check basis); the
    # fixed installed POWER is what makes that thrust at the sizing density.
    t_installed_N = TW_CONTROL_TARGET * thrust_eff_N
    p_anchor_W = _hp_fixed_fm(dv, inp, thrust_eff_N, rho_anchor)
    p_installed_W = _hp_fixed_fm(dv, inp, t_installed_N, rho_anchor)
    thrust_hi_N = t_installed_N * 4.0                      # bisection upper bracket

    bp = battery_power_check(inp, res)                     # fixed pack hardware
    try:
        from .thermal import thermal_analysis
        th = thermal_analysis(dv, inp, res)
        lim_comp = th["limiting_component"]
        dT_ss_ISA = float(th["components"][lim_comp]["dT_C"])
        lim_C = float(th["components"][lim_comp]["limit_C"])
        thermal_ok_avail = True
    except Exception:
        lim_comp, dT_ss_ISA, lim_C, thermal_ok_avail = None, 0.0, 0.0, False

    ctx = {
        "thrust_eff_N": thrust_eff_N, "p_anchor_W": p_anchor_W,
        "p_installed_W": p_installed_W, "thrust_hi_N": thrust_hi_N,
        "v_pack": float(bp["pack_voltage_V"]), "cap_Ah": float(bp["capacity_Ah"]),
        "available_C": float(bp["available_C"]), "peak_factor": float(inp.battery_peak_factor),
        "lim_comp": lim_comp, "dT_ss_ISA": dT_ss_ISA, "lim_C": lim_C,
        "thermal_ok_avail": thermal_ok_avail,
    }

    grid = [_row(dv, inp, res, T_C, h, ctx) for T_C in temps_C for h in altitudes_m]

    # Limiting condition = the failing point that fails EARLIEST as conditions
    # worsen (lowest hover power among those violating margin<1 or C-rate). None
    # if the whole grid clears both hard limits.
    failing = [g for g in grid if (g["hover_margin"] < 1.0 or not g["c_rate_ok"])]
    limiting = min(failing, key=lambda g: g["hover_power_W"]) if failing else None

    design = _row_for(grid, DESIGN_TEMP_C, DESIGN_ALT_M) \
        or _row(dv, inp, res, DESIGN_TEMP_C, DESIGN_ALT_M, ctx)
    isa_sl = _row_for(grid, 15.0, 0.0) or _row(dv, inp, res, 15.0, 0.0, ctx)

    return {
        "grid": grid,
        "temps_C": list(temps_C), "altitudes_m": list(altitudes_m),
        "limiting_condition": limiting,
        "design_condition": design,
        "hot_day_ok": bool(design["point_ok"]),
        "design_temp_C": DESIGN_TEMP_C, "design_altitude_m": DESIGN_ALT_M,
        "isa_sl": isa_sl,
        "install_basis": {
            "P_installed_W": float(p_installed_W),
            "TW_control_target": float(TW_CONTROL_TARGET),
            "download_factor": float(download),
            "hover_thrust_eff_N": float(thrust_eff_N),
            "rho_anchor": float(rho_anchor),
        },
        "method": ("density-altitude correction rho=rho_ISA(h)*T_ISA(h)/T_actual "
                   "(ISA lapse 6.5 K/km); hover power = sized power * sqrt(rho_sized/rho) "
                   "(momentum theory, fixed FM, via propulsion.hover_power_W); thrust "
                   "margin = max-thrust-at-installed-power / hover thrust "
                   "(flight.TW_CONTROL_TARGET basis); C-rate via battery_power_check; "
                   "thermal proxy = power ratio scaling the ISA dT_ss."),
        "references": ("ICAO Standard Atmosphere Doc 7488/3 (1993); "
                       "FAA-H-8083-25B ch.4 (density altitude); "
                       "Leishman, Principles of Helicopter Aerodynamics (hover)."),
        "note": ("Design condition 35 C / 500 m = Korean summer ambient at a "
                 "typical inland field elevation (both effects stack: hot air + "
                 "field altitude -> lower density than either alone)."),
    }


def _row_for(grid, temp_C, altitude_m):
    for g in grid:
        if abs(g["temp_C"] - temp_C) < 1e-9 and abs(g["altitude_m"] - altitude_m) < 1e-9:
            return g
    return None
