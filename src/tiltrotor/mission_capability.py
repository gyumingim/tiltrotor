"""Mission capability — endurance / loiter with the payload systems running.

The battery is sized for the FLIGHT power (cruise/hover/transition). A military ISR
mission also runs payload avionics — an EO/IR gimbal, a datalink, a companion
computer — that draw continuous electrical power the flight sizing ignores. This
reports the real operational numbers: loiter endurance and radius WITH the payload
on, and how much they cost versus flight-only. All from the sized battery energy +
the payload power (representative default; override for a specific payload).

Representative small-UAV ISR load: EO/IR gimbal ~15 W + datalink ~15 W +
companion computer ~10 W ~ 40 W.
"""
from __future__ import annotations

ISR_PAYLOAD_POWER_W = 40.0     # EO/IR gimbal + datalink + companion computer (representative)


def mission_capability(dv, inp, res, payload_power_W: float = ISR_PAYLOAD_POWER_W) -> dict:
    from .weights import BATTERY_SPECIFIC_ENERGY_WH_KG, BATTERY_USABLE_FRACTION
    E_Wh = res.battery_kg * BATTERY_SPECIFIC_ENERGY_WH_KG * BATTERY_USABLE_FRACTION
    cruise_P = res.cruise_power_W
    v_cruise = inp.mission.cruise_speed_ms

    endur_flight_h = E_Wh / cruise_P if cruise_P > 0 else 0.0
    endur_payload_h = E_Wh / (cruise_P + payload_power_W) if cruise_P > 0 else 0.0
    penalty_pct = (1 - endur_payload_h / endur_flight_h) * 100 if endur_flight_h > 0 else 0.0
    # out-and-back radius: cruise out, loiter, cruise back is design-specific; report the
    # simple straight-line range at cruise speed with payload running (upper bound on radius).
    range_km = endur_payload_h * v_cruise * 3.6
    # battery growth to hold the flight endurance WITH the payload on
    batt_scale = (cruise_P + payload_power_W) / cruise_P if cruise_P > 0 else 1.0

    return {
        "payload_power_W": payload_power_W,
        "usable_energy_Wh": E_Wh,
        "endurance_flight_only_min": endur_flight_h * 60,
        "endurance_with_payload_min": endur_payload_h * 60,
        "endurance_penalty_pct": penalty_pct,
        "still_air_range_km": range_km,
        "battery_growth_to_hold_endurance": batt_scale,   # x more battery for same time w/ payload
    }
