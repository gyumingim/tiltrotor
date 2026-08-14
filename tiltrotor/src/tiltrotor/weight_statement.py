"""Group weight statement — the standard mass breakdown + empty-weight fraction.

The BOM lists every part; this rolls it up into the design-review GROUP WEIGHT
STATEMENT (structure / propulsion / energy / avionics / control / payload) with
fractions, and the key conceptual-design metric it exposes: the EMPTY-WEIGHT
FRACTION (airframe + systems, i.e. everything but battery and payload) / MTOW.
That fraction is what tells you whether the structure/propulsion is heavy for the
class. Pure roll-up of the already-computed BOM masses — no new assumptions.
"""
from __future__ import annotations

# groups counted as "useful load" (not airframe empty weight)
_USEFUL_LOAD = {"Energy", "Payload"}


def weight_statement(dv, inp, res) -> dict:
    from .bom import compute_bom

    rows = compute_bom(dv, inp, res)
    groups: dict[str, float] = {}
    for r in rows:
        groups[r.category] = groups.get(r.category, 0.0) + r.total_mass_g
    total_g = sum(groups.values())
    payload_g = groups.get("Payload", 0.0)
    energy_g = groups.get("Energy", 0.0)
    empty_g = total_g - payload_g - energy_g          # airframe + systems (no batt/payload)

    return {
        "groups_g": dict(sorted(groups.items(), key=lambda kv: -kv[1])),
        "group_fraction": {k: v / total_g for k, v in groups.items()} if total_g else {},
        "total_g": total_g,
        "empty_weight_g": empty_g,
        "empty_weight_fraction": empty_g / total_g if total_g else 0.0,
        "battery_fraction": energy_g / total_g if total_g else 0.0,
        "payload_fraction": payload_g / total_g if total_g else 0.0,
        "bom_vs_mtow_error_pct": (total_g / 1000 - res.mtow_kg) / res.mtow_kg * 100 if res.mtow_kg else 0.0,
    }
