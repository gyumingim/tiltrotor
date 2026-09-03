"""Phase 4 — Bill of Materials (conceptual parts list + masses).

Derives quantities from the configuration and masses from the same models used
for MTOW, plus conceptual estimates for the off-the-shelf electronics. Battery
capacity and a suggested cell count come from the sized battery energy.
"""
from __future__ import annotations

from dataclasses import dataclass

from . import propulsion, weights
from .config import DesignInputs, DesignVars, TiltConfig
from .layout import main_tail
from .mission import Result

# Conceptual component-mass estimates (g) for off-the-shelf electronics.
ESC_MASS_G = 12.0
TILT_SERVO_MASS_G = 30.0
CONTROL_SERVO_MASS_G = 15.0   # aileron / elevator / rudder servo
FC_MASS_G = 15.0
GPS_MASS_G = 20.0
RX_MASS_G = 10.0
CELL_NOMINAL_V = 3.7


@dataclass
class BomRow:
    category: str
    item: str
    qty: int
    unit_mass_g: float
    spec: str = ""

    @property
    def total_mass_g(self) -> float:
        return self.qty * self.unit_mass_g


def compute_bom(dv: DesignVars, inp: DesignInputs, res: Result) -> list[BomRow]:
    n = inp.n_rotors
    rows: list[BomRow] = []

    # Battery cell count (needed for motor KV) — bigger craft -> higher voltage.
    cells = 3 if res.mtow_kg < 2 else 4 if res.mtow_kg < 6 else 6 if res.mtow_kg < 15 else 12
    voltage = cells * CELL_NOMINAL_V

    # (7) Motor/prop matching: prop pitch speed matched to cruise -> required KV.
    prop_dia_in = 2 * dv.rotor_radius_m / 0.0254
    # The pitch the BLADE DESIGNER solved, not a rule of thumb. This was
    # `0.5 * prop_dia_in` ("typical pitch ~ 50% diameter") while `design_blade_for_hover`
    # had already solved P/D = 0.57 on the same design -- 14% out, so the parts list
    # specified a different propeller from the one every other module analysed.
    _pd = ((res.prop_info or {}).get("pitch_over_diameter"))
    prop_pitch_in = (_pd if _pd and _pd > 0 else 0.5) * prop_dia_in
    pitch_m = prop_pitch_in * 0.0254
    rpm_cruise = inp.mission.cruise_speed_ms / pitch_m * 60
    kv = rpm_cruise / (0.7 * voltage)                    # cruise ~ 70% throttle

    # Propulsion: motor+prop group mass from the sizing model, ESCs separate.
    # Same peak torque the sizing loop solved for this blade — motor mass follows
    # torque, and the fallback disk-area law is 2-3x light. This is the THIRD place the
    # rotor-group mass is read (mission, thermal, here); leaving this one on the old law
    # made the BOM total miss MTOW by exactly the four motors' worth of difference.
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
    motor_group_g = propulsion.rotor_mass_kg(dv.rotor_radius_m, n, _q, group_mass_kg=_grp) / n * 1000
    rows.append(BomRow("Propulsion", "Motor+prop assy", n, motor_group_g,
                       f"~{kv:.0f}KV, prop {prop_dia_in:.0f}x{prop_pitch_in:.0f}in @ {cells}S"))
    rows.append(BomRow("Propulsion", "ESC", n, ESC_MASS_G, ""))
    n_tilt = (0 if inp.tilt == TiltConfig.LIFT_CRUISE
              else n if inp.tilt == TiltConfig.ALL4 else 2)
    if n_tilt:
        rows.append(BomRow("Propulsion", "Tilt servo", n_tilt, TILT_SERVO_MASS_G,
                           inp.tilt.value))
    # LIFT_CRUISE: the nose tractor group is a real part with a sized mass. It is
    # charged in mission's rotor_kg (see the outer loop), so it must appear here or
    # the BOM-vs-MTOW closure -- the check that caught 350 g of missing aircraft on
    # 2026-08-29 -- would flag exactly this much daylight.
    if inp.tilt == TiltConfig.LIFT_CRUISE:
        _mc = (res.prop_info or {}).get("motor_cruise") or {}
        if _mc.get("group_mass_kg"):
            _d_in = 2.0 * getattr(inp, "cruise_prop_radius_m", 0.127) / 0.0254
            rows.append(BomRow("Propulsion", "Cruise motor+prop assy", 1,
                               _mc["group_mass_kg"] * 1000,
                               f"nose tractor, prop ~{_d_in:.0f}in; lift props "
                               f"2-blade, PARK parallel to stream (7.7x drag if not)"))

    # (control) servos sized by hinge-moment formula (torque spec, not a guess).
    from .flight import control_surfaces
    from .layout import compute_layout
    cs = control_surfaces(dv, inp, res, compute_layout(dv, inp, res))
    rows.append(BomRow("Control", "Aileron servo", 2, CONTROL_SERVO_MASS_G,
                       f">={cs['aileron']['servo_kgcm']:.1f}kg-cm (wing)"))
    if "elevator" in cs:
        rows.append(BomRow("Control", "Elevator servo", 1, CONTROL_SERVO_MASS_G,
                           f">={cs['elevator']['servo_kgcm']:.1f}kg-cm (tail)"))
        rows.append(BomRow("Control", "Rudder servo", 1, CONTROL_SERVO_MASS_G,
                           f">={cs['rudder']['servo_kgcm']:.1f}kg-cm (tail)"))

    # Energy: battery from sized energy + suggested cell count.
    energy_Wh = res.battery_kg * weights.BATTERY_SPECIFIC_ENERGY_WH_KG * weights.BATTERY_USABLE_FRACTION
    cap_mAh = energy_Wh / voltage * 1000
    # PACK COUNT is a real part count: two packs is two connectors, two current paths
    # and two things to charge. `weights.battery_mass_kg` already charges the mass
    # penalty; this is the line a builder orders from.
    _np = max(1, int(inp.n_battery_packs))
    rows.append(BomRow("Energy", "Battery (LiPo)", _np, res.battery_kg * 1000 / _np,
                       f"{cells}S ~{cap_mAh / _np:.0f}mAh each"
                       f" ({energy_Wh:.0f}Wh total"
                       + (", parallel-redundant" if _np > 1 else "") + ")"))
    # Flight-termination system, when one is fitted. Charged in `weights.mtow_kg`, so
    # it has to appear here or the BOM-vs-MTOW closure opens by exactly its mass.
    _para = float(inp.parachute_kg)
    if _para > 0:
        rows.append(BomRow("Safety", "Parachute / FTS", 1, _para * 1000,
                           "ballistic recovery, BVLOS expectation for this class"))

    # Avionics
    rows.append(BomRow("Avionics", "Flight controller", 1, FC_MASS_G, ""))
    rows.append(BomRow("Avionics", "GPS", 1, GPS_MASS_G, ""))
    rows.append(BomRow("Avionics", "Receiver", 1, RX_MASS_G, ""))

    # Structure (printed)
    _n_panels = max(1, int(getattr(inp, "n_wings", 1) or 1))
    rows.append(BomRow("Structure", "Wing (printed)", _n_panels,
                       weights.wing_mass_kg(dv, inp.material, _n_panels) / _n_panels * 1000,
                       f"{inp.material.name} walls{inp.material.n_walls} infill{inp.material.infill_fraction*100:.0f}%"))
    tail = main_tail(dv, inp)
    if tail is not None:
        rows.append(BomRow("Structure", "Tail (printed)", 1,
                           weights.tail_mass_kg(tail.S_h_m2 + tail.S_v_m2) * 1000, ""))
    elif inp.add_tail and inp.n_wings == 2:
        # A TANDEM's fin and its boom. `mission` charges their mass, `layout` balances
        # them and `solid` draws them -- and until 2026-08-29 the parts list had neither,
        # so a builder reading the BOM would not have made them.
        from .layout import tandem_fin
        _fin = tandem_fin(dv, inp)
        rows.append(BomRow("Structure", "Fin (printed)", 1,
                           _fin.fin_mass_kg * 1000,
                           f"{_fin.b_v_mm:.0f}x{_fin.c_v_mm:.0f}mm, "
                           f"S_v {_fin.S_v_m2*1e4:.0f}cm2"))
        rows.append(BomRow("Structure", "Tail boom (carbon tube)", 1,
                           _fin.boom_mass_kg * 1000,
                           f"{_fin.boom_len_mm:.0f}mm x OD"
                           f"{weights.BOOM_CARBON_OD_MM:.0f}mm"))
    # The PHYSICAL pod+boom group `mission` charges, not the legacy 12%-of-MTOW
    # fraction. They are not the same number: measured on the reference monoplane the
    # fraction gives 841.6 g and the physical group 943.0 g, so the builder was told to
    # make a fuselage 101 g lighter than the one the aircraft flies with.
    try:
        from .layout import nominal_fuselage_m, rotor_positions
        _fL, _fW, _fH, _, _ = nominal_fuselage_m(dv, inp, res.battery_kg)
        _rx = [x for x, _ in rotor_positions(dv, inp, res.battery_kg)]
        _boom = (max(_rx) - min(_rx)) + 0.10 if len(_rx) > 1 else _fL
        fus_boom_g = (weights.fuselage_group_mass_kg(_fL, _fW, _fH, _boom, 2,
                                                     inp.material)
                      + weights.root_fillet_mass_kg(dv, inp)) * 1000
    except Exception:
        fus_boom_g = weights.FUSELAGE_MASS_FRACTION * res.mtow_kg * 1000
    rows.append(BomRow("Structure", "Fuselage+booms (printed)", 1, fus_boom_g, ""))
    # The fillet is listed separately as well as folded into the group above ONLY when
    # it is fitted, so the builder can see it; the qty-0 row is skipped rather than
    # printed as a zero, which would read as "make one, of nothing".
    _fil_g = weights.root_fillet_mass_kg(dv, inp) * 1000
    if _fil_g > 0:
        rows.append(BomRow("Structure", "  of which wing-root fillets", 1, 0.0,
                           f"{_fil_g:.0f} g, included in the row above"))
    # Carbon spar rod threaded through the printed wing segments (align + strength).
    from .solid import SPAR_TUBE_DIAMETER_MM
    spar_g = weights.spar_mass_kg(dv, 1) * 1000      # one rod, per panel
    rows.append(BomRow("Structure", "Carbon spar rod", _n_panels, spar_g,
                       f"D{SPAR_TUBE_DIAMETER_MM:.0f} x {dv.span_m*1000:.0f}mm (through wing)"))

    # What `AVIONICS_MASS_KG` covers beyond the parts above. The mass model charges a
    # single 300 g "FC, GPS, radio, wiring" allowance; the rows above itemise 213 g of it
    # (avionics 45 + ESCs 48 + tilt servos 60 + control servos 60). The remainder is real
    # mass the aircraft carries -- harness, connectors, fasteners, mounts -- and leaving
    # it off the parts list is what made the BOM 1.9% lighter than the aeroplane.
    _av_itemised_g = sum(r.qty * r.unit_mass_g for r in rows
                         if r.category in ("Avionics", "Control")
                         or r.item in ("ESC", "Tilt servo"))
    _misc_g = max(0.0, weights.AVIONICS_MASS_KG * 1000 - _av_itemised_g)
    if _misc_g > 0:
        rows.append(BomRow("Avionics", "Wiring, connectors, fasteners", 1, _misc_g,
                           "balance of the avionics/wiring allowance the mass model charges"))

    # Payload
    rows.append(BomRow("Payload", "Payload", 1, inp.mission.payload_kg * 1000, ""))
    return rows


def bom_total_g(rows: list[BomRow]) -> float:
    return sum(r.total_mass_g for r in rows)
