"""Constraint-driven layout: fuselage box, rotor positions, boom length.

These are NOT aerodynamically optimized — they are geometric/packaging rules:
  - Fuselage: a box sized to hold payload + battery + avionics (with margin).
  - CG: placed at 25% of the mean chord (standard subsonic neutral-point margin).
  - Rotors: longitudinally symmetric about the CG so hover thrust balances, and
            far enough fore/aft to clear the wing; laterally clear of the fuselage.
  - Booms: two side rails spanning the front-to-rear rotor pair.

All outputs in mm. Coordinate frame for the assembly: x = aft (downstream) from
the wing-root leading edge, y = lateral from the centreline.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .config import X_AC_MAC_FRAC, DesignInputs, DesignVars
from .mission import Result
from .weights import BATTERY_SPECIFIC_ENERGY_WH_KG, BATTERY_USABLE_FRACTION

MM = 1000.0
# Packaging assumptions (conceptual; first thing to tune against real hardware).
PAYLOAD_DENSITY = 700.0        # kg/m^3, mixed payload/electronics packing
BATTERY_DENSITY = 1900.0       # kg/m^3, LiPo pack (~180 Wh/kg, ~350 Wh/L)
AVIONICS_VOLUME_M3 = 5.0e-4    # 0.5 L for FC/GPS/radio/wiring
PACKING_MARGIN = 1.4           # empty space inside the fuselage
CLEARANCE_MM = 25.0            # prop-tip to structure clearance
# Fuselage box proportions: length : width : height.
# The L/H ratio is OPTIMIZED (not guessed): for a body holding a fixed volume,
# fuselage drag ∝ FF(f)·f^(1/3) with fineness f = L/D_eq and Raymer form factor
# FF = 1 + 60/f³ + f/400. Adding a structure-weight term (∝ wetted area ∝ f^(1/3))
# and minimizing gives f ≈ 6.7 (drag+structure balance; real fuselages are 5-7),
# i.e. L/H = f·(W/H + 1)/2. This replaces the old stubby f≈2.6 (63% more drag).
# width:height = 1.0 (circular). For a given cross-sectional area a circle has the
# minimum perimeter -> minimum wetted area -> minimum skin-friction drag, and it makes
# the Haack-profile fuselage a true body of revolution.
FUS_W_TO_H = 1.0


def _optimal_fuselage_L_to_H(w_to_h: float = FUS_W_TO_H, struct_weight: float = 0.5) -> float:
    best_f, best_cost, f = 6.0, 1e18, 3.0
    while f <= 10.0:
        ff = 1 + 60 / f ** 3 + f / 400
        cost = (ff + struct_weight) * f ** (1 / 3)
        if cost < best_cost:
            best_cost, best_f = cost, f
        f += 0.02
    return best_f * (w_to_h + 1) / 2     # L/H from the optimal fineness L/D_eq


FUS_LEN_TO_H = _optimal_fuselage_L_to_H()   # ~6.74 (= optimal fineness, since W/H=1)

# Tail sizing (conceptual, tail-volume method). H-tail is sized to hit the
# target static margin; V-tail uses a standard volume coefficient.
X_AC_WING = X_AC_MAC_FRAC   # single source in config; used as the CG target too
TAIL_ARM_FACTOR = 3.0  # tail moment arm L = factor * MAC
TAIL_EFF = 0.9         # tail dynamic-pressure efficiency (eta_t)
V_TAIL_VOLUME = 0.04   # vertical-tail volume coefficient (central in the 0.03-0.08
                       # range for this class; a touch more yaw-stability margin)
AR_HTAIL = 4.0
AR_VTAIL = 1.5


@dataclass
class Tail:
    arm_mm: float          # moment arm, wing AC -> tail AC
    S_h_m2: float; b_h_mm: float; c_h_mm: float    # horizontal stab
    S_v_m2: float; b_v_mm: float; c_v_mm: float    # vertical stab
    V_H: float; V_V: float                          # volume coefficients achieved
    static_margin: float   # fraction of MAC (CG ahead of neutral point)
    np_mac: float          # neutral point, fraction of MAC


def compute_tail(dv: DesignVars, sm_target: float) -> Tail:
    """Size the tail by the tail-volume method to reach `sm_target`.

    With CG at the wing AC (25% MAC, set by compute_layout), the static margin
    equals V_H * k where k = eta_t * (1 - de/da). So the required horizontal
    tail volume is V_H = sm_target / k. Verified numerically: AR=9 -> k=0.573,
    sm=0.15 -> V_H=0.262, S_HT=0.031 m^2 (355 x 89 mm). (Nelson, Flight Stability)
    """
    S_w, MAC, b, AR = dv.wing_area_m2, dv.mean_chord_m, dv.span_m, dv.aspect_ratio
    CLa_w = 2 * math.pi * AR / (AR + 2)      # finite-wing lift-curve slope, /rad
    de_da = 2 * CLa_w / (math.pi * AR)       # downwash gradient
    k = TAIL_EFF * (1 - de_da)
    L = TAIL_ARM_FACTOR * MAC

    V_H = sm_target / k
    S_h = V_H * S_w * MAC / L
    b_h = math.sqrt(AR_HTAIL * S_h); c_h = S_h / b_h

    V_V = V_TAIL_VOLUME
    S_v = V_V * S_w * b / L
    b_v = math.sqrt(AR_VTAIL * S_v); c_v = S_v / b_v

    np_mac = X_AC_WING + V_H * k
    return Tail(arm_mm=L * MM, S_h_m2=S_h, b_h_mm=b_h * MM, c_h_mm=c_h * MM,
                S_v_m2=S_v, b_v_mm=b_v * MM, c_v_mm=c_v * MM, V_H=V_H, V_V=V_V,
                static_margin=np_mac - X_AC_WING, np_mac=np_mac)


@dataclass
class Layout:
    x_cg_mm: float                      # aft of wing-root LE
    fus_len_mm: float
    fus_width_mm: float
    fus_height_mm: float
    rotor_radius_mm: float
    rotor_long_sep_mm: float            # front-to-rear rotor spacing (2*Lx)
    rotor_lat_sep_mm: float             # left-to-right spacing (2*boom_y)
    boom_len_mm: float
    boom_y_mm: float
    rotors_xy_mm: list                  # [(x, y), ...] 4 rotor hub centres
    total_length_mm: float              # nose (front prop) to tail (rear prop/stab)
    tail: Tail | None = None            # None for tandem (rear wing is the stabiliser)
    tail_x_ac_mm: float = 0.0           # tail aerodynamic centre, aft of wing LE
    # Weight & balance (real CG from component masses; battery placed to trim).
    cg_target_mm: float = 0.0           # desired CG (25% MAC)
    cg_actual_mm: float = 0.0           # achieved CG after placing the battery
    battery_x_mm: float = 0.0           # required battery longitudinal position
    balance_ok: bool = True             # battery fits inside the fuselage?
    static_margin_actual: float = 0.0   # from the achieved CG (fraction of MAC)


def fuselage_dims_m(internal_volume_m3: float):
    """(L, W, H) in metres for a required internal volume, from the shared fineness
    (FUS_LEN_TO_H) and cross-section aspect (FUS_W_TO_H). Single source for the
    volume->box sizing (layout, fuselage-drag estimate, and hover download)."""
    h = (internal_volume_m3 / (FUS_LEN_TO_H * FUS_W_TO_H)) ** (1 / 3)
    return FUS_LEN_TO_H * h, FUS_W_TO_H * h, h


def rotor_positions_m(dv: DesignVars, fus_width_m: float) -> list:
    """4 rotor hub (x, y) in metres: longitudinally symmetric about the CG (25% MAC),
    clear of the wing fore/aft and of the fuselage side. Single source for the quad
    layout (used by compute_layout AND the hover-download overlap)."""
    clr = CLEARANCE_MM / MM
    MAC, R = dv.mean_chord_m, dv.rotor_radius_m
    x_cg = X_AC_WING * MAC
    lx = 0.5 * MAC + R + clr
    by = fus_width_m / 2 + R + clr
    return [(x_cg - lx, by), (x_cg - lx, -by), (x_cg + lx, by), (x_cg + lx, -by)]


def compute_layout(dv: DesignVars, inp: DesignInputs, res: Result) -> Layout:
    mean_chord_mm = dv.mean_chord_m * MM
    R = dv.rotor_radius_m * MM

    # --- fuselage box from internal volume (shared sizing helper) ---
    energy_Wh = res.battery_kg * BATTERY_SPECIFIC_ENERGY_WH_KG * BATTERY_USABLE_FRACTION
    # externally slung payload does not take up internal pod volume
    v_payload = 0.0 if inp.mission.payload_external else inp.mission.payload_kg / PAYLOAD_DENSITY
    v_batt = res.battery_kg / BATTERY_DENSITY
    v_int = (v_payload + v_batt + AVIONICS_VOLUME_M3) * PACKING_MARGIN  # m^3
    L_m, W_m, H_m = fuselage_dims_m(v_int)
    fus_h, fus_w, fus_len = H_m * MM, W_m * MM, L_m * MM

    # --- CG at 25% mean chord; rotors from the shared quad-layout helper ---
    x_cg = X_AC_WING * mean_chord_mm
    rotors = [(x * MM, y * MM) for x, y in rotor_positions_m(dv, W_m)]
    x_front, x_rear = rotors[0][0], rotors[2][0]
    boom_y = rotors[0][1]
    # boom ends just past the hubs to carry the nacelles (disks sweep beyond it).
    boom_len = (x_rear - x_front) + 4 * CLEARANCE_MM

    # --- tail (monoplane only; tandem's rear wing is the stabiliser) ---
    tail = None
    tail_x_ac = 0.0
    aft_extent = x_rear + R
    if inp.add_tail and inp.n_wings == 1:
        tail = compute_tail(dv, inp.target_static_margin)
        tail_x_ac = x_cg + tail.arm_mm
        tail_te = tail_x_ac + 0.75 * tail.c_h_mm      # tail AC at 25% tail chord
        aft_extent = max(aft_extent, tail_te)

    total_len = aft_extent - (x_front - R)

    # --- weight & balance: real CG from component masses; place battery to trim ---
    wb = _weight_balance(dv, inp, res, mean_chord_mm, x_cg, fus_len,
                         rotors, tail, tail_x_ac)

    return Layout(
        x_cg_mm=x_cg, fus_len_mm=fus_len, fus_width_mm=fus_w, fus_height_mm=fus_h,
        rotor_radius_mm=R, rotor_long_sep_mm=x_rear - x_front, rotor_lat_sep_mm=2 * boom_y,
        boom_len_mm=boom_len, boom_y_mm=boom_y, rotors_xy_mm=rotors,
        total_length_mm=total_len, tail=tail, tail_x_ac_mm=tail_x_ac,
        cg_target_mm=x_cg, cg_actual_mm=wb["cg_actual"], battery_x_mm=wb["battery_x"],
        balance_ok=wb["ok"], static_margin_actual=wb["sm_actual"],
    )


def _weight_balance(dv: DesignVars, inp: DesignInputs, res: Result, MAC: float,
                    x_target: float, fus_len: float, rotors, tail, tail_x_ac) -> dict:
    """Solve for the battery position that trims CG to 25% MAC; check feasibility.

    Moment balance about the wing-root LE: sum(m_i * x_i) = M_total * x_cg.
    The battery is the movable ballast; if it must sit outside the fuselage the
    design has a balance problem and the achieved CG (battery clamped) is reported.
    """
    from . import propulsion, weights
    mat, cal = inp.material, inp.structure_calibration
    m_wing = weights.wing_mass_kg(dv, mat) * cal
    m_tail = (weights.tail_mass_kg(tail.S_h_m2 + tail.S_v_m2) * cal) if tail else 0.0
    m_rotor = propulsion.rotor_mass_kg(dv.rotor_radius_m, inp.n_rotors)
    m_fus = weights.FUSELAGE_MASS_FRACTION * res.mtow_kg * cal
    m_av = weights.AVIONICS_MASS_KG
    m_batt = max(res.battery_kg, 1e-3)
    m_pay = inp.mission.payload_kg

    x_rotor = sum(x for x, _ in rotors) / len(rotors)   # motor group centroid
    x_wing = 0.42 * MAC                                 # wing structural CG aft of LE
    x_fus = x_av = x_target                             # pod centred on 1/4 chord
    # DROPPABLE / variable payload goes AT the CG — the standard stores practice
    # (external ordnance hangs at the CG for exactly this reason): at up to ~46% of
    # MTOW, ANY offset makes releasing it swing the CG outside the stability band.
    # (The old -0.08*fus_len forward offset made the optimized design statically
    # UNSTABLE after payload drop, SM -0.13 — caught by cg_envelope.) The battery
    # then trims only the small residual imbalance.
    x_pay = x_target
    x_tail = tail_x_ac if tail else x_target

    fixed_m = m_wing + m_tail + m_rotor + m_fus + m_av + m_pay
    fixed_mx = (m_wing * x_wing + m_tail * x_tail + m_rotor * x_rotor
                + m_fus * x_fus + m_av * x_av + m_pay * x_pay)
    M = fixed_m + m_batt
    x_batt = (M * x_target - fixed_mx) / m_batt         # battery x for CG=target

    fx0, fx1 = x_fus - fus_len / 2, x_fus + fus_len / 2
    ok = fx0 <= x_batt <= fx1
    x_batt_c = min(max(x_batt, fx0), fx1)
    cg_actual = (fixed_mx + m_batt * x_batt_c) / M
    np_mac = (tail.np_mac if tail else X_AC_WING)
    return {"cg_actual": cg_actual, "battery_x": x_batt_c, "ok": ok,
            "sm_actual": np_mac - cg_actual / MAC,
            # component (mass_kg, x_mm) breakdown — consumed by cg_envelope.py to sweep
            # loading states (payload on/off, position tolerances) with the battery FROZEN
            # at its as-built position. Single source: same masses/arms as the trim solve.
            "components": {
                "wing": (m_wing, x_wing), "tail": (m_tail, x_tail),
                "rotor_group": (m_rotor, x_rotor), "fuselage": (m_fus, x_fus),
                "avionics": (m_av, x_av), "payload": (m_pay, x_pay),
                "battery": (m_batt, x_batt_c),
            },
            "np_mac": np_mac, "fus_x_range": (fx0, fx1)}
