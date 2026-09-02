"""6-DOF flight-dynamics modal analysis (fixed-wing / cruise mode).

Static + dynamic stability tells you the aircraft won't diverge; this tells you
HOW it flies — the natural oscillation modes an autopilot (and a pilot) actually
feel. It builds the classic longitudinal and lateral-directional approximations
from the REAL AVL stability derivatives plus an estimated inertia tensor, and
reports each mode's frequency, damping and a handling-qualities verdict.

Modes:
  Longitudinal — short-period (fast pitch bob) and phugoid (slow speed/altitude).
  Lateral      — roll subsidence, dutch roll (yaw-roll wobble), spiral.

This is the standard conceptual dynamic-stability check (Nelson, "Flight
Stability and Automatic Control"; Etkin, "Dynamics of Flight"). It is NOT a
6-DOF time-marching simulator or the tilt-transition dynamics — those need the
full nonlinear equations of motion. Cruise/airplane mode only.
"""
from __future__ import annotations

import math

from .config import DesignInputs, DesignVars
from .mission import Result

G = 9.81


def inertia_tensor(dv: DesignVars, inp: DesignInputs, res: Result, lay) -> dict:
    """Estimate roll/pitch/yaw moments of inertia (kg*m^2) from component point
    masses at their layout positions (about the CG). Conceptual: distributed wing
    as a spanwise rod, rotors as point masses at the boom corners, everything else
    lumped near the CG / tail."""
    from . import propulsion, weights
    mat, cal = inp.material, inp.structure_calibration
    b = dv.span_m
    MM = 1000.0
    x_cg = lay.cg_actual_mm / MM                       # m, aft of wing LE

    m_wing = weights.wing_mass_kg(dv, mat, int(getattr(inp, 'n_wings', 1))) * cal
    # Tail mass, or -- for a TANDEM -- the fin and its boom, which `mission` charges and
    # `_weight_balance` places. Leaving them out here would put 165 g at zero arm on the
    # one axis (pitch) where they have the LONGEST arm on the aircraft: the fin sits
    # ~0.8 m from the CG, so it carries more Iyy per gram than anything else aboard.
    m_tail = (weights.tail_mass_kg(lay.tail.S_h_m2 + lay.tail.S_v_m2) * cal) if lay.tail else 0.0
    x_tail_tandem = None
    if lay.tail is None and int(getattr(inp, "n_wings", 1)) == 2 and inp.add_tail:
        from .layout import tandem_fin
        _fin = tandem_fin(dv, inp)
        m_tail = (_fin.fin_mass_kg + _fin.boom_mass_kg) * cal
        x_tail_tandem = ((_fin.fin_mass_kg * (_fin.x_le_mm / MM + 0.25 * _fin.c_v_mm / MM)
                          + _fin.boom_mass_kg * (_fin.x_rear_te_mm / MM
                                                 + 0.5 * _fin.boom_len_mm / MM))
                         / max(_fin.fin_mass_kg + _fin.boom_mass_kg, 1e-9))
    # The SIZED motor+prop group -- this feeds Ixx/Iyy/Izz, so a rotor group 3x light mis-sizes the
    # ENTIRE inertia tensor and with it roll, dutch-roll and spiral behaviour.
    m_rotor = (propulsion.rotor_group_mass_per_rotor(inp, res, dv.rotor_radius_m)
               * inp.n_rotors)
    m_fus = weights.FUSELAGE_MASS_FRACTION * res.mtow_kg * cal
    m_batt = res.battery_kg
    m_pay = inp.mission.payload_kg
    m_av = weights.AVIONICS_MASS_KG

    # x positions (m, relative to CG); lateral/vertical offsets are small except wing+rotors
    x_wing = 0.42 * dv.mean_chord_m - x_cg
    x_tail = ((lay.tail_x_ac_mm / MM - x_cg) if lay.tail
              else ((x_tail_tandem - x_cg) if x_tail_tandem is not None else 0.0))
    x_batt = lay.battery_x_mm / MM - x_cg
    y_rotor = lay.boom_y_mm / MM
    rotor_x = [x / MM - x_cg for x, _ in lay.rotors_xy_mm]

    # Ixx (roll): spanwise spread dominates -> wing as a rod (m b^2/12) + rotors at +-y
    # Booms: two carbon/printed tubes running fore-aft at +-y_rotor, so for roll they
    # are point masses at that offset. They were simply absent from every sum below.
    m_boom = weights.printed_boom_mass_kg(lay.boom_len_mm / MM, 2, mat)
    # Fuselage about its own long axis, as a box of the layout's pod section. Small,
    # but it is the only thing the centreline masses (battery, payload, avionics)
    # legitimately contribute to roll, so leaving it out was not conservative, just
    # incomplete.
    fus_w, fus_h = lay.fus_width_mm / MM, lay.fus_height_mm / MM
    I_fus_roll = m_fus * (fus_w ** 2 + fus_h ** 2) / 12.0

    # Ixx (roll): spanwise spread dominates -> wing as a rod (m b^2/12) + rotors and
    # booms at +-y + the tail's own span + the fuselage about its axis.
    # The tail term used to be written and then multiplied by 0.0, with no comment and
    # no reason: a tail has span and does contribute, and that one term is over half of
    # what was missing (0.060 of 0.089 on the 2026-08-28 design).
    # A monoplane's tail has SPAN and contributes to roll; a tandem's fin is a single
    # centreline surface and contributes essentially nothing there. Using the same
    # 0.3*b arm for it would invent roll inertia the aircraft does not have.
    _tail_roll_arm = (0.3 * b) if lay.tail else 0.0
    Ixx = (m_wing * b ** 2 / 12 + (m_rotor + m_boom) * y_rotor ** 2
           + m_tail * _tail_roll_arm ** 2
           + I_fus_roll)
    # Iyy (pitch): fore/aft spread -> tail arm, rotors fore/aft, battery offset.
    # A TANDEM carries half its wing mass ~2 MAC aft of the front panel, and putting all
    # of it at the front station under-states Iyy badly -- which then inflates the
    # short-period frequency, the same way the 0.25-MAC AVL reference did. Same total
    # mass, two stations.
    if int(getattr(inp, "n_wings", 1)) == 2:
        from .layout import REAR_WING_X_LE_OVER_ROOT
        from .geometry import _trapezoid_chords
        c_root_half, _ = _trapezoid_chords(dv.wing_area_m2 / 2.0, dv.span_m, dv.taper)
        x_wing_rear = x_wing + REAR_WING_X_LE_OVER_ROOT * c_root_half
        wing_pitch = 0.5 * m_wing * (x_wing ** 2 + x_wing_rear ** 2)
    else:
        wing_pitch = m_wing * x_wing ** 2
    Iyy = (m_tail * x_tail ** 2 + (m_rotor / len(rotor_x)) * sum(x ** 2 for x in rotor_x)
           + m_batt * x_batt ** 2 + wing_pitch)
    # Izz (yaw): fore/aft AND lateral spread (roughly Ixx + Iyy for a flat vehicle)
    Izz = (Iyy + (m_rotor + m_boom) * y_rotor ** 2 + m_wing * b ** 2 / 12
           + m_tail * _tail_roll_arm ** 2)
    # Floors so a light lumped estimate never gives absurdly small inertia. They are
    # PICKED, and it is worth being exact about what they still do.
    #
    # Adding the boom, tail and fuselage-own-axis terms above (2026-08-28) lifted the
    # baseline clear: on the optimised design all three are now model outputs, Ixx
    # 0.586 against a floor of 0.575. But clear by 1.9% is not clear, so it was swept.
    # Over 45 feasible-mass designs (4.0-8.5 kg, AR 8-12, R 0.13-0.16, taper 0.4-0.7):
    #
    #   Ixx  computed/floor 0.765-1.298   floor binds on 20/45   k_x/b 0.124-0.161
    #   Iyy  computed/floor 1.750-3.289   never binds            k_y/b 0.049-0.083
    #   Izz  computed/floor 0.833-1.132   floor binds on  8/45   k_z/b 0.133-0.181
    #
    # The Ixx floor implies a FIXED k_x/b of sqrt(0.02) = 0.141, and the computed values
    # run 0.124-0.161. So it is not a floor at all: it sits in the middle of this
    # aircraft's own physics and clips the lower half of the design space. A floor is
    # supposed to catch a broken model, not to bisect the answer distribution. It reads
    # low here because over half of MTOW -- payload, battery, avionics -- sits ON the
    # centreline, where it contributes almost nothing to roll; the 0.02*m*b^2 form
    # assumes span-distributed mass (wing fuel, wing engines) and this aircraft has none.
    # It gets worse with weight, not better: the extra mass of a heavy design is battery,
    # so the floor grows with m while the computed value barely moves.
    #
    # Left as-is deliberately, because the consequence was measured rather than assumed:
    # across those designs, disabling the floors changes ZERO airworthiness verdicts --
    # not one stable/well_damped flag in `flight_modes` (45 designs) and not one ADS-33
    # hover rating in `ads33_hover_handling` (27 designs). What it does change is the
    # reported roll time constant, by up to 23.5%, and the <ixx> written into the JSBSim
    # aircraft XML. So the floors are harmless to every GATE and material to two REPORTED
    # numbers, which is exactly why `floor_binding` is published and why
    # `test_the_inertia_floor_never_decides_airworthiness` locks the harmlessness.
    #
    # If that test ever fires, do not raise the floor: finish the mass distribution
    # (payload, battery and avionics own-inertia are still absent from the sums above).
    m = res.mtow_kg
    ixx_raw, iyy_raw, izz_raw = Ixx, Iyy, Izz
    ixx_floor = 0.02 * m * b ** 2
    iyy_floor = 0.01 * m * dv.mean_chord_m ** 2 + 0.02 * m * (x_tail or 0.3) ** 2
    Ixx = max(Ixx, ixx_floor)
    Iyy = max(Iyy, iyy_floor)
    izz_floor = Ixx + Iyy * 0.5
    Izz = max(Izz, izz_floor)
    return {"Ixx": Ixx, "Iyy": Iyy, "Izz": Izz,
            "Ixx_computed": ixx_raw, "Iyy_computed": iyy_raw, "Izz_computed": izz_raw,
            "Ixx_floor": ixx_floor, "Iyy_floor": iyy_floor, "Izz_floor": izz_floor,
            "floor_binding": {"Ixx": Ixx > ixx_raw + 1e-12,
                              "Iyy": Iyy > iyy_raw + 1e-12,
                              "Izz": Izz > izz_raw + 1e-12},
            "radius_of_gyration_over_b": {"x": (Ixx / m) ** 0.5 / b,
                                          "y": (Iyy / m) ** 0.5 / b,
                                          "z": (Izz / m) ** 0.5 / b},
            "note": ("a floor-bound inertia is a PICKED value, not a model output. The "
                     "Ixx floor implies a fixed k_x/b of 0.141 while this aircraft "
                     "computes 0.124-0.161, so it clips the lower half of the design "
                     "space rather than catching a broken model -- over half of MTOW is "
                     "on the centreline and contributes almost nothing to roll. Measured "
                     "harmless to every gate (0 verdict changes in flight_modes over 45 "
                     "designs and ads33_hover_handling over 27) but worth up to 23.5% on "
                     "the reported roll time constant and on the JSBSim <ixx>. The "
                     "lumped sums still omit payload, battery and avionics own-inertia.")}


def _mode(omega: float, zeta: float) -> dict:
    """Package a 2nd-order oscillatory mode; period + a stability/damping verdict."""
    stable = zeta > 0 and omega > 0
    period = 2 * math.pi / omega if omega > 1e-9 else float("inf")
    return {"omega_rad_s": omega, "zeta": zeta, "period_s": period,
            "stable": bool(stable), "well_damped": bool(zeta >= 0.3)}


def flight_modes(dv: DesignVars, inp: DesignInputs, res: Result) -> dict:
    """Longitudinal + lateral-directional modes from REAL AVL derivatives + inertia.
    Returns {"available": False} if the AVL binary is missing."""
    from . import verify
    from .layout import compute_layout
    import aerosandbox as asb
    if not verify.binaries_available():
        return {"available": False}

    lay = compute_layout(dv, inp, res)
    I = inertia_tensor(dv, inp, res, lay)
    Ixx, Iyy, Izz = I["Ixx"], I["Iyy"], I["Izz"]

    m = res.mtow_kg
    atmo = asb.Atmosphere(altitude=inp.mission.altitude_m)
    rho = atmo.density()
    V = inp.mission.cruise_speed_ms
    q = 0.5 * rho * V * V

    # Hand AVL the CG the LAYOUT computed, not the 0.25-MAC default. They agree for a
    # monoplane (compute_tail puts the CG at the wing AC by construction) and they do
    # not for a tandem, where the CG belongs at ~0.79 MAC.
    _lay_cg = None
    try:
        from .layout import compute_layout as _cl
        _lay_cg = _cl(dv, inp, res).x_cg_mm / (dv.mean_chord_m * 1000.0)
    except Exception:
        _lay_cg = None
    ap = verify._full_airplane(dv, inp, x_cg_mac=_lay_cg)

    # The reference area and chord AVL'S OWN derivatives are non-dimensionalised on, not
    # the tool's planform numbers. They are not the same thing: AeroSandbox takes s_ref
    # and c_ref from the FIRST wing, so on a tandem they are HALF the planform values
    # (0.200 m^2 / 0.1043 m against 0.400 / 0.200), and even on a monoplane c_ref is the
    # MAC while `dv.mean_chord_m` is the mean chord S/b -- 0.2087 against 0.200.
    # Multiplying a half-referenced Cma by the full S and full c makes Ma four times too
    # large and the short-period frequency twice too high: measured, 26.5 rad/s against
    # jsbsim's 5.7 on the same aeroplane with the same inertia tensor. This is the same
    # reference-area trap `flight_envelope.corner_speed_closure` was carrying.
    S = float(ap.s_ref)
    b = float(ap.b_ref)
    c = float(ap.c_ref)

    def _avl(alpha):
        return asb.AVL(airplane=ap,
                       op_point=asb.OperatingPoint(atmosphere=atmo, velocity=V,
                                                   alpha=alpha),
                       avl_command=str(verify.AVL_CMD), timeout=60).run()

    # Derivatives at the alpha the aircraft CRUISES at, not at a hard-coded 3 deg. The
    # trim alpha is 4.19 deg on the monoplane and 4.17 on the tandem (both configurations
    # cruise near CL 0.72 per panel), so 3.0 was a nearby but different flight condition:
    # measured, Cma -0.8357 -> -0.8292, CLa 5.640 -> 5.615, Cnb +0.0606 -> +0.0615, about
    # 1%. Small, and free to remove -- one extra AVL call on a reporting path, and the
    # modes, the handling-qualities grades and the control design downstream are then for
    # the condition the aircraft is actually in. The polar is linear here, so one
    # Newton step off the first solve lands it.
    ALPHA_SEED_DEG = 3.0
    run = _avl(ALPHA_SEED_DEG)
    alpha_used = ALPHA_SEED_DEG
    try:
        cla_per_deg = float(run.get("CLa", 0.0)) * math.pi / 180.0
        if cla_per_deg > 1e-6:
            a_trim = ALPHA_SEED_DEG + (float(res.cruise_CL) - float(run["CL"])) / cla_per_deg
            if abs(a_trim - ALPHA_SEED_DEG) > 0.05 and -10.0 < a_trim < 15.0:
                run = _avl(a_trim)
                alpha_used = a_trim
    except Exception:
        pass                                  # keep the seed solve rather than no modes
    d = lambda k: float(run.get(k, 0.0))
    CLa, Cma, Cmq = d("CLa"), d("Cma"), d("Cmq")
    Clp, Clb, Clr = d("Clp"), d("Clb"), d("Clr")
    Cnb, Cnr, Cnp = d("Cnb"), d("Cnr"), d("Cnp")
    CYb = d("CYb")

    # --- longitudinal short-period (alpha, q):  s^2 - (Mq + Za/V)s + (Mq Za/V - Ma) = 0
    Ma = q * S * c * Cma / Iyy                       # 1/s^2  (Cma<0 -> Ma<0, stable)
    Mq = q * S * c ** 2 * Cmq / (2 * V * Iyy)        # 1/s
    Za_V = -q * S * CLa / (m * V)                    # 1/s  (Z_alpha / V)
    wsp2 = Mq * Za_V - Ma
    w_sp = math.sqrt(wsp2) if wsp2 > 0 else 0.0
    z_sp = (-(Mq + Za_V) / (2 * w_sp)) if w_sp > 1e-9 else 0.0
    short_period = _mode(w_sp, z_sp)

    # --- phugoid (Lanchester): omega ~ sqrt(2) g / V, zeta ~ 1/(sqrt(2) L/D)
    LD = res.cruise_LD
    w_ph = math.sqrt(2) * G / V
    z_ph = 1.0 / (math.sqrt(2) * LD) if LD > 0 else 0.0
    phugoid = _mode(w_ph, z_ph)

    # --- roll subsidence: eigenvalue Lp = q S b^2 Clp / (2 V Ixx);  tau = -1/Lp
    Lp = q * S * b ** 2 * Clp / (2 * V * Ixx)        # 1/s (<0)
    tau_roll = -1.0 / Lp if Lp < -1e-9 else float("inf")
    roll = {"eigen_1_s": Lp, "tau_s": tau_roll, "stable": bool(Lp < 0)}

    # --- dutch roll (beta, r): s^2 - (Yb/V + Nr)s + (Yb/V Nr + Nb) = 0
    Nb = q * S * b * Cnb / Izz                       # 1/s^2 (Cnb>0 -> Nb>0)
    Nr = q * S * b ** 2 * Cnr / (2 * V * Izz)        # 1/s (<0)
    Yb_V = q * S * CYb / (m * V)                     # 1/s (<0)
    wdr2 = Yb_V * Nr + Nb
    w_dr = math.sqrt(wdr2) if wdr2 > 0 else 0.0
    z_dr = (-(Yb_V + Nr) / (2 * w_dr)) if w_dr > 1e-9 else 0.0
    dutch_roll = _mode(w_dr, z_dr)

    # --- spiral: lambda ~ (g/V)(Clb Cnr - Clr Cnb)/(Clb Cnp - Clp Cnb); stable if <0
    num = Clb * Cnr - Clr * Cnb
    den = Clb * Cnp - Clp * Cnb
    lam_spiral = (G / V) * num / den if abs(den) > 1e-9 else 0.0
    spiral = {"eigen_1_s": lam_spiral,
              "tau_s": (-1.0 / lam_spiral if abs(lam_spiral) > 1e-9 else float("inf")),
              "stable": bool(lam_spiral < 0)}

    all_ok = (short_period["stable"] and phugoid["stable"] and roll["stable"]
              and dutch_roll["stable"])   # spiral is often mildly unstable & acceptable
    return {
        "available": True, "inertia": I,
        "short_period": short_period, "phugoid": phugoid,
        "roll": roll, "dutch_roll": dutch_roll, "spiral": spiral,
        "flyable": bool(all_ok),
        "alpha_deg": alpha_used,          # the condition these derivatives are FOR
        "CL_at_alpha": float(run.get("CL", float("nan"))),
        "cruise_CL_target": float(res.cruise_CL),
        # The derivatives every mode above is built from. They were computed, used and
        # then dropped: a caller asking "is Clb negative?" -- the roll-stability check
        # that dihedral exists to satisfy -- got nothing back, and the only way to see
        # the number was to re-run AVL. Exposing them costs nothing and makes the modes
        # auditable against the derivatives that produced them.
        "derivatives": {"CLa": CLa, "Cma": Cma, "Cmq": Cmq,
                        "Clp": Clp, "Clb": Clb, "Clr": Clr,
                        "Cnb": Cnb, "Cnr": Cnr, "Cnp": Cnp, "CYb": CYb},
    }
