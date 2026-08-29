"""Rotor hover power (momentum theory) and cruise propulsive power.

Hover model — ideal momentum theory with a figure-of-merit correction:
    P_ideal (per rotor) = T^1.5 / sqrt(2 * rho * A),   A = pi * R^2
    P_shaft = P_ideal / FM
    P_elec  = P_shaft / eta_motor
This is the standard hover relation (see Leishman, *Principles of Helicopter
Aerodynamics*). FM ~ 0.6-0.7 is typical for small UAV rotors; eta_motor ~ 0.85.

Cruise — the wing carries lift, the rotor(s) only overcome drag:
    P_elec = drag * V / (eta_prop * eta_motor)
"""
from __future__ import annotations

import math

FIGURE_OF_MERIT = 0.65      # fallback small-rotor hover efficiency
ETA_MOTOR = 0.85            # electrical -> shaft. FALLBACK ONLY: motor.size_motor
#                             derives this from the sized motor, and the measured
#                             regressions put 0.85 at a shear stress of ~11 kPa — the
#                             aggressive end of the 4.0-10.3 kPa measured range. Holding
#                             it constant let the sizing loop pick an ever-lighter motor
#                             and never pay the efficiency that costs (Aerospace 11(8) 649
#                             measures the fall as nearly linear in shear stress).
ETA_PROP_CRUISE = 0.70      # propulsive efficiency in forward flight — EVIDENCE-CORRECTED
#                             2026-07-19: UIUC J-sweep campaign (validation/validate_uiuc_jsweep.py,
#                             Brandt&Selig data) measured PEAK eta 0.66-0.72 across six small APC
#                             props at this Reynolds regime; the prior 0.75 exceeded every measured
#                             peak. 0.70 = upper-middle of the measured band (best prop 0.716);
#                             still assumes near-peak-J operation (stated optimism, now bounded).
KAPPA_INDUCED = 1.15        # induced power factor (non-ideal wake)


def figure_of_merit_bemt(thrust_per_rotor_N: float, rotor_radius_m: float, rho: float,
                         tip_speed_ms: float, solidity: float, blade_cd0: float) -> float:
    """Hover figure of merit from blade-element momentum theory.

    C_T = T / (rho * A * Vtip^2);  C_P = kappa*C_T^1.5/sqrt(2) + sigma*cd0/8;
    FM = (C_T^1.5/sqrt(2)) / C_P.  Replaces the fixed FM with a physics-based
    value that responds to disk loading, tip speed and blade solidity.
    """
    A = math.pi * rotor_radius_m ** 2
    C_T = thrust_per_rotor_N / (rho * A * tip_speed_ms ** 2)
    if C_T <= 0:
        return FIGURE_OF_MERIT
    ideal = C_T ** 1.5 / math.sqrt(2)
    C_P = KAPPA_INDUCED * ideal + solidity * blade_cd0 / 8
    return min(max(ideal / C_P, 0.3), 0.85)


def hover_power_W(thrust_total_N: float, rotor_radius_m: float, n_rotors: int,
                  rho: float = 1.225, tip_speed_ms: float | None = None,
                  solidity: float = 0.10, blade_cd0: float = 0.02,
                  eta_motor: float | None = None) -> float:
    """Total electrical power to hover, all rotors sharing the weight equally.

    If tip_speed_ms is given, the figure of merit comes from BEMT; otherwise the
    fixed FIGURE_OF_MERIT is used.
    """
    thrust_per_rotor = thrust_total_N / n_rotors
    disk_area = math.pi * rotor_radius_m ** 2
    fm = (figure_of_merit_bemt(thrust_per_rotor, rotor_radius_m, rho, tip_speed_ms,
                               solidity, blade_cd0)
          if tip_speed_ms else FIGURE_OF_MERIT)
    p_ideal = thrust_per_rotor ** 1.5 / math.sqrt(2 * rho * disk_area)
    p_shaft = p_ideal / fm
    em = ETA_MOTOR if eta_motor is None else max(0.30, min(0.98, float(eta_motor)))
    return n_rotors * p_shaft / em


def cruise_power_W(drag_N: float, speed_ms: float, interference_factor: float = 1.0,
                   eta_prop: float | None = None,
                   eta_motor: float | None = None) -> float:
    """Total electrical power in cruise for a given trimmed drag.

    `interference_factor` (<=1) is the fleet-average thrust multiplier from
    rotor_interference: on this airframe the four rotors are two FORE/AFT pairs, so
    in cruise each trailing rotor sits in its leader's wake and makes measurably less
    thrust for the same power. Making the SAME total thrust therefore costs more
    power, by 1/factor. Leaving it out (the old behaviour, factor = 1) flattered
    cruise power - and range with it - by ~12% on this layout.

    `eta_prop` overrides the constant with the value computed for THIS blade at THIS
    cruise point (prop_forward). The constant is a measured PEAK efficiency and so
    assumes near-peak advance-ratio operation; a hover-sized proprotor asked for 7%
    of its hover thrust does not operate there, so the constant is optimistic by a
    large factor and is kept only as a fallback.
    """
    k = max(1e-3, min(1.0, float(interference_factor)))
    eta = ETA_PROP_CRUISE if eta_prop is None else max(0.05, min(0.95, float(eta_prop)))
    em = ETA_MOTOR if eta_motor is None else max(0.30, min(0.98, float(eta_motor)))
    return drag_N * speed_ms / (eta * em * k)


DOWNLOAD_CD = 0.5   # wing-in-downwash drag coefficient (partial, not full bluff)


def _wing_wake_overlap(dv, inp, rotors=None, fountain_band=None):
    """Shared geometry: the wing planform area under the rotor disks in the hover
    (90 deg-tilt) orientation, by grid integration. Returns (s_overlap, s_wing,
    s_disk) in m^2. Single source for the hover download penalty, the
    conversion-corridor CLmax knockdown AND the higher-fidelity download_model, so
    they stay geometrically consistent.

    ``rotors`` overrides the default quad layout with an explicit [(x, y), ...]
    hub list (used by download_model's XV-15 side-by-side-tip anchor). When
    ``fountain_band`` (fraction of the semispan) is given, ALSO returns
    ``(s_fountain, s_band)``: s_band is the wing area inside the centreline band
    |y| < fountain_band*b2, and s_fountain is the part of that band whose
    chordwise station is flanked by an immersing disk on BOTH the +y and -y side
    -- the footprint of the side-by-side-rotor fountain where the two inward wall
    jets meet at the symmetry plane (see download_model)."""
    import numpy as np
    from .geometry import _trapezoid_chords, wing_panels
    R, b2 = dv.rotor_radius_m, dv.span_m / 2
    sx = b2 * np.tan(np.radians(dv.sweep_deg))
    if rotors is None:
        from .layout import rotor_positions
        rotors = rotor_positions(dv, inp)    # shared quad layout, at the design CG
    xr = [x for x, _ in rotors]

    # EVERY panel the configuration has. This integrated a single full-area wing at
    # x = 0 for both configurations, so a tandem and a monoplane returned the same
    # download (1.0301) -- while the tandem's rear rotors sit directly over its rear
    # wing. Measured with the real planform and the real rotor stations, the tandem's
    # overlap is 680.7 cm2 against 171.7 and its download is 1.1193.
    panels = wing_panels(dv, int(getattr(inp, "n_wings", 1)))
    x_hi = max(max(xr) + R,
               max(x_le + _trapezoid_chords(a, dv.span_m, dv.taper)[0] for a, x_le in panels))
    nx, ny = 200, 200
    xs = np.linspace(min(min(xr) - R, 0.0), x_hi, nx)
    ys = np.linspace(-b2, b2, ny)
    X, Y = np.meshgrid(xs, ys)
    in_wing = np.zeros_like(X, dtype=bool)
    for area, x_le in panels:
        Cr, Ct = _trapezoid_chords(area, dv.span_m, dv.taper)
        le = x_le + (np.abs(Y) / b2) * sx
        chord = Cr - (Cr - Ct) * (np.abs(Y) / b2)
        in_wing |= (X >= le) & (X <= le + chord)
    under = np.zeros_like(X, dtype=bool)
    under_l = np.zeros_like(X, dtype=bool)               # immersed by a +y (left) disk
    under_r = np.zeros_like(X, dtype=bool)               # immersed by a -y (right) disk
    for rx, ry in rotors:
        disk = (X - rx) ** 2 + (Y - ry) ** 2 <= R ** 2
        under |= disk
        if ry > 1e-9:
            under_l |= disk
        elif ry < -1e-9:
            under_r |= disk
    cell = (xs[1] - xs[0]) * (ys[1] - ys[0])
    s_overlap = float(np.sum(in_wing & under) * cell)
    s_wing = float(np.sum(in_wing) * cell)
    s_disk = inp.n_rotors * math.pi * R ** 2
    if fountain_band is None:
        return s_overlap, s_wing, s_disk
    band = np.abs(Y) <= fountain_band * b2
    flanked = (under_l.any(axis=0) & under_r.any(axis=0))    # per-x column
    flanked2d = np.broadcast_to(flanked, X.shape)
    s_fountain = float(np.sum(in_wing & band & flanked2d) * cell)
    s_band = float(np.sum(in_wing & band) * cell)
    return s_overlap, s_wing, s_disk, s_fountain, s_band


def hover_download_factor(dv, inp) -> float:
    """Hover thrust penalty from rotor wake pressing on the wing (geometry only).

    download/thrust = CD * S_overlap / S_disk_total, where S_overlap is the wing
    planform area actually under the rotor disks (found numerically). The ratio is
    thrust-independent (disk loading cancels). For a layout with rotors fore/aft of
    the wing the overlap is small -> low download, which the fixed 1.05 missed.
    """
    s_overlap, _, s_disk = _wing_wake_overlap(dv, inp)
    return 1.0 + DOWNLOAD_CD * s_overlap / s_disk


def wing_immersed_fraction(dv, inp) -> float:
    """Fraction (0..1) of the WING planform that sits under the rotor disks — the
    geometric footprint of the rotor downwash on the wing in the hover / 90 deg-tilt
    orientation. Grounds the conversion-corridor CLmax knockdown in real geometry:
    a wing largely clear of the wake loses little CLmax, a mostly-immersed wing loses
    a lot, and the number now RESPONDS to the rotor placement instead of a blanket
    constant. Same overlap integration as hover_download_factor, normalised by the
    wing area rather than the disk area."""
    s_overlap, s_wing, _ = _wing_wake_overlap(dv, inp)
    return s_overlap / s_wing if s_wing > 1e-9 else 0.0


def _root_tip_chords(dv):
    from .geometry import _trapezoid_chords
    return _trapezoid_chords(dv.wing_area_m2, dv.span_m, dv.taper)


def rotor_acoustics(dv, inp, a_sound_ms: float | None = None) -> dict:
    """Rotor noise indicators (tip Mach, RPM, blade-passing frequency).

    Tip Mach dominates rotor noise: keep it low for a quiet (low acoustic
    signature) aircraft — militarily valuable. M_tip < ~0.5 is quiet.
    """
    from .config import A_SOUND_MS
    a_sound_ms = A_SOUND_MS if a_sound_ms is None else float(a_sound_ms)
    R = dv.rotor_radius_m
    v_tip = inp.rotor_tip_speed_ms
    m_tip = v_tip / a_sound_ms
    rpm = v_tip / (2 * math.pi * R) * 60
    bpf_hz = inp.rotor_blades * rpm / 60
    level = "낮음(저소음)" if m_tip < 0.45 else "보통" if m_tip < 0.60 else "높음"
    return {"M_tip": m_tip, "rpm": rpm, "bpf_hz": bpf_hz, "level": level}


# --- Rotor-group mass ---------------------------------------------------------------
# The old law was `0.12 * (R/0.20)**2` — mass proportional to DISK AREA. That is a
# propeller-mass law, not a motor-mass law, and the motor dominates the group. A motor's
# mass follows its TORQUE: torque is magnetic shear stress acting on the rotor's
# cylindrical surface at its radius, so for a can of diameter d and length 0.6*d
#     Q     = tau * (pi*d*0.6d) * (d/2) = 0.94 * tau * d^3
#     m     = rho_eff * 0.471 * d^3                (same cylinder and effective density
#                                                   thermal.py already uses)
#  => Q/m   = 0.94*tau / (0.471*rho_eff)           independent of size
# With tau = 10 kPa (small BLDC air-gap shear is ~5-15 kPa) and rho_eff = 3500 kg/m^3
# this gives ~5.7 N*m/kg of PEAK torque.
#
# Independent corroboration, not calibration: inverting thermal.thermal_analysis for the
# group mass that lets this airframe hover its required 2 minutes demands 160-200 g
# (88-110 g of motor) — and the shear-stress law above returns a motor in that range for
# the same peak torque. The two routes were derived separately and agree.
#
# The R^2 law is kept as the fallback for callers that cannot supply a torque, and it is
# ~2-3x light: at this airframe's 0.741 N*m peak it implies 15.8 N*m/kg, far outside any
# achievable air-gap shear.
MOTOR_SHEAR_STRESS_PA = 10.0e3   # air-gap shear; the one real assumption here
MOTOR_EFF_DENSITY = 3500.0       # mirrors thermal.MOTOR_DENSITY (copper+steel+magnet+air)
MOTOR_TORQUE_DENSITY = 0.94 * MOTOR_SHEAR_STRESS_PA / (0.471 * MOTOR_EFF_DENSITY)
MOTOR_MASS_FRACTION = 0.55       # mirrors thermal.MOTOR_MASS_FRAC (motor share of group)
MIN_GROUP_MASS_KG = 0.03         # a rotor group is never lighter than this in practice


def rotor_group_mass_per_rotor(inp, res, rotor_radius_m: float) -> float:
    """The SIZED motor+ESC+prop mass of one rotor group, for callers that hold a Result.

    `rotor_mass_kg` has three paths and its own docstring says the no-argument one --
    the 0.12*(R/0.20)^2 disk-area law -- is "2-3x light" and kept only so nothing
    crashes. `whirl_flutter` and `whirl_flutter_flap` were taking exactly that path,
    so the nacelle they hung on the wingtip was a third of the real one. Measured on
    the R=0.15 design: 67.5 g against the sized 199.5 g, a factor of 2.96, and it moved
    the flap-whirl speed from 41.0 to 50.0 m/s (a heavier pylon is MORE stable, because
    the rotor's polar inertia -- and so the gyroscopic coupling that drives whirl --
    comes from the blades and does not grow with it).

    Anything holding a mission Result can read the sized value, so this is the entry
    point for those callers and the fallback stays for the ones that cannot.
    """
    grp = ((getattr(res, "prop_info", None) or {}).get("motor") or {}).get("group_mass_kg")
    n = int(getattr(inp, "n_rotors", 4))
    return rotor_mass_kg(rotor_radius_m, n, group_mass_kg=grp) / n


def rotor_mass_kg(rotor_radius_m: float, n_rotors: int,
                  peak_torque_Nm: float | None = None,
                  group_mass_kg: float | None = None) -> float:
    """Motor + ESC + prop mass for all rotors, in descending order of trustworthiness.

    `group_mass_kg` — one rotor group already sized by `motor.size_motor`, which uses
        the measured regressions of Aerospace 2024, 11(8), 649 (mass within 10% of a
        30-motor catalogue, and reproducing that paper's own two instrumented motors to
        -17% and +10% here). This is the path the sizing loop takes.
    `peak_torque_Nm` — fallback shear-stress law kept for callers that have a torque but
        no sized motor. NOTE it takes a PEAK torque into a continuous-duty relation and
        therefore over-sizes; `motor.size_motor` is the correct entry point.
    neither — the original disk-area scaling, 0.12*(R/0.20)^2. That is a PROPELLER mass
        law (mass with disk area) applied to a group the motor dominates, and it is
        2-3x light. Kept only so nothing crashes without a torque.
    """
    if group_mass_kg and group_mass_kg > 0:
        return n_rotors * max(MIN_GROUP_MASS_KG, group_mass_kg)
    if peak_torque_Nm and peak_torque_Nm > 0:
        m_motor = peak_torque_Nm / MOTOR_TORQUE_DENSITY
        per_rotor = max(MIN_GROUP_MASS_KG, m_motor / MOTOR_MASS_FRACTION)
        return n_rotors * per_rotor
    per_rotor = 0.12 * (rotor_radius_m / 0.20) ** 2
    return n_rotors * per_rotor
