"""Proprotor WHIRL FLUTTER — the defining tiltrotor aeroelastic instability.

Whirl flutter is *the* tiltrotor design driver (the XV-15 / V-22 sizing case and
the reason tiltrotors are hard). At high forward speed the proprotor on a flexible
wing/pylon can go dynamically unstable: the nacelle axis precesses (whirls) in a
backward or forward mode, and the proprotor's own aerodynamic hub loads pump energy
into that whirl until a mode's damping crosses zero. The wing-flutter tools already
here (``aeroelasticity.py``, ``flutter_modal.py``) do NOT capture this — they model
the wing section, not the spinning proprotor on its pylon. This module adds it.

MODEL — classic rigid-proprotor / flexible-pylon whirl flutter
--------------------------------------------------------------
The 2-DOF gimballed-pylon model of Houbolt & Reed (NACA TR R-19). The nacelle at
the wingtip is free to PITCH (theta, about the spanwise axis) and YAW (psi, about
the vertical axis) on the wing's beam/torsion flexibility. The spinning proprotor
adds (a) a GYROSCOPIC coupling between pitch and yaw (polar inertia * spin rate),
and (b) quasi-steady aerodynamic HUB LOADS — a normal force and a hub moment that,
because the disk sits AHEAD of the pivot, feed a skew-symmetric pitch<->yaw
coupling and a speed-dependent negative damping. Sweeping airspeed V, we assemble
the 2-DOF (4-state) aeroelastic matrix, take its eigenvalues, and find the speed
where a whirl mode's damping first crosses zero => V_whirl_flutter.

The proprotor aerodynamic hub derivatives (Q_n normal force, Q_m hub moment) are
obtained here from a transparent quasi-steady blade-element strip integration over
the disk (first-harmonic azimuthal average) for a windmilling proprotor — the same
strip-theory route Houbolt & Reed took, and Ribner's "propeller in yaw" mechanism.

STIFFNESS / INERTIA — reused from the tool, not invented
--------------------------------------------------------
* Pylon PITCH stiffness  K_theta  <- wing TORSION  GJ at the tip  (GJ / L_semi):
  a wingtip nacelle nodding in the vertical plane twists the wing.
* Pylon YAW  stiffness   K_psi    <- wing BENDING  EI at the tip  (EI / L_semi):
  the wing's tip rotational stiffness resists the nacelle swinging fore/aft.
  (The tool carries vertical-bending EI, not chordwise EI, so this is a proxy;
  real chordwise bending is stiffer — stated in `idealizations`.)
  EI, GJ, L, rho come straight from ``aeroelasticity._wing_props`` (=> structures.py),
  so whirl flutter shares the SAME verified composite stiffnesses as every other
  aeroelastic check — single source, no re-derivation.
* Nacelle pitch/yaw inertia and rotor polar (spin) inertia are built from the
  rotor+nacelle mass (``propulsion.rotor_mass_kg``) and the pylon overhang geometry.
* Proprotor speed Omega = rotor_tip_speed / R; blade count, solidity, a0 from config/bemt.

HONEST SCOPE — a conceptual SCREEN, not CAMRAD/RCAS
---------------------------------------------------
Idealizations (all listed in the returned ``idealizations``): rigid proprotor (no
blade flap/lag/gimbal dynamics), quasi-steady proprotor aero at zero mean blade
loading (windmilling), uniform inflow, linear pylon springs from the two available
wing stiffnesses, a single flight condition, small structural damping assumed.
The aerodynamic-derivative MAGNITUDES are therefore approximate; the model's value
is the right STRUCTURE and TRENDS (stable at low V, a whirl mode destabilising above
a critical speed) and a first go/no-go margin vs the flight envelope. A comprehensive
rotor-dynamics analysis (elastic blades, unsteady aero, trim) is the next fidelity
step.

References
----------
* Houbolt, J.C. & Reed, W.H., "Propeller-Nacelle Whirl Flutter," NACA TR R-19
  (1962) / J. Aerospace Sciences 29(3):333-346.
* Reed, W.H., "Propeller-Rotor Whirl Flutter: A State-of-the-Art Review,"
  J. Sound & Vibration 4(3):526-544 (1966).
* Johnson, W., "Rotorcraft Aeromechanics," Cambridge Univ. Press (2013),
  ch. on proprotor whirl flutter (also "Helicopter Theory," 1980).
* Ribner, H.S., "Propellers in Yaw," NACA Report 820 (1945) — the propeller
  side-force / hub-moment derivatives underlying the aerodynamic coupling.
"""
from __future__ import annotations

import math

import numpy as np

# --- assumptions exposed as module constants (documented, easy to audit) ---
STRUCTURAL_DAMPING_ZETA = 0.03   # assumed pylon structural damping ratio per mode
NACELLE_STRUCT_FRACTION = 1.2    # PICKED: nacelle shell + tilt actuator + bearings mass as a
#                                  multiple of the rotor-group mass (order-of-magnitude). Sets
#                                  the whirling pitch/yaw inertia; see PROVENANCE_AUDIT.md.
# BLADE_MASS_FRACTION = 0.30 was here: the blades' share of the rotor-group mass.
# It was calibrated when the group mass came from a disk-area law, and when a motor
# regression took that slot the denominator changed meaning underneath it -- blade
# mass came out 29.93 g against 5.27 g from geometry, 5.7x, on a blade whose whole
# 2-blade APC-sized equivalent is 19-22 g INCLUDING the hub. Blade mass is now
# computed from geometry and material density (`blade_structure.blade_mass_kg`,
# 6.46 g/blade) and the group mass receives it, so the fraction has no readers left.
# Deleted rather than left at 0.30: a live constant is an invitation to divide by it
# again. `test_blade_mass_never_comes_from_a_fraction_again` guards the direction.
ROOT_CUTOUT = 0.15               # proprotor blade root cut-out (r/R), matches bemt.py


def _pylon_overhang_m(dv) -> float:
    """Pivot-to-disk distance a (m) — the whirl lever arm that turns a hub side force
    into a pivot moment. PICKED geometric estimate, anchored to real tiltrotor
    practice: the rotor plane sits ~0.5 R ahead of the wing/pylon elastic axis on
    the XV-15 (0.5*R term), plus a chord-scaled pivot-aft-of-LE offset (0.6*c term).
    It is NOT read from the CAD here on purpose: in the quad-boom layout the fore/aft
    rotor arms differ and the cruise (airplane-mode) shaft geometry is not the hover
    CAD, so a config-representative ~1 R estimate is the honest screen-level value.
    MEASURED SENSITIVITY (2026-08-28) — the value is uncertain but does not govern.
    There is a physical reason to think it could be larger here: on the XV-15 the pylon
    hangs off the WINGTIP and the elastic axis is the wing, so the lever is the pylon
    length; on this airframe the rotors sit on BOOMS running fore and aft from the wing,
    so a boom-root pivot would give a ~ the boom half-length (262 mm on the reference
    design, 1.5x the picked 172 mm). Sweeping the lever over that whole disagreement and
    beyond:

        a = 100 mm -> V_whirl 76.0 m/s   2.36x required
        a = 172 mm -> V_whirl 68.4 m/s   2.12x required   (picked)
        a = 262 mm -> V_whirl 60.7 m/s   1.88x required   (boom-root geometry)
        a = 360 mm -> V_whirl 54.0 m/s   1.68x required

    A 3.6x swing in the lever leaves the design clearing whirl flutter by 1.68-2.36x
    throughout. So this stays a picked constant on purpose: the honest treatment of an
    uncertain screen-level value is to measure whether it governs, not to replace it
    with a second estimate that looks more authoritative. It does not govern.
    See PROVENANCE_AUDIT.md for the ledger entry."""
    return 0.6 * dv.mean_chord_m + 0.5 * dv.rotor_radius_m


def _proprotor_hub_derivatives(R, Nb, sigma, a0, Omega, V, rho,
                               root=ROOT_CUTOUT, n_r=24):
    """Quasi-steady proprotor hub-load derivatives at airspeed V (windmilling).

    Strip-theory, first-harmonic azimuthal average (Houbolt-Reed / Ribner route).
    For a unit shaft angular displacement the disk sees a 1/rev change in local
    angle of attack; integrating the resulting blade lift over azimuth and radius
    gives two hub-load derivatives (per radian of shaft tilt):

        Q_n = normal force  perpendicular to the shaft, in the tilt plane  [N/rad]
        Q_m = hub moment    about the in-plane axis (the cross moment)     [N*m/rad]

    Derivation (windmilling => zero mean blade loading, c_l0 = 0):
      element chord c = sigma*pi*R/Nb; tangential speed U_T = Omega*r, axial U_P = V,
      W = hypot(U_T, U_P). A shaft tilt theta modulates U_T at 1/rev by V*theta*cos psi
      (the in-plane component of the freestream), which perturbs the inflow angle and
      hence the AoA by d(alpha) = (V^2/W^2)*theta*cos psi. The element lift is then
      dL = (1/2 rho W^2 c a0) d(alpha) = 1/2 rho c a0 V^2 * theta*cos psi: the local
      dynamic pressure W^2 CANCELS the V^2/W^2 tilt-to-AoA gain, leaving the FREESTREAM
      dynamic pressure 1/2 rho V^2 (the "propeller-as-a-fin" side-force scaling ~rho V^2,
      NOT rho (Omega R)^2). Resolving dL (perpendicular to W) into thrust (cos phi=U_T/W)
      and in-plane (sin phi=U_P/W) parts and averaging over azimuth (<cos^2>=<sin^2>=1/2):
        Q_n = 1/2 * Nb * integral( (U_P/W) * K(r) ) dr      (normal force)
        Q_m = 1/2 * Nb * integral( r*(U_T/W) * K(r) ) dr    (thrust-asymmetry moment)
      with K(r) = 1/2 rho c a0 V^2.  (Ribner NACA Rep. 820, propeller-in-yaw; Houbolt &
      Reed 1962; Johnson, *Rotorcraft Aeromechanics* ch. 19.)  This is DELIBERATELY a
      V^2 (not W^2) derivative — see the inline note; contrast whirl_delta3.M_theta,
      whose W^2 is correct there because delta-3 is a direct feather (d alpha = d theta).
    """
    c = sigma * math.pi * R / Nb            # representative blade chord from solidity
    dr = (1.0 - root) * R / n_r
    Q_n = 0.0
    Q_m = 0.0
    for i in range(n_r):
        x = root + (i + 0.5) * (1.0 - root) / n_r
        r = x * R
        U_T = Omega * r
        U_P = V
        W = math.hypot(U_T, U_P)
        if W < 1e-9:
            continue
        # Lift perturbation per unit shaft-TILT angle. NOTE (do not "fix" to W^2):
        # a shaft tilt is NOT a blade feather. It modulates the in-plane velocity by
        # dU_T = V*theta*cos(psi), which perturbs the inflow angle and hence AoA by
        # d(alpha) = -(U_P/W^2)*dU_T = (V^2/W^2)*theta*cos(psi). The element lift is
        # dL = (1/2 rho W^2 c a0)*d(alpha) = (1/2 rho W^2 c a0)*(V^2/W^2)*theta =
        # 1/2 rho c a0 V^2 * theta — the local dynamic pressure W^2 CANCELS against
        # the V^2/W^2 tilt-to-AoA gain, leaving the freestream q = 1/2 rho V^2. This
        # is the physically-correct "propeller-as-a-fin" side-force scaling ~rho V^2
        # (Ribner, NACA Rep. 820, propeller-in-yaw; Houbolt & Reed 1962; Johnson,
        # *Rotorcraft Aeromechanics* ch. 19). It is DELIBERATELY different from
        # whirl_delta3.M_theta, which uses 1/2 rho W^2 because a delta-3 pitch-flap
        # coupling IS a direct feather (d(alpha) = d(theta), no V^2/W^2 gain).
        K = 0.5 * rho * c * a0 * V * V       # lift-perturbation scale (per element)
        Q_n += (U_P / W) * K * dr
        Q_m += r * (U_T / W) * K * dr
    Q_n *= 0.5 * Nb
    Q_m *= 0.5 * Nb
    return Q_n, Q_m


def _whirl_matrices(V, P):
    """Assemble the 2-DOF (pitch theta, yaw psi) mass/damping/stiffness matrices at
    airspeed V. States order [theta, psi]. See module docstring for the derivation;
    the aerodynamic terms use the effective-AoA form alpha = angle - (a/V)*rate so
    the pivot-overhang motion supplies the (destabilising, ~ -a^2 Q_n / V) aero
    damping that eventually overwhelms the structural damping = whirl flutter."""
    I_t, I_p = P["I_theta"], P["I_psi"]
    K_t, K_p = P["K_theta"], P["K_psi"]
    C_t, C_p = P["C_theta"], P["C_psi"]
    a, gyro = P["a"], P["I_P_Omega"]         # overhang, gyroscopic coupling I_P*Omega

    Q_n, Q_m = _proprotor_hub_derivatives(P["R"], P["Nb"], P["sigma"], P["a0"],
                                          P["Omega"], max(V, 1e-3), P["rho"])

    M = np.diag([I_t, I_p])
    # Stiffness: +a*Q_n direct (propeller-ahead-of-pivot aero spring) on the diagonal,
    # -/+ Q_m skew (the pitch<->yaw cross moment) off-diagonal — the whirl coupling.
    K = np.array([[K_t + a * Q_n, -Q_m],
                  [Q_m,            K_p + a * Q_n]])
    # Damping: structural C minus the aero term a^2 Q_n / V (grows ~ V => destabilising),
    # gyroscopic +/- (I_P Omega) plus its small aero companion a Q_m / V off-diagonal.
    aero_damp = a * a * Q_n / max(V, 1e-3)
    cross = gyro + a * Q_m / max(V, 1e-3)
    C = np.array([[C_t - aero_damp, cross],
                  [-cross,          C_p - aero_damp]])
    return M, C, K


def _state_matrix(V, P):
    """First-order state matrix A (4x4) for x = [theta, psi, theta', psi']."""
    M, C, K = _whirl_matrices(V, P)
    Minv = np.linalg.inv(M)
    A = np.zeros((4, 4))
    A[:2, 2:] = np.eye(2)
    A[2:, :2] = -Minv @ K
    A[2:, 2:] = -Minv @ C
    return A


def _whirl_direction(vec, Omega):
    """Classify a whirl eigenvector as backward / forward relative to the rotor spin.

    The nacelle-axis tip traces (Y,Z) ~ (psi, -theta) in the disk plane; for a mode
    ~ exp(i*omega*t) (omega>0) its orbital sense is sign(theta*psi' - psi*theta')
    = -sign(Im(conj(theta)*psi)) (see e.g. Reed 1966). The rotor spins in the
    +y->+z sense (sign of Omega); a tip whirl in the SAME sense is 'forward', the
    OPPOSITE sense is 'backward' — the classic unstable proprotor mode."""
    theta, psi = complex(vec[0]), complex(vec[1])
    tip_sense = -(np.conj(theta) * psi).imag       # orbital sense of the axis tip
    if abs(tip_sense) < 1e-12:
        return "indeterminate"
    same = (tip_sense > 0) == (Omega > 0)
    return "forward" if same else "backward"


def whirl_flutter(dv, inp, res, v_max: float = 160.0, v_step: float = 1.0,
                  dive_factor: float | None = None,
                  flutter_margin: float | None = None) -> dict:
    """Proprotor whirl-flutter screen for the wingtip nacelle.

    Sweeps airspeed, assembles the Houbolt-Reed 2-DOF pitch/yaw pylon model with
    gyroscopic + quasi-steady proprotor aero, eigen-solves at each speed, tracks the
    least-stable whirl mode, and returns the speed where its damping crosses zero.

    Returns a dict with V_whirl_flutter_ms (inf if none in range), the whirl
    frequency & direction, the pylon modal data, and the clearance verdict vs the
    required speed (flutter_margin * V_dive, V_dive = dive_factor * V_cruise — the
    same FAR-23.629 rule ``aeroelasticity.aeroelastic_summary`` uses).
    """
    from .config import DIVE_FACTOR, FLUTTER_MARGIN
    dive_factor = DIVE_FACTOR if dive_factor is None else float(dive_factor)
    flutter_margin = FLUTTER_MARGIN if flutter_margin is None else float(flutter_margin)
    from . import aeroelasticity as ae
    from . import bemt
    from .propulsion import rotor_group_mass_per_rotor, rotor_mass_kg

    wp = ae._wing_props(dv, inp, res)         # EI, GJ, c, L (semi-span), rho, ...
    EI, GJ, L, rho = wp["EI"], wp["GJ"], wp["L"], wp["rho"]

    # --- geometry / proprotor operating point -----------------------------------
    R = dv.rotor_radius_m
    Nb = int(getattr(inp, "rotor_blades", 2))
    sigma = float(getattr(inp, "rotor_solidity", 0.10))
    a0 = bemt.CL_ALPHA                        # blade lift-curve slope (reuse bemt)
    v_tip = float(getattr(inp, "rotor_tip_speed_ms", 110.0))
    Omega = v_tip / R                         # representative proprotor speed (rad/s)
    a = _pylon_overhang_m(dv)                 # pivot->disk lever arm

    # --- masses & inertias -------------------------------------------------------
    # The SIZED group, not the disk-area fallback that rotor_mass_kg's own
    # docstring calls "2-3x light" -- this module was taking that path, so the
    # nacelle on the wingtip was a third of the real one (67.5 g vs 199.5 g).
    m_rotor = rotor_group_mass_per_rotor(inp, res, R)    # motor+ESC+prop, per rotor
    m_nac = m_rotor + NACELLE_STRUCT_FRACTION * m_rotor        # + nacelle/tilt structure
    # Nacelle pitch/yaw inertia about the wingtip pivot: point mass at overhang a
    # plus the proprotor's own transverse inertia (~1/4 m R^2, disk about a diameter).
    I_transverse = 0.25 * m_rotor * R ** 2
    I_theta = I_psi = m_nac * a ** 2 + I_transverse
    # Rotor polar (spin) inertia: blades as rods 0->R, I_P = 1/3 * m_blades * R^2.
    # Blades from their OWN geometry and material, not a fraction of the rotor
    # group. The fraction was calibrated against a disk-area rotor mass that has
    # since been replaced by a motor regression, leaving the blade 1.6x heavy --
    # which showed up here as a 3% flap-whirl margin where the real one is 27%.
    from .blade_structure import rotor_blades_mass_kg
    m_blades = rotor_blades_mass_kg(dv, inp)
    I_P = (1.0 / 3.0) * m_blades * R ** 2
    I_P_Omega = I_P * Omega                    # gyroscopic coupling magnitude

    # --- pylon stiffness from the reused wing stiffnesses ------------------------
    K_theta = GJ / L                           # pitch  <- wing torsion  (tip torsional spring)
    K_psi = EI / L                             # yaw    <- wing bending   (tip bending  spring)
    # small assumed structural damping, C = 2 zeta sqrt(K I) per mode
    C_theta = 2 * STRUCTURAL_DAMPING_ZETA * math.sqrt(max(K_theta * I_theta, 0.0))
    C_psi = 2 * STRUCTURAL_DAMPING_ZETA * math.sqrt(max(K_psi * I_psi, 0.0))

    w_theta = math.sqrt(K_theta / I_theta)     # pylon pitch natural freq (rad/s)
    w_psi = math.sqrt(K_psi / I_psi)           # pylon yaw natural freq (rad/s)

    P = {"I_theta": I_theta, "I_psi": I_psi, "K_theta": K_theta, "K_psi": K_psi,
         "C_theta": C_theta, "C_psi": C_psi, "a": a, "I_P_Omega": I_P_Omega,
         "R": R, "Nb": Nb, "sigma": sigma, "a0": a0, "Omega": Omega, "rho": rho}

    # --- required clearance speed (same rule as aeroelasticity.aeroelastic_summary)
    v_cruise = inp.mission.cruise_speed_ms
    v_dive = dive_factor * v_cruise
    v_req = flutter_margin * v_dive

    # --- airspeed sweep: track the least-stable oscillatory (whirl) mode ---------
    v_flutter = float("inf")
    f_flutter = 0.0
    direction = "n/a"
    damping_low = None
    prev_g = None
    prev_V = None
    # frequency/direction of the least-stable mode at the end of the sweep (for the
    # no-flutter-in-range report)
    last_freq = 0.0
    last_dir = "n/a"
    for V in np.arange(max(v_step, 1.0), v_max + 1e-9, v_step):
        A = _state_matrix(float(V), P)
        eig, vecs = np.linalg.eig(A)
        osc = [(i, e) for i, e in enumerate(eig) if e.imag > 1e-6]   # omega > 0 modes
        if not osc:
            continue
        # least-stable oscillatory mode = largest real part
        i_crit, e_crit = max(osc, key=lambda t: t[1].real)
        g = float(e_crit.real)
        last_freq = abs(float(e_crit.imag)) / (2 * math.pi)
        last_dir = _whirl_direction(vecs[:2, i_crit], Omega)
        if damping_low is None:
            damping_low = g                      # damping at the lowest swept speed
        if prev_g is not None and prev_g < 0.0 <= g:   # damping crossed zero -> flutter
            frac = -prev_g / (g - prev_g) if g != prev_g else 0.0
            v_flutter = prev_V + frac * (float(V) - prev_V)
            f_flutter = last_freq
            direction = last_dir
            break
        prev_g, prev_V = g, float(V)

    no_flutter = not math.isfinite(v_flutter)
    if no_flutter and damping_low is not None and damping_low >= 0.0:
        # already unstable at the lowest swept speed: a RISING zero-crossing never occurs,
        # so the design flutters at/below the minimum speed -> must NOT read as flutter-free.
        v_flutter = max(v_step, 1.0)
        f_flutter, direction = last_freq, last_dir
        no_flutter = False
    elif no_flutter:                             # genuinely flutter-free: report mode at v_max
        f_flutter = last_freq
        direction = last_dir

    mu_flutter = (v_flutter / (Omega * R)) if math.isfinite(v_flutter) else float("nan")
    clears = (not math.isfinite(v_flutter)) or (v_flutter >= v_req)

    return {
        "V_whirl_flutter_ms": v_flutter,
        "no_flutter_in_range": no_flutter,
        "whirl_frequency_Hz": f_flutter,
        "whirl_direction": direction,
        "advance_ratio_at_flutter": mu_flutter,
        # flight envelope / clearance
        "V_cruise_ms": v_cruise,
        "V_dive_ms": v_dive,
        "V_required_ms": v_req,
        "margin_vs_V_dive": (v_flutter / v_dive) if math.isfinite(v_flutter) else float("inf"),
        "margin_vs_required": (v_flutter / v_req) if math.isfinite(v_flutter) else float("inf"),
        "clear": bool(clears),
        # diagnostics
        "damping_low_speed": damping_low if damping_low is not None else 0.0,
        "pylon_pitch_freq_Hz": w_theta / (2 * math.pi),
        "pylon_yaw_freq_Hz": w_psi / (2 * math.pi),
        "K_theta_pitch_Nm_rad": K_theta,
        "K_psi_yaw_Nm_rad": K_psi,
        "I_theta_pitch_kgm2": I_theta,
        "I_polar_spin_kgm2": I_P,
        "overhang_a_m": a,
        "Omega_rad_s": Omega,
        "v_max_swept_ms": v_max,
        "method": ("Houbolt-Reed 2-DOF rigid-proprotor / flexible-pylon whirl flutter; "
                   "gyroscopic + quasi-steady strip-theory proprotor hub loads"),
        "idealizations": [
            "rigid proprotor (no blade flap/lag/gimbal dynamics)",
            "quasi-steady proprotor aero at zero mean blade loading (windmilling); "
            "a powered/loaded proprotor raises the hub derivatives and LOWERS V_whirl",
            "uniform inflow, no wake/induced-velocity model",
            "linear pylon springs: pitch<-wing GJ, yaw<-wing EI (vertical-bending "
            "EI is a proxy for the stiffer chordwise bending)",
            f"assumed structural damping zeta={STRUCTURAL_DAMPING_ZETA} per mode",
            "single flight condition; proprotor speed fixed at tip_speed/R",
            "conceptual SCREEN — not a CAMRAD/RCAS comprehensive rotor-dynamics analysis",
        ],
        "references": [
            "Houbolt & Reed, NACA TR R-19 (1962)",
            "Reed, J. Sound Vib. 4(3):526-544 (1966)",
            "Johnson, Rotorcraft Aeromechanics (2013)",
            "Ribner, Propellers in Yaw, NACA Rep. 820 (1945)",
        ],
    }
