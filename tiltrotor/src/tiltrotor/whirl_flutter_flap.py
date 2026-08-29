"""Proprotor whirl flutter WITH rotor flap / gimbal dynamics — a fidelity step up.

The sibling module :mod:`tiltrotor.whirl_flutter` models the *rigid*-proprotor
Houbolt-Reed problem: only the nacelle PITCH (theta) and YAW (psi) move, and the
spinning disk is a rigid gyro bolted to the pylon. Real high-speed tiltrotors
(XV-15, V-22) do NOT use rigid proprotors — they use **gimballed / flapping**
proprotors, and the blade FLAP degrees of freedom are the actual whirl-flutter
design driver. A gimballed rotor's tip-path-plane (TPP) can tilt on its gimbal
spring; that flap motion couples gyroscopically and aerodynamically to the pylon,
and it is the flap regressing mode (near ``(nu_beta - 1)*Omega`` in the fixed
frame) beating against the pylon whirl mode that sets the flutter speed. This
module adds those flap DOF and compares the coupled flutter speed to the rigid
baseline.

MODEL — coupled pylon (2-DOF) + gimbal flap (2-DOF), 4-DOF / 8-state
--------------------------------------------------------------------
States  q = [theta, psi, beta_c, beta_s]:

* ``theta`` nacelle pitch, ``psi`` nacelle yaw — the SAME pylon springs/inertias
  the rigid model builds (reused verbatim from ``whirl_flutter`` so the pylon
  natural frequencies are identical and the comparison isolates the flap effect).
* ``beta_c, beta_s`` cyclic flap (gimbal TPP tilt) in the NON-rotating frame —
  the multiblade / gimbal representation (Johnson, Coleman-Feingold). ``beta_c``
  tilts the disk in the pitch plane, ``beta_s`` in the yaw plane, so the total
  aerodynamic disk tilt is ``theta+beta_c`` and ``psi+beta_s``.

Physics captured (all dimensional, assembled as M q'' + C q' + K q = 0):

1. **Flap gyroscopic dynamics.** Treating the gimbal as a spinning disk of polar
   inertia ``I_P`` and diametral inertia ``I_d = I_P/2`` (uniform-rotor value; the
   ``2`` is exactly the multiblade Coriolis coefficient), the fixed-frame cyclic
   flap carries the ``+/- I_P*Omega`` Coriolis coupling between ``beta_c`` and
   ``beta_s`` that yields the flap regressing ``(nu-1)Omega`` and advancing
   ``(nu+1)Omega`` modes.
2. **Gimbal spring.** Flap frequency ``nu = gimbal_freq_ratio`` (per rev, ~1.0 for
   a gimballed rotor) sets the spring ``K_g = I_d*Omega^2*(nu^2-1)``. That spring
   is the ONLY tilt moment the (ideal, frictionless) gimbal transmits to the pylon
   — the rotor's aerodynamic HUB PITCHING MOMENT (``Q_m``) no longer loads the
   pylon directly as in the rigid model; it flaps the gimbal instead, and only
   ``K_g*beta`` reaches the pylon. Likewise the rotor's gyroscopic reaction routes
   through flap rather than coupling pitch<->yaw directly. This re-routing is the
   essential higher-fidelity difference.
3. **Flap aero damping.** Quasi-steady strip-theory flap damping ``C_f`` (the
   classic ``gamma/8`` Lock-number damping, here integrated over the disk with the
   SAME (Nb/2) cyclic convention as the hub derivatives) resists ``beta_c', beta_s'``.
4. **Shared aero.** The disk hub NORMAL/SIDE force ``Q_n`` (transmitted through the
   hub bearing regardless of the gimbal) still loads the pylon through the overhang
   ``a``; because the effective disk angle now includes flap, ``Q_n`` also feeds
   flap back to the pylon.  ``Q_n``, ``Q_m`` come straight from
   ``whirl_flutter._proprotor_hub_derivatives`` (quasi-steady, windmilling,
   Ribner/Houbolt-Reed strip theory) so both models share one aerodynamic source.

Sweeping airspeed V, we assemble the 8x8 state matrix, eigen-solve, track the
least-stable oscillatory mode, and report the speed where its damping crosses zero
=> ``V_whirl_flutter_flap``, next to the rigid baseline.

HONEST SCOPE — a conceptual higher-fidelity SCREEN, not CAMRAD/RCAS
------------------------------------------------------------------
Idealizations (returned in ``idealizations``): linear cyclic-flap (gimbal)
representation, quasi-steady blade aero at zero mean loading (windmilling),
uniform inflow, an IDEAL gimbal (spring + centrifugal only; no lag, no delta-3,
no elastic blade bending/torsion, no pitch-flap coupling), pylon springs from the
two available wing stiffnesses, a single flight condition. The flap frequency
``nu`` is an input, not derived from blade structure. The result is the right
STRUCTURE and TRENDS (a flap-regressing mode coupling to pylon whirl, shifting the
flutter speed up or down) and a first go/no-go margin — not a comprehensive
rotor-dynamics analysis with elastic blades, unsteady aero and trim.

References
----------
* Johnson, W., "Rotorcraft Aeromechanics," Cambridge Univ. Press (2013), and
  "Helicopter Theory," Princeton (1980) — proprotor whirl-flutter and gimballed /
  flapping rotor dynamics (multiblade coordinates, flap regressing/advancing).
* Kvaternik, R.G. & Kohn, J.S., "An Experimental and Analytical Investigation of
  Proprotor Whirl Flutter," NASA TP-1047 (also TN D-7677), 1977.
* Reed, W.H., "Propeller-Rotor Whirl Flutter: A State-of-the-Art Review,"
  J. Sound & Vibration 4(3):526-544 (1966).
* Houbolt, J.C. & Reed, W.H., "Propeller-Nacelle Whirl Flutter," NACA TR R-19
  (1962) — the rigid-proprotor baseline this module extends.
"""
from __future__ import annotations

import math

import numpy as np

# Reuse the rigid model's helpers + assumptions verbatim (do NOT re-derive) so the
# pylon and the shared aerodynamics are identical between the two models.
from . import whirl_flutter as _wf
from .whirl_flutter import (
    NACELLE_STRUCT_FRACTION,
    ROOT_CUTOUT,
    STRUCTURAL_DAMPING_ZETA,
    _proprotor_hub_derivatives,
    _pylon_overhang_m,
    _whirl_direction,
)


def _flap_aero_damping(R, Nb, sigma, a0, Omega, V, rho,
                       root=ROOT_CUTOUT, n_r=24):
    """Quasi-steady cyclic-flap aerodynamic damping C_f  [N*m*s/rad].

    A blade flapping at rate beta_dot gains an out-of-plane velocity ~ r*beta_dot,
    an angle-of-attack change ~ r*beta_dot/W, hence a lift change and a restoring
    flap moment  r*dL.  Integrating over the blade and averaging over azimuth with
    the SAME (Nb/2) first-harmonic cyclic convention used for the hub derivatives
    gives the generalized cyclic flap damping.  In hover (W->Omega*r) this reduces
    exactly to the classic  gamma/8 * I_beta * Omega  Lock-number flap damping.
    """
    c = sigma * math.pi * R / Nb
    dr = (1.0 - root) * R / n_r
    Cf = 0.0
    for i in range(n_r):
        x = root + (i + 0.5) * (1.0 - root) / n_r
        r = x * R
        W = math.hypot(Omega * r, V)
        Cf += 0.5 * rho * c * a0 * W * r * r * dr
    return 0.5 * Nb * Cf


def _flap_pylon_params(dv, inp, res, gimbal_freq_ratio):
    """Build every constant of the coupled pylon+flap model.

    The pylon block (I_theta, K_theta, C_theta, a, Q_n/Q_m source, Omega ...) is
    reconstructed EXACTLY as ``whirl_flutter.whirl_flutter`` builds it, so the two
    models share the same pylon.  The flap block adds the gimbal inertia/spring.
    """
    from . import aeroelasticity as ae
    from . import bemt
    from .propulsion import rotor_group_mass_per_rotor, rotor_mass_kg

    wp = ae._wing_props(dv, inp, res)
    EI, GJ, L, rho = wp["EI"], wp["GJ"], wp["L"], wp["rho"]

    R = dv.rotor_radius_m
    Nb = int(getattr(inp, "rotor_blades", 2))
    sigma = float(getattr(inp, "rotor_solidity", 0.10))
    a0 = bemt.CL_ALPHA
    v_tip = float(getattr(inp, "rotor_tip_speed_ms", 110.0))
    Omega = v_tip / R
    a = _pylon_overhang_m(dv)

    # masses & inertias (identical to the rigid model) -----------------------
    # The SIZED group, not the disk-area fallback that rotor_mass_kg's own
    # docstring calls "2-3x light" -- this module was taking that path, so the
    # nacelle on the wingtip was a third of the real one (67.5 g vs 199.5 g).
    m_rotor = rotor_group_mass_per_rotor(inp, res, R)
    m_nac = m_rotor + NACELLE_STRUCT_FRACTION * m_rotor
    I_transverse = 0.25 * m_rotor * R ** 2
    I_theta = I_psi = m_nac * a ** 2 + I_transverse
    # Blades from their OWN geometry and material, not a fraction of the rotor
    # group. The fraction was calibrated against a disk-area rotor mass that has
    # since been replaced by a motor regression, leaving the blade 1.6x heavy --
    # which showed up here as a 3% flap-whirl margin where the real one is 27%.
    from .blade_structure import rotor_blades_mass_kg
    m_blades = rotor_blades_mass_kg(dv, inp)
    I_P = (1.0 / 3.0) * m_blades * R ** 2          # rotor polar (spin) inertia
    I_P_Omega = I_P * Omega                         # gyroscopic coupling magnitude

    # gimbal flap block ------------------------------------------------------
    I_d = 0.5 * I_P                                 # diametral flap inertia (I_P/2)
    nu = float(gimbal_freq_ratio)                   # flap frequency / Omega
    K_g = I_d * Omega ** 2 * (nu ** 2 - 1.0)        # gimbal spring (can be <0 if nu<1)

    # pylon springs & structural damping (reused wing stiffnesses) -----------
    K_theta = GJ / L
    K_psi = EI / L
    C_theta = 2 * STRUCTURAL_DAMPING_ZETA * math.sqrt(max(K_theta * I_theta, 0.0))
    C_psi = 2 * STRUCTURAL_DAMPING_ZETA * math.sqrt(max(K_psi * I_psi, 0.0))

    return {
        "I_theta": I_theta, "I_psi": I_psi, "K_theta": K_theta, "K_psi": K_psi,
        "C_theta": C_theta, "C_psi": C_psi, "a": a,
        "I_P": I_P, "I_P_Omega": I_P_Omega, "I_d": I_d, "K_g": K_g, "nu": nu,
        "R": R, "Nb": Nb, "sigma": sigma, "a0": a0, "Omega": Omega, "rho": rho,
        "w_theta": math.sqrt(K_theta / I_theta), "w_psi": math.sqrt(K_psi / I_psi),
    }


def _flap_matrices(V, P):
    """Assemble the 4-DOF (theta, psi, beta_c, beta_s) M, C, K at airspeed V.

    See the module docstring for the derivation.  Effective aerodynamic disk
    angles (per plane) are  Phi = (pylon tilt + flap tilt) - (a/V)*pylon_rate ;
    the hub side force Q_n loads the pylon through the overhang a, the hub pitching
    moment Q_m flaps the gimbal, and the gimbal spring K_g feeds flap back to the
    pylon.  Rows: 0=theta, 1=psi, 2=beta_c, 3=beta_s.
    """
    Vc = max(V, 1e-3)
    I_t, I_p = P["I_theta"], P["I_psi"]
    K_t, K_p = P["K_theta"], P["K_psi"]
    C_t, C_p = P["C_theta"], P["C_psi"]
    a = P["a"]
    I_d, K_g = P["I_d"], P["K_g"]
    gyro = P["I_P_Omega"]

    Q_n, Q_m = _proprotor_hub_derivatives(P["R"], P["Nb"], P["sigma"], P["a0"],
                                          P["Omega"], Vc, P["rho"])
    C_f = _flap_aero_damping(P["R"], P["Nb"], P["sigma"], P["a0"],
                             P["Omega"], Vc, P["rho"])

    aQn_V = a * a * Q_n / Vc          # pylon overhang aero damping (destabilizing)
    aQm_V = a * Q_m / Vc              # aero companion of the cross moment

    M = np.zeros((4, 4))
    C = np.zeros((4, 4))
    K = np.zeros((4, 4))

    # --- mass ---------------------------------------------------------------
    M[0, 0] = I_t
    M[1, 1] = I_p
    M[2, 2] = I_d;  M[2, 0] = I_d     # flap carries shaft pitch accel (abs. disk)
    M[3, 3] = I_d;  M[3, 1] = I_d     # flap carries shaft yaw accel

    # --- damping ------------------------------------------------------------
    # pylon: structural minus overhang aero damping (gyro removed -> now via flap)
    C[0, 0] = C_t - aQn_V
    C[1, 1] = C_p - aQn_V
    # flap beta_c eq: flap damping + gyroscopic -I_P*Omega on (psi', beta_s')
    #                 + aero-cross companion -a*Qm/V on psi'
    C[2, 2] = C_f
    C[2, 1] = -gyro - aQm_V
    C[2, 3] = -gyro
    # flap beta_s eq: mirror with +gyro / +a*Qm/V on (theta', beta_c')
    C[3, 3] = C_f
    C[3, 0] = gyro + aQm_V
    C[3, 2] = gyro

    # --- stiffness ----------------------------------------------------------
    # pylon: structural + normal-force aero spring a*Qn; flap coupling a*Qn - K_g
    K[0, 0] = K_t + a * Q_n
    K[0, 2] = a * Q_n - K_g
    K[1, 1] = K_p + a * Q_n
    K[1, 3] = a * Q_n - K_g
    # flap beta_c: gimbal spring + aero cross moment Q_m from the yaw plane
    K[2, 2] = K_g
    K[2, 1] = Q_m
    K[2, 3] = Q_m
    # flap beta_s: gimbal spring + aero cross moment -Q_m from the pitch plane
    K[3, 3] = K_g
    K[3, 0] = -Q_m
    K[3, 2] = -Q_m

    return M, C, K


def _flap_state_matrix(V, P):
    """First-order 8x8 state matrix for x = [q, q'], q = [theta, psi, beta_c, beta_s]."""
    M, C, K = _flap_matrices(V, P)
    Minv = np.linalg.inv(M)
    A = np.zeros((8, 8))
    A[:4, 4:] = np.eye(4)
    A[4:, :4] = -Minv @ K
    A[4:, 4:] = -Minv @ C
    return A


def hub_flap_frequency_ratio(dv, inp, res) -> float:
    """The flap frequency ratio for the hub this aircraft HAS (see `config.rotor_hub`).

    "rigid": the blade's own computed first flap mode
    (`blade_structure.blade_dynamics`). "gimballed": `config.GIMBAL_FREQ_RATIO_ASSUMED`,
    which a gimbal spring sets. The default is rigid because the parts list has no
    gimbal in it -- see the note on `config.rotor_hub`.
    """
    from .config import GIMBAL_FREQ_RATIO_ASSUMED
    hub = str(getattr(inp, "rotor_hub", "rigid")).lower()
    if hub.startswith("gimbal"):
        return float(GIMBAL_FREQ_RATIO_ASSUMED)
    try:
        from .blade_structure import blade_dynamics
        return float(blade_dynamics(dv, inp, res)["gimbal_freq_ratio_computed"])
    except Exception:
        return float(GIMBAL_FREQ_RATIO_ASSUMED)      # conservative fallback


def whirl_flutter_flap(dv, inp, res, gimbal_freq_ratio: float | None = None,
                       v_max: float = 200.0, v_step: float = 0.5,
                       dive_factor: float | None = None,
                       flutter_margin: float | None = None) -> dict:
    """Gimballed-proprotor whirl-flutter screen (pylon + rotor flap), vs the rigid baseline.

    Builds the coupled 4-DOF (nacelle pitch/yaw + cyclic gimbal flap) model on the
    SAME pylon the rigid ``whirl_flutter`` uses, sweeps airspeed, eigen-solves the
    8x8 state matrix at each speed, tracks the least-stable oscillatory (whirl)
    mode, and returns the speed where its damping crosses zero.  Also runs the
    rigid-proprotor baseline for a direct comparison — flap dynamics can shift the
    flutter speed UP or DOWN; the result is reported honestly either way.

    Parameters
    ----------
    gimbal_freq_ratio : flap frequency / Omega (``nu_beta``).  ~1.0 for a gimballed
        proprotor (a small gimbal spring puts it just above 1.0, e.g. 1.05).

    Returns a dict with ``V_whirl_flutter_flap_ms`` (inf if none in range), the
    whirl frequency & direction, the flap frequency ratio used, the flap
    regressing/advancing mode frequencies, the clearance verdict vs the required
    speed, AND the full rigid baseline dict under ``rigid_baseline`` plus the
    flap/rigid speed ratio.
    """
    from .config import DIVE_FACTOR, FLUTTER_MARGIN
    # the ratio for the hub this aircraft HAS -- see `hub_flap_frequency_ratio`
    gimbal_freq_ratio = (hub_flap_frequency_ratio(dv, inp, res)
                         if gimbal_freq_ratio is None else float(gimbal_freq_ratio))
    dive_factor = DIVE_FACTOR if dive_factor is None else float(dive_factor)
    flutter_margin = FLUTTER_MARGIN if flutter_margin is None else float(flutter_margin)
    P = _flap_pylon_params(dv, inp, res, gimbal_freq_ratio)
    Omega, R = P["Omega"], P["R"]
    nu = P["nu"]

    # required clearance speed (same FAR-23.629 rule the rigid model / aeroelasticity use)
    v_cruise = inp.mission.cruise_speed_ms
    v_dive = dive_factor * v_cruise
    v_req = flutter_margin * v_dive

    v_flutter = float("inf")
    f_flutter = 0.0
    direction = "n/a"
    damping_low = None
    prev_g = None
    prev_V = None
    last_freq = 0.0
    last_dir = "n/a"
    for V in np.arange(max(v_step, 0.5), v_max + 1e-9, v_step):
        A = _flap_state_matrix(float(V), P)
        eig, vecs = np.linalg.eig(A)
        osc = [(i, e) for i, e in enumerate(eig) if e.imag > 1e-6]
        if not osc:
            continue
        i_crit, e_crit = max(osc, key=lambda t: t[1].real)
        g = float(e_crit.real)
        last_freq = abs(float(e_crit.imag)) / (2 * math.pi)
        last_dir = _whirl_direction(vecs[:2, i_crit], Omega)   # classify from pylon (theta,psi)
        if damping_low is None:
            damping_low = g
        if prev_g is not None and prev_g < 0.0 <= g:
            frac = -prev_g / (g - prev_g) if g != prev_g else 0.0
            v_flutter = prev_V + frac * (float(V) - prev_V)
            f_flutter = last_freq
            direction = last_dir
            break
        prev_g, prev_V = g, float(V)

    no_flutter = not math.isfinite(v_flutter)
    if no_flutter and damping_low is not None and damping_low >= 0.0:
        # unstable already at the lowest swept speed -> flutters at/below it; a rising
        # zero-crossing never fires, so guard against a false "clear" verdict.
        v_flutter = max(v_step, 0.5)
        f_flutter, direction = last_freq, last_dir
        no_flutter = False
    elif no_flutter:
        f_flutter = last_freq
        direction = last_dir

    clears = no_flutter or (v_flutter >= v_req)
    mu_flutter = (v_flutter / (Omega * R)) if math.isfinite(v_flutter) else float("nan")

    # rigid-proprotor baseline for a direct, honest comparison ----------------
    rigid = _wf.whirl_flutter(dv, inp, res, dive_factor=dive_factor,
                              flutter_margin=flutter_margin)
    v_rigid = rigid["V_whirl_flutter_ms"]
    if math.isfinite(v_flutter) and math.isfinite(v_rigid) and v_rigid > 0:
        ratio = v_flutter / v_rigid
    else:
        ratio = float("nan")

    # fixed-frame flap mode frequencies (regressing/advancing) for reporting ---
    f_flap_regress_Hz = abs(nu - 1.0) * Omega / (2 * math.pi)
    f_flap_advance_Hz = (nu + 1.0) * Omega / (2 * math.pi)

    return {
        "V_whirl_flutter_flap_ms": v_flutter,
        "no_flutter_in_range": no_flutter,
        "whirl_frequency_Hz": f_flutter,
        "whirl_direction": direction,
        "advance_ratio_at_flutter": mu_flutter,
        # flap / gimbal characterization
        "gimbal_freq_ratio_nu": nu,
        "flap_frequency_rad_s": nu * Omega,
        "flap_frequency_Hz": nu * Omega / (2 * math.pi),
        "flap_regressing_Hz": f_flap_regress_Hz,
        "flap_advancing_Hz": f_flap_advance_Hz,
        "gimbal_spring_Nm_rad": P["K_g"],
        "I_flap_diametral_kgm2": P["I_d"],
        # flight envelope / clearance
        "V_cruise_ms": v_cruise,
        "V_dive_ms": v_dive,
        "V_required_ms": v_req,
        "margin_vs_V_dive": (v_flutter / v_dive) if math.isfinite(v_flutter) else float("inf"),
        "margin_vs_required": (v_flutter / v_req) if math.isfinite(v_flutter) else float("inf"),
        "clear": bool(clears),
        # direct comparison to the rigid baseline
        "V_whirl_flutter_rigid_ms": v_rigid,
        "flap_over_rigid_ratio": ratio,
        "rigid_baseline": rigid,
        # diagnostics
        "damping_low_speed": damping_low if damping_low is not None else 0.0,
        "pylon_pitch_freq_Hz": P["w_theta"] / (2 * math.pi),
        "pylon_yaw_freq_Hz": P["w_psi"] / (2 * math.pi),
        "Omega_rad_s": Omega,
        "overhang_a_m": P["a"],
        "v_max_swept_ms": v_max,
        "method": ("Coupled pylon(2-DOF)+gimbal-flap(2-DOF cyclic) whirl flutter; "
                   "multiblade flap gyroscopics + gimbal spring + quasi-steady "
                   "strip-theory hub loads (extends Houbolt-Reed with rotor flap)"),
        "idealizations": [
            "linear cyclic-flap (gimbal) representation; flap frequency nu is an "
            "input, not derived from blade structure",
            "ideal gimbal: centrifugal + spring only (no lag DOF, no delta-3 "
            "pitch-flap coupling, no elastic blade bending/torsion)",
            "quasi-steady blade aero at zero mean loading (windmilling); a "
            "powered/loaded proprotor raises the hub derivatives",
            "hub pitching moment Q_m flaps the (frictionless) gimbal; only the "
            "gimbal spring K_g reaches the pylon (rigid model fed Q_m to the pylon)",
            "uniform inflow, no wake/induced-velocity model",
            "diametral flap inertia I_d = I_P/2 (uniform-rotor value)",
            "pylon springs reused from whirl_flutter (pitch<-GJ, yaw<-EI proxy)",
            "single flight condition; conceptual SCREEN — not CAMRAD/RCAS",
        ],
        "references": [
            "Johnson, Rotorcraft Aeromechanics (2013); Helicopter Theory (1980)",
            "Kvaternik & Kohn, NASA TP-1047 / TN D-7677 (1977)",
            "Reed, J. Sound Vib. 4(3):526-544 (1966)",
            "Houbolt & Reed, NACA TR R-19 (1962)",
        ],
    }
