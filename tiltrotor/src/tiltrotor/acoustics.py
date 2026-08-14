"""Far-field rotor-noise estimate — acoustic signature = military detectability.

For a military tiltrotor, how far away it can be *heard* matters as much as how
far it can be *seen*. This module turns the tool's existing rotor numbers (tip
speed, blade count, hover thrust/torque) into a far-field sound-pressure level
(SPL, dB and A-weighted dBA) and the range at which it fades into a quiet-rural
ambient (~35 dBA).

Two source mechanisms, both tonal-dominated at this design's low tip Mach:

  1. ROTATIONAL (tonal) noise at the blade-passing frequency and its harmonics.
     Loading noise from the steady thrust+torque dipole is the classic Gutin
     formula (L. Gutin, 1936; see Marte & Kurtz, "A Review of Aerodynamic Noise
     From Propellers, Rotors, and Lift Fans", JPL TR 32-1462, 1970, eq. for the
     m-th harmonic):

        p_m = (m B Omega)/(2*sqrt2*pi*c*S) * [ -T cos(th) + Q c/(Omega Re^2) ]
              * J_{mB}( m B (Omega Re/c) sin(th) )

     T,Q = per-rotor thrust/torque; Re ~ 0.8R effective radius; th = polar angle
     from the rotor axis; J = Bessel function of the first kind; S = distance.
     A compact Deming-style THICKNESS term is added (blade-volume displacement);
     it scales with M_tip^2 and is negligible here (M_tip ~ 0.3) — the physically
     correct result for a low-tip-speed rotor.

  2. BROADBAND (vortex) noise — a compact aeroacoustic DIPOLE whose radiated
     power scales as rho * A_blade * V^6 / c^3 (Curle 1955 / Lighthill dipole
     scaling; standard rotor "vortex noise" form, e.g. Schlegel-King-Mull 1966).
     The efficiency constant K_BB is a calibrated order-of-magnitude value that
     places broadband ~10 dB below the tonal fundamental for a low-Mach small
     rotor — a rough add-on, NOT a first-principles prediction.

Multiple rotors are combined INCOHERENTLY (+10*log10 N). Distance uses spherical
spreading (-6 dB per doubling) plus a simple ISO-9613-1 atmospheric-absorption
term. A-weighting (IEC 61672) is applied per frequency to get dBA.

HONEST SCOPE: a conceptual EMPIRICAL estimate, not a CAA / PSU-WOPWOP / Farassat-
1A aeroacoustic prediction. It ignores terrain, ground reflection, real blade
loading harmonics, atmospheric variability, forward-flight Doppler/convective
amplification, and full 3-D directivity (only the loudest polar angle is used).
Pure Python + numpy + math.
"""
from __future__ import annotations

import math

import numpy as np

from .propulsion import ETA_MOTOR

P_REF = 2e-5              # reference pressure, 20 uPa (threshold of hearing)
AMBIENT_DBA = 35.0       # quiet-rural night ambient -> detectability threshold
N_HARMONICS = 10         # BPF harmonics summed for the tonal spectrum
RE_FRAC = 0.8            # effective acoustic source radius, fraction of R
BLADE_TC = 0.10          # blade thickness/chord (thin low-Re section)
K_THICK = 1.0            # thickness compact-source constant (order 1, uncalibrated)
K_BB = 1e-7             # PICKED/CALIBRATED broadband dipole efficiency: tuned so broadband
#                         sits ~10 dB below the tonal fundamental. The V^6 dipole SCALING
#                         (Curle/Lighthill) is grounded, but this ABSOLUTE level is a fitted
#                         constant, so detection_range_m inherits its uncertainty. A first-
#                         principles replacement is Brooks-Pope-Marcolini self-noise (NASA
#                         RP-1218) or the Schlegel-King-Mull vortex-noise SPL correlation
#                         (USAAVLABS TR 66-4). See PROVENANCE_AUDIT.md.
REF_DISTANCES_M = (10.0, 100.0)


def _isa(altitude_m: float) -> tuple[float, float]:
    """ISA troposphere -> (density kg/m^3, speed of sound m/s). Dependency-free."""
    T0, p0, L, R, g, gamma = 288.15, 101325.0, 0.0065, 287.05, 9.80665, 1.4
    T = T0 - L * altitude_m
    p = p0 * (T / T0) ** (g / (R * L))
    rho = p / (R * T)
    return rho, math.sqrt(gamma * R * T)


def _besselj(order: int, x: np.ndarray) -> np.ndarray:
    """J_order(x) via the integral representation (pure numpy, any real x>=0):
        J_n(x) = (1/pi) * integral_0^pi cos(n*tau - x*sin(tau)) dtau.
    Vectorized over x; trapezoidal quadrature (n even integer orders here)."""
    x = np.atleast_1d(np.asarray(x, dtype=float))
    tau = np.linspace(0.0, math.pi, 400)
    w = np.full(tau.shape, tau[1] - tau[0])
    w[0] *= 0.5
    w[-1] *= 0.5
    integ = np.cos(order * tau[None, :] - x[:, None] * np.sin(tau)[None, :])
    return (integ @ w) / math.pi


def a_weighting_db(f: np.ndarray) -> np.ndarray:
    """A-weighting offset in dB at frequency f (Hz), IEC 61672 (dBA = dB + A(f))."""
    f = np.asarray(f, dtype=float)
    ra = (12194.0 ** 2 * f ** 4) / (
        (f ** 2 + 20.6 ** 2)
        * np.sqrt((f ** 2 + 107.7 ** 2) * (f ** 2 + 737.9 ** 2))
        * (f ** 2 + 12194.0 ** 2)
    )
    return 20.0 * np.log10(ra) + 2.00


def _atm_absorption_db_per_m(f: np.ndarray) -> np.ndarray:
    """Crude atmospheric absorption alpha(f) [dB/m], ~ISO 9613-1 at 20C/70%RH.
    ~0.005 dB/m at 1 kHz, growing with frequency; small for low tonal harmonics."""
    f = np.asarray(f, dtype=float)
    return 0.002 * (f / 1000.0) + 0.005 * (f / 1000.0) ** 2


def acoustic_signature(dv, inp, res, altitude_m: float | None = None) -> dict:
    """Far-field rotor-noise signature for the current design.

    Returns BPF + harmonics, tip Mach, worst-case (loudest-direction) SPL in dB
    and dBA at reference distances, and the detection range where dBA falls to
    the quiet-rural ambient. See module docstring for the models and their scope.
    """
    alt = inp.mission.altitude_m if altitude_m is None else altitude_m
    rho, c = _isa(alt)

    # --- rotor kinematics (consistent with propulsion.rotor_acoustics) ---
    R = dv.rotor_radius_m
    B = inp.rotor_blades
    N = inp.n_rotors
    v_tip = inp.rotor_tip_speed_ms
    omega = v_tip / R                        # rad/s
    rpm = omega * 60.0 / (2.0 * math.pi)
    bpf = B * rpm / 60.0                      # blade-passing frequency, Hz
    tip_mach = v_tip / c
    harmonics = [(m + 1) * bpf for m in range(N_HARMONICS)]

    # --- per-rotor thrust & torque from the tool's hover solution ---
    thrust_per_rotor = res.mtow_kg * 9.81 / N                # hover: weight / N rotors
    p_shaft_per_rotor = res.hover_power_W * ETA_MOTOR / N     # elec -> shaft (undo eta_motor)
    torque_per_rotor = p_shaft_per_rotor / omega

    Re = RE_FRAC * R
    Me = omega * Re / c                       # effective-radius rotational Mach
    # blade chord from solidity (sigma = B c / (pi R)) -> compact thickness source area
    chord = inp.rotor_solidity * math.pi * R / B
    A_x = 0.7 * (BLADE_TC * chord) * chord     # blade cross-section area (airfoil ~0.7 t*c)
    A_blade_total = inp.rotor_solidity * math.pi * R ** 2     # total blade planform area

    # thickness "equivalent force" (dimensionally consistent compact-source approx;
    # ~M_tip^2 smaller than loading, so negligible at low tip Mach)
    f_thick = K_THICK * rho * omega * Re * A_x * v_tip * tip_mach

    orders = np.array([(m + 1) * B for m in range(N_HARMONICS)])   # Bessel orders mB
    m_idx = np.arange(1, N_HARMONICS + 1)
    freqs = np.array(harmonics)

    def _tonal_p_at_1m(theta: float) -> np.ndarray:
        """RMS pressure (Pa) of each BPF harmonic at 1 m, polar angle theta (rad),
        summed incoherently over the N rotors."""
        s, cth = math.sin(theta), math.cos(theta)
        kernel = (m_idx * B * omega) / (2.0 * math.sqrt(2.0) * math.pi * c * 1.0)
        loading = -thrust_per_rotor * cth + torque_per_rotor * c / (omega * Re ** 2)
        x = m_idx * B * Me * s
        Jn = np.array([_besselj(int(o), np.array([xx]))[0] for o, xx in zip(orders, x)])
        p_load = np.abs(kernel * loading * Jn)
        p_thick = np.abs(kernel * f_thick * Jn)          # thickness (compact approx)
        p_rotor = np.sqrt(p_load ** 2 + p_thick ** 2)
        return p_rotor * math.sqrt(N)                     # +10log10(N) incoherent rotors

    # --- broadband (vortex) dipole: radiated power ~ rho A V^6 / c^3 ---
    V07 = 0.7 * v_tip
    W_bb = K_BB * rho * A_blade_total * V07 ** 6 / c ** 3 * N     # W, all rotors
    p_bb_1m = math.sqrt(rho * c * W_bb / (4.0 * math.pi))         # RMS Pa at 1 m
    t07 = BLADE_TC * chord
    f_bb = 0.28 * V07 / t07                                       # Strouhal peak freq, Hz

    def _spl_at(theta: float, r: float) -> tuple[float, float]:
        """(SPL dB, SPL dBA) at distance r for polar angle theta, all sources."""
        p_h = _tonal_p_at_1m(theta) / r * 10 ** (-_atm_absorption_db_per_m(freqs) * r / 20.0)
        p_b = p_bb_1m / r * 10 ** (-_atm_absorption_db_per_m(np.array([f_bb]))[0] * r / 20.0)
        ms = np.concatenate([p_h ** 2, [p_b ** 2]])              # mean-square by source
        aw = np.concatenate([a_weighting_db(freqs), [a_weighting_db(np.array([f_bb]))[0]]])
        spl_db = 10.0 * math.log10(float(np.sum(ms)) / P_REF ** 2 + 1e-30)
        spl_dba = 10.0 * math.log10(float(np.sum(ms * 10 ** (aw / 10.0))) / P_REF ** 2 + 1e-30)
        return spl_db, spl_dba

    # --- pick the loudest polar angle (worst case for detectability) ---
    thetas = np.radians(np.linspace(20.0, 160.0, 29))
    peak_theta = max(thetas, key=lambda th: _spl_at(th, 100.0)[1])
    peak_deg = math.degrees(peak_theta)

    spl_db = {d: _spl_at(peak_theta, d)[0] for d in REF_DISTANCES_M}
    spl_dba = {d: _spl_at(peak_theta, d)[1] for d in REF_DISTANCES_M}

    # --- detection range: distance where dBA decays to the ambient threshold ---
    def _dba(r: float) -> float:
        return _spl_at(peak_theta, r)[1]

    lo, hi = 1.0, 2.0e5
    if _dba(hi) > AMBIENT_DBA:
        detection_range = hi                      # still audible at the cap (very loud)
    else:
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if _dba(mid) > AMBIENT_DBA:
                lo = mid
            else:
                hi = mid
        detection_range = 0.5 * (lo + hi)

    return {
        "bpf_hz": bpf,
        "harmonics_hz": harmonics,
        "rpm": rpm,
        "tip_Mach": tip_mach,
        "n_blades": B,
        "n_rotors": N,
        "thrust_per_rotor_N": thrust_per_rotor,
        "torque_per_rotor_Nm": torque_per_rotor,
        "peak_directivity_deg": peak_deg,
        "reference_distances_m": list(REF_DISTANCES_M),
        "SPL_dB": spl_db,             # {distance_m: dB} at the loudest direction
        "SPL_dBA": spl_dba,           # {distance_m: dBA}
        "spl_dB_10m": spl_db[10.0],
        "spl_dBA_10m": spl_dba[10.0],
        "spl_dB_100m": spl_db[100.0],
        "spl_dBA_100m": spl_dba[100.0],
        "broadband_freq_hz": f_bb,
        "ambient_dBA": AMBIENT_DBA,
        "detection_range_m": detection_range,
        "note": ("conceptual empirical estimate (Gutin loading + compact thickness "
                 "+ dipole broadband); worst-case direction; not a CAA/WOPWOP prediction"),
    }
