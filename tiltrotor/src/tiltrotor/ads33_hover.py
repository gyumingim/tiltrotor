"""ADS-33E-PRF hover / low-speed handling qualities — the RIGHT standard for the
rotor-borne regime.

``handling_qualities.py`` grades the airplane-mode short period with MIL-STD-1797A /
MIL-F-8785C (CAP, damping) — the FIXED-WING standard, valid only for wing-borne
cruise. A tiltrotor's critical phases are HOVER and CONVERSION, flown rotor-borne,
where the applicable standard is **ADS-33E-PRF** (Aeronautical Design Standard-33E,
Handling Qualities Requirements for Military Rotorcraft, US Army AMCOM 2000). This
module assesses the hover / low-speed small-amplitude attitude response with the
ADS-33 **bandwidth / phase-delay** criterion (the primary small-amplitude metric).

Method (ADS-33E-PRF sec. 3.3.2; Hoh et al. USAAVSCOM users' guide)
-----------------------------------------------------------------
The criterion is applied to the CLOSED-LOOP, AUGMENTED attitude response the pilot
sees (attitude per cockpit-controller input). A bare multirotor's attitude plant is
a double integrator 1/(I s^2) — open-loop unstable, so bandwidth is only defined for
the aircraft + flight-control-system (Tischler, *Practical Methods for Aircraft and
Rotorcraft Flight Control Design*, AIAA 2017; Padfield, *Helicopter Flight Dynamics*).
We therefore build the bare hover plant, close a representative Attitude-Command /
Attitude-Hold (ACAH) inner loop designed to the best bandwidth that still keeps a
healthy stability margin, and score THAT response.

From the closed-loop frequency response (phase in deg, decreasing with frequency):
  * omega_BWphase = frequency where phase = -135 deg   (45 deg phase margin)
  * omega_180     = frequency where phase = -180 deg    (phase crossover)
  * omega_BWgain  = frequency where gain is 6 dB above the gain at omega_180
  * omega_BW      = min(omega_BWphase, omega_BWgain)    (Rate response-types)
  * tau_p (phase delay) = -(phi(2*omega_180) - phi(omega_180)) / (2*omega_180 * 57.3)  [s]
If omega_BWgain < omega_BWphase the loop is GAIN-limited -> PIO-prone (flagged).
(These definitions are exact/canonical and hard-coded.)

Hover plant (conceptual fidelity)
---------------------------------
Per axis, control moment -> attitude:
  P(s) = (M_max / I) / (s^2 (tau_r s + 1))   with a lumped delay e^(-tau_d s),
where M_max = differential rotor thrust (or torque, for yaw) x moment arm from the
actual rotor geometry, I = axis inertia (flightdynamics.inertia_tensor), tau_r =
rotor+motor thrust-response lag, tau_d = sensor/compute/PWM delay. The achievable
bandwidth is LAG/DELAY-limited (Tischler): omega_BW cannot be pushed far past
~1/(2..3 (tau_r+tau_d)) without losing the phase margin — so tau_r is the dominant
input and is exposed as a constant.

Boundaries (ADS-33E-PRF sec. 3.3.2.1, hover/low-speed small-amplitude)
---------------------------------------------------------------------
The Level-1/2/3 regions are GRAPHICAL figures in the standard; only the tau_p <= 0.20 s
Level-1 cap is reproducible from text with full confidence. The bandwidth corners
below are best-estimates flagged with confidence and are kept as EDITABLE constants —
digitize the ADS-33E figures (or use the CONDUIT-encoded vertex lists) to lock them.
Pitch and roll share the same small-amplitude hover boundary in the standard.

NOTE on vehicle SIZE: raw ADS-33 boundaries are for full-scale rotorcraft. Small UAVs
are more agile and are more honestly held to **Froude-scaled** (higher) bandwidth
boundaries (Ivler et al., "Toward a UAS Handling Qualities Specification," VFS 2022):
the Level-1 bandwidth scales ~ sqrt(L_full/L_uav). ``froude_ref_length_m`` enables this.

References: ADS-33E-PRF (2000) sec. 3.3.2; Hoh/Mitchell/Aponso users' guide; Tischler
et al. (AIAA 2017, CONDUIT); Padfield (Helicopter Flight Dynamics); Ivler VFS 2022
(UAS/Froude); Bouabdallah 2007, Pounds et al. 2010 (rotor time constants).
"""
from __future__ import annotations

import math

import numpy as np

G = 9.81

# --- plant / FCS assumptions (documented; the bandwidth is lag-dominated) -------
ROTOR_SPOOL_TAU_S = 0.10     # rotor+motor thrust-response first-order lag for a ~0.3 m
#                              electric prop (Bouabdallah 2007; Pounds et al. 2010: 0.05-0.15 s)
FCS_DELAY_TAU_S = 0.02       # lumped sensor + compute + PWM transport delay of a small FCS
CONTROL_THRUST_FRACTION = 0.5   # per-rotor thrust modulation reserved for attitude control
#                                 (of hover thrust) — leaves margin for lift; authority, not
#                                 the (lag-limited) linear bandwidth, depends on this
DESIGN_PHASE_MARGIN_DEG = 45.0  # gains designed to the max bandwidth holding this margin

# --- ADS-33E hover/low-speed small-amplitude boundaries (EDITABLE; see confidence) ---
# Each: (omega_BW Level-1 min [rad/s], omega_BW Level-2 min [rad/s], tau_p Level-1 max [s]).
# confidence: 'high' | 'med' | 'low' — see module docstring; digitize figures to confirm.
ADS33_BOUNDARIES = {
    # axis: {category: (bw_L1, bw_L2, taup_L1, confidence)}
    "pitch": {
        "tracking": (2.0, 1.0, 0.20, "med"),      # bw corner med, tau_p cap high
        "general": (1.0, 0.5, 0.30, "low"),       # the 1.0-vs-2.0 corner is least certain
    },
    "roll": {                                     # same figure as pitch (hover small-amp)
        "tracking": (2.0, 1.0, 0.20, "med"),
        "general": (1.0, 0.5, 0.30, "low"),
    },
    "yaw": {
        "tracking": (3.5, 2.0, 0.20, "med"),
        "general": (2.0, 1.0, 0.20, "med-high"),  # yaw general L1=2.0 corroborated (ADS-33F work)
    },
}
TAU_P_L1_CAP_S = 0.20    # Level-1 phase-delay cap (high confidence, all axes/tracking)


def _freq_response(num_gain, tau_r, tau_d, K_theta, K_q, omega):
    """Closed-loop attitude/command frequency response T(jw) for the ACAH loop.

    Bare plant P = num_gain/(s^2 (tau_r s+1)) e^(-tau_d s), num_gain = M_max/I.
    2-DOF ACAH structure (standard): the rate gain K_q is INNER FEEDBACK only (on the
    measured rate), the attitude gain K_theta acts on the command error — so the pilot
    command is NOT differentiated and there is no command-path zero:
        theta/theta_cmd = K_theta P / (1 + (K_theta + K_q s) P).
    (Putting K_q on the command instead adds a lead zero that fictitiously raises the
    bandwidth.) Returns (gain_dB, phase_deg).
    """
    jw = 1j * omega
    P = num_gain / (jw ** 2 * (tau_r * jw + 1.0)) * np.exp(-tau_d * jw)
    L_open = (K_theta + K_q * jw) * P                    # loop transmission (margins)
    T = (K_theta * P) / (1.0 + L_open)                   # command-following response
    gain_db = 20.0 * np.log10(np.abs(T) + 1e-30)
    phase = np.degrees(np.unwrap(np.angle(T)))
    return gain_db, phase


def _cross(omega, y, level, descending=True):
    """First frequency where y crosses `level` (linear interp). None if no crossing."""
    d = y - level
    for i in range(len(d) - 1):
        if d[i] == 0.0:
            return float(omega[i])
        if d[i] * d[i + 1] < 0.0:                 # sign change -> crossing in (i, i+1)
            f = d[i] / (d[i] - d[i + 1])
            return float(omega[i] * (omega[i + 1] / omega[i]) ** f)   # log-interp in omega
    return None


def bandwidth_phase_delay(omega, gain_db, phase_deg, rate_type=True):
    """omega_BW and tau_p from a closed-loop response (ADS-33 definitions, verified).

    Returns dict with omega_BW, omega_BWphase, omega_BWgain, omega_180, tau_p, gain_limited.
    """
    w_phase = _cross(omega, phase_deg, -135.0)         # 45 deg phase margin
    w_180 = _cross(omega, phase_deg, -180.0)           # phase crossover
    out = {"omega_BWphase": w_phase, "omega_180": w_180,
           "omega_BWgain": None, "omega_BW": w_phase, "tau_p": None,
           "gain_limited": False}
    if w_180 is not None:
        gain_at_180 = float(np.interp(math.log(w_180), np.log(omega), gain_db))
        w_gain = _cross(omega, gain_db, gain_at_180 + 6.0)   # 6 dB above gain(omega_180)
        out["omega_BWgain"] = w_gain
        if rate_type and w_gain is not None and w_phase is not None:
            out["omega_BW"] = min(w_gain, w_phase)
            out["gain_limited"] = w_gain < w_phase
        # phase delay from the octave omega_180 .. 2*omega_180
        phi_1 = float(np.interp(math.log(w_180), np.log(omega), phase_deg))
        two = 2.0 * w_180
        if two <= omega[-1]:
            phi_2 = float(np.interp(math.log(two), np.log(omega), phase_deg))
            out["tau_p"] = -(phi_2 - phi_1) / (2.0 * w_180 * 57.3)
    return out


def _design_and_assess_axis(M_max, I, tau_r, tau_d):
    """Design an ACAH loop to the best bandwidth holding DESIGN_PHASE_MARGIN, then
    return its ADS-33 bandwidth/phase-delay metrics + the max angular accel authority."""
    num_gain = M_max / I                          # rad/s^2 at unit command
    omega = np.logspace(-1, 2.3, 900)             # 0.1 .. ~200 rad/s
    # Sweep target closed-loop natural frequency; pick the largest that still keeps the
    # open-loop phase margin >= DESIGN_PHASE_MARGIN (bandwidth is lag/delay-limited).
    best = None
    for wn in np.linspace(0.5, 12.0, 120):
        zeta = 0.7
        K_theta = wn * wn * I / M_max             # place nominal double-int poles
        K_q = 2.0 * zeta * wn * I / M_max
        # open-loop phase margin with the real lag + delay
        jw = 1j * omega
        P = num_gain / (jw ** 2 * (tau_r * jw + 1.0)) * np.exp(-tau_d * jw)
        L = (K_theta + K_q * jw) * P
        mag = np.abs(L)
        wc = _cross(omega, 20 * np.log10(mag + 1e-30), 0.0)   # gain crossover (0 dB)
        if wc is None:
            continue
        ph_wc = float(np.interp(math.log(wc), np.log(omega), np.degrees(np.unwrap(np.angle(L)))))
        pm = 180.0 + ph_wc
        if pm >= DESIGN_PHASE_MARGIN_DEG:
            best = (K_theta, K_q, wn)
        else:
            break                                  # margin only drops as wn rises
    if best is None:
        best = (0.5 * 0.5 * I / M_max, 2 * 0.7 * 0.5 * I / M_max, 0.5)
    K_theta, K_q, wn = best
    gain_db, phase = _freq_response(num_gain, tau_r, tau_d, K_theta, K_q, omega)
    m = bandwidth_phase_delay(omega, gain_db, phase, rate_type=True)
    m["alpha_max_rad_s2"] = num_gain               # max angular accel authority at full cmd
    m["design_wn_rad_s"] = wn
    return m


def _grade(axis, omega_bw, tau_p, category, froude_factor):
    b = ADS33_BOUNDARIES[axis][category]
    bw_L1, bw_L2, taup_L1, conf = b[0] * froude_factor, b[1] * froude_factor, b[2], b[3]
    if omega_bw is None:
        return 3, conf, (bw_L1, bw_L2, taup_L1)
    tp = tau_p if tau_p is not None else 0.0
    if omega_bw >= bw_L1 and tp <= taup_L1:
        lvl = 1
    elif omega_bw >= bw_L2 and tp <= taup_L1 + 0.05:
        lvl = 2
    else:
        lvl = 3
    return lvl, conf, (bw_L1, bw_L2, taup_L1)


def ads33_hover_handling(dv, inp, res, lay=None, category: str = "general",
                         froude_ref_length_m: float | None = None) -> dict:
    """ADS-33E hover/low-speed bandwidth-phase-delay handling qualities, per axis.

    ``category``: 'general' (all other MTEs) or 'tracking' (target acquisition & tracking).
    ``froude_ref_length_m``: if given, Froude-scale the bandwidth boundaries by
    sqrt(froude_ref_length_m / vehicle_length) so a small UAV is held to the (higher)
    scaled Level-1 bandwidth (Ivler VFS 2022). Default None = raw full-scale boundaries.
    """
    from .flightdynamics import inertia_tensor
    from .layout import compute_layout
    if lay is None:
        lay = compute_layout(dv, inp, res)
    I = inertia_tensor(dv, inp, res, lay)
    Ixx, Iyy, Izz = I["Ixx"], I["Iyy"], I["Izz"]

    n = max(inp.n_rotors, 1)
    T_h = res.mtow_kg * G / n                       # per-rotor hover thrust (N)
    dT = CONTROL_THRUST_FRACTION * T_h              # per-rotor control thrust modulation
    rot = lay.rotors_xy_mm
    x_cg = lay.x_cg_mm
    # pitch: differential fore/aft thrust; roll: differential lateral thrust
    M_pitch = dT * sum(abs(x - x_cg) for x, _ in rot) / 1000.0        # N*m at full cmd
    M_roll = dT * sum(abs(y) for _, y in rot) / 1000.0
    # yaw: differential rotor reaction torque; dQ/dT ~ 1.5 Q_h/T_h (momentum theory)
    Omega = inp.rotor_tip_speed_ms / dv.rotor_radius_m
    Q_h = res.hover_power_W / (n * Omega) if Omega > 0 else 0.0
    dQ = 1.5 * (Q_h / T_h) * dT if T_h > 0 else 0.0
    M_yaw = dQ * n

    tau_r, tau_d = ROTOR_SPOOL_TAU_S, FCS_DELAY_TAU_S
    axes = {
        "pitch": _design_and_assess_axis(M_pitch, Iyy, tau_r, tau_d),
        "roll": _design_and_assess_axis(M_roll, Ixx, tau_r, tau_d),
        "yaw": _design_and_assess_axis(M_yaw, Izz, tau_r, tau_d),
    }

    # Froude scaling of the bandwidth boundaries for a small UAV
    froude_factor = 1.0
    if froude_ref_length_m is not None:
        L_uav = max(lay.fus_len_mm / 1000.0, 1e-3)
        froude_factor = math.sqrt(froude_ref_length_m / L_uav)

    results = {}
    worst = 1
    for ax, m in axes.items():
        lvl, conf, bnd = _grade(ax, m["omega_BW"], m["tau_p"], category, froude_factor)
        worst = max(worst, lvl)
        results[ax] = {
            "omega_BW_rad_s": m["omega_BW"], "tau_p_s": m["tau_p"],
            "omega_180_rad_s": m["omega_180"], "gain_limited_PIO": m["gain_limited"],
            "alpha_max_rad_s2": m["alpha_max_rad_s2"], "level": lvl,
            "boundary_L1_bw": bnd[0], "boundary_L2_bw": bnd[1], "boundary_L1_taup": bnd[2],
            "boundary_confidence": conf,
        }
    return {
        "available": True,
        "category": category,
        "worst_level": worst,
        "all_level1": worst == 1,
        "froude_scaled": froude_ref_length_m is not None,
        "froude_factor": froude_factor,
        "axes": results,
        "assumptions": {
            "rotor_spool_tau_s": tau_r, "fcs_delay_tau_s": tau_d,
            "control_thrust_fraction": CONTROL_THRUST_FRACTION,
            "response_type": "ACAH (augmented) — bare multirotor attitude is undefined-bandwidth",
        },
        "caveats": ("ADS-33 is written for single-main-rotor helicopters; applying it to "
                    "multirotors is accepted research practice, not officially sanctioned. "
                    "Bandwidth boundary corners are digitized-from-figure estimates (see "
                    "boundary_confidence); the tau_p<=0.20 s Level-1 cap is firm. Small UAVs "
                    "should arguably use Froude-scaled boundaries (froude_ref_length_m)."),
        "method": ("ADS-33E-PRF 3.3.2 bandwidth/phase-delay on the augmented ACAH hover "
                   "response; plant M_max/(I s^2)/(tau_r s+1) e^-(tau_d s); gains to 45deg PM."),
        "references": ("ADS-33E-PRF (2000); Hoh/Mitchell users' guide; Tischler AIAA 2017 "
                       "(CONDUIT); Padfield; Ivler VFS 2022 (UAS/Froude)."),
    }


if __name__ == "__main__":   # pragma: no cover
    from .config import DesignInputs, DesignVars
    from .mission import evaluate
    dv = DesignVars(span_m=2.0, aspect_ratio=9.0, taper=0.7, sweep_deg=3.0,
                    twist_deg=-2.0, rotor_radius_m=0.18, airfoil="naca4412")
    inp = DesignInputs()
    a = ads33_hover_handling(dv, inp, evaluate(dv, inp), category="general")
    print(f"ADS-33 hover ({a['category']}): worst Level {a['worst_level']}")
    for ax, r in a["axes"].items():
        bw = r["omega_BW_rad_s"]; tp = r["tau_p_s"]
        print(f"  {ax:5s}: omega_BW={bw:.2f} rad/s  tau_p={tp:.3f} s  Level {r['level']} "
              f"(L1 needs bw>={r['boundary_L1_bw']:.1f}, tau_p<={r['boundary_L1_taup']:.2f}; "
              f"conf {r['boundary_confidence']})  PIO={r['gain_limited_PIO']}")
