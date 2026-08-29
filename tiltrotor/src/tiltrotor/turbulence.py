"""Continuous-turbulence gust loads — Dryden PSD atmospheric turbulence model.

The COMPLEMENT to gust.py: gust.py answers "what does the single worst discrete
gust do" (Pratt / 1-cosine, FAR/CS-23.341). This module answers "what is the
*statistical* gust load in continuous atmospheric turbulence" — the aircraft flies
for a long time through a random, stationary velocity field and we want the RMS
(and a design N-sigma) load factor. This is the power-spectral / continuous-gust
approach of MIL-HDBK-1797 (was MIL-F-8785C) and Hoblit, "Gust Loads on Aircraft"
(AIAA Education Series, 1988). It does NOT modify gust.py; it uses the SAME
quasi-steady gust-to-lift slope so the two methods are consistent.

Model (Dryden, VERTICAL component w_g). The one-sided spatial PSD is
    Phi_wg(Omega) = sigma_w^2 * (L_w/pi) * (1 + 3 (L_w Omega)^2) / (1 + (L_w Omega)^2)^2
with
    Omega   = spatial frequency (rad/m) = omega / V   (omega = temporal rad/s),
    L_w     = turbulence scale length (m),
    sigma_w = RMS gust velocity (turbulence intensity, m/s).
This normalization integrates to the variance over Omega in [0, inf):
    integral_0^inf Phi_wg(Omega) dOmega = sigma_w^2         (verified in tests).
[Proof: with x=L_w*Omega, integral = sigma_w^2/pi * int_0^inf (1+3x^2)/(1+x^2)^2 dx,
 and int_0^inf (1+3x^2)/(1+x^2)^2 dx = 3*(pi/2) - 2*(pi/4) = pi.]

Load factor. The wing turns a vertical gust w_g into an incremental load factor. At
conceptual fidelity the QUASI-STEADY gain is the same slope gust.py's Pratt code uses,
    dn/dw_g = rho * V * a * S / (2 W)                       (per unit m/s of gust),
so the discrete and continuous methods share one aerodynamic model. Because a constant
gain just scales the PSD, the closed form drops out of the variance identity:
    sigma_n = |dn/dw_g| * sigma_w        (quasi-steady RMS load factor).
We ALSO integrate a plunge-alleviated transfer function (the aircraft accelerates in
heave and relieves low-frequency gusts) to show the dynamic reduction; it is reported
separately and is always <= the quasi-steady value.

Design load. In stationary Gaussian turbulence the load factor is Gaussian with std
sigma_n, so a level n = 1 + N_sigma*sigma_n is exceeded with probability given by the
Gaussian tail (N_sigma=3 -> ~0.13% of the time, one-sided). This N_sigma*sigma_n form
is the "design envelope / A-value" idea of the PSD method (Hoblit ch. 4; MIL-HDBK-1797
uses a design ratio A = n/sigma_n against a turbulence intensity).

References: MIL-HDBK-1797 (Flying Qualities of Piloted Aircraft, turbulence models);
MIL-F-8785C (superseded, same Dryden forms); Hoblit, "Gust Loads on Aircraft" (AIAA,
1988); Etkin, "Dynamics of Atmospheric Flight" (Wiley, 1972).
"""
from __future__ import annotations

import math

import aerosandbox as asb
import numpy as np
from scipy import integrate

from .gust import G, _lift_curve_slope

# --- Turbulence severity: RMS vertical gust velocity sigma_w (m/s) ---------------
# Representative low-altitude RMS gust intensities. MIL-F-8785C / MIL-HDBK-1797 tie
# sigma_w to a probability of exceedance; these three bands are the customary
# "light / moderate / severe" values used in conceptual design (e.g. Hoblit tbl.,
# FAA turbulence categories ~ 5 / 10 / >15 ft/s RMS). Stated in m/s with the ft/s
# equivalent so the basis is explicit. NOT fitted — pick the band, cite the source.
SEVERITY_SIGMA_W_MS: dict[str, float] = {
    "light": 1.5,      # ~5 ft/s RMS  — fair-weather boundary-layer turbulence
    "moderate": 3.0,   # ~10 ft/s RMS — the usual conceptual-design design case
    "severe": 6.0,     # ~20 ft/s RMS — storm/rotor, structural limit territory
}

# Height floor for the low-altitude scale-length law. altitude_m in the mission is
# MSL and defaults to 0; a small UAV still flies tens of m above the ground, so we
# clamp the height-above-ground used by the MIL scale-length formula.
MIN_HEIGHT_AGL_M = 3.0


def dryden_psd_wg(Omega, sigma_w: float, L_w: float):
    """Vertical Dryden PSD Phi_wg(Omega) [ (m/s)^2 / (rad/m) ].

    Omega : spatial frequency (rad/m); scalar or numpy array.
    Integrates to sigma_w^2 over Omega in [0, inf) (one-sided convention).
    MIL-HDBK-1797 / Hoblit eq. for the vertical component.
    """
    Omega = np.asarray(Omega, dtype=float)
    x = (L_w * Omega) ** 2
    return sigma_w ** 2 * (L_w / math.pi) * (1.0 + 3.0 * x) / (1.0 + x) ** 2


def dryden_scale_lengths_m(height_agl_m: float) -> dict:
    """Low-altitude Dryden turbulence scale lengths (m) from MIL-HDBK-1797.

    Below ~1000 ft the field is anisotropic and the scales grow with height h:
        L_w = h                                   (vertical, h in ft)
        L_u = L_v = h / (0.177 + 0.000823 h)^1.2  (longitudinal/lateral, h in ft)
    Returned in metres. At small-UAV heights L_w/L_u ~ 0.2-0.3 (the "L_w ~ 0.5 L_u"
    rule of thumb is the high-altitude isotropic limit where all three converge).
    """
    h = max(height_agl_m, MIN_HEIGHT_AGL_M)
    h_ft = h / 0.3048
    L_w_ft = h_ft                                            # vertical scale = height
    L_u_ft = h_ft / (0.177 + 0.000823 * h_ft) ** 1.2        # longitudinal/lateral
    return {
        "L_w_m": L_w_ft * 0.3048,
        "L_u_m": L_u_ft * 0.3048,
        "L_v_m": L_u_ft * 0.3048,
        "height_agl_m": h,
    }


def continuous_turbulence_loads(dv, inp, res, severity: str = "moderate",
                                sigma_w_ms: float | None = None,
                                height_agl_m: float = 30.0, N_sigma: float = 3.0,
                                load_limit: float | None = None) -> dict:
    """RMS and design load factor in continuous Dryden turbulence at cruise.

    severity     : "light" | "moderate" | "severe" (sets sigma_w unless overridden).
    sigma_w_ms   : explicit RMS gust intensity (m/s); overrides `severity` if given.
    height_agl_m : height above ground for the scale-length law (default 30 m).
    N_sigma      : standard deviations for the design load (default 3; ~0.13% tail).
    load_limit   : structural limit load factor, for the within-limit verdict.

    Returns sigma_w, scale lengths, the quasi-steady gust-to-load gain, the
    quasi-steady RMS load factor sigma_n (closed form AND numerically integrated,
    which must agree), a plunge-alleviated sigma_n, and n_design = 1 + N_sigma*sigma_n.
    """
    from .loadcases import MANOEUVRE_LIMIT_N
    load_limit = MANOEUVRE_LIMIT_N if load_limit is None else float(load_limit)
    if severity not in SEVERITY_SIGMA_W_MS and sigma_w_ms is None:
        raise ValueError(f"severity must be one of {list(SEVERITY_SIGMA_W_MS)} "
                         f"or pass sigma_w_ms; got {severity!r}")
    sigma_w = float(sigma_w_ms) if sigma_w_ms is not None else SEVERITY_SIGMA_W_MS[severity]

    rho = float(asb.Atmosphere(altitude=inp.mission.altitude_m).density())
    V = inp.mission.cruise_speed_ms
    S = dv.wing_area_m2
    m = res.mtow_kg
    W = m * G                                                # weight (N)
    a = _lift_curve_slope(dv.aspect_ratio)                  # 3-D lift-curve slope (1/rad)

    scales = dryden_scale_lengths_m(height_agl_m)
    L_w = scales["L_w_m"]

    # Quasi-steady gust-to-load gain — identical slope to gust.py's Pratt formula.
    gain_qs = rho * V * a * S / (2.0 * W)                   # dn per (m/s) of gust

    # Closed form: a constant gain scales the PSD, so sigma_n = gain * sigma_w exactly.
    sigma_n_qs_closed = gain_qs * sigma_w

    # Numerical cross-check: sigma_n^2 = integral_0^inf |H|^2 Phi_wg dOmega, H = gain_qs.
    # (Verifies the integration recovers the closed form -> integrator is converged.)
    def _integrand_qs(Omega):
        return (gain_qs ** 2) * dryden_psd_wg(Omega, sigma_w, L_w)
    var_qs, _ = integrate.quad(_integrand_qs, 0.0, np.inf, limit=400)
    sigma_n_qs = math.sqrt(max(var_qs, 0.0))

    # Plunge-alleviated (dynamic) transfer function. Heave EOM m*z_ddot = q S a (w_g - z_dot)/V
    # gives, per unit gust, H(omega) = (k/W)*m*omega/(m*omega - i k) with k = q S a / V and
    # omega = V*Omega. |H|^2 -> (gain_qs)^2 as omega->inf (recovers quasi-steady) and -> 0 as
    # omega->0 (the aircraft accelerates away from slow gusts): a physical high-pass relief.
    q = 0.5 * rho * V * V
    k = q * S * a / V
    def _integrand_dyn(Omega):
        omega = V * Omega
        H2 = (k / W) ** 2 * (m ** 2 * omega ** 2) / (m ** 2 * omega ** 2 + k ** 2)
        return H2 * dryden_psd_wg(Omega, sigma_w, L_w)
    var_dyn, _ = integrate.quad(_integrand_dyn, 0.0, np.inf, limit=400)
    sigma_n_dyn = math.sqrt(max(var_dyn, 0.0))

    # --- The two branches above are not two MODELS. They are the two LIMITS of one. -----
    # Quasi-steady is the aircraft held rigidly at altitude (no heave permitted); the
    # "alleviated" branch is the aircraft left completely free to be pushed by the gust.
    # Real flight sits between them, and WHERE depends on the altitude-hold loop — which
    # is a control-law decision, not model-form uncertainty. Writing the heave equation
    # with a damped altitude hold,
    #     m z_ddot + (k + C_z) z_dot + K_z z = k w_g,      K_z = m wz^2,  C_z = 2 zeta m wz
    # and taking the STRUCTURAL load as the WING's own lift change k(w_g - z_dot)/W (the
    # controller's opposing force acts elsewhere and does not unload the wing),
    #     |H|^2 = (k/W)^2 * [(K_z - m w^2)^2 + w^2 C_z^2] / [(K_z - m w^2)^2 + w^2 (k+C_z)^2]
    # which returns the free-heave branch at wz = 0 and quasi-steady as wz -> infinity.
    # A tighter altitude hold therefore BUYS BACK the gust load it was relieving.
    def _sigma_n_at_hold(wz_rad_s: float, zeta: float = 0.7) -> float:
        Kz = m * wz_rad_s ** 2
        Cz = 2.0 * zeta * m * wz_rad_s

        def _integrand(Omega):
            w = V * Omega
            num = (Kz - m * w * w) ** 2 + (w * Cz) ** 2
            den = (Kz - m * w * w) ** 2 + (w * (k + Cz)) ** 2
            return (k / W) ** 2 * (num / den) * dryden_psd_wg(Omega, sigma_w, L_w)

        var, _ = integrate.quad(_integrand, 0.0, np.inf, limit=400)
        return math.sqrt(max(var, 0.0))

    hold_sweep = [{"omega_z_rad_s": wz, "sigma_n": _sigma_n_at_hold(wz)}
                  for wz in (0.0, 0.25, 0.5, 1.0, 2.0, 4.0)]

    # Design load factor at N_sigma standard deviations (Gaussian turbulence).
    # Use the (conservative) quasi-steady sigma_n for the design verdict.
    n_design = 1.0 + N_sigma * sigma_n_qs
    # One-sided Gaussian exceedance probability of the +N_sigma level.
    exceed_prob = 0.5 * math.erfc(N_sigma / math.sqrt(2.0))

    return {
        "severity": severity if sigma_w_ms is None else "custom",
        "sigma_w_ms": sigma_w,
        "scale_length_Lw_m": L_w,
        "scale_lengths_m": scales,
        "lift_slope_per_rad": a,
        "gust_to_load_gain_per_ms": gain_qs,
        "sigma_n": sigma_n_qs,                 # primary: quasi-steady RMS load factor
        "sigma_n_closed_form": sigma_n_qs_closed,
        "sigma_n_dynamic": sigma_n_dyn,        # plunge-alleviated (<= quasi-steady)
        "alleviation_ratio": (sigma_n_dyn / sigma_n_qs) if sigma_n_qs > 0 else 0.0,
        "altitude_hold_sweep": hold_sweep,     # sigma_n vs altitude-hold bandwidth
        "altitude_hold_note": (
            "quasi-steady and 'alleviated' are the two LIMITS of one model, not two "
            "models: altitude held rigidly vs free heave. A real autopilot sits between "
            "them and a tighter hold buys back the load it was relieving, so which "
            "branch applies is a CONTROL-LAW choice. Sweep: omega_z = 0 reproduces the "
            "free-heave branch, large omega_z reproduces quasi-steady."),
        "N_sigma": N_sigma,
        "n_design": n_design,
        "delta_n_design": n_design - 1.0,
        "exceedance_probability": exceed_prob,
        "load_limit": load_limit,
        "within_limit": n_design <= load_limit,
        "method": "Dryden continuous-turbulence PSD (vertical w_g), quasi-steady + "
                  "plunge-alleviated gust-to-load transfer function",
        "references": "MIL-HDBK-1797; MIL-F-8785C; Hoblit, 'Gust Loads on Aircraft' "
                      "(AIAA, 1988); Etkin, 'Dynamics of Atmospheric Flight' (1972)",
        "notes": "N0/zero-crossing rate is omitted: for the vertical Dryden PSD the "
                 "load-factor A-integral (int Omega^2 |H|^2 Phi dOmega) diverges under "
                 "quasi-steady/plunge aero (needs a Sears/actuator high-frequency "
                 "rolloff), so a converged N0 is not reported at this fidelity.",
    }


def altitude_hold_limit(dv, inp, res, severities=("light", "moderate", "severe"),
                        height_agl_m: float = 30.0, N_sigma: float = 3.0,
                        load_limit: float | None = None, zeta: float = 0.7,
                        wz_max_rad_s: float = 20.0) -> dict:
    """How fast may the ALTITUDE-HOLD loop be, for each turbulence intensity?

    This is the same physics as `continuous_turbulence_loads`, asked the useful way
    round. Its two branches — quasi-steady and "plunge-alleviated" — are not two
    competing models: they are the rigid-altitude and free-heave LIMITS of one model,
    and a real autopilot sits between them. A gust pushes the aircraft; letting it be
    pushed is what relieves the load; an altitude-hold loop fights that and buys the
    load back. So the question "is the alleviation real?" has no answer until the
    control law is chosen, and the honest output is not a band but a REQUIREMENT:

        to fly in turbulence of intensity sigma_w, keep the altitude-hold bandwidth
        below omega_z.

    Returns, per severity, the largest omega_z whose 3-sigma load factor still clears
    `load_limit` (None if even free heave exceeds it, i.e. no control law helps).
    """
    from .loadcases import MANOEUVRE_LIMIT_N
    load_limit = MANOEUVRE_LIMIT_N if load_limit is None else float(load_limit)
    out = []
    for sev in severities:
        base = continuous_turbulence_loads(dv, inp, res, severity=sev,
                                           height_agl_m=height_agl_m,
                                           N_sigma=N_sigma, load_limit=load_limit)
        allowed_sigma_n = (load_limit - 1.0) / N_sigma
        free = base["sigma_n_dynamic"]
        if free > allowed_sigma_n:
            out.append({"severity": sev, "sigma_w_ms": base["sigma_w_ms"],
                        "max_omega_z_rad_s": None, "unlimited": False,
                        "verdict": "not flyable at any altitude-hold gain — even free "
                                   "heave exceeds the load limit"})
            continue
        lo, hi = 0.0, wz_max_rad_s
        if _sigma_n_with_hold(dv, inp, res, wz_max_rad_s, base, zeta) <= allowed_sigma_n:
            out.append({"severity": sev, "sigma_w_ms": base["sigma_w_ms"],
                        "max_omega_z_rad_s": wz_max_rad_s, "unlimited": True,
                        "verdict": "no altitude-hold restriction"})
            continue
        for _ in range(40):
            mid = 0.5 * (lo + hi)
            if _sigma_n_with_hold(dv, inp, res, mid, base, zeta) <= allowed_sigma_n:
                lo = mid
            else:
                hi = mid
        out.append({"severity": sev, "sigma_w_ms": base["sigma_w_ms"],
                    "max_omega_z_rad_s": lo, "unlimited": False,
                    "verdict": f"altitude-hold bandwidth must stay below "
                               f"{lo:.2f} rad/s ({lo / (2 * math.pi):.2f} Hz)"})
    return {"limits": out, "damping_ratio": zeta, "N_sigma": N_sigma,
            "load_limit": load_limit,
            "note": ("the quasi-steady / plunge-alleviated 'band' is a control-law "
                     "choice, not model-form uncertainty; this reports it as a "
                     "requirement on the altitude-hold loop")}


def _sigma_n_with_hold(dv, inp, res, wz_rad_s: float, base: dict, zeta: float) -> float:
    """RMS load factor with a damped altitude hold of natural frequency `wz_rad_s`.

    m z_ddot + (k + C_z) z_dot + K_z z = k w_g, with the STRUCTURAL load taken as the
    wing's own lift change k(w_g - z_dot)/W — the controller's opposing force acts
    through the tail/rotors and does not unload the wing.
    """
    rho = float(asb.Atmosphere(altitude=inp.mission.altitude_m).density())
    V = inp.mission.cruise_speed_ms
    S, m = dv.wing_area_m2, res.mtow_kg
    W = m * G
    a = _lift_curve_slope(dv.aspect_ratio)
    L_w = base["scale_length_Lw_m"]
    sigma_w = base["sigma_w_ms"]
    k = 0.5 * rho * V * V * S * a / V
    Kz, Cz = m * wz_rad_s ** 2, 2.0 * zeta * m * wz_rad_s

    def _integrand(Omega):
        w = V * Omega
        num = (Kz - m * w * w) ** 2 + (w * Cz) ** 2
        den = (Kz - m * w * w) ** 2 + (w * (k + Cz)) ** 2
        return (k / W) ** 2 * (num / den) * dryden_psd_wg(Omega, sigma_w, L_w)

    var, _ = integrate.quad(_integrand, 0.0, np.inf, limit=400)
    return math.sqrt(max(var, 0.0))
