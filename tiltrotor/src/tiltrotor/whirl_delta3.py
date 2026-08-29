"""Proprotor whirl flutter WITH delta-3 (pitch-flap) coupling — the XV-15/V-22 cure.

The sibling module :mod:`tiltrotor.whirl_flutter_flap` builds the coupled
pylon(2-DOF) + gimbal-flap(2-DOF cyclic) whirl-flutter model and shows that this
design FAILS whirl flutter: the flap-regressing mode drives the least-stable whirl
mode unstable at ``V_whirl ~ 17 m/s`` (nu=1.05) — well below the required
``~32 m/s`` — and an optimizer sweep found NO design in the box that clears it by
pylon stiffness / geometry alone. The real-world tiltrotor fixes are (1) **delta-3
pitch-flap coupling**, (2) a stiff conversion-axis downstop, and (3) reduced tip
speed. This module adds the first and by far the most important of those — the
delta-3 term the XV-15 and V-22 actually use — on top of the EXACT same coupled
model, and answers the sizing question: *can delta-3 alone save this design, and
at what value?*

WHAT DELTA-3 IS
---------------
A gimballed/flapping blade whose pitch bearing is offset from a line perpendicular
to the flap hinge has a KINEMATIC pitch-flap coupling: when the blade flaps up by
``beta`` its pitch changes by ::

    d(theta)_blade = -tan(delta3) * beta

(the pitch-horn / flap-hinge geometry; ``delta3`` is the hinge skew angle). That
extra blade pitch changes the blade angle of attack, hence its lift, hence an
aerodynamic FLAP moment proportional to ``beta`` — i.e. delta-3 adds an
*aerodynamic flap stiffness* that shifts the flap natural frequency and the
flap-regressing whirl mode, restabilising the coupled pylon+flap system.

SIGN CONVENTION (tiltrotor, not helicopter)
-------------------------------------------
We adopt the standard **tiltrotor** convention (Gaffey 1969; XV-15/V-22): a
NEGATIVE ``delta3`` gives flap-up -> pitch-DOWN, an angle-of-attack-REDUCING
coupling that OPPOSES the flap and stiffens it. This is the sign OPPOSITE the
helicopter/edgewise-flow result — a high-inflow proprotor restabilises with
NEGATIVE delta-3, which is why the XV-15 and V-22 both use ``delta3 ~ -15 deg``.
Concretely the delta-3 aerodynamic flap-stiffness increment is ::

    dK_delta3 = -M_theta * tan(delta3)          [N*m/rad]

with ``M_theta = (Nb/2) * integral( 1/2 rho c a0 W^2 r dr ) > 0`` the strip-theory
**pitch -> flap-moment** derivative (the companion of the flap-rate damping ``C_f``
that ``whirl_flutter_flap`` already integrates). For ``delta3 < 0`` we get
``tan(delta3) < 0`` so ``dK_delta3 > 0`` — a flap-STIFFENING, restabilising term;
for ``delta3 = 0`` every delta-3 term vanishes and the model reduces EXACTLY to the
``whirl_flutter_flap`` baseline (a built-in consistency check). ``delta3 > 0``
lowers the flap frequency and is destabilising, as expected.

WHERE IT ENTERS THE COUPLED MATRIX
----------------------------------
Reusing ``whirl_flutter_flap._flap_matrices`` verbatim for the baseline
pylon+flap block, delta-3 adds two physically-distinct contributions:

1. **Flap aero stiffness** (the dominant, well-established term): the
   flapping-induced pitch feeds an aero flap moment back onto the cyclic flap, so
   ``dK_delta3`` is added to the flap diagonal ``K[beta_c,beta_c]`` and
   ``K[beta_s,beta_s]``. This raises the effective flap frequency ``nu_eff`` and
   moves the flap-regressing mode ``(nu-1)*Omega`` — the mechanism that lifts the
   whirl-flutter speed.
2. **Flap -> pylon cross-coupling**: the SAME flapping-induced pitch alters the
   hub side force that the flapped disk transmits to the pylon through the overhang
   ``a``, giving a ``-tan(delta3) * a * Q_n`` increment on the pylon pitch/yaw rows
   (``K[theta,beta_c]``, ``K[psi,beta_s]``). This is a secondary correction; the
   flap-frequency shift (1) does almost all of the work.

HONEST SCOPE
------------
Same conceptual-screen caveats as ``whirl_flutter_flap`` (linear cyclic-flap /
gimbal representation, quasi-steady windmilling strip-theory aero, uniform inflow,
one flight condition, ideal gimbal) PLUS: delta-3 is modelled by its FIRST-ORDER
aerodynamic flap-stiffness increment ``dK_delta3 = -M_theta*tan(delta3)`` and the
companion flap->pylon hub-force cross term — a linear, quasi-steady pitch-flap
coupling, not the full nonlinear kinematics with blade torsion/lag. The magnitude
is strip-theory-approximate; the STRUCTURE, sign and TREND (negative delta-3
stiffens the flap and raises ``V_whirl``; monotonically at this design's computed
gimbal ratio, though not at every ratio -- see `delta3_sweep`) are the deliverable, plus a
first go/no-go on how much delta-3 this specific design needs. Not CAMRAD/RCAS.

References
----------
* Johnson, W., "Rotorcraft Aeromechanics," Cambridge Univ. Press (2013) — proprotor
  whirl flutter, pitch-flap (delta-3) coupling, multiblade flap dynamics.
* Gaffey, T.M., "The Effect of Positive Pitch-Flap Coupling (Negative delta-3) on
  Rotor Blade Motion Stability and Flapping," J. American Helicopter Soc. 14(2),
  1969 — the tiltrotor delta-3 sign result this module follows.
* Kvaternik, R.G. & Kohn, J.S., "An Experimental and Analytical Investigation of
  Proprotor Whirl Flutter," NASA TP-1047 / TN D-7677 (1977).
* Nixon, M.W. & Piatak, D.J. et al., tiltrotor whirl-flutter / aeroelastic-stability
  studies (NASA Langley TDT) — delta-3 and pylon stiffness as the design cures.
* Houbolt, J.C. & Reed, W.H., "Propeller-Nacelle Whirl Flutter," NACA TR R-19 (1962).
"""
from __future__ import annotations

import math

import numpy as np

# Reuse the flap model's assembly + shared aero VERBATIM (do NOT modify it) so the
# only difference between this model and the baseline is the delta-3 coupling.
from . import whirl_flutter_flap as _wff
from .whirl_flutter import _proprotor_hub_derivatives, _whirl_direction


def _flap_pitch_aero_moment(P, V, root=0.15, n_r=24):
    """Strip-theory pitch -> flap-moment derivative  M_theta  [N*m/rad], > 0.

    A unit increase in blade pitch raises the local angle of attack by 1, adding
    lift ``dL = 1/2 rho W^2 c a0`` per unit span, whose flap moment about the hinge
    is ``r*dL``.  Integrating over the blade and summing the ``Nb`` blades with the
    same ``(Nb/2)`` first-harmonic cyclic convention used for the hub derivatives
    and the flap damping ``C_f`` gives the generalized cyclic pitch->flap moment.
    It is the aerodynamic-stiffness companion of ``whirl_flutter_flap._flap_aero_
    damping`` (which integrates ``W*r^2`` for the flap-RATE damping; this integrates
    ``W^2*r`` for the pitch stiffness), so the two share one strip-theory source.
    delta-3 turns this into a flap stiffness via ``d(theta)=-tan(delta3)*beta``.
    """
    R, Nb, sigma, a0 = P["R"], P["Nb"], P["sigma"], P["a0"]
    Omega, rho = P["Omega"], P["rho"]
    c = sigma * math.pi * R / Nb
    Mt = 0.0
    for i in range(n_r):
        x = root + (i + 0.5) * (1.0 - root) / n_r
        r = x * R
        W = math.hypot(Omega * r, V)
        Mt += 0.5 * rho * c * a0 * W * W * r * ((1.0 - root) * R / n_r)
    return 0.5 * Nb * Mt


def _delta3_matrices(V, P, delta3_deg, pylon_cross=True):
    """Coupled 4-DOF (theta, psi, beta_c, beta_s) M, C, K WITH delta-3 coupling.

    Starts from the EXACT baseline ``whirl_flutter_flap._flap_matrices`` and adds
    the delta-3 aerodynamic flap-stiffness increment ``dK = -M_theta*tan(delta3)``
    on the cyclic-flap diagonal, plus (optionally) the flap->pylon hub-force cross
    term.  At ``delta3_deg = 0`` the additions are exactly zero => baseline.
    """
    M, C, K = _wff._flap_matrices(V, P)                 # baseline pylon+flap block
    t = math.tan(math.radians(delta3_deg))
    if t == 0.0:
        return M, C, K
    Vc = max(V, 1e-3)
    Mt = _flap_pitch_aero_moment(P, Vc)
    dK = -Mt * t                                        # delta3<0 -> dK>0 (stiffening)

    # (1) flap aero stiffness on the cyclic flap diagonal (beta_c, beta_s = rows 2,3)
    K[2, 2] += dK
    K[3, 3] += dK

    # (2) flap -> pylon cross-coupling: flapping-induced pitch changes the hub side
    #     force the flapped disk feeds the pylon through the overhang a.
    if pylon_cross:
        Q_n, _ = _proprotor_hub_derivatives(P["R"], P["Nb"], P["sigma"], P["a0"],
                                            P["Omega"], Vc, P["rho"])
        K[0, 2] += -t * P["a"] * Q_n
        K[1, 3] += -t * P["a"] * Q_n
    return M, C, K


def _delta3_state_matrix(V, P, delta3_deg, pylon_cross=True):
    """First-order 8x8 state matrix for x=[q,q'], q=[theta,psi,beta_c,beta_s]."""
    M, C, K = _delta3_matrices(V, P, delta3_deg, pylon_cross)
    Minv = np.linalg.inv(M)
    A = np.zeros((8, 8))
    A[:4, 4:] = np.eye(4)
    A[4:, :4] = -Minv @ K
    A[4:, 4:] = -Minv @ C
    return A


def _sweep_delta3(P, delta3_deg, Omega, v_max, v_step, pylon_cross=True):
    """Airspeed sweep: track the least-stable oscillatory (whirl) mode and return
    the speed where its damping crosses zero.  Mirrors ``whirl_flutter_flap`` so the
    delta-3 result is directly comparable.  Returns a dict with the flutter speed
    (inf if none in range), whirl frequency/direction and the low-speed damping."""
    v_flutter = float("inf")
    f_flutter = 0.0
    direction = "n/a"
    damping_low = None
    prev_g = prev_V = None
    last_freq = 0.0
    last_dir = "n/a"
    for V in np.arange(max(v_step, 0.5), v_max + 1e-9, v_step):
        A = _delta3_state_matrix(float(V), P, delta3_deg, pylon_cross)
        eig, vecs = np.linalg.eig(A)
        osc = [(i, e) for i, e in enumerate(eig) if e.imag > 1e-6]
        if not osc:
            continue
        i_crit, e_crit = max(osc, key=lambda t: t[1].real)
        g = float(e_crit.real)
        last_freq = abs(float(e_crit.imag)) / (2 * math.pi)
        last_dir = _whirl_direction(vecs[:2, i_crit], Omega)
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
        # unstable at the lowest swept speed -> flutters at/below it (no rising crossing);
        # guard against a false "clear" verdict.
        v_flutter = max(v_step, 0.5)
        f_flutter, direction = last_freq, last_dir
        no_flutter = False
    elif no_flutter:
        f_flutter = last_freq
        direction = last_dir
    return {
        "V_whirl": v_flutter,
        "no_flutter_in_range": no_flutter,
        "whirl_frequency_Hz": f_flutter,
        "whirl_direction": direction,
        "damping_low_speed": damping_low if damping_low is not None else 0.0,
    }


def whirl_flutter_delta3(dv, inp, res, delta3_deg: float = -15.0,
                         gimbal_freq_ratio: float | None = None,
                         v_max: float = 200.0, v_step: float = 0.5,
                         dive_factor: float | None = None,
                         flutter_margin: float | None = None,
                         pylon_cross: bool = True) -> dict:
    """Gimballed-proprotor whirl flutter WITH delta-3 pitch-flap coupling.

    Builds the pylon(2-DOF)+cyclic-flap(2-DOF) coupled model of
    ``whirl_flutter_flap`` and ADDS the delta-3 aerodynamic flap-stiffness increment
    ``dK = -M_theta*tan(delta3)`` (+ flap->pylon hub-force cross term), sweeps
    airspeed, eigen-solves the 8x8 state matrix, tracks the least-stable whirl mode
    and returns the speed where its damping crosses zero — next to the delta3=0
    baseline (``whirl_flutter_flap.whirl_flutter_flap`` at the SAME
    ``gimbal_freq_ratio``) so the delta-3 benefit is isolated.

    Parameters
    ----------
    delta3_deg : pitch-flap coupling angle (deg).  NEGATIVE stabilises (XV-15/V-22
        use ~ -15).  ``0`` reproduces the no-delta-3 flap baseline exactly.
    gimbal_freq_ratio : flap frequency / Omega (``nu_beta``), ~1.0-1.1 for a
        gimballed proprotor; passed identically to model and baseline.

    Returns a dict with ``V_whirl_flutter_delta3_ms`` (inf if none in range), the
    whirl frequency/direction, the delta-3 flap-stiffness increment and effective
    flap frequency, the clearance verdict vs the required speed, AND the no-delta-3
    baseline under ``baseline_no_delta3`` plus the delta-3 / baseline speed ratio.
    """
    from .config import DIVE_FACTOR, FLUTTER_MARGIN, GIMBAL_FREQ_RATIO_ASSUMED
    gimbal_freq_ratio = GIMBAL_FREQ_RATIO_ASSUMED if gimbal_freq_ratio is None else float(gimbal_freq_ratio)
    dive_factor = DIVE_FACTOR if dive_factor is None else float(dive_factor)
    flutter_margin = FLUTTER_MARGIN if flutter_margin is None else float(flutter_margin)
    P = _wff._flap_pylon_params(dv, inp, res, gimbal_freq_ratio)
    Omega, R, nu = P["Omega"], P["R"], P["nu"]

    # required clearance speed — SAME FAR-23.629 rule the other models use
    v_cruise = inp.mission.cruise_speed_ms
    v_dive = dive_factor * v_cruise
    v_req = flutter_margin * v_dive

    sw = _sweep_delta3(P, delta3_deg, Omega, v_max, v_step, pylon_cross)
    v_flutter = sw["V_whirl"]
    no_flutter = sw["no_flutter_in_range"]
    clears = no_flutter or (v_flutter >= v_req)
    mu_flutter = (v_flutter / (Omega * R)) if math.isfinite(v_flutter) else float("nan")

    # delta-3 characterization at the flap-frequency-defining condition ----------
    t = math.tan(math.radians(delta3_deg))
    Mt = _flap_pitch_aero_moment(P, max(v_dive, 1e-3))
    dK = -Mt * t
    K_flap_eff = P["K_g"] + dK
    nu_eff = math.sqrt(max(1.0 + K_flap_eff / (P["I_d"] * Omega ** 2), 0.0))
    f_flap_regress_eff = abs(nu_eff - 1.0) * Omega / (2 * math.pi)

    # no-delta-3 baseline (the SAME coupled flap model) for a direct comparison ----
    baseline = _wff.whirl_flutter_flap(dv, inp, res, gimbal_freq_ratio=gimbal_freq_ratio,
                                       v_max=v_max, v_step=v_step,
                                       dive_factor=dive_factor, flutter_margin=flutter_margin)
    v_base = baseline["V_whirl_flutter_flap_ms"]
    if math.isfinite(v_flutter) and math.isfinite(v_base) and v_base > 0:
        ratio = v_flutter / v_base
        gain = v_flutter - v_base
    else:
        ratio = float("nan")
        gain = float("nan")

    return {
        "V_whirl_flutter_delta3_ms": v_flutter,
        "no_flutter_in_range": no_flutter,
        "whirl_frequency_Hz": sw["whirl_frequency_Hz"],
        "whirl_direction": sw["whirl_direction"],
        "advance_ratio_at_flutter": mu_flutter,
        # delta-3 characterization
        "delta3_deg": delta3_deg,
        "tan_delta3": t,
        "M_theta_pitch_flap_moment_Nm_rad": Mt,
        "delta3_flap_stiffness_increment_Nm_rad": dK,
        "gimbal_spring_Nm_rad": P["K_g"],
        "flap_stiffness_effective_Nm_rad": K_flap_eff,
        "gimbal_freq_ratio_nu": nu,
        "flap_freq_ratio_effective_nu": nu_eff,
        "flap_regressing_Hz_effective": f_flap_regress_eff,
        "I_flap_diametral_kgm2": P["I_d"],
        "pylon_cross_coupling": bool(pylon_cross),
        # flight envelope / clearance
        "V_cruise_ms": v_cruise,
        "V_dive_ms": v_dive,
        "V_required_ms": v_req,
        "margin_vs_V_dive": (v_flutter / v_dive) if math.isfinite(v_flutter) else float("inf"),
        "margin_vs_required": (v_flutter / v_req) if math.isfinite(v_flutter) else float("inf"),
        "clear": bool(clears),
        # direct comparison vs the no-delta-3 flap baseline
        "V_whirl_baseline_no_delta3_ms": v_base,
        "delta3_over_baseline_ratio": ratio,
        "delta3_speed_gain_ms": gain,
        "baseline_no_delta3": baseline,
        # diagnostics
        "damping_low_speed": sw["damping_low_speed"],
        "Omega_rad_s": Omega,
        "v_max_swept_ms": v_max,
        "method": ("Coupled pylon(2-DOF)+gimbal-flap(2-DOF cyclic) whirl flutter WITH "
                   "delta-3 pitch-flap coupling: aero flap-stiffness increment "
                   "dK=-M_theta*tan(delta3) on the cyclic flap + flap->pylon hub-force "
                   "cross term (extends whirl_flutter_flap; XV-15/V-22 delta-3 cure)"),
        "idealizations": [
            "delta-3 modelled by its FIRST-ORDER aero flap-stiffness increment "
            "dK=-M_theta*tan(delta3) (+ flap->pylon hub-force cross term); linear "
            "quasi-steady pitch-flap coupling, not full nonlinear kinematics",
            "tiltrotor sign convention (Gaffey 1969): negative delta-3 stiffens the "
            "flap (opposite the helicopter/edgewise result)",
            "M_theta is a windmilling strip-theory pitch->flap-moment derivative; a "
            "powered/loaded proprotor changes its magnitude",
            "inherits every whirl_flutter_flap idealization: linear cyclic-flap "
            "gimbal model, quasi-steady aero, uniform inflow, ideal gimbal, pylon "
            "springs from wing GJ/EI, single flight condition — conceptual SCREEN",
        ],
        "references": [
            "Johnson, Rotorcraft Aeromechanics (2013)",
            "Gaffey, J. Am. Helicopter Soc. 14(2), 1969 (negative delta-3)",
            "Kvaternik & Kohn, NASA TP-1047 / TN D-7677 (1977)",
            "Nixon & Piatak et al., NASA Langley tiltrotor whirl-flutter studies",
            "Houbolt & Reed, NACA TR R-19 (1962)",
        ],
    }


def delta3_sweep(dv, inp, res, deltas_deg=(-45, -30, -15, 0, 15),
                 gimbal_freq_ratio: float | None = None,
                 v_max: float = 220.0, v_step: float = 0.5,
                 dive_factor: float | None = None,
                 flutter_margin: float | None = None,
                 pylon_cross: bool = True) -> dict:
    """Sweep delta-3 and answer THE question: can delta-3 alone clear whirl flutter?

    For each delta-3 in ``deltas_deg`` runs the coupled pylon+flap sweep, reports
    ``V_whirl`` and the margin vs the required speed, finds the delta-3 that
    MAXIMISES the whirl-flutter speed, and — by scanning 1 deg at a time over
    ``-45..0 deg`` and then bisecting the bracket where the margin first reaches
    1.0 — the MINIMUM
    ``|delta3|`` that clears (``None`` if no delta-3 in range clears).

    Returns a dict with a ``points`` list (one entry per delta-3), the best point,
    the minimum-|delta3|-that-clears, an ``any_clears`` verdict and the delta3=0
    baseline for reference.
    """
    from .config import DIVE_FACTOR, FLUTTER_MARGIN, GIMBAL_FREQ_RATIO_ASSUMED
    gimbal_freq_ratio = GIMBAL_FREQ_RATIO_ASSUMED if gimbal_freq_ratio is None else float(gimbal_freq_ratio)
    dive_factor = DIVE_FACTOR if dive_factor is None else float(dive_factor)
    flutter_margin = FLUTTER_MARGIN if flutter_margin is None else float(flutter_margin)
    P = _wff._flap_pylon_params(dv, inp, res, gimbal_freq_ratio)
    Omega, R = P["Omega"], P["R"]

    v_cruise = inp.mission.cruise_speed_ms
    v_dive = dive_factor * v_cruise
    v_req = flutter_margin * v_dive

    def v_of(d):
        return _sweep_delta3(P, d, Omega, v_max, v_step, pylon_cross)["V_whirl"]

    points = []
    for d in deltas_deg:
        sw = _sweep_delta3(P, float(d), Omega, v_max, v_step, pylon_cross)
        v = sw["V_whirl"]
        points.append({
            "delta3_deg": float(d),
            "V_whirl_ms": v,
            "margin_vs_required": (v / v_req) if math.isfinite(v) else float("inf"),
            "clear": bool((not math.isfinite(v)) or (v >= v_req)),
            "whirl_frequency_Hz": sw["whirl_frequency_Hz"],
            "whirl_direction": sw["whirl_direction"],
        })

    # best (max V_whirl); inf (no flutter in range) beats any finite speed
    def _key(p):
        v = p["V_whirl_ms"]
        return (1, 0.0) if not math.isfinite(v) else (0, v)
    best = max(points, key=_key)

    # baseline (delta3 = 0) for reference
    v0 = v_of(0.0)

    # minimum |delta3| that clears: scan -1,-2,... deg down to -45 for the first
    # clearing angle, then bisect the 1-deg bracket for a precise threshold.
    min_clear_delta3 = None
    min_clear_V = None
    prev_d = 0.0
    prev_clear = (not math.isfinite(v0)) or (v0 >= v_req)
    if prev_clear:
        min_clear_delta3 = 0.0
        min_clear_V = v0
    else:
        d = -1.0
        while d >= -45.0 - 1e-9:
            v = v_of(d)
            cl = (not math.isfinite(v)) or (v >= v_req)
            if cl:
                lo, hi = prev_d, d          # lo does NOT clear, hi clears (hi more negative)
                for _ in range(40):
                    mid = 0.5 * (lo + hi)
                    vm = v_of(mid)
                    if (not math.isfinite(vm)) or (vm >= v_req):
                        hi = mid
                    else:
                        lo = mid
                min_clear_delta3 = hi
                min_clear_V = v_of(hi)
                break
            prev_d = d
            d -= 1.0

    any_clears = min_clear_delta3 is not None

    # Does MORE delta-3 stay safe? `min_abs_delta3_that_clears_deg` only says where the
    # margin is first reached. Everything downstream of it -- "build -20 instead of -15
    # for margin" -- silently assumes V_whirl keeps rising. Whether it does depends on the
    # GIMBAL FLAP RATIO, which is why this is measured per run rather than asserted:
    #
    #   nu 1.05 (what the optimiser enforces)  -15..-23 deg: 23.22 -> 26.08, monotone
    #   nu 1.10 (what this module used to      -15..-23 deg: 33.56, 36.38, 36.07, 36.01,
    #            default to, and nothing else                36.12 -- a local maximum at
    #            in the tool used)                           -17 and a trough at -21
    #   nu 1.2548 (the blade's COMPUTED ratio,  -15..-23 deg: 53.00 -> 55.55, monotone
    #            blade_structure.blade_dynamics)
    #
    # So the trough is real at 1.10 and absent at both the ratio the optimiser uses and
    # the one this aircraft's blade actually has. The dip survives a 10x finer airspeed
    # grid unchanged to 3 significant figures, so where it appears it is a
    # governing-branch switch and not discretisation. 5 deg steps: fine enough to catch a
    # re-crossing of any width a builder could hit, ~7 extra eigen-solves.
    clear_contiguous = None
    dip_delta3_deg = None
    if any_clears:
        clear_contiguous = True
        d = math.floor(min_clear_delta3 / 5.0) * 5.0
        while d >= -45.0 - 1e-9:
            vd = v_of(d)
            if math.isfinite(vd) and vd < v_req:
                clear_contiguous = False
                if dip_delta3_deg is None:
                    dip_delta3_deg = d
            d -= 5.0

    # Monotonicity of the swept points, measured -- the note used to CLAIM it.
    fin = [(p_["delta3_deg"], p_["V_whirl_ms"]) for p_ in points
           if math.isfinite(p_["V_whirl_ms"])]
    fin.sort(key=lambda t: -t[0])          # 0, -15, -30, ... (increasingly negative)
    non_monotone_at = [d for (d, v), (_, pv) in zip(fin[1:], fin[:-1]) if v < pv - 1e-9]

    return {
        "points": points,
        "best_delta3_deg": best["delta3_deg"],
        "best_V_whirl_ms": best["V_whirl_ms"],
        "best_margin_vs_required": best["margin_vs_required"],
        "best_clears": best["clear"],
        "V_whirl_delta3_0_ms": v0,
        "any_delta3_clears": bool(any_clears),
        "min_abs_delta3_that_clears_deg": (abs(min_clear_delta3)
                                           if min_clear_delta3 is not None else None),
        "min_clear_delta3_deg": min_clear_delta3,
        "min_clear_V_whirl_ms": min_clear_V,
        "clear_region_contiguous": clear_contiguous,
        "first_dip_below_required_deg": dip_delta3_deg,
        "monotone_over_swept_points": (len(non_monotone_at) == 0),
        "non_monotone_at_deg": non_monotone_at,
        # flight envelope / bookkeeping
        "V_cruise_ms": v_cruise,
        "V_dive_ms": v_dive,
        "V_required_ms": v_req,
        "gimbal_freq_ratio_nu": P["nu"],
        "Omega_rad_s": Omega,
        "pylon_cross_coupling": bool(pylon_cross),
        "search_range_deg": (-45.0, 0.0),
        "method": ("delta-3 sweep on the coupled pylon+gimbal-flap whirl-flutter "
                   "model; per-delta3 airspeed sweep + eigen-solve, best (max "
                   "V_whirl) and bisected minimum |delta3| that clears V_required"),
        "note": ("Negative delta-3 stiffens the flap and raises V_whirl "
                 "(tiltrotor/Gaffey sign)"
                 + (" MONOTONICALLY over the swept points at this gimbal ratio."
                    if len(non_monotone_at) == 0 else
                    " -- but NOT monotonically at this gimbal ratio: there is a local "
                    "maximum and a shallow trough where the governing branch switches, "
                    "unchanged under a 10x finer airspeed grid.")
                 + " Monotonicity is a property of nu, not of delta-3 alone: measured on "
                 "the baseline it holds at nu 1.05 and at the blade's computed 1.2548, "
                 "and fails at 1.10. Use clear_region_contiguous, not the sign of "
                 "delta-3, to decide whether adding coupling beyond the threshold is "
                 "still safe. Whether a REALISTIC delta-3 (~-15 deg, as on XV-15/V-22) "
                 "is enough BY ITSELF also depends on nu, and strongly: the minimum "
                 "|delta-3| that clears is 32.1 deg at nu 1.05 (what the optimiser "
                 "enforces), 13.8 deg at nu 1.10 (which nothing else in the tool used) "
                 "and 0.0 deg at the blade's computed 1.2548 -- so read "
                 "min_abs_delta3_that_clears_deg together with gimbal_freq_ratio_nu, "
                 "never on its own."),
    }
