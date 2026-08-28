"""Radially-integrated Blade-Element Momentum Theory (BEMT) for the proprotor.

propulsion.py sizes hover with momentum theory and a lumped figure-of-merit.
This module integrates the blade station-by-station along the radius with the
ACTUAL chord and twist distributions, solving the standard closed-form hover BEMT
inflow with a Prandtl tip-loss factor at each station (Leishman, *Principles of
Helicopter Aerodynamics*, ch. 3). Hover inflow:

    sigma(x) = Nb * c(x) / (pi * R),     x = r / R
    lambda(x) = (sigma*a / 16F) * (sqrt(1 + 32F*theta*x/(sigma*a)) - 1)   [iterate F]
    dCT = 0.5 * sigma * a * (theta - lambda/x) * x^2 dx
    CP  = integral( lambda*dCT + 0.5*sigma*cd0*x^3 dx )
    FM  = (CT^1.5 / sqrt2) / CP

It lets us (a) get FM from the real blade shape instead of a fixed 0.65, and
(b) quantify how much the ideal Betz/Goldstein blade (hyperbolic chord + 1/x
twist, which gives uniform inflow = minimum induced power) beats a naive
linearly-tapered, linearly-twisted blade. A small real-propeller table anchors
the disk-loading / FM range to hardware.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

CL_ALPHA = 5.75          # lift-curve slope (per rad), typical low-Re section
BLADE_CD0 = 0.020        # blade profile drag coefficient
ROOT_CUTOUT = 0.15       # blade starts at 15% R (hub)


def _prandtl_F(x: float, phi: float, n_blades: int) -> float:
    """Prandtl tip-loss factor at station x with inflow angle phi."""
    if x >= 1.0 or phi <= 1e-6:
        return 1.0
    f = n_blades / 2 * (1 - x) / (x * phi)
    return max(2 / math.pi * math.acos(min(1.0, math.exp(-f))), 1e-3)


NU_AIR = 1.46e-5           # kinematic viscosity, m^2/s


def bemt_hover(radius_m: float, n_blades: int, omega_rad_s: float, rho: float,
               chord_over_R, pitch_rad, cl_alpha: float = CL_ALPHA,
               cd0: float = BLADE_CD0, root: float = ROOT_CUTOUT, n: int = 80,
               tip_loss: bool = True, cd0_fn=None) -> dict:
    """Hover thrust/power/FM by integrating BEMT along the blade.

    chord_over_R(x) and pitch_rad(x) are callables of the normalized radius x=r/R.

    ``cd0_fn(re)`` optionally replaces the constant blade profile drag with a
    Reynolds-dependent one, evaluated at each station from the local relative speed
    and chord. This is not decoration: validated against the six UIUC static sweeps
    (validation/validate_bemt_static.py), the constant-cd0 form under-predicts hover
    POWER by 40% across every propeller, which over-predicts figure of merit by ~37%
    (predicted 0.79 against a measured 0.58). A blade trade that weighs hover against
    cruise on top of that bias tips the wrong way and picks the wrong blade pitch.
    """
    xs = [root + (1.0 - root) * (i + 0.5) / n for i in range(n)]   # midpoint rule
    dx = (1.0 - root) / n
    CT = CP = 0.0
    for x in xs:
        sigma = n_blades * chord_over_R(x) / math.pi
        th = pitch_rad(x)
        a = cl_alpha
        F = 1.0
        lam = 0.0
        for _ in range(20 if tip_loss else 1):
            disc = 1 + 32 * F * th * x / (sigma * a) if sigma > 0 else 1.0
            lam = (sigma * a / (16 * F)) * (math.sqrt(max(disc, 0.0)) - 1) if disc > 0 else 0.0
            if not tip_loss:
                break
            newF = _prandtl_F(x, lam / x if x > 0 else 0.0, n_blades)
            if abs(newF - F) < 1e-4:
                F = newF
                break
            F = newF
        phi = lam / x if x > 0 else 0.0
        cl = a * (th - phi)
        dCT = 0.5 * sigma * cl * x * x * dx
        CT += dCT
        cd = cd0
        if cd0_fn is not None:
            c_local = chord_over_R(x) * radius_m
            w_local = math.hypot(omega_rad_s * x * radius_m, lam * omega_rad_s * radius_m)
            cd = cd0_fn(w_local * c_local / NU_AIR)
        CP += lam * dCT + 0.5 * sigma * cd * x ** 3 * dx
    A = math.pi * radius_m ** 2
    v_tip = omega_rad_s * radius_m
    T = CT * rho * A * v_tip ** 2
    P = CP * rho * A * v_tip ** 3
    fm = (CT ** 1.5 / math.sqrt(2)) / CP if CP > 0 else 0.0
    return {"CT": CT, "CP": CP, "FM": fm, "thrust_N": T, "power_W": P,
            "tip_speed_ms": v_tip}


def _solve_collective(target_thrust_N, radius_m, n_blades, omega, rho, chord_over_R,
                      base_pitch, cl_alpha=CL_ALPHA, cd0=BLADE_CD0,
                      stall_aware: bool = True) -> dict:
    """Bisection on a collective pitch offset so BEMT thrust hits the target.

    `stall_aware` routes the hover solve through `prop_forward.bemt_hover_nl`, whose
    section can stall. The closed-form `bemt_hover` above cannot: it uses Cl = a*alpha
    with no ceiling, which against the six measured UIUC static sweeps over-predicts
    figure of merit by ~73% at this scale (validation/validate_bemt_static.py). The
    numbers this function feeds reach the user through the dossier, and with the linear
    model they read 1.26x high in absolute FM and 2.2x high on the ideal-vs-linear blade
    GAIN (0.756/0.798/+5.6% against a stall-aware 0.657/0.673/+2.5%). The conclusion —
    the ideal blade wins — survives; only its size was inflated.
    """
    solver = None
    if stall_aware:
        try:
            from .prop_forward import bemt_hover_nl as _nl
            solver = _nl
        except Exception:
            solver = None
    lo_deg, hi_deg = -5.0, 35.0

    def _at(collective_rad):
        if solver is not None:
            return solver(omega, radius_m, n_blades, chord_over_R,
                          lambda x, m=collective_rad: base_pitch(x) + m, rho)
        return bemt_hover(radius_m, n_blades, omega, rho, chord_over_R,
                          lambda x, m=collective_rad: base_pitch(x) + m, cl_alpha, cd0)

    # SCAN, then refine -- and say so when the target is out of reach.
    # Plain bisection assumes thrust rises monotonically with collective. With a
    # stalling section it SATURATES and can fall back, so bisection walks to a bracket
    # end, and the version this replaces then returned that end AS IF it were a trim.
    # The signature was two different disk loadings coming back with identical figures
    # of merit: 100 and 150 N/m^2 both gave FM 0.5392 (pinned at -5 deg), and 500 through
    # 1000 N/m^2 all gave 0.4552 (pinned at 35 deg). Neither was a trimmed rotor.
    n_scan = 17
    pts = [(x, _at(math.radians(x)))
           for x in (lo_deg + (hi_deg - lo_deg) * i / (n_scan - 1) for i in range(n_scan))]
    thrusts = [r["thrust_N"] for _, r in pts]

    a_deg = b_deg = None
    for (xa, ra), (xb, rb) in zip(pts, pts[1:]):
        if (ra["thrust_N"] - target_thrust_N) * (rb["thrust_N"] - target_thrust_N) <= 0.0:
            # order the bracket so thrust increases from a to b, post-stall segments too
            a_deg, b_deg = ((xa, xb) if ra["thrust_N"] <= rb["thrust_N"] else (xb, xa))
            break

    if a_deg is None:
        short = max(thrusts) < target_thrust_N
        pick = max(pts, key=lambda p: p[1]["thrust_N"]) if short else             min(pts, key=lambda p: p[1]["thrust_N"])
        out = dict(pick[1])
        out["collective_deg"] = pick[0]
        out["trimmed"] = False
        out["trim_error"] = pick[1]["thrust_N"] / target_thrust_N - 1.0
        out["trim_reason"] = (
            f"blade cannot reach {target_thrust_N:.1f} N anywhere in "
            f"{lo_deg:.0f}..{hi_deg:.0f} deg collective (max {max(thrusts):.1f} N)"
            if short else
            f"blade makes {min(thrusts):.1f} N even at {lo_deg:.0f} deg, above the "
            f"{target_thrust_N:.1f} N target")
        out["stall_aware"] = solver is not None
        return out

    a, b = math.radians(a_deg), math.radians(b_deg)
    res, mid = None, 0.5 * (a + b)
    for _ in range(20):
        mid = 0.5 * (a + b)
        res = _at(mid)
        if res["thrust_N"] < target_thrust_N:
            a = mid
        else:
            b = mid
    res = dict(res)
    err = res["thrust_N"] / target_thrust_N - 1.0
    res["collective_deg"] = math.degrees(mid)
    res["trim_error"] = err
    res["trimmed"] = abs(err) < 0.02
    res["trim_reason"] = "" if res["trimmed"] else (
        f"bisection closed {err:+.1%} off the target thrust")
    res["stall_aware"] = solver is not None
    return res


def ideal_vs_linear_blade(dv, inp, res) -> dict:
    """Run BEMT on THIS rotor for two blades of equal solidity — a naive linear one
    and the ideal Betz/Goldstein one (hyperbolic chord + 1/x twist = uniform inflow,
    minimum induced power) — both trimmed to the hover thrust. The FM gap is the
    payoff of using the physically-optimal blade the tool already draws."""
    from .propulsion import hover_download_factor
    R = dv.rotor_radius_m
    Nb = inp.rotor_blades
    v_tip = inp.rotor_tip_speed_ms
    omega = v_tip / R
    import aerosandbox as asb
    rho = float(asb.Atmosphere(altitude=inp.mission.altitude_m).density())
    download = hover_download_factor(dv, inp)
    thrust_per_rotor = res.mtow_kg * 9.81 * download / inp.n_rotors

    # EQUAL SOLIDITY, or this measures blade AREA instead of blade SHAPE.
    # The two shape functions do not carry the same area on their own: integrated over
    # the working span [ROOT_CUTOUT, 1] the Betz 1/x chord holds 10% more blade than the
    # linear one. The earlier version multiplied both by `sigma*pi/Nb` and called that
    # equal solidity, which handed the "ideal" blade a tenth more area to win with -- and
    # it still lost. Each shape is scaled to the same solidity here, and the realised
    # solidity of both ships in the result so the claim stays checkable.
    sigma = inp.rotor_solidity

    from .prop_forward import at_solidity, solidity_of

    def _solidity_of(c_over_R):
        return solidity_of(c_over_R, Nb, ROOT_CUTOUT)

    def _at_solidity(shape):
        return at_solidity(shape, Nb, sigma, ROOT_CUTOUT)

    linear_chord = _at_solidity(lambda x: 1.3 - 0.6 * x)               # linear taper
    ideal_chord = _at_solidity(lambda x: min(2.0, 0.5 / max(x, 0.2)))  # Betz 1/x, capped
    def linear_twist(x):
        return math.radians(20 - 12 * x)                   # simple washout
    def ideal_twist(x):
        return math.atan(0.10 / x) if x > 0 else math.radians(30)  # theta_tip/x

    lin = _solve_collective(thrust_per_rotor, R, Nb, omega, rho, linear_chord, linear_twist)
    idl = _solve_collective(thrust_per_rotor, R, Nb, omega, rho, ideal_chord, ideal_twist)
    # WHICH blade wins is not a fixed fact, and the reason has to travel with the
    # number. "Ideal" (Betz/Goldstein) means minimum INDUCED power for a blade with no
    # stall and no profile drag. That is not the same as the best figure of merit at a
    # real disk loading: the Betz chord goes as 1/x, so its fat root runs the highest
    # local lift coefficient and is the first thing to separate. Below the loading where
    # that root separates, the ideal blade wins as the theory says; above it, it loses.
    # The stall counts and disk loading that decide it for THIS rotor are returned rather
    # than written here, because a measured number in a comment goes stale silently and
    # this one already did twice.
    return {
        "linear_trimmed": lin.get("trimmed"), "ideal_trimmed": idl.get("trimmed"),
        "trimmed": bool(lin.get("trimmed") and idl.get("trimmed")),
        "linear_trim_reason": lin.get("trim_reason"),
        "ideal_trim_reason": idl.get("trim_reason"),
        "linear_collective_deg": lin.get("collective_deg"),
        "ideal_collective_deg": idl.get("collective_deg"),
        "linear_stalled_stations": lin.get("stalled_stations"),
        "ideal_stalled_stations": idl.get("stalled_stations"),
        "n_stations": lin.get("n_stations"),
        "winner": ("ideal" if idl["FM"] > lin["FM"] else "linear")
                  if (lin.get("trimmed") and idl.get("trimmed")) else None,
        "reason": (
            "figures of merit are not comparable here: "
            + "; ".join(f"{n} blade {r}" for n, r in
                        (("linear", lin.get("trim_reason")), ("ideal", idl.get("trim_reason")))
                        if r)
            if not (lin.get("trimmed") and idl.get("trimmed")) else
            "minimum-induced-power blade wins at equal solidity, as the theory says "
            "when neither blade is stall-limited" if idl["FM"] > lin["FM"] else
            "the ideal (Betz) blade's 1/x root chord stalls first at this disk loading"),
        "thrust_per_rotor_N": thrust_per_rotor,
        "disk_loading_N_m2": thrust_per_rotor / (math.pi * R * R),
        "solidity": sigma,
        "linear_solidity": _solidity_of(linear_chord),
        "ideal_solidity": _solidity_of(ideal_chord),
        "linear_FM": lin["FM"], "linear_power_W": lin["power_W"] * inp.n_rotors,
        "ideal_FM": idl["FM"], "ideal_power_W": idl["power_W"] * inp.n_rotors,
        "FM_gain_pct": (idl["FM"] / lin["FM"] - 1) * 100 if lin["FM"] > 0 else 0.0,
        "power_saved_W": (lin["power_W"] - idl["power_W"]) * inp.n_rotors,
        "rho": rho,
    }


@dataclass
class Prop:
    name: str
    diameter_in: float
    pitch_in: float
    blades: int


# Representative small-UAV propellers (real APC/T-Motor model designations). Used
# to sanity-check that our rotor's disk loading and BEMT FM land in the hardware
# range — geometry specs are the manufacturers'; thrust/FM come from BEMT.
PROP_DB = [
    Prop("APC 10x5E", 10, 5, 2),
    Prop("APC 12x6E", 12, 6, 2),
    Prop("APC 14x7E", 14, 7, 2),
    Prop("T-Motor 15x5", 15, 5, 2),
    Prop("APC 18x8", 18, 8, 2),
]


def prop_bemt(prop: Prop, rpm: float, rho: float = 1.225) -> dict:
    """Static-hover BEMT of a catalogue prop: pitch/diameter sets the twist
    (theta(x) = atan(pitch / (2*pi*x*R))), chord from a representative taper."""
    R = prop.diameter_in * 0.0254 / 2
    pitch_m = prop.pitch_in * 0.0254
    omega = rpm * 2 * math.pi / 60
    # activity-typical chord ~ 8% D constant-ish, mild taper
    def chord_over_R(x):
        return 0.16 * (1.1 - 0.5 * x)
    def pitch_rad(x):
        return math.atan(pitch_m / (2 * math.pi * max(x, 0.15) * R))
    r = bemt_hover(R, prop.blades, omega, rho, chord_over_R, pitch_rad)
    A = math.pi * R ** 2
    r["disk_loading_Nm2"] = r["thrust_N"] / A
    r["diameter_in"] = prop.diameter_in
    r["rpm"] = rpm
    return r
