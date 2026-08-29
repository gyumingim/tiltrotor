"""Forward-flight proprotor BEMT — cruise efficiency as a FUNCTION, not a constant.

Why this exists
---------------
`propulsion.ETA_PROP_CRUISE` was a single number (0.70). A constant cannot answer
the one question the literature says matters most for a tiltrotor's cruise:

    "at what rotor speed should the proprotor turn in cruise?"

Measured (LITERATURE_2020s.md §22): proprotor efficiency **0.6079 @3200 rpm ->
0.7733 @2000 rpm, +27%**, and modern tilt-rotor systems cruise at **40-70% of
hover rpm** where older ones held 83-100%. A fixed eta is blind to that entire
design freedom: it reports the same cruise power whether the rotor is turning at
its hover speed (bad) or slowed to its efficient advance ratio (good).

The physics is just the advance ratio. A blade station at x = r/R sees the
freestream V axially and Omega*r tangentially, so its angle of attack is
    alpha(x) = theta(x) - atan( V(1+a) / (Omega r (1-a')) ).
Hold Omega at the hover value and V/(Omega R) is small: every station runs at high
alpha, high induced loss, low eta. Slow Omega and alpha falls toward the section's
efficient point -- until Omega gets so low that alpha goes negative and the blade
starts windmilling. Between those is a peak, and its location is what the rpm
schedule needs.

Model
-----
Standard propeller blade-element momentum theory (Glauert), one annulus per
station, Prandtl tip loss, solved by damped fixed-point iteration on the axial
and swirl induction factors (a, a'):

    sigma'(x) = Nb*c(x) / (2*pi*r)                    local solidity
    phi       = atan( V(1+a) / (Omega r (1-a')) )     inflow angle
    alpha     = theta(x) - phi
    Cn = Cl cos(phi) - Cd sin(phi);  Ct = Cl sin(phi) + Cd cos(phi)
    a /(1+a ) = sigma' Cn / (4 F sin^2(phi))          axial momentum
    a'/(1-a') = sigma' Ct / (4 F sin(phi) cos(phi))   angular momentum

then T = int 0.5 rho W^2 Nb c Cn dr,  Q = int 0.5 rho W^2 Nb c Ct r dr,
P = Omega Q, eta = T V / P, J = V/(nD), CT = T/(rho n^2 D^4), CP = P/(rho n^3 D^5).

Validation
----------
`validation/validate_bemt_jsweep.py` runs this against SIX measured APC propeller
J-sweeps (UIUC Propeller DB, Brandt & Selig AIAA 2011-1255) using each prop's own
measured chord/twist distribution. The section model (`SECTION`) is set ONCE from
low-Reynolds airfoil practice and is **not** tuned per propeller -- see
`validate_bemt_jsweep.py` for the measured error, both in absolute eta and, more
importantly for us, in the LOCATION of the efficiency peak, since that is what the
rpm schedule actually consumes.

Honest scope: this is a 2-D-section BEMT. It has no radial flow, no unsteady
effects, no hub/spinner, and no compressibility. It is used here for the *trend*
eta(J) and the *location* of its optimum; the absolute level is cross-checked
against measurement and the residual error is reported by the validator rather
than absorbed into a fudge factor.
"""
from __future__ import annotations

import dataclasses
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Section:
    """Low-Reynolds 2-D section model. One setting for every propeller — a per-prop
    fit would make the validation meaningless."""
    cl_alpha: float = 5.75      # 1/rad, thin-airfoil value knocked down for low Re
    alpha0_deg: float = -2.5    # zero-lift angle of a mildly cambered prop section
    cl_max: float = 1.15        # low-Re stall ceiling
    cd0: float = 0.020          # profile drag at zero lift, AT re_ref
    cd_k: float = 0.020         # induced/viscous quadratic term, Cd = cd0 + k*Cl^2
    re_ref: float = 2.0e5       # Reynolds number the cd0 above is quoted at
    re_exp: float = 0.25        # cd0 ~ Re^-0.25; see cd0_at() for the bracket
    re_floor: float = 3.0e4     # below this the correlation is not extrapolated
    re_cap: float = 1.0e6       # and above this the benefit is capped
    # POST-STALL model. "flat" is what this section has always done: hold Cl at cl_max
    # and add a fixed 0.10 to Cd. Neither half has a source, and the design leans on
    # them -- the blade this tool builds runs 45% of its span stalled in hover, so the
    # hover thrust and the design window's lower bound sit on top of this branch.
    #
    # "viterna" is the standard post-stall extrapolation used by wind-turbine and
    # rotorcraft BEM codes (L.A. Viterna & Janetzke 1982; L. Viterna & Corrigan 1982),
    # which continues the polar to 90 deg on flat-plate theory:
    #     Cl = A1*sin(2a) + A2*cos^2(a)/sin(a),   A1 = Cd_max/2
    #     Cd = B1*sin^2(a) + B2*cos(a),           B1 = Cd_max
    #     Cd_max = 1.11 + 0.018*AR  (AR 9-10 covers most blades -> Cd_max ~ 1.28)
    # A2 and B2 are defined so the branch meets (Cl_s, Cd_s) exactly at the stall angle,
    # so no blending is needed -- verified to 1e-16 here.
    #
    # WHICH ONE IS RIGHT WAS SETTLED BY MEASUREMENT, and it is not the textbook one.
    # Run on the same six UIUC static (wind-off) sweeps that anchor the rest of this
    # module, at the mid-rpm point of each, with 40 stations and each prop on its own
    # measured chord and twist:
    #
    #     post-stall     CT mean err    CT MAE    CP MAE
    #     flat            -4.4%          6.5%     14.9%
    #     viterna        -19.5%         19.5%     32.0%
    #
    # Viterna is three times worse on thrust. The reason is regime, not implementation:
    # those propellers run 47-100% of their span stalled in the static condition, so the
    # post-stall branch IS the answer, and Viterna is a DEEP-stall flat-plate
    # extrapolation built to reach 90 deg. Just past cl_max a low-Reynolds section with
    # a laminar separation bubble stalls SOFTLY and holds lift near cl_max far longer
    # than flat-plate theory allows; Viterna drops it to 0.87 by 15 deg and 0.78 by
    # 25 deg and under-predicts thrust accordingly.
    #
    # So "flat" is the default not for lack of a source but because it wins on the data,
    # and this comment is that source. "viterna" stays available: it is the right shape
    # at genuinely high incidence, and it is a useful pessimistic bracket.
    # (validation/validate_post_stall.py reproduces the table.)
    post_stall: str = "flat"    # "flat" | "viterna"
    viterna_AR: float = 9.5     # blade aspect ratio in Cd_max; 9-10 fits most blades

    def cd0_at(self, re: float) -> float:
        """Profile drag scaled to the LOCAL Reynolds number.

        This is not cosmetic: the rpm schedule works by slowing the rotor, which
        lowers Re at every station (Re = W*c/nu, and W falls with Omega). With a
        constant cd0 the model would collect the benefit of slowing down and pay
        none of the cost, and would happily recommend an unphysically slow rotor.
        The exponent is BRACKETED BY PHYSICS, not fitted: a laminar flat plate gives
        Cf ~ Re^-0.5 and a turbulent one Re^-0.2, and a real low-Re section (laminar
        bubble, turbulent reattachment) sits between them. Within that admissible
        bracket the six-propeller validation gives a peak-J error of 3.6% (exp 0.25)
        to 5.0% (exp 0.5) against 8.3% with no Re dependence at all. 0.25 is the
        nominal because most of the blade runs above transition here; the bracket is
        carried as model-form uncertainty and `validate_bemt_jsweep.py --bracket`
        re-runs the rpm schedule at both ends to show the recommendation does not
        depend on the choice.

        Honest limit: the Re treatment does NOT improve the absolute LEVEL — the
        cross-propeller spread of the eta error is 0.065 with it and 0.063 without.
        The level error is dominated by what this model omits (hub, spinner, blade
        thickness, real section data), which is why the mission path uses this model
        as a RATIO against the measurement-anchored ETA_PROP_CRUISE.
        """
        r = min(max(re, self.re_floor), self.re_cap)
        return self.cd0 * (self.re_ref / r) ** self.re_exp

    def _viterna(self, delta: float, cd0: float) -> tuple[float, float]:
        """Viterna-Corrigan branch, entered at the stall point and mirrored for
        negative incidence about the zero-lift angle so both sides stay continuous."""
        a0 = math.radians(self.alpha0_deg)
        delta_s = self.cl_max / self.cl_alpha          # incidence past zero lift at stall
        a_s = delta_s + a0                             # geometric stall angle
        cl_s = self.cl_max
        cd_s = cd0 + self.cd_k * cl_s * cl_s
        cd_max = 1.11 + 0.018 * self.viterna_AR
        sa, ca = math.sin(a_s), math.cos(a_s)
        a1, b1 = 0.5 * cd_max, cd_max
        a2 = (cl_s - cd_max * sa * ca) * sa / (ca * ca)
        b2 = (cd_s - cd_max * sa * sa) / ca
        # evaluate on the positive side, then carry the sign back
        sgn = 1.0 if delta > 0.0 else -1.0
        a = min(abs(delta) + a0, 0.5 * math.pi)        # flat plate beyond 90 deg
        sn = max(math.sin(a), 1e-6)
        cl = a1 * math.sin(2.0 * a) + a2 * math.cos(a) ** 2 / sn
        cd = b1 * math.sin(a) ** 2 + b2 * math.cos(a)
        return sgn * cl, cd

    def coeffs(self, alpha_rad: float, re: float | None = None) -> tuple[float, float]:
        delta = alpha_rad - math.radians(self.alpha0_deg)
        cl = self.cl_alpha * delta
        cd0 = self.cd0 if re is None else self.cd0_at(re)
        if abs(cl) <= self.cl_max:
            return cl, cd0 + self.cd_k * cl * cl
        if self.post_stall == "viterna":
            return self._viterna(delta, cd0)
        cl = math.copysign(self.cl_max, cl)     # post-stall: hold Cl, pay drag
        return cl, cd0 + self.cd_k * cl * cl + 0.10


# The section model. Functions take `section=None` and resolve to THIS at call time --
# binding it as a default argument (`section: Section = SECTION`) froze it at import, so
# reassigning `prop_forward.SECTION` for a sensitivity sweep silently did nothing. That
# is the classic default-evaluated-once trap and it hid a whole class of study.
SECTION = Section()
ROOT_CUTOUT = 0.15
NU_AIR = 1.46e-5          # kinematic viscosity, m^2/s (sea level, 15 C)
SCAN_STEP_DEG = 3.0       # pitch-scan step; the scan only brackets, the refine bisects
SCAN_STATIONS = 14        # blade stations during that scan (full count for the refine)
TRIM_TOL = 1e-3           # relative thrust tolerance; the trim bisections exit here
#                           rather than burning a fixed 50 steps. The optimizer calls
#                           this thousands of times, and 0.1% of thrust is far below
#                           the model's own validated accuracy.


def trim_collective_to_thrust(evaluate, target_N: float, lo_deg: float = -10.0,
                              hi_deg: float = 40.0, n_scan: int = 13,
                              n_refine: int = 22, tol: float = 0.02) -> dict:
    """Bisect a collective offset onto a target thrust -- and SAY SO when it cannot.

    `evaluate(collective_rad)` returns a BEMT result dict carrying "thrust_N".

    Every collective trim here started life as a bare bisection: run a fixed number of
    iterations, return whatever the last evaluation was. Two things break that.

      * Thrust SATURATES past stall instead of rising, so the function is not monotonic
        and a bisection can settle on the far side of the peak -- a blade that "makes
        the thrust" only by being deeply separated.
      * When the target is simply out of reach, the loop walks to a bracket END and
        returns it as though it were a trim. The tell was two different disk loadings
        coming back with IDENTICAL figures of merit (100 and 150 N/m^2 both at the low
        bracket, 500 through 1000 N/m^2 all at the high one).

    So: scan the range, take the FIRST crossing (the unstalled side of the peak),
    refine inside that bracket, and report `trimmed` either way. Callers that compare
    two rotors must check it -- comparing an untrimmed rotor against a trimmed one is
    not a comparison.
    """
    pts = []
    for i in range(n_scan):
        d = lo_deg + (hi_deg - lo_deg) * i / (n_scan - 1)
        pts.append((math.radians(d), evaluate(math.radians(d))))
    thrusts = [r["thrust_N"] for _, r in pts]

    a = b = None
    for (ra, va), (rb, vb) in zip(pts, pts[1:]):
        if (va["thrust_N"] - target_N) * (vb["thrust_N"] - target_N) <= 0.0:
            a, b = ((ra, rb) if va["thrust_N"] <= vb["thrust_N"] else (rb, ra))
            break

    if a is None:
        short = max(thrusts) < target_N
        pick = (max(pts, key=lambda p: p[1]["thrust_N"]) if short
                else min(pts, key=lambda p: p[1]["thrust_N"]))
        return {"result": pick[1], "collective_rad": pick[0],
                "collective_deg": math.degrees(pick[0]), "trimmed": False,
                "trim_error": pick[1]["thrust_N"] / target_N - 1.0 if target_N else 0.0,
                "trim_reason": (
                    f"blade cannot reach {target_N:.2f} N anywhere in "
                    f"{lo_deg:.0f}..{hi_deg:.0f} deg collective (max {max(thrusts):.2f} N)"
                    if short else
                    f"blade makes {min(thrusts):.2f} N even at {lo_deg:.0f} deg, above "
                    f"the {target_N:.2f} N target")}

    out, mid = None, 0.5 * (a + b)
    for _ in range(n_refine):
        mid = 0.5 * (a + b)
        out = evaluate(mid)
        if abs(out["thrust_N"] - target_N) <= TRIM_TOL * target_N:
            break
        if out["thrust_N"] < target_N:
            a = mid
        else:
            b = mid
    err = out["thrust_N"] / target_N - 1.0 if target_N else 0.0
    return {"result": out, "collective_rad": mid, "collective_deg": math.degrees(mid),
            "trimmed": abs(err) <= tol, "trim_error": err,
            "trim_reason": "" if abs(err) <= tol else
            f"bisection closed {err:+.1%} off the target thrust"}



def _prandtl_F(x: float, phi: float, n_blades: int) -> float:
    """Prandtl tip-loss factor. Also applies the root loss at the hub cut-out."""
    s = abs(math.sin(phi))
    if s < 1e-6 or x >= 1.0:
        return 1e-3 if x >= 1.0 else 1.0
    f_tip = n_blades * (1.0 - x) / (2.0 * x * s)
    F = 2.0 / math.pi * math.acos(min(1.0, math.exp(-f_tip)))
    if x > ROOT_CUTOUT:
        f_root = n_blades * (x - ROOT_CUTOUT) / (2.0 * x * s)
        F *= 2.0 / math.pi * math.acos(min(1.0, math.exp(-f_root)))
    return max(F, 1e-3)


def bemt_forward(V_ms: float, omega_rad_s: float, radius_m: float, n_blades: int,
                 chord_over_R, pitch_rad, rho: float = 1.225,
                 section: Section | None = None, n_stations: int = 40,
                 root: float = ROOT_CUTOUT) -> dict:
    """Axial-flow propeller BEMT. Returns thrust, power, eta, J, CT, CP.

    ``chord_over_R(x)`` and ``pitch_rad(x)`` are callables of x = r/R; ``pitch_rad``
    is the blade angle from the plane of rotation to the chord line (UIUC ``beta``).
    """
    section = section or SECTION      # resolved at CALL time, not definition time
    R, Nb = radius_m, n_blades
    if omega_rad_s <= 1e-6 or R <= 0:
        return {"thrust_N": 0.0, "power_W": 0.0, "eta": 0.0, "J": float("inf"),
                "CT": 0.0, "CP": 0.0, "converged": False}
    dx = (1.0 - root) / n_stations
    T = Q = 0.0
    converged_all = True
    for i in range(n_stations):
        x = root + (i + 0.5) * dx
        r = x * R
        c = chord_over_R(x) * R
        if c <= 0:
            continue
        sigma_p = Nb * c / (2.0 * math.pi * r)
        theta = pitch_rad(x)
        a, ap = 0.0, 0.0
        ok = False
        for _ in range(200):
            v_ax = V_ms * (1.0 + a)
            v_tan = omega_rad_s * r * (1.0 - ap)
            if v_tan <= 1e-6:
                break
            phi = math.atan2(v_ax, v_tan)
            F = _prandtl_F(x, phi, Nb)
            re = math.hypot(v_ax, v_tan) * c / NU_AIR
            cl, cd = section.coeffs(theta - phi, re)
            cn = cl * math.cos(phi) - cd * math.sin(phi)
            ct = cl * math.sin(phi) + cd * math.cos(phi)
            s2 = max(math.sin(phi) ** 2, 1e-8)
            sc = max(math.sin(phi) * math.cos(phi), 1e-8)
            # a/(1+a) = K  ->  a = K/(1-K); guard the K->1 singularity
            K = sigma_p * cn / (4.0 * F * s2)
            a_new = K / (1.0 - K) if K < 0.95 else 19.0
            Kp = sigma_p * ct / (4.0 * F * sc)
            ap_new = Kp / (1.0 + Kp)
            a_new = max(-0.5, min(2.0, a_new))
            ap_new = max(-0.5, min(0.9, ap_new))
            if abs(a_new - a) < 1e-6 and abs(ap_new - ap) < 1e-6:
                a, ap, ok = a_new, ap_new, True
                break
            a += 0.35 * (a_new - a)          # damped fixed point
            ap += 0.35 * (ap_new - ap)
        converged_all &= ok
        v_ax = V_ms * (1.0 + a)
        v_tan = omega_rad_s * r * (1.0 - ap)
        phi = math.atan2(v_ax, v_tan)
        W2 = v_ax * v_ax + v_tan * v_tan
        cl, cd = section.coeffs(theta - phi, math.sqrt(W2) * c / NU_AIR)
        cn = cl * math.cos(phi) - cd * math.sin(phi)
        ct = cl * math.sin(phi) + cd * math.cos(phi)
        dr = dx * R
        T += 0.5 * rho * W2 * Nb * c * cn * dr
        Q += 0.5 * rho * W2 * Nb * c * ct * r * dr
    P = omega_rad_s * Q
    n_rev = omega_rad_s / (2.0 * math.pi)
    D = 2.0 * R
    J = V_ms / (n_rev * D) if n_rev > 0 else float("inf")
    CT = T / (rho * n_rev ** 2 * D ** 4) if n_rev > 0 else 0.0
    CP = P / (rho * n_rev ** 3 * D ** 5) if n_rev > 0 else 0.0
    eta = (T * V_ms / P) if P > 1e-9 and T > 0 else 0.0
    return {"thrust_N": T, "power_W": P, "eta": eta, "J": J, "CT": CT, "CP": CP,
            "torque_Nm": Q, "converged": converged_all}


# --------------------------------------------------------------------------
# The tool's own blade, and the rpm schedule that is the point of this module
# --------------------------------------------------------------------------

def bemt_hover_nl(omega_rad_s: float, radius_m: float, n_blades: int,
                  chord_over_R, pitch_rad, rho: float = 1.225,
                  section: Section | None = None, n_stations: int = 40,
                  root: float = ROOT_CUTOUT) -> dict:
    """Hover BEMT with a NONLINEAR section — i.e. one that can stall.

    `bemt.bemt_hover` solves the classical closed-form hover inflow, which is only
    closed-form because it assumes Cl = a*alpha with no stall. Validated against the
    six UIUC STATIC sweeps at matched thrust, that assumption over-predicts figure of
    merit by **73% on average** (predicted ~0.77 against measured 0.34-0.66), and the
    error tracks blade pitch exactly as stall would: the high-pitch props (14x12,
    14x13, 17x12) are the worst. In hover the only inflow angle a station gets comes
    from its own induced velocity, so a high-pitch blade sits at a huge angle of
    attack and separates. A model with no stall cannot see that, and it made "more
    blade pitch" look free.

    Solved per station: with swirl neglected and Prandtl tip/root loss F,
        blade element   dT = 0.5 rho W^2 Nb c Cn dr,  W = Omega r / cos(phi)
        momentum        dT = 4 pi rho v_i^2 r F dr,   v_i = Omega r tan(phi)
    equating gives one nonlinear equation per station,
        sigma' * Cn(theta - phi) = 4 F(phi) sin^2(phi),   sigma' = Nb c / (2 pi r)
    which is bisected on phi. Cn comes from the SAME `Section` the cruise BEMT uses,
    so one blade is described by one physics in both regimes.
    """
    section = section or SECTION      # resolved at CALL time, not definition time
    R, Nb = radius_m, n_blades
    if omega_rad_s <= 1e-6 or R <= 0:
        return {"CT": 0.0, "CP": 0.0, "FM": 0.0, "thrust_N": 0.0, "power_W": 0.0}
    dx = (1.0 - root) / n_stations
    T = Q = 0.0
    n_stalled = 0
    alpha_stall = section.cl_max / section.cl_alpha + math.radians(section.alpha0_deg)
    for i in range(n_stations):
        x = root + (i + 0.5) * dx
        r = x * R
        c = chord_over_R(x) * R
        if c <= 0:
            continue
        sigma_p = Nb * c / (2.0 * math.pi * r)
        theta = pitch_rad(x)
        v_tan = omega_rad_s * r

        def residual(phi):
            F = _prandtl_F(x, phi, Nb)
            re = (v_tan / max(math.cos(phi), 1e-3)) * c / NU_AIR
            cl, cd = section.coeffs(theta - phi, re)
            cn = cl * math.cos(phi) - cd * math.sin(phi)
            return sigma_p * cn - 4.0 * F * math.sin(phi) ** 2

        lo, hi = 1e-4, max(1e-3, min(theta, math.radians(80.0)))
        if residual(lo) <= 0.0:                 # no positive-thrust solution here
            continue
        if residual(hi) > 0.0:
            phi = hi
        else:
            for _ in range(50):
                phi = 0.5 * (lo + hi)
                if hi - lo < 1e-5:
                    break
                if residual(phi) > 0.0:
                    lo = phi
                else:
                    hi = phi
            phi = 0.5 * (lo + hi)
        W = v_tan / max(math.cos(phi), 1e-3)
        re = W * c / NU_AIR
        cl, cd = section.coeffs(theta - phi, re)
        cn = cl * math.cos(phi) - cd * math.sin(phi)
        ct_ = cl * math.sin(phi) + cd * math.cos(phi)
        if (theta - phi) > alpha_stall:
            n_stalled += 1
        dr = dx * R
        T += 0.5 * rho * W * W * Nb * c * cn * dr
        Q += 0.5 * rho * W * W * Nb * c * ct_ * r * dr
    P = omega_rad_s * Q
    A = math.pi * R * R
    v_tip = omega_rad_s * R
    CT = T / (rho * A * v_tip ** 2) if v_tip > 0 else 0.0
    CP = P / (rho * A * v_tip ** 3) if v_tip > 0 else 0.0
    fm = (CT ** 1.5 / math.sqrt(2)) / CP if CP > 1e-12 and CT > 0 else 0.0
    return {"CT": CT, "CP": CP, "FM": min(fm, 1.0), "thrust_N": T, "power_W": P,
            "torque_Nm": Q, "tip_speed_ms": v_tip,
            "stalled_stations": n_stalled, "n_stations": n_stations,
            "stalled_fraction": n_stalled / max(1, n_stations)}


def solidity_of(chord_over_R, n_blades: int, root: float = ROOT_CUTOUT,
                n: int = 400) -> float:
    """The solidity a chord distribution ACTUALLY has.

    sigma = Nb/pi * integral_root^1 (c/R) dx. The integral runs from the root cutout,
    not from the axis, because that is where the blade starts.
    """
    step = (1.0 - root) / n
    return (n_blades / math.pi
            * sum(chord_over_R(root + step * (i + 0.5)) for i in range(n)) * step)


def at_solidity(shape, n_blades: int, sigma: float, root: float = ROOT_CUTOUT):
    """Scale a chord SHAPE so the blade has exactly `sigma` solidity.

    Every chord shape here used to carry its own hand-fitted normalising constant
    (1.27 for the ellipse, (1+lambda)/(1+lambda/2) for the linear taper, none at all
    for Betz), each derived by integrating the shape over [0, 1] -- over the whole
    disk, including the hub the blade does not occupy. Integrated over the real span
    [ROOT_CUTOUT, 1] those constants left the three shapes at 0.89, 0.81 and 0.81 of
    the requested solidity: all three blades too small, and by DIFFERENT amounts, so a
    chord-shape trade study was comparing blade AREA and calling it blade SHAPE.

    Normalising numerically removes the constants and the discrepancy together.
    """
    a = solidity_of(shape, n_blades, root)
    k = sigma / a if a > 0 else 0.0
    return lambda x, k=k: k * shape(x)


def design_blade(inp, twist_root_deg: float = 32.0, twist_tip_deg: float = 12.0,
                 chord_shape: str = "betz", taper: float = 0.6):
    """(chord_over_R, pitch_rad) for a proprotor blade — ONE definition, used by both
    the hover BEMT (`bemt.bemt_hover`) and the cruise BEMT here.

    That sharing is the point. A blade that is optimal in hover is not merely
    suboptimal in cruise, it is unusable: the ideal (Betz) hover blade puts its
    LARGEST chord and its highest twist inboard, and in cruise those inboard stations
    see an inflow angle far above their blade angle (at x=0.2, phi=42 deg against a
    26 deg blade angle) so the widest part of the blade produces NEGATIVE thrust.
    Measured with this model, the hover-ideal blade makes negative net thrust at every
    rotor speed up to the hover value. Evaluating the two regimes on two different
    imaginary blades would have hidden that completely.

    chord_shape:
      "betz"   hyperbolic c ~ 1/x, minimum induced power in HOVER
      "linear" linearly tapered, the conventional compromise
      "ellipse" elliptical, the cruise-favouring shape in the literature
    """
    Nb = inp.rotor_blades
    if chord_shape == "betz":
        shape = lambda x: min(2.0, 0.5 / max(x, 0.2))          # noqa: E731
    elif chord_shape == "ellipse":
        shape = lambda x: math.sqrt(max(0.0, 1.0 - x * x))     # noqa: E731
    else:
        shape = lambda x: 1.0 - (1.0 - taper) * x              # noqa: E731
    # normalised over the REAL span, so all three shapes carry the same blade area
    chord_over_R = at_solidity(shape, Nb, inp.rotor_solidity)

    t_root, t_tip = math.radians(twist_root_deg), math.radians(twist_tip_deg)

    def pitch_rad(x):
        f = (1.0 / max(x, 0.2) - 1.0) / (1.0 / ROOT_CUTOUT - 1.0)
        return t_tip + (t_root - t_tip) * max(0.0, min(1.0, f))

    return chord_over_R, pitch_rad


_BLADE_CACHE: dict = {}
BLADE_CACHE_MAX = 4096


# Fraction of the plateau at which the thrust curve counts as saturated. 1% is well
# outside the ~1e-7 flatness of the plateau itself and well inside the rise.
SATURATION_TOL = 0.01


def max_static_thrust(omega, R, n_blades, chord_over_R, pitch_rad, rho,
                      max_collective_deg: float = 35.0, n_scan: int = 13,
                      n_stations: int = 14, section: Section | None = None) -> dict:
    """The most static thrust this blade can make, found by SCANNING collective.

    Thrust saturates past stall instead of rising without bound, so "how much more
    thrust than hover asks for" is the thrust at the MAXIMUM of that curve. Evaluating
    it at one asserted collective offset -- this used to be a flat +25 deg -- lands
    wherever that offset happens to fall: before the peak for a blade that stalls late,
    and PAST it, on the falling side, for one that stalls early. The Betz blade stalls
    early (its 1/x root runs the highest local lift coefficient), so the asserted offset
    understated the ceiling of exactly the blade whose ceiling matters most.

    Measured on the ideal-vs-linear pair at equal solidity, that ceiling is the real
    Betz penalty: 33.1 N against the linear blade's 42.2 N, -21%. Figure of merit is
    where the ideal blade WINS; thrust margin is where it pays for it.

    The curve does NOT peak and fall. Measured on all three chord shapes it rises onto a
    plateau and stays flat there to ~1e-7 of the maximum, so `at_collective_deg` is now
    the SATURATION ONSET -- the smallest collective already within `SATURATION_TOL` of
    the ceiling -- and not an argmax that float ties decide. On the AR-13 test blade the
    onsets are 5.5 deg (elliptical), 6.0 deg (Betz) and 11.8 deg (linear), while the
    ceilings are 20.96, 18.53 and 24.16 N: the Betz blade's penalty is the LOW CEILING,
    not an early peak.
    """
    def _T(d):
        return bemt_hover_nl(omega, R, n_blades, chord_over_R,
                             lambda x, m=math.radians(d): pitch_rad(x) + m, rho,
                             n_stations=n_stations, section=section)

    grid = [max_collective_deg * i / (n_scan - 1) for i in range(n_scan)]
    thrusts = [float(_T(d)["thrust_N"]) for d in grid]
    best = max(thrusts)

    # WHERE the curve saturates, by bisection -- NOT the argmax. Measured on all three
    # blade shapes the curve does not peak and fall: it rises onto a PLATEAU and stays
    # there, flat to ~1e-7 of the maximum from 20 deg to the 35 deg scan edge. A strict
    # `>` argmax over that plateau is therefore decided by float ties, and it moved from
    # 23.3 deg to 8.75 deg on the elliptical blade under a 0.66% change in design thrust
    # with the curve shape unchanged. `max_thrust_N` -- the plateau value, which is what
    # `hover_thrust_margin` uses -- is unaffected and robust; only the reported angle was
    # noise, so it is replaced by a quantity that means something: the smallest collective
    # at which the blade is already within SATURATION_TOL of everything it will ever make.
    lo_i = 0
    for i, t in enumerate(thrusts):
        if t >= best * (1.0 - SATURATION_TOL):
            lo_i = i
            break
    onset = grid[lo_i]
    if lo_i > 0:                                  # refine between the last point below
        a, b = grid[lo_i - 1], grid[lo_i]         # threshold and the first at/above it
        for _ in range(6):                        # ~0.05 deg on a 2.9 deg grid
            m = 0.5 * (a + b)
            if float(_T(m)["thrust_N"]) >= best * (1.0 - SATURATION_TOL):
                b = m
            else:
                a = m
        onset = b

    tail = [t for d, t in zip(grid, thrusts) if d >= 0.6 * max_collective_deg]
    flat = (max(tail) - min(tail)) / best if (tail and best > 0) else 0.0
    return {"max_thrust_N": best, "at_collective_deg": onset,
            "saturation_onset_deg": onset, "saturation_tolerance": SATURATION_TOL,
            "plateau_flatness": flat,
            "stalled_fraction_at_max": None,
            "saturating": onset < max_collective_deg - 1e-9}


# --- Blade aspect ratio: where this model was validated, and where it is extrapolating
# The section model and this BEMT are anchored on six UIUC propellers. Those are 10-12 in
# two-bladed props whose BLADE aspect ratio -- blade length over mean chord -- runs
# 4.86-5.00. That is a narrow band, and blade AR does not depend on rotor radius at all:
#
#     c_mean = sigma*pi*R/Nb,  blade length = (1-ROOT_CUTOUT)*R
#     =>  AR = (1 - ROOT_CUTOUT) * Nb / (sigma * pi)          -- R cancels
#
# So AR is fixed by solidity and blade count alone. The default (2 blades, sigma 0.10)
# gives 5.41: just above the validation band, which is why the blade model can be
# trusted. Moving either input walks straight out of it -- 3 blades at sigma 0.10 gives
# 8.12, and the solidity 0.22 that a PRINTED PLA blade would need to survive its own
# root stress gives 2.46, half the validated value. A low-AR blade loses more to tip and
# root than the Prandtl factor here models and its 2-D section data over-predicts lift,
# so numbers out there are optimistic extrapolation, not prediction.
#
# This is reported rather than clamped: the tool's job is to say when it is outside its
# evidence, not to refuse to compute.
BLADE_AR_VALIDATED = (4.86, 5.00)     # the six UIUC anchor propellers
# The standing is ASYMMETRIC, because the physics is. This model is 2-D sections plus a
# Prandtl tip/root loss. A MORE slender blade (higher AR) is MORE two-dimensional, so
# going up from the anchor band the model gets better, not worse -- it is the same
# assumption a wing analysis makes at high aspect ratio. Going DOWN is the dangerous
# direction: a stubby blade has strong three-dimensional relief that Prandtl's factor
# does not carry, and its 2-D section data over-predicts lift. Below about 4 that is no
# longer a correction, it is a different problem.
#
# The first version of this guard used one symmetric tolerance of 30% of the bound,
# which made "near" span AR 3.4-6.5 -- a factor of 1.9, wide enough to wave through the
# solidity 0.14 blade (AR 3.87) that the mission-energy sweep liked. That is exactly the
# case the guard exists to flag.
BLADE_AR_STUBBY_LIMIT = 4.0           # below this the 3-D relief is not a correction
BLADE_AR_SLENDER_NOTE = 10.0          # above this, note that few real proprotors go there


def blade_aspect_ratio(inp, root: float = ROOT_CUTOUT) -> float:
    """Blade length / mean chord. Independent of rotor radius (it cancels)."""
    sigma = float(getattr(inp, "rotor_solidity", 0.10))
    nb = int(getattr(inp, "rotor_blades", 2))
    return (1.0 - root) * nb / (sigma * math.pi) if sigma > 0 else float("inf")


def fixed_pitch_fallback(dv, inp, res) -> dict:
    """If every collective jammed, would this aircraft still fly?

    A variable-pitch proprotor here keeps its four INDEPENDENT motors -- collective is
    used to schedule hover-vs-cruise pitch, not to control attitude, which rotor speed
    still does. So a jammed collective does not lose the rotor: it reverts to a
    fixed-pitch rotor at whatever angle it stuck. The literature's variable-pitch
    quadrotors cannot say that, because they drive all four rotors from ONE motor and
    pitch IS the only control (docs/LITERATURE_2020s.md 62.7).

    That fail-operational property is only real if the aircraft is sized inside the
    FIXED-pitch flyable window as well. Measured across four configurations, the
    variable-pitch optimum already sits on the fixed window's lower edge in three of
    them -- the two architectures share that edge, because pitch freedom cannot rescue
    a blade that is already stalled -- so the rule is usually free. In the fourth
    (ALL4) it costs one radius step.

    Reported for every design; charged as a penalty only in robust mode, because
    "degrade instead of fall" is a reliability buffer, not a law of physics.
    """
    if not getattr(inp, "variable_pitch", False):
        return {"applicable": False, "ok": True, "reason": ""}
    from .mission import evaluate
    fixed = evaluate(dv, dataclasses.replace(inp, variable_pitch=False))
    return {
        "applicable": True,
        "ok": bool(fixed.feasible),
        "fixed_pitch_mtow_kg": fixed.mtow_kg if fixed.feasible else None,
        "reason": "" if fixed.feasible else (
            f"a jammed collective leaves a fixed-pitch rotor at R={dv.rotor_radius_m:.3f} m, "
            f"which does not fly here ({fixed.reason}); size inside the fixed-pitch "
            "window to keep the failure a degradation rather than a loss"),
    }


def blade_ar_standing(inp, root: float = ROOT_CUTOUT) -> dict:
    """Is this blade inside the aspect-ratio evidence the model was validated on?"""
    ar = blade_aspect_ratio(inp, root)
    lo, hi = BLADE_AR_VALIDATED
    if lo <= ar <= hi:
        standing, note = "validated", ""
    elif ar > hi:
        # slender side: the 2-D assumption improves, so this stays trustworthy
        standing = "above_band"
        note = (f"blade AR {ar:.2f} is above the {lo:.2f}-{hi:.2f} anchor band. A more "
                "slender blade is MORE two-dimensional, so the section model is not "
                "strained by this direction"
                + (f"; note {ar:.2f} is beyond {BLADE_AR_SLENDER_NOTE:.0f}, which few "
                   "real proprotors reach" if ar > BLADE_AR_SLENDER_NOTE else ""))
    elif ar >= BLADE_AR_STUBBY_LIMIT:
        standing = "near"
        note = (f"blade AR {ar:.2f} is below the {lo:.2f}-{hi:.2f} anchor band but above "
                f"{BLADE_AR_STUBBY_LIMIT:.1f}; three-dimensional relief is growing, so "
                "treat a few percent as model form")
    else:
        standing = "extrapolated"
        note = (f"blade AR {ar:.2f} is {ar / lo:.2f}x the anchor band and below "
                f"{BLADE_AR_STUBBY_LIMIT:.1f} -- a blade this stubby loses more to tip "
                "and root than this model's Prandtl factor captures and its 2-D section "
                "data over-predicts lift, so its numbers are optimistic extrapolation")
    return {"blade_aspect_ratio": ar, "validated_band": BLADE_AR_VALIDATED,
            "standing": standing,
            "inside_validated_band": bool(lo <= ar <= hi),
            "trustworthy": standing in ("validated", "above_band", "near"),
            "note": note}


def design_blade_for_hover(inp, radius_m: float, thrust_per_rotor_N: float,
                           washout_deg: float = 20.0, chord_shape: str = "ellipse",
                           rho: float = 1.225, taper: float = 0.6,
                           section: Section | None = None):
    """The blade a fixed-pitch proprotor actually gets, in the order a designer works.

    Hover tip speed is NOT an outcome — it is chosen first, from noise and tip Mach
    (`inp.rotor_tip_speed_ms`), and every other module in this tool (whirl flutter,
    acoustics, blade structure, control allocation) already reads it as the hover
    rotor speed. So the blade PITCH LEVEL is not free: it is whatever makes the hover
    thrust AT that tip speed. Sweeping pitch level as if it were free produced blades
    that hovered at 73-114% of the design tip speed, i.e. four different aircraft.

    That leaves the genuinely free shape parameters:
      washout_deg   root-to-tip twist difference (the DISTRIBUTION, not the level)
      chord_shape   "ellipse" | "betz" | "linear"

    Returns (chord_over_R, pitch_rad, info) with the solved pitch level in `info`.
    """
    # The sizing loop and the optimizer re-solve this blade constantly with barely
    # different thrust. Key on the inputs rounded to 0.1% -- three orders below the
    # model's own validated accuracy -- so repeats are free without changing answers.
    key = (round(radius_m, 6), float(f"{thrust_per_rotor_N:.4g}"), round(washout_deg, 3),
           chord_shape, round(taper, 4), inp.rotor_blades,
           round(inp.rotor_solidity, 5), round(inp.rotor_tip_speed_ms, 4),
           round(rho, 5), (section.cd0 if section else None))
    hit = _BLADE_CACHE.get(key)
    if hit is not None:
        return hit
    omega = inp.rotor_tip_speed_ms / radius_m
    chord, _ = design_blade(inp, 0.0, 0.0, chord_shape, taper)

    def shaped_pitch(tip_deg):
        t_tip = math.radians(tip_deg)
        t_root = math.radians(tip_deg + washout_deg)

        def pitch_rad(x):
            f = (1.0 / max(x, 0.2) - 1.0) / (1.0 / ROOT_CUTOUT - 1.0)
            return t_tip + (t_root - t_tip) * max(0.0, min(1.0, f))
        return pitch_rad

    # Thrust is NOT monotonic in blade pitch once the section can stall: it rises,
    # peaks, then falls as the blade separates. A bisection assumes monotonicity and
    # can settle on the far (stalled) side of that peak, handing back a blade that
    # "makes the thrust" only by being deeply separated. So scan first and take the
    # FIRST (unstalled) crossing, then refine inside that bracket.
    def thrust_at(tip_deg: float, n_st: int = SCAN_STATIONS) -> float:
        return bemt_hover_nl(omega, radius_m, inp.rotor_blades, chord,
                             shaped_pitch(tip_deg), rho, section=section,
                             n_stations=n_st)["thrust_N"]

    # The scan only has to BRACKET the crossing, so it runs coarse in both pitch and
    # blade stations; the refine below runs at full resolution inside that bracket.
    scan = [-10.0 + i * SCAN_STEP_DEG for i in range(int(70 / SCAN_STEP_DEG) + 1)]
    lo = hi = None
    prev_t, prev_a = thrust_at(scan[0]), scan[0]
    for a in scan[1:]:
        t = thrust_at(a)
        if prev_t < thrust_per_rotor_N <= t:
            lo, hi = prev_a, a
            break
        prev_t, prev_a = t, a
    peak = max(prev_t, thrust_per_rotor_N) if lo is None else None
    if lo is None:                                     # never reaches it: stall-limited
        out = bemt_hover_nl(omega, radius_m, inp.rotor_blades, chord,
                            shaped_pitch(scan[-1]), rho, section=section)
        res = (chord, shaped_pitch(scan[-1]), {
            "tip_pitch_deg": scan[-1], "root_pitch_deg": scan[-1] + washout_deg,
            "hover_FM": out["FM"], "hover_power_W": out["power_W"],
            "hover_thrust_N": out["thrust_N"], "pitch_solved": False,
            "washout_deg": washout_deg, "chord_shape": chord_shape,
            "reason": "no blade pitch hovers this thrust before the blade stalls"})
        if len(_BLADE_CACHE) < BLADE_CACHE_MAX:
            _BLADE_CACHE[key] = res
        return res
    out = None
    for _ in range(40):
        mid = 0.5 * (lo + hi)
        out = bemt_hover_nl(omega, radius_m, inp.rotor_blades, chord,
                            shaped_pitch(mid), rho, section=section)
        if abs(out["thrust_N"] - thrust_per_rotor_N) <= TRIM_TOL * thrust_per_rotor_N:
            lo = hi = mid
            break
        if out["thrust_N"] < thrust_per_rotor_N:
            lo = mid
        else:
            hi = mid
    tip_deg = 0.5 * (lo + hi)
    pitch = shaped_pitch(tip_deg)
    _ar = blade_ar_standing(inp)
    # GEOMETRIC PITCH of the blade this function just solved, at 0.75R -- the station a
    # propeller's catalogue "D x P" is quoted at. The BOM used to assume P = 0.5*D
    # ("typical"), which on this design is 14% off the pitch actually solved for
    # (P/D 0.57), so the parts list described a different propeller from the one
    # analysed. Reported here so there is one number, not two.
    _x75 = 0.75
    _p75 = 2.0 * math.pi * _x75 * radius_m * math.tan(pitch(_x75))
    info = {"tip_pitch_deg": tip_deg, "root_pitch_deg": tip_deg + washout_deg,
            "geometric_pitch_075R_m": _p75,
            "pitch_over_diameter": _p75 / (2.0 * radius_m),
            "blade_aspect_ratio": _ar["blade_aspect_ratio"],
            "blade_ar_standing": _ar["standing"], "blade_ar_note": _ar["note"],
            "hover_FM": out["FM"], "hover_power_W": out["power_W"],
            "hover_thrust_N": out["thrust_N"],
            "pitch_solved": True,
            "washout_deg": washout_deg, "chord_shape": chord_shape}
    if len(_BLADE_CACHE) < BLADE_CACHE_MAX:
        _BLADE_CACHE[key] = (chord, pitch, info)
    return chord, pitch, info


def hover_performance(inp, radius_m: float, thrust_per_rotor_N: float,
                      chord_over_R, pitch_rad, rho: float = 1.225) -> dict:
    """Hover FM of the SAME blade, trimmed to the hover thrust.

    Uses the hover BEMT (bemt.py) because the forward-flight momentum balance here
    degenerates at V=0 (dT = 4*pi*rho*V^2*a(1+a)*r*F vanishes). Variable pitch trims
    the collective; fixed pitch trims the rotor SPEED instead, which is what a
    fixed-pitch multirotor actually does.
    """
    omega_h = inp.rotor_tip_speed_ms / radius_m
    tr = trim_collective_to_thrust(
        lambda m: bemt_hover_nl(omega_h, radius_m, inp.rotor_blades, chord_over_R,
                                lambda x, mm=m: pitch_rad(x) + mm, rho),
        thrust_per_rotor_N)
    out = tr["result"]
    return {"FM": out["FM"], "power_W": out["power_W"], "thrust_N": out["thrust_N"],
            "collective_deg": tr["collective_deg"], "trimmed": tr["trimmed"],
            "trim_error": tr["trim_error"], "trim_reason": tr["trim_reason"]}


def fixed_pitch_hover(inp, radius_m: float, thrust_per_rotor_N: float,
                      chord_over_R, pitch_rad, rho: float = 1.225,
                      max_tip_mach: float = 0.60, a_sound_ms: float | None = None) -> dict:
    """Hover point of a FIXED-pitch blade: the rotor SPEED trims the thrust.

    A fixed-pitch multirotor has no collective, so trimming hover with a collective
    offset (as `hover_performance` does for the variable-pitch architecture) would
    compare two different aircraft. Here the blade pitch is whatever it was designed
    to be and the rpm moves instead — which also means a low-pitch blade must spin
    FASTER to hover, so the hover tip Mach is an output, not an assumption.
    """
    from .config import A_SOUND_MS
    a_sound_ms = A_SOUND_MS if a_sound_ms is None else float(a_sound_ms)
    lo, hi = 0.2, 2.0                     # multiples of the nominal hover tip speed
    omega_nom = inp.rotor_tip_speed_ms / radius_m
    out = None
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        out = bemt_hover_nl(mid * omega_nom, radius_m, inp.rotor_blades,
                            chord_over_R, pitch_rad, rho)
        if out["thrust_N"] < thrust_per_rotor_N:
            lo = mid
        else:
            hi = mid
    frac = 0.5 * (lo + hi)
    v_tip = frac * inp.rotor_tip_speed_ms
    return {"FM": out["FM"], "power_W": out["power_W"], "thrust_N": out["thrust_N"],
            "rpm_fraction": frac, "tip_speed_ms": v_tip,
            "tip_mach": v_tip / a_sound_ms,
            "feasible": frac < 1.99 and v_tip / a_sound_ms <= max_tip_mach}


# How far above hover rpm a FIXED-pitch rotor is allowed to spin in cruise. It has no
# other control, so it must overspeed to make cruise thrust -- unlike the variable-pitch
# sweep below, which is capped at MAX_RPM_FRACTION = 1.00 because collective does the
# work instead. The two limits are different quantities with confusingly similar names;
# this one is named so `mission` can read it rather than repeat the literal, which it was
# doing (`cap = 1.30  # fixed_pitch_cruise's max_rpm_fraction`) with nothing keeping the
# copy in step.
FIXED_PITCH_MAX_RPM_FRACTION = 1.30


def fixed_pitch_cruise(inp, radius_m: float, thrust_per_rotor_N: float, V_ms: float,
                       chord_over_R, pitch_rad, rho: float = 1.225,
                       max_rpm_fraction: float = FIXED_PITCH_MAX_RPM_FRACTION,
                       n_stations: int = 40,
                       section: Section | None = None) -> dict:
    """Cruise point of a FIXED-pitch blade: rotor SPEED is the only control, so the
    rpm is not chosen for efficiency — it is whatever meets the thrust. Returns
    feasible=False when no rotor speed within the limit makes the required thrust,
    which is the honest answer for a hover-optimised blade."""
    omega_h = inp.rotor_tip_speed_ms / radius_m
    lo, hi = 0.05 * omega_h, max_rpm_fraction * omega_h
    t_hi = bemt_forward(V_ms, hi, radius_m, inp.rotor_blades, chord_over_R,
                        pitch_rad, rho, section=section,
                        n_stations=n_stations)["thrust_N"]
    if t_hi < thrust_per_rotor_N:
        return {"feasible": False, "eta": 0.0, "rpm_fraction": max_rpm_fraction,
                "thrust_N": t_hi,
                "reason": f"no rotor speed <= {max_rpm_fraction:.0%} of hover makes "
                          f"the cruise thrust (best {t_hi:+.2f} N of "
                          f"{thrust_per_rotor_N:.2f} N)"}
    out = None
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        out = bemt_forward(V_ms, mid, radius_m, inp.rotor_blades, chord_over_R,
                           pitch_rad, rho, section=section, n_stations=n_stations)
        if abs(out["thrust_N"] - thrust_per_rotor_N) <= TRIM_TOL * thrust_per_rotor_N:
            lo = hi = mid
            break
        if out["thrust_N"] < thrust_per_rotor_N:
            lo = mid
        else:
            hi = mid
    frac = 0.5 * (lo + hi) / omega_h
    return {"feasible": True, "eta": out["eta"], "rpm_fraction": frac,
            "rpm": 0.5 * (lo + hi) * 60 / (2 * math.pi), "J": out["J"],
            "thrust_N": out["thrust_N"], "power_W": out["power_W"], "reason": ""}


MIN_RPM_FRACTION = 0.35     # ASSERTED, not derived -- see the caveat below
#   The variable-pitch optimum lands exactly ON this bound, which by the rule used
#   everywhere else in this tool (proportions.bound_driven) means nothing designed it.
#   Two pieces of physics that would actually set it are NOT modelled:
#     1. motor/ESC efficiency vs rpm. ETA_MOTOR is a flat 0.85; the literature has
#        ESC peak efficiency 73.3% at 10,000 rpm falling off at BOTH ends
#        (LITERATURE_2020s.md line 194), so running at a third of hover rpm costs
#        electrical efficiency that this model collects for free.
#     2. the mass of four collective-pitch mechanisms, which `weights` does not carry.
#   So `cruise_rpm_schedule` reports `bound_driven` and the variable-pitch numbers are
#   an UPPER BOUND on what that architecture buys, not a prediction. Fixed pitch is
#   the default for exactly this reason.
MAX_RPM_FRACTION = 1.00     # never faster than the hover rotor speed

# Cruise/hover rotor-speed ratio actually used by flying variable-pitch VTOL proprotors.
# The band was asserted here for a long time with no source. It now has one, and better
# than a band: a single MEASURED design point sits near its middle -- 2000 rpm cruise
# against 3200 rpm hover (0.625) on the IIT Kanpur variable-pitch quadrotor biplane VTOL,
# whose BEMT was validated against experiment and which flew as a scaled prototype
# (arXiv:1801.02938; docs/LITERATURE_2020s.md section 62.1).
#
# Why this ratio is an ARCHITECTURE fact, not a tuning choice: a fixed-pitch rotor cannot
# reach it. Slowing a fixed-pitch blade at cruise speed raises the inflow angle until the
# blade windmills -- which is the upper bound of this tool's own design window. Measured
# here, fixed pitch cruises at 0.956 of hover rotor speed and variable pitch wants 0.400.
CRUISE_RPM_RATIO_BAND = (0.40, 0.70)
CRUISE_RPM_RATIO_FLOWN = 0.625
TIP_MACH_LIMIT = 0.75       # helical tip Mach ceiling (compressibility + noise)


def cruise_rpm_schedule(dv, inp, thrust_required_N: float, V_ms: float,
                        rho: float = 1.225, a_sound_ms: float | None = None,
                        collective_trim: bool = True, n_stations: int = 24) -> dict:
    """Choose the cruise rotor speed that maximises propulsive efficiency.

    Sweeps rotor speed from MIN_RPM_FRACTION to MAX_RPM_FRACTION of the hover tip
    speed. At each speed the collective is trimmed so the rotor makes the required
    thrust (a real proprotor is variable-pitch; without the trim the comparison
    would be between rotors producing different thrust, which is meaningless), and
    the helical tip Mach number is checked. Returns the best point plus the whole
    sweep so the caller can see the shape of the curve rather than a bare number.
    """
    from .config import A_SOUND_MS
    a_sound_ms = A_SOUND_MS if a_sound_ms is None else float(a_sound_ms)
    R = dv.rotor_radius_m
    omega_hover = inp.rotor_tip_speed_ms / R
    chord, pitch0 = design_blade(inp)
    per_rotor = thrust_required_N / inp.n_rotors

    def run(omega: float, dtheta: float) -> dict:
        return bemt_forward(V_ms, omega, R, inp.rotor_blades, chord,
                            lambda x: pitch0(x) + dtheta, rho, n_stations=n_stations)

    def trim(omega: float) -> tuple[dict, float]:
        """Bisect a collective offset onto the required thrust."""
        lo, hi = math.radians(-15.0), math.radians(45.0)
        out = run(omega, 0.0)
        if not collective_trim:
            return out, 0.0
        for _ in range(36):
            mid = 0.5 * (lo + hi)
            out = run(omega, mid)
            if abs(out["thrust_N"] - per_rotor) <= TRIM_TOL * per_rotor:
                return out, mid
            if out["thrust_N"] < per_rotor:
                lo = mid
            else:
                hi = mid
        return out, 0.5 * (lo + hi)

    sweep = []
    best = None
    n_pts = 14
    for i in range(n_pts):
        frac = MIN_RPM_FRACTION + (MAX_RPM_FRACTION - MIN_RPM_FRACTION) * i / (n_pts - 1)
        omega = frac * omega_hover
        v_tip = omega * R
        m_helical = math.hypot(v_tip, V_ms) / a_sound_ms
        out, dtheta = trim(omega)
        feasible = (m_helical <= TIP_MACH_LIMIT
                    and out["thrust_N"] >= 0.98 * per_rotor
                    and out["eta"] > 0.0)
        pt = {"rpm_fraction": frac, "rpm": omega * 60.0 / (2.0 * math.pi),
              "tip_speed_ms": v_tip, "helical_tip_mach": m_helical,
              "eta": out["eta"], "J": out["J"], "power_W": out["power_W"],
              "collective_deg": math.degrees(dtheta),
              "thrust_N": out["thrust_N"], "feasible": feasible}
        sweep.append(pt)
        if feasible and (best is None or pt["eta"] > best["eta"]):
            best = pt

    hover_pt = next((p for p in sweep if abs(p["rpm_fraction"] - 1.0) < 1e-9), None)
    if best is None:                       # nothing trimmed: fall back, say so
        return {"ok": False, "sweep": sweep, "eta": None, "rpm_fraction": 1.0,
                "reason": "no feasible rotor speed met the thrust and tip-Mach limits"}
    gain = (best["eta"] / hover_pt["eta"] - 1.0) if hover_pt and hover_pt["eta"] > 0 else 0.0
    # How flat is the optimum? If several rotor speeds sit within a hair of the best
    # eta, the exact pick is not meaningful (it moved from 0.35 to 0.40 merely on a
    # change of blade-station count) even though the eta LEVEL is solid. Callers get
    # the width so they quote the level and not a false-precision rpm.
    near = [p["rpm_fraction"] for p in sweep
            if p["feasible"] and p["eta"] >= best["eta"] - 0.01]
    flat_width = (max(near) - min(near)) if near else 0.0
    feas = [p for p in sweep if p["feasible"]]
    at_low = bool(feas) and abs(best["rpm_fraction"] - min(p["rpm_fraction"] for p in feas)) < 1e-9
    return {"ok": True, "bound_driven": at_low, "eta": best["eta"],
            "rpm_fraction": best["rpm_fraction"],
            "rpm": best["rpm"], "J": best["J"], "collective_deg": best["collective_deg"],
            "helical_tip_mach": best["helical_tip_mach"],
            "eta_at_hover_rpm": hover_pt["eta"] if hover_pt else None,
            "gain_vs_hover_rpm": gain, "sweep": sweep,
            "flat_width": flat_width,
            "in_literature_band": (CRUISE_RPM_RATIO_BAND[0] - 1e-9 <= best["rpm_fraction"]
                                   <= CRUISE_RPM_RATIO_BAND[1] + 1e-9),
            "rpm_ratio_vs_flown": best["rpm_fraction"] / CRUISE_RPM_RATIO_FLOWN,
            "reason": ""}


# --- Blade surface finish -----------------------------------------------------------
# The section model above is anchored on the UIUC propellers, which are INJECTION
# MOULDED and aerodynamically smooth. This aircraft's blades are FDM-printed, and at the
# blade's own Reynolds number that is not the same surface.
#
# Schlichting's admissible roughness for a plate of length c at Reynolds number Re is
# k_adm ~ 100 c / Re; below it the surface is hydraulically smooth and roughness costs
# nothing. At the 75%-radius station (c ~ 26 mm, Re ~ 1e5) that is only ~26 um of
# equivalent sand-grain roughness k_s, and printed surfaces are rougher than they look:
# k_s runs several times the quoted Ra. Measured Ra for printed UAV propellers
# (Polymers 2025, 17(8), 1015): PLA at 0.2 mm layers 16-18 um, PLA at 0.1 mm 8.8-9.5 um,
# PETG at 0.1 mm 5.8-8.7 um. With k_s ~ 5 Ra that is 85, 46 and 37 um — 3.3x, 1.8x and
# 1.4x the admissible value. Printed blades are rough even at best quality.
#
# The consequence is not cosmetic. Fully-rough skin friction
#     cf = (1.89 + 1.62 log10(c/k_s))^-2.5
# runs 25-60% above smooth-turbulent here, and pushing the section cd0 up by that much
# makes an as-printed 0.2 mm PLA blade unable to hover this aircraft at all.
KS_OVER_RA = 5.0          # equivalent sand-grain roughness vs quoted arithmetic Ra
SURFACE_FINISH_RA_M = {   # measured Ra, Polymers 2025 17(8) 1015
    "smoothed": 1.0e-6,       # sanded / filled / commercial-equivalent
    "petg_0.1mm": 7.3e-6,
    "pla_0.1mm": 9.1e-6,
    "pla_0.2mm": 17.0e-6,     # standard-quality FDM, straight off the bed
}


def roughness_cd0_factor(finish: str, chord_m: float, reynolds: float,
                         friction_share: float = 0.6) -> dict:
    """How much a printed surface raises section profile drag at this Reynolds number.

    `friction_share` is the fraction of section cd0 that is skin friction (the rest is
    pressure/form drag, which roughness barely moves). Only that share is scaled.
    """
    ra = SURFACE_FINISH_RA_M.get(finish, SURFACE_FINISH_RA_M["pla_0.1mm"])
    ks = KS_OVER_RA * ra
    k_adm = 100.0 * chord_m / max(reynolds, 1.0)
    cf_smooth = 0.074 / max(reynolds, 1.0) ** 0.2
    cf_rough = (1.89 + 1.62 * math.log10(max(chord_m / ks, 1.001))) ** -2.5
    ratio = max(1.0, cf_rough / cf_smooth)
    return {"finish": finish, "Ra_m": ra, "ks_m": ks,
            "admissible_ks_m": k_adm, "hydraulically_smooth": ks <= k_adm,
            "cf_rough": cf_rough, "cf_smooth": cf_smooth, "cf_ratio": ratio,
            "cd0_factor": 1.0 + friction_share * (ratio - 1.0)}


def section_for_finish(finish: str, chord_m: float = 0.026, reynolds: float = 1.0e5,
                       base: Section | None = None) -> Section:
    """The section model corrected for a given printed surface finish."""
    b = base or SECTION
    f = roughness_cd0_factor(finish, chord_m, reynolds)
    # dataclasses.replace, NOT a field-by-field rebuild. The rebuild listed every field
    # by name, so a field added to Section later was silently dropped here and reverted
    # to its default -- which would have quietly defeated the `post_stall` switch on the
    # one path that matters (mission -> design_blade_for_hover).
    return dataclasses.replace(b, cd0=b.cd0 * f["cd0_factor"])


def tip_loss_headroom(inp, radius_m: float, thrust_per_rotor_N: float,
                      chord_over_R, pitch_rad, rho: float = 1.225,
                      section: Section | None = None) -> dict:
    """How much hover figure of merit is sitting in the tip loss, and could be recovered.

    Published tip treatments — sweep, anhedral, winglet-like tips — raise rotor figure
    of merit by weakening the tip vortex; a swept tip is reported at >= +3% FM over a
    square one, and anhedral adds to that. Modelling one of those shapes at this fidelity
    would mean inventing a factor and then tuning it until it reproduced the published
    3%, which is curve-fitting in a physics costume.

    What CAN be stated without inventing anything is the ceiling: run the same blade at
    the same thrust with the Prandtl tip loss switched off, and the difference is the
    most any tip shape could ever recover. Measured on the reference design that is
    +8.2% FM (22 W per rotor, ~89 W across four) — so the published +3% captures roughly
    a third of what is there.

    Thrust is MATCHED between the two runs. Comparing at fixed collective instead lets
    the thrust move and gives a nonsense answer (it briefly showed tip loss IMPROVING
    figure of merit here, which is how the mistake was caught).
    """
    omega = inp.rotor_tip_speed_ms / radius_m
    saved = globals()["_prandtl_F"]

    def _trim() -> dict:
        tr = trim_collective_to_thrust(
            lambda m: bemt_hover_nl(omega, radius_m, inp.rotor_blades, chord_over_R,
                                    lambda x, mm=m: pitch_rad(x) + mm, rho,
                                    section=section),
            thrust_per_rotor_N)
        out = dict(tr["result"])
        out["trimmed"] = tr["trimmed"]
        return out

    def _root_only(x, phi, n_blades):
        sn = abs(math.sin(phi))
        if sn < 1e-6 or x >= 1.0:
            return 1e-3 if x >= 1.0 else 1.0
        if x <= ROOT_CUTOUT:
            return 1.0
        f = n_blades * (x - ROOT_CUTOUT) / (2.0 * x * sn)
        return max(2.0 / math.pi * math.acos(min(1.0, math.exp(-f))), 1e-3)

    try:
        base = _trim()
        globals()["_prandtl_F"] = _root_only
        perfect_tip = _trim()
        globals()["_prandtl_F"] = lambda x, phi, nb: 1.0
        no_loss = _trim()
    finally:
        globals()["_prandtl_F"] = saved

    gain = (perfect_tip["FM"] / base["FM"] - 1.0) if base["FM"] > 0 else 0.0
    return {
        # A headroom measured between two rotors that were never trimmed to the same
        # thrust is not a headroom. Comparing at fixed collective once showed tip loss
        # IMPROVING figure of merit, which is how that lesson was learned.
        "trimmed": bool(base.get("trimmed") and perfect_tip.get("trimmed")),
        "FM_as_modelled": base["FM"], "FM_perfect_tip": perfect_tip["FM"],
        "FM_no_tip_or_root_loss": no_loss["FM"],
        "available_FM_gain": gain,
        "power_saving_per_rotor_W": base["power_W"] - perfect_tip["power_W"],
        "power_saving_all_rotors_W": (base["power_W"] - perfect_tip["power_W"]) * inp.n_rotors,
        "published_swept_tip_gain": 0.03,
        "fraction_of_ceiling_a_swept_tip_captures": (0.03 / gain) if gain > 1e-9 else None,
        "note": ("ceiling only — no tip shape is modelled. Thrust is matched between "
                 "runs; comparing at fixed collective gives a nonsense answer."),
    }
