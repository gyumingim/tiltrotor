"""Rear rotor in the FRONT rotor's wake — the quad-tiltrotor's own interference.

WHY THIS EXISTS
---------------
This aircraft carries its four proprotors as two fore/aft PAIRS on side booms. In
forward flight the front rotor's wake convects straight back, and the rear rotor
of each pair flies into it. Until now every thrust budget in the tool assumed all
four rotors deliver isolated-rotor thrust:

    T_max = TW_CONTROL_TARGET * W          (flight.py)

i.e. the loss was taken as ZERO. Published measurements on exactly this geometry
say otherwise:

  * forward flight, rotors in line: rear rotor loses up to **24% thrust** and 20%
    power (Numerical Analysis of Multirotor Aerodynamic Interactions in Forward and
    Transition Flight, J. Aircraft 2025, doi 10.2514/1.C038518);
  * still ~**11%** at 30 deg and 60 deg nacelle tilt — i.e. it does NOT vanish
    partway through conversion, which is exactly where the corridor is tightest;
  * in HOVER the loss is small for fore/aft pairs, because the wake goes DOWN and
    misses the rear disk entirely — the same reason a lateral spacing of one
    diameter holds the loss under 4% for side-by-side rotors.

So the loss is a strong function of where the wake goes, which is a function of
nacelle angle and speed. That is why it matters here and not in a plain multirotor.

MODEL
-----
Geometry from first principles, MAGNITUDE calibrated to the published numbers —
and this split is stated rather than blurred, because the calibration is the part
that is not derivable here.

1. WAKE DIRECTION. A rotor at tilt beta (90 deg = helicopter, 0 deg = airplane)
   pushes its wake along its own axis at the fully-developed speed 2*v_i while the
   freestream V sweeps it downstream. The wake travels along the vector sum, so its
   skew from the rotor axis is

       chi = atan2( V_perp , 2*v_i + V_axial )

   with V_axial = V*cos(beta_from_axis) resolved onto the rotor axis. In hover
   (V=0) chi=0 and the wake goes straight down the axis; at speed chi grows and the
   tube lies down toward the horizontal.

2. IMPINGEMENT. Propagate that tube over the longitudinal separation dx to the rear
   rotor's plane and ask how much of the rear disk it covers. Two circles of radius
   R whose centres are offset by d overlap over the standard lens area; the offset
   here is the wake's lateral+vertical drift relative to the rear hub, including any
   deliberate vertical offset dz between the pairs.

3. THRUST FACTOR.
       T_rear / T_isolated = 1 - K_MAX * f_immersed
   K_MAX = 0.24 is the fully-immersed forward-flight loss from the reference above.
   The linear-in-immersion form is the simplest one that honours the three measured
   anchors (0 in hover, ~0.11 mid-tilt, 0.24 in cruise) and it is checked against
   them in `calibration_check()`.

WHAT THIS IS NOT
----------------
Not a wake model. It does not roll up, contract, or decay the wake, and it ignores
the swirl the rear rotor sees. It converts a published loss into a geometry-aware
schedule so the thrust budget stops assuming a number everyone knows is wrong.
Replacing it with the free-wake or VPM solution is the honest upgrade path.
"""
from __future__ import annotations

import math

# Fully-immersed forward-flight thrust loss of the trailing rotor (J. Aircraft 2025).
K_MAX_THRUST_LOSS = 0.24
# Published mid-conversion anchor: still ~11% at 30-60 deg nacelle tilt.
MID_TILT_ANCHOR = {30.0: 0.11, 60.0: 0.11}


# Far-wake contraction (momentum theory: the fully developed slipstream narrows to
# R/sqrt(2)) and the turbulent spreading half-angle of the wake beyond it. A rotor
# wake does not stay a cylinder: it contracts, then breaks down and spreads. Treating
# it as a LINE was the first version's error - it made the wake miss the rear disk
# entirely at intermediate nacelle angles, contradicting the published ~11% loss
# there. The spreading rate below is the one that recovers that anchor while leaving
# the hover and cruise anchors intact (see calibration_check).
WAKE_CONTRACTION = 1.0 / math.sqrt(2.0)      # 0.707
WAKE_SPREAD_TAN = 0.20                        # ~11 deg half-angle, turbulent jet-like


def wake_radius(distance_m: float, rotor_radius_m: float) -> float:
    """Effective radius of the front rotor's wake `distance_m` downstream."""
    return WAKE_CONTRACTION * rotor_radius_m + WAKE_SPREAD_TAN * max(0.0, distance_m)


def _disk_overlap_fraction(offset: float, radius: float, other_radius: float | None = None) -> float:
    """Fraction of the disk of `radius` covered by a disk of `other_radius` at `offset`."""
    d, R = abs(float(offset)), float(radius)
    r = R if other_radius is None else float(other_radius)
    if R <= 0 or r <= 0:
        return 0.0
    if d >= R + r:
        return 0.0
    if d <= abs(R - r):                       # one disk fully inside the other
        return min(1.0, (r * r) / (R * R))
    # general circle-circle lens area
    a = (R * R * math.acos((d * d + R * R - r * r) / (2 * d * R))
         + r * r * math.acos((d * d + r * r - R * R) / (2 * d * r))
         - 0.5 * math.sqrt(max(0.0, (-d + R + r) * (d + R - r) * (d - R + r) * (d + R + r))))
    return max(0.0, min(1.0, a / (math.pi * R * R)))


def wake_skew_deg(V_ms: float, v_i_ms: float, tilt_deg: float) -> float:
    """Angle between the rotor axis and the convected wake, degrees.

    tilt_deg: 90 = helicopter (axis vertical), 0 = airplane (axis along flight path).
    """
    beta = math.radians(max(0.0, min(90.0, tilt_deg)))
    # freestream is horizontal; the rotor axis makes angle beta with the vertical,
    # so the axial component of V is V*cos(beta) and the in-plane part V*sin(beta).
    v_ax = V_ms * math.cos(beta)
    v_perp = V_ms * math.sin(beta)
    denom = 2.0 * max(1e-6, v_i_ms) + v_ax
    return math.degrees(math.atan2(v_perp, denom))


def rear_rotor_factor(V_ms: float, v_i_ms: float, tilt_deg: float,
                      dx_m: float, radius_m: float, dz_m: float = 0.0) -> dict:
    """Thrust multiplier on the TRAILING rotor of a fore/aft pair.

    dx_m: longitudinal hub separation, dz_m: vertical offset of the rear hub.
    """
    R = max(1e-6, float(radius_m))
    chi = math.radians(wake_skew_deg(V_ms, v_i_ms, tilt_deg))
    beta = math.radians(max(0.0, min(90.0, tilt_deg)))
    # Where the wake centreline sits when it reaches the rear hub's station. In
    # airplane mode (beta=0) the axis is horizontal and the wake runs straight at
    # the rear disk; in helicopter mode it is pushed below it by the axis tilt.
    drop = dx_m * math.tan(max(0.0, beta - chi))
    offset = math.hypot(drop, float(dz_m))
    # the wake arrives as a spread tube, not a line
    travel = math.hypot(dx_m, drop)
    R_w = wake_radius(travel, R)
    f_imm = _disk_overlap_fraction(offset, R, R_w)
    factor = 1.0 - K_MAX_THRUST_LOSS * f_imm
    return {
        "thrust_factor": factor,
        "loss_fraction": 1.0 - factor,
        "immersed_fraction": f_imm,
        "wake_skew_deg": math.degrees(chi),
        "wake_offset_at_rear_m": offset,
        "wake_radius_at_rear_m": R_w,
        "K_max": K_MAX_THRUST_LOSS,
    }


# --------------------------------------------------------------------------
# Published loss schedule vs nacelle angle.
#
# The geometric model above reproduces the two ENDS (no loss in hover, 24% in
# cruise) but not the MIDDLE: measurements report ~11% at BOTH 30 and 60 deg — a
# plateau — whereas pure geometry gives a monotonic ramp that has barely entered
# the wake at 60 deg. Tuning the spreading rate until the curve passed through the
# plateau would be curve-fitting wearing a physics costume, so it is not done.
#
# Instead: where measurements exist they ARE the answer, and the geometric model is
# kept as an INDEPENDENT estimate used for two things it is actually good for -
# telling you how the loss moves when the layout moves (dx, dz), and disagreeing
# out loud. The thrust budget takes the WORSE of the two.
#
# MEASURED LIMIT (2026-08-28), because that last claim is only half true. In CRUISE
# (tilt 0) the loss does not move with dx AT ALL - it stays at 0.2400 out to a rear-hub
# separation of 66 R (10 m on this aircraft). Two things cause it and they compound:
#
#   1. At beta = 0 the wake axis is horizontal, so `drop` is zero and the rear disk sits
#      CONCENTRIC with the wake. `_disk_overlap_fraction(0, R, R_w)` is then 1.0 for any
#      R_w >= R: the model has the wake SPREADING with travel but not DILUTING as it
#      spreads, so a tube five radii across still counts as full immersion.
#   2. Even if it did dilute, `trailing_loss` takes max(published, geometric) and the
#      geometric branch is 0.24 * f_imm <= 0.24 = published at tilt 0. Geometry can only
#      ever MATCH the published anchor in cruise, never exceed it.
#
# So: this tool cannot advise on fore/aft rotor spacing in cruise, and it should not be
# read as saying spacing is free. dz DOES move it (0.240 -> 0.018 at 2 R) because a
# vertical offset enters through `offset` rather than through the overlap saturation.
# Fixing 1 alone changes no answer - max() would discard the smaller geometric value.
# What would actually earn a spacing trade is a published anchor measured AS A FUNCTION
# of separation, not the single K_MAX = 0.24 point this schedule is built on.
# `test_cruise_interference_does_not_move_with_rotor_spacing` pins it so it stays visible.
#
# WORSE, in the 15-25 deg band the geometric model runs BACKWARDS: more separation gives
# MORE loss. At tilt 20, R = 0.15, going from dx = 0.561 m to 2.5 m moves the wake
# centreline away from the rear hub (offset 0.099 -> 0.441 m) but widens the tube faster
# (R_w 0.220 -> 0.614 m), so immersion RISES 0.924 -> 1.000. `_disk_overlap_fraction`
# credits coverage at full strength no matter how wide the tube has grown.
#
# The principled repair is momentum conservation -- weight the immersed fraction by the
# deficit intensity, which falls as (R_contracted / R_w)^2 as the wake spreads. It was
# NOT applied, and the reason is the calibration: `test_geometry_ends_match_the
# _measurements` requires the geometric branch to reproduce the 24% cruise anchor at the
# nominal dx, and with dilution it gives 0.064 there. Restoring 0.24 would mean re-tuning
# K_MAX or the spread rate until the anchor came back -- the exact curve-fit-in-a-physics-
# costume this module refuses above. The honest state is: geometry is calibrated as
# "full immersion at nominal spacing = 24%", it is trustworthy AT that spacing, and its
# spacing derivative is not a physical result. `trailing_loss` takes max(published,
# geometric), and the published schedule is 0.153 at tilt 20 against a geometric 0.104-
# 0.240, so the reversal does reach the answer in this band -- it is not purely internal.
# --------------------------------------------------------------------------
PUBLISHED_LOSS_VS_TILT = [(90.0, 0.00), (60.0, 0.11), (30.0, 0.11), (0.0, K_MAX_THRUST_LOSS)]


def published_loss(tilt_deg: float) -> float:
    """Trailing-rotor thrust loss from the measured anchors, linear between them."""
    t = max(0.0, min(90.0, float(tilt_deg)))
    pts = sorted(PUBLISHED_LOSS_VS_TILT, key=lambda p: p[0])
    if t <= pts[0][0]:
        return pts[0][1]
    if t >= pts[-1][0]:
        return pts[-1][1]
    for (t0, l0), (t1, l1) in zip(pts[:-1], pts[1:]):
        if t0 <= t <= t1:
            return l0 + (l1 - l0) * (t - t0) / (t1 - t0)
    return pts[-1][1]


def trailing_loss(V_ms: float, v_i_ms: float, tilt_deg: float, dx_m: float,
                  radius_m: float, dz_m: float = 0.0) -> dict:
    """Trailing-rotor loss: measured schedule vs geometry, worse of the two."""
    geo = rear_rotor_factor(V_ms, v_i_ms, tilt_deg, dx_m, radius_m, dz_m)
    pub = published_loss(tilt_deg)
    # A deliberate vertical offset is a layout change the published anchors never
    # saw, so its relief is applied through the GEOMETRIC model only - the measured
    # schedule cannot know about it.
    if dz_m:
        flat = rear_rotor_factor(V_ms, v_i_ms, tilt_deg, dx_m, radius_m, 0.0)
        relief = (geo["loss_fraction"] / flat["loss_fraction"]) if flat["loss_fraction"] > 1e-9 else 1.0
        pub *= max(0.0, min(1.0, relief))
    loss = max(pub, geo["loss_fraction"])
    return {
        "loss_fraction": loss,
        "thrust_factor": 1.0 - loss,
        "published_schedule": pub,
        "geometric_model": geo["loss_fraction"],
        "governed_by": "published" if pub >= geo["loss_fraction"] else "geometry",
        "disagreement": abs(pub - geo["loss_fraction"]),
        "geometry_detail": geo,
    }


def quad_thrust_factor(V_ms: float, v_i_ms: float, tilt_deg: float,
                       dx_m: float, radius_m: float, dz_m: float = 0.0) -> float:
    """Fleet-average thrust multiplier: 2 front rotors clean, 2 rear in the wake."""
    r = trailing_loss(V_ms, v_i_ms, tilt_deg, dx_m, radius_m, dz_m)
    return 0.5 * (1.0 + r["thrust_factor"])


def calibration_check(v_i_ms: float, dx_m: float, radius_m: float,
                      V_cruise_ms: float = 20.0) -> dict:
    """Compare the model against the three published anchors it must honour."""
    out = {}
    out["hover_tilt90"] = rear_rotor_factor(0.0, v_i_ms, 90.0, dx_m, radius_m)["loss_fraction"]
    for t, want in MID_TILT_ANCHOR.items():
        got = rear_rotor_factor(V_cruise_ms * 0.6, v_i_ms, t, dx_m, radius_m)["loss_fraction"]
        out[f"tilt{int(t)}"] = {"model": got, "published": want}
    out["cruise_tilt0"] = {
        "model": rear_rotor_factor(V_cruise_ms, v_i_ms, 0.0, dx_m, radius_m)["loss_fraction"],
        "published": K_MAX_THRUST_LOSS}
    return out


def vertical_offset_advice(radius_m: float) -> dict:
    """The cheapest geometric cure, with its source.

    A vertically offset rear rotor climbs out of the front wake without touching the
    lateral or longitudinal layout — so it does not move pylon mass outboard and does
    not disturb the whirl-flutter margin, which is the constraint that blocks the
    other fixes here. Published quadrotor work finds power loading peaks at a
    vertical spacing ratio of about one rotor radius (Investigation of a Vertically
    Offset Rear-Rotor Quadrotor Configuration, Drones 2026, mdpi 2504-446X/10/2/92).
    """
    return {
        "suggested_dz_m": float(radius_m),
        "rationale": ("clears the trailing rotor out of the front wake without moving "
                      "mass outboard, so the whirl-flutter margin is untouched"),
        "reference": "Drones 10(2) 92 (2026), vertically offset rear-rotor quadrotor",
    }
