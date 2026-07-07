"""Cruise aerodynamics via AeroSandbox AeroBuildup.

AeroBuildup is a fast, differentiable viscous+induced buildup (wing profile
drag from NeuralFoil + induced drag + form factors). We use it for the
optimization loop; AVL/XFOIL are reserved for a final high-fidelity check
(verify.py) so we don't pay a subprocess launch on every candidate.

The lumped `extra_CDA_m2` term folds in everything not modeled as a lifting
surface (fuselage, mounts, and — set by mission.py — any stopped rotors).
"""
from __future__ import annotations

import aerosandbox as asb
import aerosandbox.numpy as np

ALPHA_SWEEP_DEG = np.linspace(-4, 12, 17)  # polar sample range


def _atmosphere(altitude_m: float) -> asb.Atmosphere:
    return asb.Atmosphere(altitude=altitude_m)


def cruise_polar(airplane: asb.Airplane, speed_ms: float, altitude_m: float,
                 extra_CDA_m2: float = 0.0) -> dict:
    """Sample the drag polar over ALPHA_SWEEP_DEG.

    Returns arrays CL, CD (CD already includes the extra flat-plate term
    normalized by the reference area) plus the reference area used.
    """
    atmo = _atmosphere(altitude_m)
    op = asb.OperatingPoint(atmosphere=atmo, velocity=speed_ms, alpha=ALPHA_SWEEP_DEG)
    aero = asb.AeroBuildup(airplane=airplane, op_point=op).run()

    s_ref = airplane.s_ref
    CL = np.array(aero["CL"])
    CD = np.array(aero["CD"]) + extra_CDA_m2 / s_ref  # add parasite as delta-CD0
    return {"alpha_deg": np.array(ALPHA_SWEEP_DEG), "CL": CL, "CD": CD, "s_ref": s_ref}


def cd_at_cl(polar: dict, target_CL: float) -> float:
    """Interpolate CD at the CL required to trim (L = W).

    If the required CL exceeds the polar's max sampled CL the wing is stalled
    for this design; we return inf so the optimizer rejects it.
    """
    CL = polar["CL"]
    CD = polar["CD"]
    if target_CL > float(np.max(CL)) or target_CL < float(np.min(CL)):
        return float("inf")
    return float(np.interp(target_CL, CL, CD))


def cruise_drag_and_LD(airplane: asb.Airplane, speed_ms: float, altitude_m: float,
                       weight_N: float, extra_CDA_m2: float = 0.0) -> dict:
    """Trimmed cruise: find CD at CL that supports the weight, return D and L/D."""
    atmo = _atmosphere(altitude_m)
    q = 0.5 * atmo.density() * speed_ms ** 2
    polar = cruise_polar(airplane, speed_ms, altitude_m, extra_CDA_m2)
    s_ref = polar["s_ref"]
    target_CL = weight_N / (q * s_ref)
    CD = cd_at_cl(polar, target_CL)
    drag_N = q * s_ref * CD
    return {
        "CL": target_CL,
        "CD": CD,
        "L_over_D": (target_CL / CD) if CD not in (0, float("inf")) else 0.0,
        "drag_N": drag_N,
        "q_Pa": q,
    }
