"""Aeroelastic tailoring — bend-twist coupling from the composite layup shifts the
divergence speed *for free*.

A laminate with OFF-AXIS plies is anisotropic in bending: its D-matrix has nonzero
D16/D26 terms, so bending the wing also TWISTS it. Orient that coupling as *washout*
(bend-up -> nose-DOWN twist) and it fights the nose-up twist that drives torsional
divergence, RAISING the divergence (and flutter) speed with no added mass. This is
the physics behind forward-swept composite wings (X-29): the skin fibres, not a
heavier spar, buy the aeroelastic margin.

What this module does
---------------------
1. ``bend_twist_coupling(stackup)`` reads the CLT D-matrix (via
   ``composite.build_abd`` — the SAME ABD builder used for the ply-stress check) and
   reports the nondimensional bend-twist coupling
       psi = D16 / sqrt(D11 * D66)     in (-1, 1).
   D positive-definite guarantees |psi|<1 (its 2x2 minor [[D11,D16],[D16,D66]] must
   stay positive-definite). The SIGN is the washout/washin flag.
2. ``tailoring_sweep(...)`` rotates the whole skin laminate by a set of angles,
   turning the coupling on and reversing its sign, and maps psi to an *effective*
   torsional stiffness GJ_eff that the divergence formula sees. It reuses
   ``aeroelasticity.divergence_speed`` (V_div ~ sqrt(GJ)) to show V_divergence vs
   ply rotation, the % shift vs the uncoupled baseline, and the best orientation.

Model — honest scope
--------------------
This is a SIMPLIFIED BEAM bend-twist coupling, not a 3-D anisotropic FEM. The
laminate's nondimensional coupling psi (a D-matrix ratio) is taken as the beam's
bend-twist coupling ratio, and folded into an effective torsional stiffness
    GJ_eff = GJ * (1 + eta * psi),
with eta a beam/divergence *coupling-effectiveness* (<1): only part of the skin
coupling reaches the section's torsional divergence response (the tailored skin is
one part of the box; single-mode divergence averages the spanwise shape). The ROBUST
results are the SIGN and the MONOTONIC trend (right-sign coupling raises V_div); the
exact magnitude is a conceptual estimate. A full anisotropic beam/plate divergence
eigen-solve is the next fidelity step.

Sign convention (stated explicitly, as required)
-------------------------------------------------
psi > 0  (D16 > 0)  == WASHOUT  == stabilising  -> GJ_eff > GJ -> higher V_div.
psi < 0             == WASHIN   == destabilising -> GJ_eff < GJ -> lower  V_div.
Which physical ply-rotation direction realises washout depends on the wing's
lift/bending reference (surface, sweep); here a positive ply rotation is mapped to
washout. Verify the sense per configuration before trusting the direction.

References
----------
* Weisshaar, "Aeroelastic Tailoring of Forward Swept Composite Wings," J. Aircraft
  18(8), 1981 — coupling sign sets the divergence trend.
* Shirk, Hertz & Weisshaar, "Aeroelastic Tailoring — Theory, Practice, and Promise,"
  J. Aircraft 23(1), 1986 — washout coupling raises divergence/flutter speeds.
* Jones, "Mechanics of Composite Materials," 2nd ed. — D16/D26 bend-twist coupling.
"""
from __future__ import annotations

import math

import numpy as np

from . import aeroelasticity as ae
from . import composite as cm

# Spanwise-dominant symmetric CROSS-PLY wing skin (0 = spanwise, 90 = chordwise).
# Cross-ply => D16 = 0 exactly => psi = 0: a genuinely UNCOUPLED baseline. Rotating
# every ply off-axis is what introduces the bend-twist coupling in the sweep.
WING_SKIN_STACKUP = (0.0, 0.0, 90.0, 0.0, 0.0, 90.0, 0.0, 0.0)

# Beam/divergence coupling-effectiveness eta (see module docstring). 0<eta<1 keeps
# GJ_eff>0 over psi in (-1,1) and honestly discounts the laminate coupling to the
# fraction that acts on the section's torsional divergence. eta=0.5 is a PICKED,
# clearly-documented screen-level value — NOT derived from a cross-section beam
# model. The sign and trend (washout stabilises) do not depend on it; only the
# magnitude does, and tailoring_sweep() reports that magnitude's eta-sensitivity
# band explicitly so the picked value never silently drives the headline number.
BEAM_COUPLING_EFFECTIVENESS = 0.5


def _sign_label(psi: float, tol: float = 1e-6) -> str:
    if psi > tol:
        return "washout"      # stabilising: raises V_divergence
    if psi < -tol:
        return "washin"       # destabilising: lowers V_divergence
    return "none"


def bend_twist_coupling(stackup_deg=WING_SKIN_STACKUP,
                        ply_thickness_mm: float = cm.PLY_THICKNESS_MM,
                        ply: dict = cm.PLY) -> dict:
    """Nondimensional laminate bend-twist coupling from the CLT D-matrix.

    Reuses ``composite.build_abd``. Returns psi = D16/sqrt(D11*D66) (in (-1,1) for
    any physical, positive-definite laminate), the sibling psi_26 = D26/sqrt(D22*D66),
    the raw D terms, the washout/washin sign, and the B-matrix coupling norm (nonzero
    only for a nonsymmetric stack — membrane-bending coupling, a second tailoring
    lever). |psi|=0 for a symmetric cross-ply / unidirectional stack (no off-axis
    plies => D16=0).
    """
    ABD, A, B, D, z, Qbars = cm.build_abd(tuple(stackup_deg), ply_thickness_mm, ply)
    D11, D22, D66 = float(D[0, 0]), float(D[1, 1]), float(D[2, 2])
    D16, D26 = float(D[0, 2]), float(D[1, 2])
    psi = D16 / math.sqrt(D11 * D66)            # in (-1,1): D pos-def => |D16|<sqrt(D11 D66)
    psi_26 = D26 / math.sqrt(D22 * D66)
    return {
        "psi": float(psi),                      # primary bend-twist coupling (D16)
        "psi_26": float(psi_26),                # secondary (D26)
        "D11": D11, "D22": D22, "D66": D66, "D16": D16, "D26": D26,
        "sign": _sign_label(psi),
        "coupled": bool(abs(psi) > 1e-6),
        "B_coupling_norm": float(np.abs(B).max()),   # ~0 => symmetric (no B coupling)
        "stackup_deg": list(stackup_deg),
    }


def coupled_GJ_eff(GJ: float, psi: float,
                   eta: float = BEAM_COUPLING_EFFECTIVENESS) -> float:
    """Effective torsional stiffness of the bend-twist-coupled beam.

    GJ_eff = GJ * (1 + eta*psi). Washout (psi>0) stiffens the section against the
    nose-up divergence twist (GJ_eff>GJ); washin (psi<0) softens it. Bounded positive
    for psi in (-1,1) since eta<1. See the module docstring for the model's scope.
    """
    return GJ * max(1.0 + eta * psi, 1e-6)


def tailoring_sweep(dv, inp, res, ply_rotations=(-20, -10, 0, 10, 20),
                    base_stackup=WING_SKIN_STACKUP,
                    eta: float = BEAM_COUPLING_EFFECTIVENESS) -> dict:
    """Rotate the whole skin laminate by each angle and report the divergence-speed
    shift from the resulting bend-twist coupling.

    For each rotation the laminate is re-stacked (every ply angle + rotation), psi is
    read from the D-matrix, GJ_eff = GJ*(1+eta*psi), and the divergence speed follows
    V_div = V_div_uncoupled * sqrt(GJ_eff/GJ) — i.e. the same closed form as
    ``aeroelasticity.divergence_speed`` (V_div ~ sqrt(GJ)) with GJ swapped for the
    coupled GJ_eff. Reports the per-rotation table, the % change vs the 0-deg
    (uncoupled, psi=0) baseline, and the best (highest-V_div) orientation.
    """
    # --- reuse the structural GJ and the uncoupled divergence speed --------------
    props = ae._wing_props(dv, inp, res)                 # single source of EI, GJ, ...
    GJ = float(props["GJ"])
    v_div_uncoupled = float(ae.divergence_speed(dv, inp, res)["V_divergence_ms"])

    table = []
    for rot in ply_rotations:
        stack = tuple(a + rot for a in base_stackup)
        cpl = bend_twist_coupling(stack)
        psi = cpl["psi"]
        gj_eff = coupled_GJ_eff(GJ, psi, eta)
        v_div = v_div_uncoupled * math.sqrt(gj_eff / GJ)  # divergence ~ sqrt(GJ_eff)
        table.append({
            "rotation_deg": float(rot),
            "psi": psi,
            "sign": cpl["sign"],
            "GJ_eff_Nm2": float(gj_eff),
            "GJ_eff_ratio": float(gj_eff / GJ),
            "V_divergence_ms": float(v_div),
        })

    # baseline = the 0-deg (uncoupled) case if present, else the psi=0 reference.
    base_row = next((r for r in table if r["rotation_deg"] == 0.0), None)
    v_base = base_row["V_divergence_ms"] if base_row else v_div_uncoupled
    for r in table:
        r["delta_pct"] = float((r["V_divergence_ms"] / v_base - 1.0) * 100.0)

    best = max(table, key=lambda r: r["V_divergence_ms"])

    # --- eta-sensitivity band ------------------------------------------------
    # The bend-twist coupling ratio psi = D16/sqrt(D11 D66) is grounded in CLT, but
    # the map to an effective torsional stiffness GJ_eff = GJ(1 + eta*psi) carries a
    # PICKED coupling-effectiveness eta (a beam-vs-plate reduction, not derived from a
    # cross-section model here). To keep that choice honest we report how much the
    # headline divergence gain moves across a plausible eta band [0.3, 0.7] rather
    # than hiding the sensitivity behind the single eta=0.5 point value.
    psi_best = best["psi"]
    eta_band = (0.3, 0.5, 0.7)
    gain_band = []
    for e in eta_band:
        gj_e = coupled_GJ_eff(GJ, psi_best, e)
        v_e = v_div_uncoupled * math.sqrt(gj_e / GJ)
        gain_band.append((e, float((v_e / v_base - 1.0) * 100.0)))
    gains_only = [g for _, g in gain_band]

    return {
        "base_stackup": list(base_stackup),
        "eta": float(eta),
        "GJ_structural_Nm2": GJ,
        "V_div_uncoupled_ms": v_div_uncoupled,
        "baseline_V_divergence_ms": float(v_base),
        "sign_convention": "psi>0 = washout (stabilising, higher V_div); psi<0 = washin",
        "psi_range": [min(r["psi"] for r in table), max(r["psi"] for r in table)],
        "table": table,
        "best": best,
        "best_rotation_deg": best["rotation_deg"],
        "divergence_gain_pct": best["delta_pct"],   # best V_div vs uncoupled baseline (eta=0.5)
        "eta_sensitivity": {
            "eta_band": [e for e, _ in gain_band],
            "divergence_gain_pct_band": gains_only,
            "divergence_gain_pct_range": [min(gains_only), max(gains_only)],
            "note": ("headline gain is at eta=0.5; the band shows the picked eta's "
                     "impact — the SIGN/trend (washout stabilises) is eta-independent, "
                     "only the magnitude scales with eta."),
        },
        "method": ("simplified beam bend-twist coupling: laminate psi=D16/sqrt(D11 D66) "
                   "(CLT, grounded) -> GJ_eff=GJ(1+eta*psi) with a PICKED effectiveness "
                   "eta -> V_div~sqrt(GJ_eff). Trend is robust; magnitude is screen-level "
                   "(see eta_sensitivity). A cross-section-resolved coupled EI-GJ-K beam "
                   "(Weisshaar 1981; Lottati 1985) or 3-D anisotropic FEM would fix eta."),
    }
