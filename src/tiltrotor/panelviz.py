"""Full-surface aerodynamic mesh from the Vortex-Lattice Method (no CFD).

VLM discretizes the whole aircraft into panels and solves the potential-flow
loading on every panel with formulas (Biot-Savart + a linear system) — seconds,
no CFD. This module extracts that paneled mesh and the per-panel loading (local
ΔCp) so it can be drawn as a coloured 3D surface: the "full mesh" result.

Physics captured: lift/pressure distribution (enough to fix the shape).
Not captured: viscosity, separation, wake detail — that needs CFD.
Reference: Katz & Plotkin, *Low-Speed Aerodynamics*.
"""
from __future__ import annotations

import aerosandbox as asb
import numpy as np

from . import aero
from .verify import _full_airplane


def compute_vlm_mesh(dv, inp, alpha_deg: float = 5.0) -> dict:
    """Run VLM and return panel corners + per-panel loading (local ΔCp)."""
    ap = _full_airplane(dv, inp)
    m = inp.mission
    atmo = aero._atmosphere(m.altitude_m)
    op = asb.OperatingPoint(atmosphere=atmo, velocity=m.cruise_speed_ms, alpha=alpha_deg)
    vlm = asb.VortexLatticeMethod(airplane=ap, op_point=op)
    res = vlm.run()

    FL = np.array(vlm.front_left_vertices)
    FR = np.array(vlm.front_right_vertices)
    BR = np.array(vlm.back_right_vertices)
    BL = np.array(vlm.back_left_vertices)
    forces = np.array(vlm.forces_geometry)          # (N,3) force per panel
    normals = np.array(vlm.normal_directions)       # (N,3)
    areas = np.array(vlm.areas)                      # (N,)

    q = 0.5 * atmo.density() * m.cruise_speed_ms ** 2
    dcp = np.sum(forces * normals, axis=1) / (q * areas)   # local loading coefficient

    N = FL.shape[0]
    verts = np.empty((4 * N, 3))
    verts[0::4], verts[1::4], verts[2::4], verts[3::4] = FL, FR, BR, BL
    base = 4 * np.arange(N)
    i = np.concatenate([base, base])
    j = np.concatenate([base + 1, base + 2])
    k = np.concatenate([base + 2, base + 3])
    cell_intensity = np.concatenate([dcp, dcp])      # one value per triangle

    return {
        "verts": verts, "i": i, "j": j, "k": k, "intensity": cell_intensity,
        "n_panels": N, "CL": float(res["CL"]), "CD": float(res["CD"]),
        "alpha_deg": alpha_deg,
    }
