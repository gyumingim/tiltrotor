"""One-way aero->structure coupling (FSI-lite) of the wing via CalculiX (in Docker).

`fem3d.wing_fem3d` loads the wing with a UNIFORM gravity-like body force sized to
n*W*g. A real wing does not carry a uniform load: it carries an (near-)elliptic
SPANWISE lift distribution — high at the root, zero at the tip. That difference
matters structurally: the elliptic load puts its resultant closer to the root, so
the root-bending moment arm is shorter and the tip deflection is typically lower
than the uniform case, for the SAME total lift.

This module replaces the uniform body force with the tool's own aerodynamic
spanwise load. It reuses the exact fem3d mesh/boundary-condition machinery
(`_prep`, `_nset`, `_run_ccx`, `_parse_results`) and instead of `*DLOAD ... GRAV`
it applies `*CLOAD` +z nodal forces on the upper-skin nodes, binned by spanwise
station, whose per-station shares follow the elliptic loading L(y)=L0*sqrt(1-(y/s)^2)
and whose TOTAL equals the same maneuver lift n*W as `wing_fem3d` (so the two are
directly comparable). This is a genuine one-way FSI (aero -> structure) using the
verified low-fi aero, and the tractable step toward full CFD-FEM coupling.

Honest scope:
  * ONE-WAY only: the aero load is NOT re-solved for the deflected wing shape.
  * SOLID PLA (one material) — same as fem3d, stiffer/stronger than the real
    infill-shell + carbon-spar wing.
  * Spanwise = analytical ELLIPTIC loading (∫ = n*W); chordwise is SIMPLIFIED
    (each station's lift is spread over its upper-skin nodes, not a resolved
    pressure field). Elliptic is the standard minimum-induced-drag reference and
    a close proxy for the tool's VLM loading for this untwisted-ish trapezoid.

Needs Docker + `calculix/ccx` image + `gmsh` + `build123d`; returns
`{"available": False, "reason": ...}` (never raises) if any are missing.
"""
from __future__ import annotations

import numpy as np

from . import fem3d


def _upper_skin_nodes(ids, xyz, n_chord_bins: int = 10, n_span_cells: int = 48):
    """Extract the wing's UPPER skin from the solid tet mesh: grid the planform into
    (chord x span) cells and keep, per cell, the single node of maximum z (thickness).
    That is the actual top surface — where a lift pressure pushes up (+z)."""
    x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    xr = x.max() - x.min() + 1e-9
    yr = y.max() - y.min() + 1e-9
    xb = np.clip(((x - x.min()) / xr * n_chord_bins).astype(int), 0, n_chord_bins - 1)
    yb = np.clip(((y - y.min()) / yr * n_span_cells).astype(int), 0, n_span_cells - 1)
    top = {}
    for i in range(len(ids)):
        key = (int(xb[i]), int(yb[i]))
        j = top.get(key)
        if j is None or z[i] > z[j]:
            top[key] = i
    up = np.array(sorted(top.values()), dtype=int)
    if len(up) < 4:                       # degenerate: fall back to every node
        up = np.arange(len(ids))
    return up


def _elliptic_cloads(ids, xyz, F_total_N: float, n_span_bins: int = 24) -> dict:
    """Build +z nodal forces (node_id -> N) realizing an elliptic SPANWISE lift whose
    integral equals F_total_N. Each spanwise bin gets its elliptic share
    ∫L(y)dy of the total, spread equally over the upper-skin nodes in that bin —
    so the distribution is independent of local mesh density."""
    y = xyz[:, 1]
    yc = 0.5 * (y.min() + y.max())        # centre plane = root (wing mirrored about y=0)
    s = y.max() - yc                       # half-span (mm)
    up = _upper_skin_nodes(ids, xyz)
    y_up = y[up] - yc                      # -s .. +s

    edges = np.linspace(-s, s, n_span_bins + 1)
    L0 = 2.0 * F_total_N / (np.pi * s)     # peak line load [N/mm]; ∫_{-s}^{s} L dy = F_total

    def _ell_int(a: float, b: float) -> float:
        # exact ∫_a^b L0*sqrt(1-(y/s)^2) dy  via  ∫sqrt(1-t^2)dt = (t*sqrt(1-t^2)+asin t)/2
        def prim(t: float) -> float:
            t = float(np.clip(t, -1.0, 1.0))
            return 0.5 * (t * np.sqrt(max(0.0, 1.0 - t * t)) + np.arcsin(t))
        return L0 * s * (prim(b / s) - prim(a / s))

    cloads: dict[int, float] = {}
    for k in range(n_span_bins):
        a, b = edges[k], edges[k + 1]
        Fk = _ell_int(a, b)
        lo, hi = (y_up >= a), (y_up <= b) if k == n_span_bins - 1 else (y_up < b)
        sel = up[lo & hi]
        if len(sel) == 0:
            continue
        f = Fk / len(sel)
        for i in sel:
            nid = int(ids[i])
            cloads[nid] = cloads.get(nid, 0.0) + f

    tot = sum(cloads.values())             # bins with no upper node lose a sliver -> rescale
    if tot > 0:
        scale = F_total_N / tot
        cloads = {nid: v * scale for nid, v in cloads.items()}
    return cloads


def wing_fsi(dv, inp, res, load_factor: float | None = None, size_max: float = 14.0) -> dict:
    """One-way aero-structural coupling of the wing.

    Applies the tool's ELLIPTIC spanwise lift (total = n*W) as upper-skin `*CLOAD`
    +z forces on the CalculiX solid wing (root encastred), solves the static
    maneuver case, and reports tip deflection + max von Mises. Also runs the
    UNIFORM-load `wing_fem3d` for the SAME total so the dict exposes the
    difference (elliptic loading -> resultant nearer the root -> typically less
    tip deflection than uniform).

    Returns `{"available": False, "reason": ...}` (never raises) if Docker / ccx /
    gmsh / build123d are unavailable.
    """
    from .loadcases import MANOEUVRE_LIMIT_N
    load_factor = MANOEUVRE_LIMIT_N if load_factor is None else float(load_factor)
    import shutil
    if not (shutil.which("docker") or shutil.which("docker.exe")):
        return {"available": False, "reason": "docker not found"}
    try:
        import gmsh          # noqa: F401
        import build123d     # noqa: F401
    except Exception as e:
        return {"available": False, "reason": f"missing dependency: {type(e).__name__}: {e}"}

    try:
        # reuse fem3d's mesh + root/tip node sets (accel is unused: we use *CLOAD, not GRAV)
        work, ids, root, tip, _accel, V_mm3 = fem3d._prep(dv, inp, res, load_factor,
                                                          size_max=size_max)
        _ids2, xyz = fem3d._parse_nodes(work / "mesh.inp")

        F_total_N = load_factor * res.mtow_kg * 9.81       # SAME total as wing_fem3d
        cloads = _elliptic_cloads(ids, xyz, F_total_N)
        if not cloads:
            return {"available": False, "reason": "no loadable upper-skin nodes"}

        cload_block = "*CLOAD\n" + "".join(
            f"{nid},3,{val:.6g}\n" for nid, val in sorted(cloads.items()))

        job = work / "job.inp"
        job.write_text(
            "*INCLUDE, INPUT=mesh.inp\n"
            + fem3d._nset("ROOT", root) + fem3d._nset("TIP", tip)
            + f"*MATERIAL, NAME=PLA\n*ELASTIC\n{fem3d.PLA_E_MPA},{fem3d.PLA_NU}\n"
            + f"*DENSITY\n{fem3d.PLA_RHO_T_MM3}\n"
            + "*SOLID SECTION, ELSET=EALL, MATERIAL=PLA\n"
            + "*STEP\n*STATIC\n*BOUNDARY\nROOT,1,3\n"
            + cload_block
            + "*NODE PRINT, NSET=TIP\nU\n*EL PRINT, ELSET=EALL\nS\n*END STEP\n",
            encoding="utf-8")

        fem3d._run_ccx(work)
        ell = fem3d._parse_results(work / "job.dat")

        # the uniform-body-force baseline (same mesh/BCs/total), for the comparison
        uni = fem3d.wing_fem3d(dv, inp, res, load_factor)
    except Exception as e:
        return {"available": False, "reason": f"{type(e).__name__}: {e}"}

    uni_tip = uni.get("tip_deflection_mm", 0.0)
    uni_vm = uni.get("max_vm_MPa", 0.0)
    return {
        "available": True,
        "load_factor": load_factor,
        "total_lift_N": F_total_N,
        "n_nodes": len(ids),
        "n_loaded_nodes": len(cloads),
        # elliptic (this module) — the realistic aero load:
        "tip_deflection_mm": ell["tip_deflection_mm"],
        "max_vm_MPa": ell["max_vm_MPa"],
        "elliptic": {"tip_deflection_mm": ell["tip_deflection_mm"],
                     "max_vm_MPa": ell["max_vm_MPa"]},
        # uniform body force (fem3d) — the old unrealistic load, for comparison:
        "uniform": {"tip_deflection_mm": uni_tip, "max_vm_MPa": uni_vm},
        "tip_ratio_elliptic_over_uniform": (ell["tip_deflection_mm"] / uni_tip)
        if uni_tip else 0.0,
        "vm_ratio_elliptic_over_uniform": (ell["max_vm_MPa"] / uni_vm) if uni_vm else 0.0,
        "wing_volume_mm3": V_mm3,
        "note": ("one-way aero->structure coupling: aero load NOT re-solved for the "
                 "deflected shape; solid-PLA model (stiffer than infill+spar); "
                 "elliptic spanwise lift (∫=n*W), simplified chordwise "
                 "(upper-skin nodal *CLOAD, not a resolved pressure field)."),
    }
