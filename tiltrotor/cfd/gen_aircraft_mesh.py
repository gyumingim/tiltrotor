"""3-D CFD volume mesh around the wing-body OML (gmsh OCC), wall-function resolution.

gmsh's Field BoundaryLayer is 2-D only, so this is an INVISCID (Euler) tet mesh:
real 3-D lift / induced drag / pressure field, but NOT viscous or interference
drag (that needs a 3-D BL mesher — snappyHexMesh/SimScale/Pointwise). Full body in
an external box; SU2 markers `body`, `farfield`.

Usage: python cfd/gen_aircraft_mesh.py   (reads cfd/su2_cases/aircraft3d/oml.step)
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
CASE = ROOT / "cfd" / "su2_cases" / "aircraft3d"


def gen(step_path: str, out_su2: str, y1: float = 0.5, n_bl: int = 12,
        bl_ratio: float = 1.25, surf_size: float = 10.0):
    import gmsh
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 1)
    gmsh.model.add("ac3d")

    gmsh.model.occ.importShapes(step_path)
    gmsh.model.occ.synchronize()
    vols = gmsh.model.getEntities(3)
    body = vols[0][1]
    xmin, ymin, zmin, xmax, ymax, zmax = gmsh.model.getBoundingBox(3, body)
    L = max(xmax - xmin, ymax - ymin, zmax - zmin)
    cx, cz = (xmin + xmax) / 2, (zmin + zmax) / 2
    pad = 6 * L
    # far-field box; y from 0 (symmetry) to +pad (half model, body is symmetric about y=0)
    cy = (ymin + ymax) / 2
    # full-body external box (no symmetry cut — the cut created slivers that crash HXT)
    box = gmsh.model.occ.addBox(cx - pad, cy - pad, cz - pad, 2 * pad, 2 * pad, 2 * pad)
    fluid, _ = gmsh.model.occ.cut([(3, box)], [(3, body)], removeObject=True, removeTool=True)
    gmsh.model.occ.synchronize()

    fluid_vol = gmsh.model.getEntities(3)[0][1]
    # classify boundary surfaces: outer box (near bbox extremes) / symmetry (y~0) / body
    surfs = [s[1] for s in gmsh.model.getBoundary([(3, fluid_vol)], oriented=False)]
    body_s, far_s = [], []
    tol = L * 1e-2
    for s in surfs:
        bx0, by0, bz0, bx1, by1, bz1 = gmsh.model.getBoundingBox(2, s)
        cxs, cys, czs = (bx0 + bx1) / 2, (by0 + by1) / 2, (bz0 + bz1) / 2
        on_box = (abs(cxs - (cx - pad)) < tol or abs(cxs - (cx + pad)) < tol or
                  abs(cys - (cy - pad)) < tol or abs(cys - (cy + pad)) < tol or
                  abs(czs - (cz - pad)) < tol or abs(czs - (cz + pad)) < tol)
        (far_s if on_box else body_s).append(s)

    gmsh.model.addPhysicalGroup(2, body_s, name="body")
    gmsh.model.addPhysicalGroup(2, far_s, name="farfield")
    gmsh.model.addPhysicalGroup(3, [fluid_vol], name="fluid")

    # size field: fine on body, coarse at far field
    df = gmsh.model.mesh.field.add("Distance")
    gmsh.model.mesh.field.setNumbers(df, "SurfacesList", body_s)
    gmsh.model.mesh.field.setNumber(df, "Sampling", 200)
    tf = gmsh.model.mesh.field.add("Threshold")
    gmsh.model.mesh.field.setNumber(tf, "InField", df)
    gmsh.model.mesh.field.setNumber(tf, "SizeMin", surf_size)
    gmsh.model.mesh.field.setNumber(tf, "SizeMax", pad * 0.25)
    gmsh.model.mesh.field.setNumber(tf, "DistMin", L * 0.1)
    gmsh.model.mesh.field.setNumber(tf, "DistMax", pad)
    gmsh.model.mesh.field.setAsBackgroundMesh(tf)

    # NOTE: gmsh's Field-based BoundaryLayer is 2-D only (3-D BL needs snappyHexMesh/
    # SimScale/Pointwise), so this produces an INVISCID (Euler) tet mesh: real 3-D lift,
    # induced drag and pressure field, but NOT viscous/interference drag. Honest limit.
    gmsh.option.setNumber("Mesh.Algorithm3D", 1)      # HXT (fast Delaunay)
    gmsh.model.mesh.generate(3)
    Path(out_su2).parent.mkdir(parents=True, exist_ok=True)
    gmsh.write(out_su2)
    n_nodes = len(gmsh.model.mesh.getNodes()[0])
    _, elt_tags, _ = gmsh.model.mesh.getElements(3)
    n_cells = sum(len(t) for t in elt_tags)
    gmsh.finalize()
    return {"nodes": n_nodes, "cells": n_cells, "body_faces": len(body_s),
            "far_faces": len(far_s), "path": out_su2}


if __name__ == "__main__":
    info = gen(str(CASE / "oml.step"), str(CASE / "mesh3d.su2"))
    print(f"3D mesh: {info['nodes']} nodes, {info['cells']} cells "
          f"(body {info['body_faces']} / far {info['far_faces']} faces)")
    print(f"  -> {info['path']}")
