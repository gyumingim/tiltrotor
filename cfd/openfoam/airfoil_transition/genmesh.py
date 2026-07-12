"""Generate a 2-D airfoil mesh for OpenFOAM (single-cell extrusion in z), gmsh v2.2 .msh.

Reuses the boundary-layer approach of cfd/gen_airfoil_mesh.py but (1) extrudes the 2-D
plane one cell thick so gmshToFoam yields real 3-D cells for a 2-D-empty OpenFOAM run,
and (2) tags only the real boundaries (airfoil wall + farfield) as physical surfaces --
the front/back planes are left ungrouped so gmshToFoam lumps them into `defaultFaces`,
which defaults to type `empty` (exactly the 2-D constraint we want).

First-cell height is sized for y+<1 (kOmegaSSTLM needs a wall-resolved boundary layer):
y1/c ~ y_plus * 6 * Re^(-7/8).

Usage (host venv, has gmsh + aerosandbox):
    python genmesh.py [airfoil] [Re] [out.msh]
Then inside the OpenFOAM Docker image:  gmshToFoam out.msh
"""
import sys
from pathlib import Path

import numpy as np


def _recluster(coords, n=300):
    """Arc-length resample the airfoil as an OPEN polyline (endpoints kept) so the first
    and last points are both the trailing edge -> clean TE-top / TE-bottom pair to blunt."""
    d = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(coords[:, 0]), np.diff(coords[:, 1])))])
    d /= d[-1]
    s = np.linspace(0.0, 1.0, n, endpoint=True)
    return np.column_stack([np.interp(s, d, coords[:, 0]), np.interp(s, d, coords[:, 1])])


def _blunt_te(coords, te_gap):
    """Split the coincident (sharp) TE into a TE-top / TE-bottom pair separated by te_gap,
    creating a small flat blunt trailing edge (standard for RANS airfoil meshes)."""
    mid = 0.5 * (coords[0] + coords[-1])
    coords = coords.copy()
    coords[0] = [mid[0], mid[1] + te_gap / 2]              # TE-top  (leads onto upper surface)
    coords[-1] = [mid[0], mid[1] - te_gap / 2]             # TE-bottom (leads onto lower surface)
    return coords


def gen_mesh(airfoil_name="sd7037", Re=150000.0, out_path="sd7037.msh",
             farfield_radius=20.0, n_bl=20, bl_ratio=1.18, y_plus=0.6,
             size_min=0.003, n_surf=280, thickness=0.05, te_fan=False, te_gap=0.01, blunt_te=True):
    import gmsh
    import aerosandbox as asb

    coords = asb.Airfoil(airfoil_name).coordinates       # Selig, closed (c[0]==c[-1]==TE)
    y1 = y_plus * 6.0 * Re ** (-7.0 / 8.0)               # y+<1 first-cell height
    bl_thickness = min(0.05, y1 * (bl_ratio ** n_bl - 1) / (bl_ratio - 1))
    coords = _recluster(coords, n=n_surf)                # coords[0], coords[-1] == TE (1,0)

    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.option.setNumber("Mesh.MshFileVersion", 2.2)    # gmshToFoam wants v2 ASCII
    gmsh.model.add("airfoil")

    te = None
    if blunt_te:
        # flat blunt TE: TE-top / TE-bottom joined by a single coarse base panel. The BL runs
        # off the two surfaces only; the base is one transfinite segment (no interior nodes ->
        # no degenerate corner-cap cells). gmsh mesh optimisation cleans the two corner cells.
        coords = _blunt_te(coords, te_gap)
        pts = [gmsh.model.geo.addPoint(x, y, 0) for x, y in coords]
        spl = gmsh.model.geo.addSpline(pts)
        te = gmsh.model.geo.addLine(pts[-1], pts[0])
        af_curves = [spl, te]
    else:
        coords = coords[:-1]                             # sharp cusp TE (drop duplicate closing pt)
        pts = [gmsh.model.geo.addPoint(x, y, 0) for x, y in coords]
        spl = gmsh.model.geo.addSpline(pts + [pts[0]])
        af_curves = [spl]
    af_loop = gmsh.model.geo.addCurveLoop(af_curves)

    R = farfield_radius
    c = gmsh.model.geo.addPoint(0.5, 0, 0)
    f = [gmsh.model.geo.addPoint(0.5 + R * np.cos(t), R * np.sin(t), 0)
         for t in np.linspace(0, 2 * np.pi, 8, endpoint=False)]
    farc = [gmsh.model.geo.addCircleArc(f[i], c, f[(i + 1) % len(f)]) for i in range(len(f))]
    ff_loop = gmsh.model.geo.addCurveLoop(farc)
    surf = gmsh.model.geo.addPlaneSurface([ff_loop, af_loop])
    if te is not None:
        gmsh.model.geo.mesh.setTransfiniteCurve(te, 2)   # blunt-TE base = ONE segment (no interior nodes)
    gmsh.model.geo.synchronize()

    # streamwise sizing (fine at wall, coarse at far field)
    df = gmsh.model.mesh.field.add("Distance")
    gmsh.model.mesh.field.setNumbers(df, "CurvesList", af_curves)
    gmsh.model.mesh.field.setNumber(df, "Sampling", 400)
    tf = gmsh.model.mesh.field.add("Threshold")
    gmsh.model.mesh.field.setNumber(tf, "InField", df)
    gmsh.model.mesh.field.setNumber(tf, "SizeMin", size_min)
    gmsh.model.mesh.field.setNumber(tf, "SizeMax", R * 0.12)
    gmsh.model.mesh.field.setNumber(tf, "DistMin", 0.02)
    gmsh.model.mesh.field.setNumber(tf, "DistMax", R * 0.5)

    bl = gmsh.model.mesh.field.add("BoundaryLayer")
    gmsh.model.mesh.field.setNumbers(bl, "CurvesList", [spl])  # BL off the airfoil surface only,
    #                                                            not the short blunt-TE base line
    gmsh.model.mesh.field.setNumber(bl, "Size", y1)
    gmsh.model.mesh.field.setNumber(bl, "Ratio", bl_ratio)
    gmsh.model.mesh.field.setNumber(bl, "Thickness", bl_thickness)
    gmsh.model.mesh.field.setNumber(bl, "Quads", 1)          # quad BL -> low non-orthogonality
    if te_fan:
        gmsh.model.mesh.field.setNumbers(bl, "FanPointsList", [pts[0]])
    gmsh.model.mesh.field.setAsBoundaryLayer(bl)
    gmsh.model.mesh.field.setAsBackgroundMesh(tf)

    # extrude one cell thick in z; recombine -> hex/prism cells for OpenFOAM
    gmsh.option.setNumber("Mesh.Algorithm", 6)           # Frontal-Delaunay (robust w/ BL + constrained TE)
    gmsh.option.setNumber("Mesh.BoundaryLayerFanElements", 7)
    ext = gmsh.model.geo.extrude([(2, surf)], 0, 0, thickness,
                                 numElements=[1], recombine=True)
    gmsh.model.geo.synchronize()

    vol = [e[1] for e in ext if e[0] == 3]

    # classify the extruded side surfaces by bounding box: airfoil (small) vs farfield (big)
    af_side, ff_side = [], []
    for dim, tag in gmsh.model.getEntities(2):
        xmin, ymin, zmin, xmax, ymax, zmax = gmsh.model.getBoundingBox(dim, tag)
        is_side = (zmax - zmin) > 0.5 * thickness          # spans the extrusion in z
        if not is_side:
            continue                                        # front/back plane -> defaultFaces(empty)
        diag_xy = np.hypot(xmax - xmin, ymax - ymin)
        (af_side if diag_xy < 5.0 else ff_side).append(tag)

    gmsh.model.addPhysicalGroup(2, af_side, name="airfoil")
    gmsh.model.addPhysicalGroup(2, ff_side, name="farfield")
    gmsh.model.addPhysicalGroup(3, vol, name="fluid")

    gmsh.model.mesh.generate(3)
    gmsh.model.mesh.optimize("Netgen")                   # repair the two blunt-TE corner cells
    Path(out_path).parent.mkdir(parents=True, exist_ok=True)
    gmsh.write(out_path)
    n_nodes = len(gmsh.model.mesh.getNodes()[0])
    gmsh.finalize()
    return {"nodes": n_nodes, "y1": y1, "bl_thickness": bl_thickness,
            "airfoil_faces": len(af_side), "farfield_faces": len(ff_side), "path": out_path}


if __name__ == "__main__":
    af = sys.argv[1] if len(sys.argv) > 1 else "sd7037"
    Re = float(sys.argv[2]) if len(sys.argv) > 2 else 150000.0
    out = sys.argv[3] if len(sys.argv) > 3 else str(Path(__file__).parent / "sd7037.msh")
    info = gen_mesh(af, Re, out)
    print(f"mesh: {info['nodes']} nodes, y1={info['y1']:.2e}, BL={info['bl_thickness']:.3f}, "
          f"airfoil_side={info['airfoil_faces']} farfield_side={info['farfield_faces']} -> {info['path']}")
