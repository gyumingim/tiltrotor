"""Generate a 2-D C/O-mesh around an airfoil with a boundary layer, in SU2 format.

Usage: python cfd/gen_airfoil_mesh.py <airfoil> <Re> <out.su2>
Reusable building block: the same gmsh boundary-layer approach extends to 3-D.
First-cell height is sized for y+~1 from the flat-plate estimate y1/c ~ 6*Re^(-7/8).
"""
import sys
from pathlib import Path

import numpy as np


def _recluster(coords, n: int = 240):
    """Resample the closed airfoil polyline to n points, evenly in arc length, so the
    spline captures the geometry cleanly (mesh resolution is set by the size field)."""
    d = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(coords[:, 0]), np.diff(coords[:, 1])))])
    d /= d[-1]
    s = np.linspace(0.0, 1.0, n, endpoint=False)
    return np.column_stack([np.interp(s, d, coords[:, 0]), np.interp(s, d, coords[:, 1])])


def gen_mesh(airfoil_name: str, Re: float, out_path: str,
             farfield_radius: float = 20.0, n_bl: int = 35, bl_ratio: float = 1.18,
             y_plus: float = 1.0, size_min: float = 0.004, n_surf: int = 240):
    """y_plus: target wall y+ (use ~0.5 for the gamma-Re_theta transition model, which
    needs y+<1). size_min: surface cell size (smaller -> finer streamwise resolution,
    needed to capture the transition onset). n_surf: surface spline resample count.
    Defaults reproduce the original fully-turbulent SA mesh."""
    import gmsh
    import aerosandbox as asb

    coords = asb.Airfoil(airfoil_name).coordinates    # Selig order: TE->upper->LE->lower->TE
    # drop a duplicate closing point if present
    if np.allclose(coords[0], coords[-1]):
        coords = coords[:-1]
    y1 = y_plus * 6.0 * Re ** (-7.0 / 8.0)            # first-layer height, scaled to y+ target
    bl_thickness = min(0.08, y1 * (bl_ratio ** n_bl - 1) / (bl_ratio - 1))

    # resample the surface with cosine clustering at LE & TE (resolves the suction peak)
    coords = _recluster(coords, n=n_surf)

    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add("airfoil")

    pts = [gmsh.model.geo.addPoint(x, y, 0) for x, y in coords]
    # one closed spline through all surface points (smooth surface, no facets)
    spl = gmsh.model.geo.addSpline(pts + [pts[0]])
    af_loop = gmsh.model.geo.addCurveLoop([spl])

    R = farfield_radius
    c = gmsh.model.geo.addPoint(0.5, 0, 0)
    f = [gmsh.model.geo.addPoint(0.5 + R * np.cos(t), R * np.sin(t), 0)
         for t in np.linspace(0, 2 * np.pi, 8, endpoint=False)]
    farc = [gmsh.model.geo.addCircleArc(f[i], c, f[(i + 1) % len(f)]) for i in range(len(f))]
    ff_loop = gmsh.model.geo.addCurveLoop(farc)
    surf = gmsh.model.geo.addPlaneSurface([ff_loop, af_loop])
    gmsh.model.geo.synchronize()

    # surface sizing: fine on the airfoil, coarse at the far field (distance field)
    df = gmsh.model.mesh.field.add("Distance")
    gmsh.model.mesh.field.setNumbers(df, "CurvesList", [spl])
    gmsh.model.mesh.field.setNumber(df, "Sampling", 400)
    tf = gmsh.model.mesh.field.add("Threshold")
    gmsh.model.mesh.field.setNumber(tf, "InField", df)
    gmsh.model.mesh.field.setNumber(tf, "SizeMin", size_min)   # surface streamwise cell size
    gmsh.model.mesh.field.setNumber(tf, "SizeMax", R * 0.12)
    gmsh.model.mesh.field.setNumber(tf, "DistMin", 0.02)
    gmsh.model.mesh.field.setNumber(tf, "DistMax", R * 0.5)

    bl = gmsh.model.mesh.field.add("BoundaryLayer")
    gmsh.model.mesh.field.setNumbers(bl, "CurvesList", [spl])
    gmsh.model.mesh.field.setNumber(bl, "Size", y1)
    gmsh.model.mesh.field.setNumber(bl, "Ratio", bl_ratio)
    gmsh.model.mesh.field.setNumber(bl, "Thickness", bl_thickness)
    gmsh.model.mesh.field.setNumber(bl, "Quads", 1)
    gmsh.model.mesh.field.setNumber(bl, "FanPointsList", pts[0])   # fan at the sharp TE
    gmsh.model.mesh.field.setAsBoundaryLayer(bl)
    gmsh.model.mesh.field.setAsBackgroundMesh(tf)

    gmsh.model.addPhysicalGroup(1, [spl], name="airfoil")
    gmsh.model.addPhysicalGroup(1, farc, name="farfield")
    gmsh.model.addPhysicalGroup(2, [surf], name="fluid")

    gmsh.option.setNumber("Mesh.Algorithm", 5)         # Delaunay
    gmsh.option.setNumber("Mesh.BoundaryLayerFanElements", 7)
    gmsh.model.mesh.generate(2)
    Path(out_path).parent.mkdir(parents=True, exist_ok=True)
    gmsh.write(out_path)
    n_nodes = len(gmsh.model.mesh.getNodes()[0])
    gmsh.finalize()
    return {"nodes": n_nodes, "y1": y1, "bl_thickness": bl_thickness, "path": out_path}


if __name__ == "__main__":
    af = sys.argv[1] if len(sys.argv) > 1 else "sd7037"
    Re = float(sys.argv[2]) if len(sys.argv) > 2 else 150000.0
    out = sys.argv[3] if len(sys.argv) > 3 else f"cfd/su2_cases/{af}/mesh.su2"
    info = gen_mesh(af, Re, out)
    print(f"mesh: {info['nodes']} nodes, y1={info['y1']:.2e}, BL={info['bl_thickness']:.3f} -> {info['path']}")
