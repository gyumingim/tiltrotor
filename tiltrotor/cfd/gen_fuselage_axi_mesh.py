"""Axisymmetric mesh of the Haack fuselage (body of revolution) for SU2 RANS.

The fuselage has a circular cross-section (W/H=1), so its drag is an AXISYMMETRIC
problem — 2-D cost, which we CAN mesh reliably (unlike the full 3-D aircraft). This
meshes the meridional half-plane (y = radius >= 0): the body profile r(x) is the
wall (with a boundary layer), y=0 is the symmetry axis, and a far box is the
freestream. SU2 runs it with AXISYMMETRIC=YES to get the real fuselage CD, which
anchors the whole-aircraft drag build-up (the piece the low-fi model fudges).

Usage: python cfd/gen_fuselage_axi_mesh.py <L_m> <R_m> <Re> <out.su2>
"""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))


def _profile(L: float, R: float, n: int = 160):
    from tiltrotor.solid import _fus_scale
    xs = np.linspace(0.0, 1.0, n)
    return [(xi * L, R * _fus_scale(xi)) for xi in xs]


def gen(L: float, R: float, Re: float, out_su2: str,
        n_bl: int = 30, bl_ratio: float = 1.2):
    import gmsh
    prof = _profile(L, R)
    r_base = prof[-1][1]
    y1 = 6.0 * (Re ** (-7.0 / 8.0)) * L                # first-cell height (y+~1), metres
    bl_th = min(0.15 * L, y1 * (bl_ratio ** n_bl - 1) / (bl_ratio - 1))
    up, down, rad = 2.0 * L, 4.0 * L, 3.0 * L          # domain pads

    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    gmsh.model.add("fus_axi")
    geo = gmsh.model.geo

    # --- bottom boundary: axis(fore) -> body profile -> base -> axis(aft) ---
    p_inlet_axis = geo.addPoint(-up, 0, 0)
    body_pts = [geo.addPoint(x, y, 0) for (x, y) in prof]   # nose (0,0) .. base (L, r_base)
    p_base_axis = geo.addPoint(L, 0, 0)
    p_outlet_axis = geo.addPoint(L + down, 0, 0)
    # far corners
    p_inlet_top = geo.addPoint(-up, rad, 0)
    p_outlet_top = geo.addPoint(L + down, rad, 0)

    l_axis_fore = geo.addLine(p_inlet_axis, body_pts[0])   # y=0, upstream of nose
    l_body = geo.addSpline(body_pts)                       # the fuselage wall
    l_base = geo.addLine(body_pts[-1], p_base_axis)        # blunt base (vertical)
    l_axis_aft = geo.addLine(p_base_axis, p_outlet_axis)   # y=0, downstream wake
    l_outlet = geo.addLine(p_outlet_axis, p_outlet_top)
    l_top = geo.addLine(p_outlet_top, p_inlet_top)
    l_inlet = geo.addLine(p_inlet_top, p_inlet_axis)

    loop = geo.addCurveLoop([l_axis_fore, l_body, l_base, l_axis_aft,
                             l_outlet, l_top, l_inlet])
    surf = geo.addPlaneSurface([loop])
    geo.synchronize()

    body_curves = [l_body, l_base]
    axis_curves = [l_axis_fore, l_axis_aft]
    far_curves = [l_outlet, l_top, l_inlet]

    df = gmsh.model.mesh.field.add("Distance")
    gmsh.model.mesh.field.setNumbers(df, "CurvesList", body_curves)
    gmsh.model.mesh.field.setNumber(df, "Sampling", 400)
    tf = gmsh.model.mesh.field.add("Threshold")
    gmsh.model.mesh.field.setNumber(tf, "InField", df)
    gmsh.model.mesh.field.setNumber(tf, "SizeMin", L / 200)
    gmsh.model.mesh.field.setNumber(tf, "SizeMax", rad / 6)
    gmsh.model.mesh.field.setNumber(tf, "DistMin", L / 40)
    gmsh.model.mesh.field.setNumber(tf, "DistMax", rad)
    gmsh.model.mesh.field.setAsBackgroundMesh(tf)

    bl = gmsh.model.mesh.field.add("BoundaryLayer")
    gmsh.model.mesh.field.setNumbers(bl, "CurvesList", body_curves)
    gmsh.model.mesh.field.setNumber(bl, "Size", y1)
    gmsh.model.mesh.field.setNumber(bl, "Ratio", bl_ratio)
    gmsh.model.mesh.field.setNumber(bl, "Thickness", bl_th)
    gmsh.model.mesh.field.setNumber(bl, "Quads", 1)
    gmsh.model.mesh.field.setNumber(bl, "FanPointsList", body_pts[-1])
    gmsh.model.mesh.field.setAsBoundaryLayer(bl)

    gmsh.model.addPhysicalGroup(1, body_curves, name="body")
    gmsh.model.addPhysicalGroup(1, axis_curves, name="axis")
    gmsh.model.addPhysicalGroup(1, far_curves, name="farfield")
    gmsh.model.addPhysicalGroup(2, [surf], name="fluid")

    gmsh.option.setNumber("Mesh.Algorithm", 5)
    gmsh.model.mesh.generate(2)
    Path(out_su2).parent.mkdir(parents=True, exist_ok=True)
    gmsh.write(out_su2)
    n_nodes = len(gmsh.model.mesh.getNodes()[0])
    gmsh.finalize()
    return {"nodes": n_nodes, "y1": y1, "r_base": r_base, "path": out_su2}


if __name__ == "__main__":
    L = float(sys.argv[1]) if len(sys.argv) > 1 else 0.615
    R = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0455
    Re = float(sys.argv[3]) if len(sys.argv) > 3 else 8.0e5
    out = sys.argv[4] if len(sys.argv) > 4 else "cfd/su2_cases/fuselage_axi/mesh.su2"
    info = gen(L, R, Re, out)
    print(f"axi mesh: {info['nodes']} nodes, y1={info['y1']:.2e} m, base r={info['r_base']:.4f} m -> {info['path']}")
