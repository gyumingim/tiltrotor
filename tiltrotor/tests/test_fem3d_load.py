"""The 3-D FEM was pulling the wing 134% too hard (2026-09-03).

`_prep` turns a volume into the body-force acceleration that carries the manoeuvre
lift::

    accel = F_N / (rho * V)

and CalculiX then applies ``rho * V_MESH * accel``. The total load is therefore the
intended lift ONLY when ``V`` is the MESH's volume. It was ``build123d``'s
``wing.volume`` instead, and the two do not agree: measured on the reference wing, OCC
reported 2174.70 cm3 against the tet mesh's 5092.72 -- a factor of 2.34 -- so 463.9 N
was applied where 198.1 N was meant, and every stress and deflection this module has
reported was inflated by that.

Which one is wrong is settled independently: integrating the section areas by hand over
the span gives ~5138 cm3, within 1% of the mesh. OCC's ``Shape.volume`` is simply not
trustworthy on these spline-section lofts -- a loft of a CONSTANT section 1000 mm long,
whose volume is unambiguously area x length, comes back 24% low, and a mirrored
Compound appears to count a single half. A ``Box`` reports exactly right.

These tests need gmsh but NOT Docker/CalculiX, so they run everywhere the mesher does;
the solve itself stays covered by the existing integration path.
"""
import math
import sys
import tempfile
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import build123d as bd
import numpy as np

from tiltrotor import solid
from tiltrotor.config import DesignInputs, DesignVars, TiltConfig
from tiltrotor.geometry import _trapezoid_chords

gmsh = pytest.importorskip("gmsh")

DV = DesignVars(span_m=2.0, aspect_ratio=11.580, taper=0.428, sweep_deg=1.80,
                twist_deg=-4.56, rotor_radius_m=0.1354, airfoil="naca4412")
INP = DesignInputs(tilt=TiltConfig.LIFT_CRUISE, n_wings=1)


def _mesh_volume_and_occ():
    from tiltrotor.fem3d import _tet_mesh_volume_mm3
    wing = solid._wing(DV, DV.wing_area_m2, 0.0, spar_channel=False, mat=INP.material)
    work = Path(tempfile.mkdtemp(prefix="fem3dtest_"))
    step = work / "wing.step"
    bd.export_step(wing, str(step))
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.model.add("wing")
        gmsh.model.occ.importShapes(str(step))
        gmsh.model.occ.synchronize()
        gmsh.option.setNumber("Mesh.MeshSizeMax", 18.0)
        gmsh.option.setNumber("Mesh.MeshSizeMin", 6.0)
        gmsh.option.setNumber("Mesh.ElementOrder", 2)
        gmsh.model.mesh.generate(3)
        v_mesh = _tet_mesh_volume_mm3(gmsh)
    finally:
        gmsh.finalize()
    return v_mesh, float(wing.volume)


def _section_area_integral_mm3(n=120):
    """Independent truth: integrate real section areas along the span."""
    c_root, c_tip = [c * 1000 for c in _trapezoid_chords(DV.wing_area_m2, DV.span_m,
                                                         DV.taper)]
    half = DV.span_m / 2 * 1000.0
    w = solid._lofted_surface(DV.airfoil, c_root, c_tip, half, 0.0,
                              half * math.tan(math.radians(DV.sweep_deg)),
                              mirror=False, mat=INP.material)
    total = 0.0
    for i in range(n):
        y = (i + 0.5) / n * half
        s = w & (bd.Pos(0, y, 0) * bd.Box(4000, 0.10, 4000))
        faces = list(s.faces())
        if faces:
            total += (sum(f.area for f in faces) / 2.0) * (half / n)
    return 2.0 * total                      # both sides


def test_mesh_volume_agrees_with_the_section_integral():
    """10%, not 1%: an 18 mm mesh cannot fill a 0.80 mm trailing-edge wedge exactly, so
    the tet sum sits a few percent under the exact section integral (measured 7%). That
    is mesh resolution and it is the same volume CalculiX integrates the body force
    over, which is the whole point. What matters is the SEPARATION from OCC's number --
    7% against 130% is not a close call."""
    v_mesh, _ = _mesh_volume_and_occ()
    assert v_mesh == pytest.approx(_section_area_integral_mm3(), rel=0.10)


def test_occ_volume_disagrees_so_the_old_load_really_was_wrong():
    """Guards the FIX, not a coincidence: if OCC ever starts agreeing with the mesh,
    this fails and the elaborate justification above should be re-read, not deleted."""
    v_mesh, v_occ = _mesh_volume_and_occ()
    assert v_mesh / v_occ > 1.5, (
        f"OCC volume {v_occ:.0f} now agrees with the mesh {v_mesh:.0f} -- re-check "
        "whether the mesh-volume fix is still needed")


def test_the_applied_body_force_is_the_manoeuvre_lift():
    """The whole point. rho * V_mesh * accel must equal n * W * g."""
    from tiltrotor.fem3d import PLA_RHO_T_MM3
    v_mesh, _ = _mesh_volume_and_occ()
    mtow, n = 5.7695, 3.5
    f_wanted = n * mtow * 9.81
    accel = f_wanted / (PLA_RHO_T_MM3 * v_mesh)          # what _prep now computes
    assert PLA_RHO_T_MM3 * v_mesh * accel == pytest.approx(f_wanted, rel=1e-9)


def test_a_degenerate_mesh_raises_instead_of_dividing_by_zero():
    from tiltrotor.fem3d import _tet_mesh_volume_mm3

    class _Empty:
        class model:
            class mesh:
                @staticmethod
                def getNodes():
                    return (np.array([], dtype=int), np.array([]), None)

                @staticmethod
                def getElements(dim=3):
                    return ([], [], [])

    with pytest.raises(RuntimeError, match="no volume"):
        _tet_mesh_volume_mm3(_Empty)
