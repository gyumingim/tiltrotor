# -*- coding: utf-8 -*-
"""
Headless FEA pipeline for the EV frame spine (8080 aluminum extrusion),
run by FreeCAD 1.1.x + CalculiX, validated against Euler-Bernoulli beam theory.

Run from repo root:
    & "C:\\Users\\a3162\\AppData\\Local\\Programs\\FreeCAD 1.1\\bin\\freecadcmd.exe" car/src/ev/fea_frame.py

What it does
------------
Models a simply-supported SOLID aluminum box beam (80x80 mm section, L=2100 mm)
carrying the vehicle weight as a uniform pressure on the top face, solves it with
CalculiX, then compares the FEA max von Mises stress and max vertical deflection
against the closed-form simply-supported UDL solution for the SAME solid section.

Simplifications / notes
-----------------------
* The real 8080 T-slot extrusion is modeled here as a SOLID 80x80 box. The T-slots
  are intentionally omitted -- they make tet meshing pathological and add little to
  a pipeline-validation exercise.
* Because of that, this validation uses I = 80^4/12 = 3.413e6 mm^4 (solid section).
  The REAL T-slot 8080 has I ~= 1.54e6 mm^4 (~45% of solid), so the real spine
  deflects ~2.2x more than the numbers below. The hand-calc uses the real I; this
  script's job is to prove the FEM pipeline is trustworthy, not to re-derive the spec.
* Unit system: mm - N - tonne (CalculiX consistent units) => stress in MPa (N/mm^2).

ASCII-only prints (console is cp949).
"""

import os
import sys

import FreeCAD as App
import Part  # noqa: F401  (needed so Part::Box is registered)
import ObjectsFem
from femmesh.gmshtools import GmshTools
from femtools.ccxtools import FemToolsCcx


# ----------------------------------------------------------------------------
# Single-source-of-truth reader (must come before the constants below)
# ----------------------------------------------------------------------------
# This file runs under freecadcmd's OWN Python, which has no build123d/numpy,
# so `from ev.frame3d import AL_YIELD` cannot work here. const_value() parses
# ONE module with ast and evaluates it statically -- no import, no execution.
# It RAISES when the source of truth is missing; it must never fall back to a
# literal, because a silent fallback is exactly how `MASS_KG = 337.0` survived
# a design-mass change for a week (see car/PDG.md gate G3).
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from ev.pdg.scan import const_value          # noqa: E402  (stdlib-only, no import of ev)


# ----------------------------------------------------------------------------
# Problem definition
# ----------------------------------------------------------------------------
L   = 2100.0      # beam length / wheelbase [mm]
B   = 80.0        # section width  [mm]
H   = 80.0        # section height [mm]

E_MPa   = 69000.0     # Young's modulus 6063-T5 [MPa = N/mm^2]
NU      = 0.33        # Poisson ratio
RHO_SI  = 2700.0      # density [kg/m^3]  (static solve => does not affect result)

# --- allowable: SINGLE SOURCE OF TRUTH (frame3d.AL_YIELD), was `YIELD = 145.0`
# 145 MPa is the MatWeb/Gabrian *typical* yield of 6063-T5. A typical value is
# not a design allowable: no mill certifies it and half the population is below
# it. The specified MINIMUM is 110 MPa, and two independent standards agree --
#   KS D 6759   A6063-T5, t <= 12 mm : yield >= 110 N/mm^2
#   ASTM B221   6063-T5, up thru 0.500 in : 16.0 ksi = 110.3 MPa
# Our profile walls are ~5.6 mm, inside both brackets. Reporting margins against
# 145 inflated every frame FoS by 145/110 = 1.32 in the OPTIMISTIC direction on
# the primary occupant-carrying structure. Evidence + citation grades:
#   car/research/04-al-yield-single-source.md
#   car/PDG.md gate G2 (the graph check that caught the split)
YIELD = const_value("frame3d", "AL_YIELD")   # [MPa] 6063-T5 specified minimum

# --- design mass: SINGLE SOURCE OF TRUTH, not a local re-declaration ---------
# This was hardcoded `MASS_KG = 337.0` -- the aluminium/steel-era total mass.
# The constitution moved to 150 kg (incl. occupant) on 2026-07-31 (commit
# 4abf65a, all-PLA/TPU rebuild + traction cap), and this file kept solving a
# 337 kg car for a week. Nothing flagged it because a plain text grep for
# "337" is drowned in false positives -- see car/PDG.md gate G3, which scopes
# the search to module-level constants and finds exactly the two real sites.
MASS_KG = const_value("driveline_pla", "M_TOTAL_KG")   # [kg] incl. occupant
G       = const_value("driveline_pla", "G_ACC")        # gravity [m/s^2]
DYN     = const_value("suspension3d", "DYN")           # bump dynamic factor
W_TOTAL = MASS_KG * G * DYN            # total load [N]
w_line  = W_TOTAL / L                  # equivalent UDL [N/mm]
PRESS   = W_TOTAL / (L * B)            # pressure on top face [MPa]

MESH_CLMAX = 20.0     # gmsh characteristic length max [mm] (~4 elem through 80 mm)

OUT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__),
                                       "..", "..", "outputs", "fea"))


def find_edge(box, x_target, z_target=0.0, tol=1e-3):
    """Return the sub-element name (e.g. 'Edge8') of the bottom edge whose both
    vertices sit at x==x_target and z==z_target (a support line along Y)."""
    for i, e in enumerate(box.Shape.Edges):
        vs = e.Vertexes
        if all(abs(v.X - x_target) < tol for v in vs) and \
           all(abs(v.Z - z_target) < tol for v in vs):
            return "Edge%d" % (i + 1)
    raise RuntimeError("support edge at x=%.1f not found" % x_target)


def find_top_face(box, z_target, tol=1e-3):
    """Return the sub-element name of the top face (all vertices at z==z_target)."""
    for i, f in enumerate(box.Shape.Faces):
        if all(abs(v.Z - z_target) < tol for v in f.Vertexes):
            return "Face%d" % (i + 1)
    raise RuntimeError("top face at z=%.1f not found" % z_target)


def main():
    if not os.path.isdir(OUT_DIR):
        os.makedirs(OUT_DIR)

    doc = App.newDocument("beam_fea")

    # --- geometry: solid box, length along X, vertical along Z ---------------
    box = doc.addObject("Part::Box", "Beam")
    box.Length = L   # X
    box.Width  = B   # Y
    box.Height = H   # Z
    doc.recompute()

    e_x0 = find_edge(box, 0.0)     # support line at x=0   (bottom)
    e_xL = find_edge(box, L)       # support line at x=L   (bottom)
    f_top = find_top_face(box, H)  # loaded top face

    # --- analysis + solver ---------------------------------------------------
    analysis = ObjectsFem.makeAnalysis(doc, "Analysis")
    solver = ObjectsFem.makeSolverCalculiXCcxTools(doc, "CalculiX")
    solver.AnalysisType = "static"
    solver.GeometricalNonlinearity = "linear"
    solver.MatrixSolverType = "default"
    solver.ThermoMechSteadyState = False
    analysis.addObject(solver)

    # --- material ------------------------------------------------------------
    mat = ObjectsFem.makeMaterialSolid(doc, "Aluminum6063")
    m = mat.Material
    m["Name"] = "Aluminum-6063-T5"
    m["YoungsModulus"] = "%f MPa" % E_MPa
    m["PoissonRatio"] = "%f" % NU
    m["Density"] = "%f kg/m^3" % RHO_SI
    mat.Material = m
    analysis.addObject(mat)

    # --- boundary conditions: simply supported -------------------------------
    # Pin at x=0 : fix Ux, Uy, Uz on the bottom support line.
    pin = ObjectsFem.makeConstraintDisplacement(doc, "Pin_x0")
    pin.References = [(box, e_x0)]
    pin.xFree = False; pin.xDisplacement = 0.0
    pin.yFree = False; pin.yDisplacement = 0.0
    pin.zFree = False; pin.zDisplacement = 0.0
    analysis.addObject(pin)

    # Roller at x=L : fix Uz (vertical) and Uy (lateral), leave Ux free.
    roller = ObjectsFem.makeConstraintDisplacement(doc, "Roller_xL")
    roller.References = [(box, e_xL)]
    roller.xFree = True
    roller.yFree = False; roller.yDisplacement = 0.0
    roller.zFree = False; roller.zDisplacement = 0.0
    analysis.addObject(roller)

    # --- load: uniform pressure (downward) on the top face -------------------
    pres = ObjectsFem.makeConstraintPressure(doc, "TopPressure")
    pres.References = [(box, f_top)]
    pres.Pressure = "%f MPa" % PRESS
    pres.Reversed = False   # positive pressure pushes INTO the solid => downward
    analysis.addObject(pres)

    # --- mesh ----------------------------------------------------------------
    femmesh = ObjectsFem.makeMeshGmsh(doc, "Mesh")
    femmesh.Shape = box
    femmesh.CharacteristicLengthMax = MESH_CLMAX
    femmesh.ElementOrder = "2nd"   # quadratic tets for bending accuracy
    analysis.addObject(femmesh)
    doc.recompute()

    gm = GmshTools(femmesh)
    err = gm.create_mesh()
    if err:
        print("GMSH message:", err)
    n_nodes = femmesh.FemMesh.NodeCount
    n_vol = femmesh.FemMesh.VolumeCount
    print("Mesh: %d nodes, %d volume elements (CLmax=%.1f mm)"
          % (n_nodes, n_vol, MESH_CLMAX))
    if n_vol == 0:
        print("FATAL: mesh has zero volume elements")
        return 2

    doc.recompute()

    # --- solve with CalculiX -------------------------------------------------
    fea = FemToolsCcx(analysis, solver)
    fea.update_objects()
    fea.setup_working_dir(OUT_DIR)
    fea.setup_ccx()
    msg = fea.check_prerequisites()
    if msg:
        print("Prerequisite problem:", msg)
        return 3
    fea.purge_results()
    fea.write_inp_file()
    fea.ccx_run()
    fea.load_results()

    # --- extract results -----------------------------------------------------
    result = None
    for obj in doc.Objects:
        if obj.isDerivedFrom("Fem::FemResultObject"):
            result = obj
            break
    if result is None:
        print("FATAL: no result object produced (CalculiX may have failed)")
        return 4

    def _get(obj, names):
        for nm in names:
            if hasattr(obj, nm):
                val = getattr(obj, nm)
                if val is not None and len(val) > 0:
                    return list(val)
        raise AttributeError("none of %s on result (have: %s)"
                             % (names, obj.PropertiesList))

    vm = _get(result, ["vonMises", "NodeStressVonMises", "StressValues"])
    disp = _get(result, ["DisplacementLengths"])
    if not vm or not disp:
        print("FATAL: result object empty")
        return 5

    fea_stress = max(vm)
    fea_disp = max(disp)

    # --- analytical Euler-Bernoulli (solid 80x80, simply supported, UDL) -----
    I = B * H ** 3 / 12.0          # 3.413e6 mm^4
    Z = I / (H / 2.0)              # section modulus
    M = w_line * L ** 2 / 8.0      # max midspan moment
    an_stress = M / Z
    an_disp = 5.0 * w_line * L ** 4 / (384.0 * E_MPa * I)

    err_stress = (fea_stress - an_stress) / an_stress * 100.0
    err_disp = (fea_disp - an_disp) / an_disp * 100.0

    pass_stress = abs(err_stress) <= 15.0
    pass_disp = abs(err_disp) <= 15.0
    overall = "PASS" if (pass_stress and pass_disp) else "FAIL"

    # --- report --------------------------------------------------------------
    line = "=" * 68
    print("")
    print(line)
    print("  HEADLESS FEA PIPELINE  --  FreeCAD 1.1 + CalculiX")
    print("  Simply-supported SOLID 80x80 mm aluminum beam, L=%.0f mm" % L)
    print(line)
    print("  Load model")
    print("    total load W      = %.0f N  (%.0f kg x %.2f x %.1f dyn)"
          % (W_TOTAL, MASS_KG, G, DYN))
    print("    UDL w             = %.4f N/mm" % w_line)
    print("    top-face pressure = %.5f MPa" % PRESS)
    print("  Section (solid)")
    print("    I = %.4e mm^4   Z = %.4e mm^3" % (I, Z))
    print(line)
    print("  Quantity            |     FEA    |  Analytical |  error")
    print("  --------------------+------------+-------------+---------")
    print("  max von Mises [MPa] | %9.4f  | %10.4f  | %+6.1f%%"
          % (fea_stress, an_stress, err_stress))
    print("  max deflection [mm] | %9.4f  | %10.4f  | %+6.1f%%"
          % (fea_disp, an_disp, err_disp))
    print(line)
    print("  stress check (<=15%%): %s   deflection check (<=15%%): %s"
          % ("PASS" if pass_stress else "FAIL",
             "PASS" if pass_disp else "FAIL"))
    print("  OVERALL VALIDATION : %s" % overall)
    print(line)
    fos = YIELD / fea_stress
    print("  Yield margin: sigma_vm %.1f MPa vs yield %.0f MPa  (FoS = %.1f)  %s"
          % (fea_stress, YIELD, fos, "OK" if fos >= 2.0 else "*** BELOW 2.0 ***"))
    print("  Allowable source: frame3d.AL_YIELD (single source of truth, read")
    print("    with pdg.scan.const_value -- no literal here). %.0f MPa is the" % YIELD)
    print("    SPECIFIED MINIMUM yield of 6063-T5 (KS D 6759 t<=12mm; ASTM B221")
    print("    up thru 0.500in = 16.0 ksi), NOT the 145 MPa typical value this")
    print("    script used until 2026-08-07 -- see car/research/04-al-yield-*.md")
    print("  NOTE: solid-section model. Real T-slot 8080 I ~= 1.54e6 mm^4")
    print("        (~45%% of solid) => real spine deflects ~2.2x these values.")
    print(line)

    return 0 if overall == "PASS" else 1


# NOTE: freecadcmd does NOT set __name__ == "__main__", so run unconditionally.
# Route output through App.Console so it reliably reaches the terminal.
_orig_print = print


def print(*args, **kwargs):  # noqa: A001
    App.Console.PrintMessage(" ".join(str(a) for a in args) + "\n")


def _run():
    rc = 1
    try:
        rc = main()
    except Exception as exc:  # noqa: BLE001
        import traceback
        App.Console.PrintError(traceback.format_exc() + "\n")
        App.Console.PrintError("ERROR: %s\n" % exc)
        rc = 10
    return rc


_rc = _run()
App.Console.PrintMessage("FEA_EXIT_CODE=%d\n" % _rc)
sys.exit(_rc)
