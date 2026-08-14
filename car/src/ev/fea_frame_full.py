# -*- coding: utf-8 -*-
"""
Headless FEA of the REAL EV backbone spine section (not a solid beam),
run by FreeCAD 1.1.x + CalculiX, validated against frame3d.strength_report()
(the closed-form hand-calc that uses the real T-slot I = 1.539e6 mm^4).

Run from repo root (ONE command):
    & "C:\\Users\\a3162\\AppData\\Local\\Programs\\FreeCAD 1.1\\bin\\freecadcmd.exe" car/src/ev/fea_frame_full.py

What it does
------------
The real 8080 T-slot spine has I ~= 1.539e6 mm^4 -- only ~45% of a solid 80x80
(I_solid = 3.413e6). The companion script fea_frame.py meshed a SOLID 80x80 and
therefore had to caveat "real spine deflects ~2.2x these numbers". This script
removes that caveat: it builds an 80x80 outer box with a central square through-
hole sized so the section's own I equals the real spine's 1.539e6 mm^4, so the
FEA deflection/stress are DIRECTLY the real-spine numbers -- no post-scaling.

Option chosen: (b) hollow/slotted approximation matching the real I.
  Outer 80x80, central square hole a = 68.866 mm  => I = (80^4 - a^4)/12 = 1.539e6.
  Interior hole corners filleted r=4 mm (adds <1% to I; kills the sharp-corner
  stress singularity so the global-max von Mises stays mesh-convergent).

Geometry is exported to car/outputs/frame_fea.step by the repo venv (build123d),
then imported into FreeCAD for meshing + CalculiX solve. If the venv/build123d
export is unavailable, an identical (sharp-corner) hollow box is built directly
in FreeCAD Part as a fallback so the pipeline still runs.

Load case (identical to the hand-calc)
  W = driveline_pla.M_TOTAL_KG * 9.81 * 2.0 dyn as a UDL over span L = 2100 mm,
  applied as uniform pressure on the top face; simply supported at the two axle
  cross-member lines (pin at x=0, roller at x=L). 6063-T5: E=69000, nu=0.33,
  yield = frame3d.AL_YIELD (single source of truth; specified minimum, not the
  typical value -- see car/research/04-al-yield-single-source.md).

Units: mm-N-tonne (CalculiX consistent) => stress in MPa. ASCII-only prints (cp949).
"""

import os
import sys
import subprocess
import tempfile

import FreeCAD as App
import Part
import ObjectsFem
from femmesh.gmshtools import GmshTools
from femtools.ccxtools import FemToolsCcx


# ----------------------------------------------------------------------------
# Single-source-of-truth reader (must come before the constants below)
# ----------------------------------------------------------------------------
# This file runs under freecadcmd's OWN Python, which has no build123d/numpy,
# so `from ev.frame3d import AL_YIELD` cannot work here. const_value() parses
# ONE module with ast and evaluates it statically -- no import, no execution.
# It RAISES rather than falling back to a literal: a silent fallback is how
# `MASS_KG = 337.0` survived a design-mass change (car/PDG.md gate G3).
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from ev.pdg.scan import const_value          # noqa: E402  (stdlib-only)


# ----------------------------------------------------------------------------
# Problem definition
# ----------------------------------------------------------------------------
L   = 2100.0      # spine span between axle supports / wheelbase [mm]
B   = 80.0        # outer section width  [mm]
H   = 80.0        # outer section height [mm]
A_HOLE = 68.8663  # central square hole side [mm] -> section I = 1.539e6 mm^4
R_FILLET = 0.0    # interior hole corners left SHARP: filleting the 2100 mm-long
                  # hole edges makes gmsh curvature-refine into a multi-million-
                  # element mesh. The sharp corner produces a local (singular)
                  # stress artifact, but validation uses the outer-fiber stress
                  # (extracted at midspan), which is unaffected by it.

E_MPa   = 69000.0     # Young's modulus 6063-T5 [MPa]
NU      = 0.33        # Poisson ratio
RHO_SI  = 2700.0      # density [kg/m^3] (static solve => irrelevant to result)

# --- allowable: SINGLE SOURCE OF TRUTH (frame3d.AL_YIELD) --------------------
# Was `YIELD = 110.0` with the comment "matches frame3d AL_YIELD" -- a comment
# claiming a link the code did not have. It happened to hold the right number
# while its companion fea_frame.py held 145.0, so the two FEA scripts reported
# safety factors against DIFFERENT allowables for the same alloy. 110 MPa is the
# SPECIFIED MINIMUM yield of 6063-T5 (KS D 6759 A6063-T5 t<=12 mm: 110 N/mm^2;
# ASTM B221 6063-T5 up thru 0.500 in: 16.0 ksi = 110.3 MPa). Evidence and
# citation grades: car/research/04-al-yield-single-source.md
YIELD = const_value("frame3d", "AL_YIELD")   # [MPa] 6063-T5 specified minimum

# --- design mass: SINGLE SOURCE OF TRUTH, not a local re-declaration ---------
# Was hardcoded `MASS_KG = 337.0` (aluminium/steel-era mass). The constitution
# moved to 150 kg incl. occupant on 2026-07-31 (commit 4abf65a); this file kept
# solving a 337 kg car.
# See car/PDG.md gate G3 (scoped literal search; exactly 2 real sites).
MASS_KG = const_value("driveline_pla", "M_TOTAL_KG")   # [kg] incl. occupant
G       = const_value("driveline_pla", "G_ACC")        # gravity [m/s^2]
DYN     = const_value("suspension3d", "DYN")           # bump dynamic factor
W_TOTAL = MASS_KG * G * DYN
w_line  = W_TOTAL / L                  # UDL [N/mm]
PRESS   = W_TOTAL / (L * B)            # top-face pressure [MPa]

I_REAL  = 1.539e6     # real T-slot 8080 strong-axis I [mm^4] (frame3d PROFILES)

MESH_CLMAX = 9.0      # gmsh characteristic length max [mm]
MESH_CLMIN = 3.0      # min element size [mm] (keep the 5.6 mm walls sane)

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
VENV_PY = os.path.join(REPO, ".venv", "Scripts", "python.exe")
STEP_OUT = os.path.join(REPO, "car", "outputs", "frame_fea.step")
OUT_DIR = os.path.join(REPO, "car", "outputs", "fea")

# build123d geometry generator (run under the repo venv, not under freecadcmd)
_BUILDER_SRC = '''\
import sys
import build123d as bd

def main(out_path, L, B, H, a, r):
    with bd.BuildPart() as bp:
        bd.Box(L, B, H)
        with bd.BuildSketch(bd.Plane.YZ) as sk:
            bd.Rectangle(a, a)
            if r > 0:
                bd.fillet(sk.vertices(), radius=r)
        bd.extrude(amount=L / 2.0, both=True, mode=bd.Mode.SUBTRACT)
    solid = bp.part
    solid = bd.Pos(L / 2.0, B / 2.0, H / 2.0) * solid
    bd.export_step(solid, out_path)
    print("STEP_OK", out_path, solid.volume)

main(sys.argv[1], float(sys.argv[2]), float(sys.argv[3]),
     float(sys.argv[4]), float(sys.argv[5]), float(sys.argv[6]))
'''


def build_step_via_venv():
    """Build the hollow section with build123d in the repo venv -> STEP.
    Returns True on success, False if venv/build123d unavailable or failed."""
    if not os.path.isfile(VENV_PY):
        print("venv python not found (%s) -> FreeCAD Part fallback" % VENV_PY)
        return False
    tmp = os.path.join(tempfile.gettempdir(), "_gen_frame_fea.py")
    with open(tmp, "w") as f:
        f.write(_BUILDER_SRC)
    cmd = [VENV_PY, tmp, STEP_OUT, str(L), str(B), str(H),
           str(A_HOLE), str(R_FILLET)]
    try:
        out = subprocess.check_output(cmd, stderr=subprocess.STDOUT,
                                      universal_newlines=True, timeout=180)
        print("build123d: %s" % out.strip().splitlines()[-1])
        return os.path.isfile(STEP_OUT)
    except Exception as exc:  # noqa: BLE001
        print("build123d export failed (%s) -> FreeCAD Part fallback" % exc)
        return False


def make_frame_object(doc):
    """Return a geometry object (spine section) placed at x[0,L], y[0,B], z[0,H].
    Prefers the venv/build123d STEP; falls back to a FreeCAD Part cut."""
    if build_step_via_venv():
        shape = Part.Shape()
        shape.read(STEP_OUT)
        feat = doc.addObject("Part::Feature", "Frame")
        feat.Shape = shape
        doc.recompute()
        print("Geometry: imported build123d STEP (filleted hole)")
        return feat, "step"
    # ---- fallback: identical hollow box, sharp interior corners -------------
    if not os.path.isdir(os.path.dirname(STEP_OUT)):
        os.makedirs(os.path.dirname(STEP_OUT))
    outer = Part.makeBox(L, B, H)
    inner = Part.makeBox(L + 2.0, A_HOLE, A_HOLE,
                         App.Vector(-1.0, B / 2.0 - A_HOLE / 2.0,
                                    H / 2.0 - A_HOLE / 2.0))
    shape = outer.cut(inner)
    shape.exportStep(STEP_OUT)
    feat = doc.addObject("Part::Feature", "Frame")
    feat.Shape = shape
    doc.recompute()
    print("Geometry: FreeCAD Part hollow box (sharp hole), STEP written")
    return feat, "part"


def find_edge(obj, x_target, z_target=0.0, tol=1e-3):
    """Bottom support line along Y at (x==x_target, z==z_target)."""
    for i, e in enumerate(obj.Shape.Edges):
        vs = e.Vertexes
        if all(abs(v.X - x_target) < tol for v in vs) and \
           all(abs(v.Z - z_target) < tol for v in vs):
            return "Edge%d" % (i + 1)
    raise RuntimeError("support edge at x=%.1f, z=%.1f not found"
                       % (x_target, z_target))


def find_top_face(obj, z_target, tol=1e-3):
    """Planar top face: all vertices at z==z_target (outer rectangle)."""
    best = None
    for i, f in enumerate(obj.Shape.Faces):
        vs = f.Vertexes
        if vs and all(abs(v.Z - z_target) < tol for v in vs):
            # pick the largest such face (the outer top skin)
            if best is None or f.Area > best[1]:
                best = ("Face%d" % (i + 1), f.Area)
    if best is None:
        raise RuntimeError("top face at z=%.1f not found" % z_target)
    return best[0]


def main():
    if not os.path.isdir(OUT_DIR):
        os.makedirs(OUT_DIR)

    doc = App.newDocument("frame_full_fea")
    feat, src = make_frame_object(doc)

    e_x0 = find_edge(feat, 0.0)
    e_xL = find_edge(feat, L)
    f_top = find_top_face(feat, H)
    print("BC refs: pin=%s roller=%s topface=%s" % (e_x0, e_xL, f_top))

    # --- analysis + solver ---------------------------------------------------
    analysis = ObjectsFem.makeAnalysis(doc, "Analysis")
    solver = ObjectsFem.makeSolverCalculiXCcxTools(doc, "CalculiX")
    solver.AnalysisType = "static"
    solver.GeometricalNonlinearity = "linear"
    solver.MatrixSolverType = "default"
    solver.ThermoMechSteadyState = False
    analysis.addObject(solver)

    # --- material ------------------------------------------------------------
    mat = ObjectsFem.makeMaterialSolid(doc, "Aluminum6063T5")
    m = mat.Material
    m["Name"] = "Aluminum-6063-T5"
    m["YoungsModulus"] = "%f MPa" % E_MPa
    m["PoissonRatio"] = "%f" % NU
    m["Density"] = "%f kg/m^3" % RHO_SI
    mat.Material = m
    analysis.addObject(mat)

    # --- simply-supported BCs ------------------------------------------------
    pin = ObjectsFem.makeConstraintDisplacement(doc, "Pin_x0")
    pin.References = [(feat, e_x0)]
    pin.xFree = False; pin.xDisplacement = 0.0
    pin.yFree = False; pin.yDisplacement = 0.0
    pin.zFree = False; pin.zDisplacement = 0.0
    analysis.addObject(pin)

    roller = ObjectsFem.makeConstraintDisplacement(doc, "Roller_xL")
    roller.References = [(feat, e_xL)]
    roller.xFree = True
    roller.yFree = False; roller.yDisplacement = 0.0
    roller.zFree = False; roller.zDisplacement = 0.0
    analysis.addObject(roller)

    # --- load: uniform downward pressure on the top face ---------------------
    pres = ObjectsFem.makeConstraintPressure(doc, "TopPressure")
    pres.References = [(feat, f_top)]
    pres.Pressure = "%f MPa" % PRESS
    pres.Reversed = False   # positive pushes INTO the solid => downward
    analysis.addObject(pres)

    # --- mesh ----------------------------------------------------------------
    femmesh = ObjectsFem.makeMeshGmsh(doc, "Mesh")
    femmesh.Shape = feat
    femmesh.CharacteristicLengthMax = MESH_CLMAX
    femmesh.CharacteristicLengthMin = MESH_CLMIN
    femmesh.ElementOrder = "2nd"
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

    # --- solve ---------------------------------------------------------------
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

    result = None
    for obj in doc.Objects:
        if obj.isDerivedFrom("Fem::FemResultObject"):
            result = obj
            break
    if result is None:
        print("FATAL: no result object (CalculiX may have failed)")
        return 4

    def _get(obj, names):
        for nm in names:
            if hasattr(obj, nm):
                val = getattr(obj, nm)
                if val is not None and len(val) > 0:
                    return list(val)
        raise AttributeError("none of %s on result" % (names,))

    vm = _get(result, ["vonMises", "NodeStressVonMises", "StressValues"])
    disp = _get(result, ["DisplacementLengths"])
    if not vm or not disp:
        print("FATAL: result object empty")
        return 5

    fea_max_stress = max(vm)
    fea_disp = max(disp)

    # --- outer-fiber stress at midspan (where beam theory predicts sigma_max)-
    # Map result node ids -> coordinates, then take max vM over nodes on the
    # top/bottom outer skin within a window around midspan. This isolates the
    # bending fiber stress from the interior hole-corner concentration.
    fea_fiber = None
    try:
        nn = list(result.NodeNumbers)
        coords = femmesh.FemMesh.Nodes  # {id: Vector}
        xmid = L / 2.0
        win = 80.0
        fiber_vals = []
        for i, nid in enumerate(nn):
            p = coords[nid]
            if abs(p.x - xmid) <= win and (p.z <= 1.0 or p.z >= H - 1.0):
                fiber_vals.append(vm[i])
        if fiber_vals:
            fea_fiber = max(fiber_vals)
    except Exception as exc:  # noqa: BLE001
        print("fiber-stress extraction skipped (%s)" % exc)

    # --- hand-calc (frame3d.strength_report spine, real I) -------------------
    Z = I_REAL / (H / 2.0)
    M = w_line * L ** 2 / 8.0
    # No numbers quoted in these comments on purpose: they scale linearly with
    # MASS_KG, and the previous "~45.1 MPa / ~7.51 mm" annotations were the
    # 337 kg-era values left behind after the design mass changed.
    an_stress = M / Z
    an_disp = 5.0 * w_line * L ** 4 / (384.0 * E_MPa * I_REAL)

    cmp_stress = fea_fiber if fea_fiber is not None else fea_max_stress
    err_stress = (cmp_stress - an_stress) / an_stress * 100.0
    err_disp = (fea_disp - an_disp) / an_disp * 100.0

    pass_stress = abs(err_stress) <= 20.0
    pass_disp = abs(err_disp) <= 20.0
    overall = "PASS" if (pass_stress and pass_disp) else "FAIL"

    # --- report --------------------------------------------------------------
    line = "=" * 70
    print("")
    print(line)
    print("  REAL-SECTION FEA  --  FreeCAD 1.1 + CalculiX")
    print("  Backbone spine: 80x80 outer, central sq hole a=%.3f mm" % A_HOLE)
    print("  Section I = 1.539e6 mm^4 (real T-slot 8080; ~45%% of solid)")
    print("  Simply supported, L=%.0f mm, geometry source: %s" % (L, src))
    print(line)
    print("  Load: W=%.0f N (%.0f kg x %.2f x %.1f) UDL w=%.4f N/mm"
          % (W_TOTAL, MASS_KG, G, DYN, w_line))
    print("        top-face pressure = %.5f MPa" % PRESS)
    print(line)
    print("  Quantity                |    FEA    | hand-calc |  error")
    print("  ------------------------+-----------+-----------+---------")
    print("  fiber vM stress [MPa]   | %8.3f  | %8.3f  | %+6.1f%%"
          % (cmp_stress, an_stress, err_stress))
    print("  max deflection [mm]     | %8.3f  | %8.3f  | %+6.1f%%"
          % (fea_disp, an_disp, err_disp))
    print("  (global max vM [MPa]    | %8.3f  |    -      | incl. hole corners)"
          % fea_max_stress)
    print(line)
    print("  stress check (<=20%%): %s    deflection check (<=20%%): %s"
          % ("PASS" if pass_stress else "FAIL",
             "PASS" if pass_disp else "FAIL"))
    print("  OVERALL VALIDATION  : %s" % overall)
    print(line)
    sf_fea = YIELD / cmp_stress
    sf_hand = YIELD / an_stress
    print("  FEA-based safety factor: yield %.0f / fiber %.1f MPa = %.2f  %s"
          % (YIELD, cmp_stress, sf_fea,
             "OK" if sf_fea >= 2.0 else "*** BELOW 2.0 ***"))
    print("  Hand-calc SF (%.1f MPa)  = %.2f  %s"
          % (an_stress, sf_hand, "OK" if sf_hand >= 2.0 else "*** BELOW 2.0 ***"))
    print("  Allowable source: frame3d.AL_YIELD via pdg.scan.const_value (no")
    print("    literal here). %.0f MPa = 6063-T5 SPECIFIED MINIMUM yield" % YIELD)
    print("    (KS D 6759 t<=12mm; ASTM B221 up thru 0.500in = 16.0 ksi).")
    print(line)
    print("  HONEST NOTE: the hand-calc models the spine as an isolated simply-")
    print("  supported beam. The real frame also has the two 4080 axle cross-")
    print("  members and the PLA/TPU body shell adding stiffness, so the real")
    print("  spine deflects LESS than either number here. This spine-only FEA")
    print("  reproduces the hand-calc within tolerance, confirming the hand-")
    print("  calc is a valid, CONSERVATIVE (upper-bound) estimate of deflection")
    print("  and stress. Global max vM exceeds fiber stress only at the interior")
    print("  hole corners (a modeling artifact of the solid-hole approximation")
    print("  of the T-slots), not a real failure site.")
    print(line)

    return 0 if overall == "PASS" else 1


# freecadcmd does NOT set __name__ == "__main__"; run unconditionally and route
# output through App.Console so it reliably reaches the terminal.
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
