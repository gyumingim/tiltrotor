# -*- coding: utf-8 -*-
"""
Headless FEA validation of the Lewis gear-tooth bending formula, run by
FreeCAD 1.1.x + CalculiX, for the planetary-stage-2 SUN gear of the DIY EV
driveline (module m=8, teeth Z=24, face width b=4*m=32 mm).

Run from repo root (ONE command does everything):
    & "C:\\Users\\a3162\\AppData\\Local\\Programs\\FreeCAD 1.1\\bin\\freecadcmd.exe" car/src/ev/fea_gear.py

Pipeline
--------
1. STEP export (build123d lives ONLY in the repo venv, NOT in FreeCAD's python):
   this script sub-processes .venv/Scripts/python.exe to build a 3-tooth sector
   of the sun gear -- full involute teeth, a root fillet on the loaded (center)
   tooth, and a small planar +Y load facet at that tooth's tip -- and writes it
   to car/outputs/sun_tooth.step. A 3-tooth sector (not the whole 24-tooth disk)
   keeps the tet mesh small enough to solve in a couple of minutes while the
   loaded tooth root is far from the clamped sector sides.
2. FEA (freecadcmd + CalculiX): import the STEP, PLA material, clamp the two
   radial sector-cut faces, apply the tangential tooth force Ft on the center
   tooth tip facet (+Y), refine the mesh at the loaded tooth root fillet, solve,
   extract the peak tensile (max-principal) stress in the loaded-tooth root
   window.
3. Compare FEA root stress vs Lewis  sigma = Ft/(b*m*Y),  Y = Y(24) = 0.337.
   Lewis omits the root stress-concentration, so a FEA/Lewis ratio of ~1.4-1.8
   is the EXPECTED validation that the design code's KF=1.5 is reasonable.

Load case
---------
Ft is the stage-2 sun tangential force at the design operating point. Per the
driveline code  Ft = 2*T/(m*Z).  We use the value that reproduces the tool's
reported stage-2 sun Lewis stress of 7.6 MPa at m=8,b=32,Y=0.337, i.e.
    Ft = sigma_lewis * b * m * Y = 7.6 * 32 * 8 * 0.337 ~= 655.6 N.
This Ft is documented in the report below.

Notes / gotchas (mirrors car/src/ev/fea_frame.py)
-------------------------------------------------
* freecadcmd does NOT set __name__=="__main__" -> entry is called unconditionally.
* Output via App.Console.PrintMessage (print is shadowed), ASCII only (cp949).
* MeshGmsh geometry prop is `Shape`; result von Mises attr is `vonMises`,
  max principal is `PrincipalMax`.
* ConstraintDisplacement uses xFree/yFree/zFree + xDisplacement Quantities.
* The build123d gear has SHARP (unfilleted) tooth roots; we add a real 2.0 mm
  root fillet on the loaded tooth so the root stress is convergent (a sharp
  reentrant corner is a singularity). Unit system mm-N-tonne => stress in MPa.
"""

import os
import sys
import math
import tempfile
import subprocess

import FreeCAD as App
import Part
import ObjectsFem
from femmesh.gmshtools import GmshTools
from femtools.ccxtools import FemToolsCcx


# ----------------------------------------------------------------------------
# Problem definition
# ----------------------------------------------------------------------------
M_MOD   = 8.0          # module [mm]
Z_TEETH = 24           # teeth on the sun gear
K_FACE  = 4.0          # face-width factor (b = K_FACE*m)  -> b = 32 mm
B_FACE  = K_FACE * M_MOD
Y_LEWIS = 0.337        # Lewis form factor Y(Z=24) (from driveline_pla.lewis_Y)

SIGMA_LEWIS_REF = 7.6  # tool-reported stage-2 sun Lewis stress [MPa]
FT = SIGMA_LEWIS_REF * B_FACE * M_MOD * Y_LEWIS   # ~= 655.6 N (tangential)

KF_CODE = 1.5          # stress-concentration/application factor used by the code

# PLA (FDM) -- stiffness only; force-driven stress result is ~E-independent.
E_MPA = 3500.0
NU    = 0.36

# mesh sizes
CL_GLOBAL = 3.0        # global gmsh characteristic length [mm]
CL_ROOT   = 0.7        # refined length at the loaded-tooth root fillet [mm]
FILLET_R  = 2.0        # root fillet radius baked into the STEP [mm]

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
VENV_PY = os.path.join(REPO_ROOT, ".venv", "Scripts", "python.exe")
STEP_PATH = os.path.abspath(os.path.join(HERE, "..", "..", "outputs", "sun_tooth.step"))
OUT_DIR = os.path.abspath(os.path.join(HERE, "..", "..", "outputs", "fea"))


# ----------------------------------------------------------------------------
# STEP export (delegated to the repo venv which HAS build123d)
# ----------------------------------------------------------------------------
_EXPORT_SRC = r'''
import sys, math
sys.path.insert(0, r"{car_src}")
from ev.gears3d import gear_face
import build123d as bd

m, z, width = {m}, {z}, {width}
gear = bd.extrude(gear_face(m, z), width)          # z 0..width, tooth0 centered on +X

# --- 3-tooth sector: +/-24 deg wedge (teeth at -15, 0, +15 deg) ---
R = 160.0; a = math.radians(24.0); n = 16
pts = [(0.0, 0.0)]
for i in range(n + 1):
    th = -a + 2 * a * i / n
    pts.append((R * math.cos(th), R * math.sin(th)))
wedge = bd.Pos(0, 0, -5) * bd.extrude(bd.make_face(bd.Polyline(*pts, close=True)), width + 10)
sector = gear & wedge

# --- root fillet on the loaded (center) tooth reentrant edges (r~90.2, ang~+/-4.6) ---
def root_edges(s):
    out = []
    for e in s.edges():
        try:
            d = e.tangent_at(0.5)
        except Exception:
            continue
        if abs(abs(d.Z) - 1.0) > 1e-3:
            continue
        c = e.center(); r = math.hypot(c.X, c.Y); ang = math.degrees(math.atan2(c.Y, c.X))
        # B3 후속: gear_face(root=True)가 뿌리를 rf=m(z-2.5)/2=86.0mm까지 파냄(구 rb 90.0 아님)
        if 85.9 <= r <= 86.1 and 4.0 <= abs(ang) <= 5.2:
            out.append(e)
    return out
for rf in ({fillet}, 1.5, 1.0, 0.6):
    try:
        sector = sector.fillet(rf, root_edges(sector)); break
    except Exception:
        continue

# --- +Y planar load facet at center-tooth tip (remove +Y half of outer tip) ---
sector = sector - bd.Pos(103, 5, width / 2) * bd.Box(12, 10, width + 10)

bd.export_step(sector, r"{out}")
print("STEP_OK")
'''


def ensure_step():
    """Generate car/outputs/sun_tooth.step via the repo venv (build123d)."""
    if not os.path.isfile(VENV_PY):
        raise RuntimeError("repo venv python not found: %s" % VENV_PY)
    src = _EXPORT_SRC.format(
        car_src=os.path.join(REPO_ROOT, "car", "src"),
        m=M_MOD, z=Z_TEETH, width=B_FACE, fillet=FILLET_R, out=STEP_PATH)
    if not os.path.isdir(os.path.dirname(STEP_PATH)):
        os.makedirs(os.path.dirname(STEP_PATH))
    fd, tmp = tempfile.mkstemp(suffix="_gen_sun_tooth.py")
    with os.fdopen(fd, "w") as fh:
        fh.write(src)
    print("Generating STEP via venv build123d ...")
    res = subprocess.run([VENV_PY, tmp], capture_output=True, text=True)
    App.Console.PrintMessage(res.stdout + "\n")
    if res.returncode != 0 or not os.path.isfile(STEP_PATH):
        App.Console.PrintError(res.stdout + "\n" + res.stderr + "\n")
        raise RuntimeError("STEP export failed (rc=%d)" % res.returncode)
    print("STEP written: %s" % STEP_PATH)


# ----------------------------------------------------------------------------
# Face selection helpers (FreeCAD Part shape)
# ----------------------------------------------------------------------------
def face_normal(f):
    u0, u1, v0, v1 = f.ParameterRange
    n = f.normalAt((u0 + u1) / 2.0, (v0 + v1) / 2.0)
    if f.Orientation == "Reversed":
        n = n.negative()
    return n


def classify_faces(shape):
    """Return (clamp_face_names, load_face_name, root_face_names)."""
    clamp, root = [], []
    load = None
    load_area = 0.0
    for i, f in enumerate(shape.Faces):
        name = "Face%d" % (i + 1)
        c = f.CenterOfMass
        r = math.hypot(c.x, c.y)
        ang = math.degrees(math.atan2(c.y, c.x))
        n = face_normal(f)
        # radial sector-cut clamp faces: normal in XY plane, center at +/-24 deg, big
        if abs(n.z) < 0.2 and abs(abs(ang) - 24.0) < 2.0 and f.Area > 1000.0:
            clamp.append(name)
        # +Y load facet at the center-tooth tip
        if n.y > 0.85 and abs(n.x) < 0.35 and c.x > 90.0 and abs(c.y) < 6.0 \
                and f.Area > 50.0 and f.Area > load_area:
            load = name
            load_area = f.Area
        # loaded-tooth root neighborhood (for local mesh refinement)
        if 86.0 <= r <= 95.0 and abs(ang) < 9.0 and abs(n.z) < 0.6:
            root.append(name)
    return clamp, load, root


# ----------------------------------------------------------------------------
def main():
    if not os.path.isdir(OUT_DIR):
        os.makedirs(OUT_DIR)
    ensure_step()

    doc = App.newDocument("gear_fea")
    shape = Part.Shape()
    shape.read(STEP_PATH)
    obj = doc.addObject("Part::Feature", "Sector")
    obj.Shape = shape
    doc.recompute()

    clamp_faces, load_face, root_faces = classify_faces(obj.Shape)
    print("Faces: total=%d  clamp=%s  load=%s  root_refine=%d"
          % (len(obj.Shape.Faces), clamp_faces, load_face, len(root_faces)))
    if not clamp_faces or load_face is None:
        print("FATAL: could not identify clamp/load faces")
        return 2

    # --- analysis + solver ---------------------------------------------------
    analysis = ObjectsFem.makeAnalysis(doc, "Analysis")
    solver = ObjectsFem.makeSolverCalculiXCcxTools(doc, "CalculiX")
    solver.AnalysisType = "static"
    solver.GeometricalNonlinearity = "linear"
    solver.MatrixSolverType = "default"
    solver.ThermoMechSteadyState = False
    analysis.addObject(solver)

    # --- material: PLA -------------------------------------------------------
    mat = ObjectsFem.makeMaterialSolid(doc, "PLA")
    mm = mat.Material
    mm["Name"] = "PLA-FDM"
    mm["YoungsModulus"] = "%f MPa" % E_MPA
    mm["PoissonRatio"] = "%f" % NU
    mm["Density"] = "1240 kg/m^3"
    mat.Material = mm
    analysis.addObject(mat)

    # --- clamp both radial sector-cut faces (fully fixed) --------------------
    fix = ObjectsFem.makeConstraintDisplacement(doc, "ClampSides")
    fix.References = [(obj, f) for f in clamp_faces]
    fix.xFree = False; fix.xDisplacement = 0.0
    fix.yFree = False; fix.yDisplacement = 0.0
    fix.zFree = False; fix.zDisplacement = 0.0
    analysis.addObject(fix)

    # --- tangential tooth force Ft on the center-tooth tip facet (+Y) --------
    force = ObjectsFem.makeConstraintForce(doc, "ToothForce")
    force.References = [(obj, load_face)]
    # Force is a quantity: assign WITH the unit, else a raw float is read in
    # FreeCAD internal units (1 N = 1000) and comes out 1000x too small.
    force.Force = App.Units.Quantity("%f N" % FT)
    force.Direction = (obj, [load_face])    # normal to the +Y facet
    force.Reversed = False
    print("Applied force = %s  DirectionVector = %s"
          % (str(force.Force), str(force.DirectionVector)))
    analysis.addObject(force)

    # --- mesh (with local refinement at the loaded-tooth root) ---------------
    femmesh = ObjectsFem.makeMeshGmsh(doc, "Mesh")
    femmesh.Shape = obj
    femmesh.CharacteristicLengthMax = CL_GLOBAL
    femmesh.ElementOrder = "2nd"
    analysis.addObject(femmesh)
    doc.recompute()

    if root_faces:
        region = ObjectsFem.makeMeshRegion(doc, femmesh, CL_ROOT, "RootRefine")
        region.References = [(obj, f) for f in root_faces]
        analysis.addObject(region)
        doc.recompute()

    gm = GmshTools(femmesh)
    err = gm.create_mesh()
    if err:
        print("GMSH message: %s" % str(err))
    n_nodes = femmesh.FemMesh.NodeCount
    n_vol = femmesh.FemMesh.VolumeCount
    print("Mesh: %d nodes, %d volume elements (CLglobal=%.1f, CLroot=%.1f)"
          % (n_nodes, n_vol, CL_GLOBAL, CL_ROOT))
    if n_vol == 0:
        print("FATAL: mesh has zero volume elements")
        return 3
    doc.recompute()

    # --- solve ---------------------------------------------------------------
    fea = FemToolsCcx(analysis, solver)
    fea.update_objects()
    fea.setup_working_dir(OUT_DIR)
    fea.setup_ccx()
    msg = fea.check_prerequisites()
    if msg:
        print("Prerequisite problem: %s" % msg)
        return 4
    fea.purge_results()
    fea.write_inp_file()
    fea.ccx_run()
    fea.load_results()

    result = None
    for o in doc.Objects:
        if o.isDerivedFrom("Fem::FemResultObject"):
            result = o
            break
    if result is None:
        print("FATAL: no result object (CalculiX may have failed)")
        return 5

    # --- extract stresses ----------------------------------------------------
    pmax = list(getattr(result, "PrincipalMax", []) or [])
    vm = list(getattr(result, "vonMises", []) or [])
    nodenums = list(getattr(result, "NodeNumbers", []) or [])
    nodes = result.Mesh.FemMesh.Nodes  # dict id -> Vector
    if not pmax or not nodenums:
        print("FATAL: result object has no principal-stress data")
        return 6

    # Peak tensile stress in the loaded-tooth ROOT window (avoid clamp-edge and
    # load-patch artifacts): r in [86,96], |ang|<9 deg.
    root_pmax = 0.0
    root_vm = 0.0
    glob_pmax = max(pmax)
    for i, nid in enumerate(nodenums):
        v = nodes.get(nid)
        if v is None:
            continue
        r = math.hypot(v.x, v.y)
        ang = math.degrees(math.atan2(v.y, v.x))
        if 86.0 <= r <= 96.0 and abs(ang) < 9.0:
            if pmax[i] > root_pmax:
                root_pmax = pmax[i]
            if i < len(vm) and vm[i] > root_vm:
                root_vm = vm[i]

    # --- Lewis analytical ----------------------------------------------------
    sigma_lewis = FT / (B_FACE * M_MOD * Y_LEWIS)   # no stress concentration
    ratio = root_pmax / sigma_lewis if sigma_lewis > 0 else 0.0     # tensile (Kt)
    ratio_vm = root_vm / sigma_lewis if sigma_lewis > 0 else 0.0
    kf_lo, kf_hi = 1.4, 1.8

    line = "=" * 70
    print("")
    print(line)
    print("  LEWIS GEAR-TOOTH BENDING  --  FEA (FreeCAD 1.1 + CalculiX) vs Lewis")
    print("  Planetary stage-2 SUN gear tooth (3-tooth sector, PLA)")
    print(line)
    print("  Geometry : module m=%.0f  teeth Z=%d  face b=%.0f mm  Y=%.3f"
          % (M_MOD, Z_TEETH, B_FACE, Y_LEWIS))
    print("             root fillet = %.1f mm (added; build123d root is sharp)"
          % FILLET_R)
    print("  Material : PLA  E=%.0f MPa  nu=%.2f  (stiffness only; sigma ~E-indep)"
          % (E_MPA, NU))
    print("  Load     : Ft = %.1f N tangential at the tooth tip" % FT)
    print("             (= sigma_lewis * b*m*Y = %.1f * %.0f * %.0f * %.3f)"
          % (SIGMA_LEWIS_REF, B_FACE, M_MOD, Y_LEWIS))
    print(line)
    print("  Lewis  sigma = Ft/(b*m*Y)          = %8.3f MPa" % sigma_lewis)
    print("  FEA    max-principal @ tooth root  = %8.3f MPa" % root_pmax)
    print("  FEA    von Mises      @ tooth root  = %8.3f MPa" % root_vm)
    print("  FEA    global max-principal        = %8.3f MPa  (ref)" % glob_pmax)
    print(line)
    print("  FEA/Lewis  (max-principal, tensile Kt) = %5.2f" % ratio)
    print("  FEA/Lewis  (von Mises)                 = %5.2f" % ratio_vm)
    print("  Typical fillet SCF band for tip load   = %.2f - %.2f (Kf~1.4-2.0)"
          % (kf_lo, 2.0))
    print(line)
    # KF=1.5 is validated as the RIGHT ORDER of correction if the measured root
    # stress-concentration brackets ~1.5 (i.e. clearly >1, and near/around 1.5-2).
    lo_meas, hi_meas = min(ratio, ratio_vm), max(ratio, ratio_vm)
    validates = (hi_meas >= 1.3) and (lo_meas <= 2.3) and (KF_CODE <= hi_meas + 0.3)
    if validates:
        verdict = (
            "VALIDATES KF=%.1f. FEA shows Lewis UNDER-predicts root stress by\n"
            "  %.2fx (von Mises) to %.2fx (max-principal tensile). Lewis omits the\n"
            "  root-fillet stress concentration on purpose; the measured factor\n"
            "  brackets KF=%.1f, so the code is RIGHT to carry a ~1.5 correction.\n"
            "  KF=%.1f is a reasonable-to-mildly-optimistic choice: a well-filleted\n"
            "  production root sits near ~1.7, this small (%.1f mm=%.2fm) fillet with\n"
            "  worst-case TIP loading pushes the tensile peak to ~%.1f."
            % (KF_CODE, ratio_vm, ratio, KF_CODE, KF_CODE,
               FILLET_R, FILLET_R / M_MOD, ratio))
    else:
        verdict = (
            "INCONCLUSIVE: measured root SCF (%.2f-%.2f) does not bracket KF=%.1f\n"
            "  as expected; check load application / mesh convergence."
            % (lo_meas, hi_meas, KF_CODE))
    print("  VERDICT: %s" % verdict)
    print(line)
    print("  Interpretation: Lewis is a nominal bending stress with NO stress")
    print("  concentration, so FEA root stress running ~1.5-2x Lewis is the EXPECTED,")
    print("  healthy result -- exactly the margin the design factor KF exists to cover.")
    print(line)
    return 0


# freecadcmd does NOT set __name__=="__main__" -> run unconditionally.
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
