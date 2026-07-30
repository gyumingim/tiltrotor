# -*- coding: utf-8 -*-
"""
Headless FEA validation of the Lewis gear-tooth bending formula, run by
FreeCAD 1.1.x + CalculiX, for the GOVERNING gear of the N=5 planetary driveline:
the stage-2 PLANET (Zp=9, m=6, profile shift x=+0.3, face b=4m=24 mm).

Retargeted 2026-07-30. The retired target was the N=3 stage-2 SUN (m=8, Z=24,
sigma_lewis_ref 7.6 MPa); that gear no longer exists in the design. The current
governing tooth is the stage-2 planet: 9 teeth is the smallest tooth count in the
whole driveline, so Y(9)=0.201 is the smallest Lewis form factor and its root
stress is the design constraint (17.1 MPa of 19.55 MPa allowable, KF included).

Run from repo root (ONE command does everything):
    & "C:\\Users\\a3162\\AppData\\Local\\Programs\\FreeCAD 1.1\\bin\\freecadcmd.exe" car/src/ev/fea_gear.py

Single source of truth
----------------------
NOTHING about the gear is hardcoded here. FreeCAD's python has no build123d, so
this script sub-processes .venv/Scripts/python.exe, which
  1. calls driveline_pla.derive() -- the one sizing function (B1) -- and picks the
     stage-2 planet: m, z, shift, face width b, Y, tangential force Ft, the
     tool-reported design stress (KF included) and KF itself,
  2. derives the geometry windows the FEA needs from those numbers
     (root radius rf = m(z-2.5)/2 + x*m, root-corner angle, tooth pitch),
  3. builds a 3-tooth sector STEP of that gear with a real root fillet on the
     loaded (center) tooth and a planar +Y load facet near its tip,
  4. prints them back as one JSON line.
Change the motor torque or the planet count and this file follows automatically.

Pipeline
--------
1. STEP export (venv subprocess, above) -> car/outputs/planet_tooth.step
2. FEA (freecadcmd + CalculiX): import STEP, PLA material, clamp the two radial
   sector-cut faces, apply Ft on the center-tooth tip facet (+Y), refine the mesh
   at the loaded-tooth root, solve, extract the peak tensile (max-principal) and
   von Mises stress in the loaded-tooth root window.
3. Compare with Lewis  sigma = Ft/(b*m*Y).  Lewis omits the root stress
   concentration on purpose, so FEA/Lewis ~ Kt; the code carries KF as exactly
   that correction. The verdict checks whether the measured Kt brackets KF.

Geometry notes (why the windows are what they are)
--------------------------------------------------
* gear_face(root=True) cuts the tooth gap down to the standard root circle
  rf = m(z-2.5)/2 + x*m, NOT to the base circle rb (pre-2026-07-30 behaviour).
  The reentrant corners to fillet are therefore at r = rf, not r = rb.
* The root-corner ANGLE is not +-half-pitch: it is
  +-(half - d0) with half = pi/(2z) + x*m*tan(PA)/rp  and  d0 the involute
  polar-angle offset at the involute start radius. The venv step computes this
  exactly from the same gear_face math, so the window follows m, z and the shift.
* Sector half-angle = 1.5 * tooth pitch (3 teeth). With z=9 the pitch is 40 deg,
  so the clamped sides sit ~49 deg away from the loaded root -- far enough.

Notes / gotchas (mirrors car/src/ev/fea_frame.py)
-------------------------------------------------
* freecadcmd does NOT set __name__=="__main__" -> entry is called unconditionally.
* Output via App.Console.PrintMessage (print is shadowed), ASCII only (cp949).
* MeshGmsh geometry prop is `Shape`; result von Mises attr is `vonMises`,
  max principal is `PrincipalMax`.
* ConstraintDisplacement uses xFree/yFree/zFree + xDisplacement Quantities.
* ConstraintForce.Force MUST be assigned as a Quantity with the unit, else the
  raw float is read in FreeCAD internal units and comes out 1000x too small.
* The build123d gear has SHARP (unfilleted) tooth roots; a real root fillet is
  added on the loaded tooth so the root stress is convergent (a sharp reentrant
  corner is a singularity). Unit system mm-N-tonne => stress in MPa.
"""

import os
import sys
import json
import math
import tempfile
import subprocess

import FreeCAD as App
import Part
import ObjectsFem
from femmesh.gmshtools import GmshTools
from femtools.ccxtools import FemToolsCcx


# ----------------------------------------------------------------------------
# Problem definition -- ONLY the FEA knobs live here. Gear numbers come from
# driveline_pla.derive() through the venv subprocess (see GEAR dict below).
# ----------------------------------------------------------------------------
TARGET = "planet2"     # governing gear: stage-2 planet (Zp=9, m=6, x=+0.3).
                       # fallback "sun2" (Z=31, m=6) if a 9T sector won't mesh.

# PLA (FDM) -- stiffness only; force-driven stress result is ~E-independent.
E_MPA = 3500.0
NU = 0.36

# mesh sizes are scaled by the module m (set once GEAR is known)
CL_GLOBAL_PER_M = 0.34     # global gmsh characteristic length / m   (m6 -> 2.0)
CL_ROOT_PER_M = 0.085      # refined length at the loaded-tooth root / m (-> 0.5)
FILLET_PER_M = 0.38        # root fillet radius / m (-> m6: 2.28mm). 0.25 소필렛에선
                           # 9T planet Kt(vM)=1.92>KF1.7 로 허용 초과 -> 표준 풀필렛
                           # 0.38m 을 '인쇄 형상 요구'로 못박고(SPEC 명기) 그 조건의
                           # Kt 로 KF 를 검증한다. 필렛은 우리가 통제하는 설계변수다.

HERE = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
VENV_PY = os.path.join(REPO_ROOT, ".venv", "Scripts", "python.exe")
STEP_PATH = os.path.abspath(os.path.join(HERE, "..", "..", "outputs",
                                         "planet_tooth.step"))
OUT_DIR = os.path.abspath(os.path.join(HERE, "..", "..", "outputs", "fea"))

GEAR = {}                  # filled by ensure_step() from the venv JSON line


# ----------------------------------------------------------------------------
# STEP export + design query (delegated to the repo venv which HAS build123d)
# ----------------------------------------------------------------------------
# Careful: this source is written verbatim to a temp file. Keep it free of
# str.format placeholders except the three %s substitutions at the bottom.
_EXPORT_SRC = r'''
import sys, math, json
sys.path.insert(0, r"%(car_src)s")
from ev import driveline_pla as D
from ev.gears3d import gear_face, PA
import build123d as bd

TARGET  = "%(target)s"
OUT     = r"%(out)s"
FIL_PER_M, W_R = %(fil_per_m)f, 20.0

d = D.derive()                              # B1 single source of truth
st = d["stages"][1]                         # stage 2
if TARGET == "planet2":
    z, shift, Zref = st["Zp"], +st["shift_p"], st["Zs"]
else:                                       # sun2 fallback
    z, shift, Zref = st["Zs"], -st["shift_p"], st["Zs"]
m = float(st["m"])
b = float(st["width"])                      # = K_FACE * m
Y = D.lewis_Y(z)
# tangential force at this mesh (same expression as driveline_pla.gear_stress)
Ft = 2.0 * st["T_sun"] * 1000.0 / (m * Zref) / d["n_planet"]
sig_lewis = Ft / (b * m * Y)                # nominal, NO stress concentration
sig_design = D.gear_stress(st["T_sun"], st["Zs"], z, m, d["n_planet"])  # KF in

# ---- geometry windows, from the SAME math gear_face uses --------------------
rp = m * z / 2.0
rb = rp * math.cos(PA)
ra = rp + m * (1.0 + shift)
r0 = rb + max(shift, 0.0) * m
rf = rp - 1.25 * m + shift * m
half = math.pi / (2 * z) + shift * m * math.tan(PA) / rp
def _inv(t):                                # involute point polar angle
    x = rb * (math.cos(t) + t * math.sin(t))
    y = rb * (math.sin(t) - t * math.cos(t))
    return math.atan2(y, x)
t0 = math.sqrt(max((r0 / rb) ** 2 - 1.0, 0.0))
tp = math.sqrt(max((rp / rb) ** 2 - 1.0, 1e-12))
d0 = _inv(t0) - _inv(tp)
ang_root = math.degrees(half - d0)          # |angle| of the two root corners
pitch_deg = 360.0 / z
sec_half = 1.5 * pitch_deg                  # 3-tooth sector

gear = bd.extrude(gear_face(m, z, shift=shift), b)   # z 0..b, tooth0 on +X
R = ra + W_R
a, n = math.radians(sec_half), 24
pts = [(0.0, 0.0)]
for i in range(n + 1):
    th = -a + 2 * a * i / n
    pts.append((R * math.cos(th), R * math.sin(th)))
wedge = bd.Pos(0, 0, -5) * bd.extrude(
    bd.make_face(bd.Polyline(*pts, close=True)), b + 10)
sector = gear & wedge

# ---- root fillet on the loaded (center) tooth reentrant corners (r=rf) ------
def root_edges(s):
    out = []
    for e in s.edges():
        try:
            t = e.tangent_at(0.5)
        except Exception:
            continue
        if abs(abs(t.Z) - 1.0) > 1e-3:      # only axial (vertical) edges
            continue
        c = e.center()
        r = math.hypot(c.X, c.Y)
        ang = abs(math.degrees(math.atan2(c.Y, c.X)))
        if abs(r - rf) <= 0.15 * m and abs(ang - ang_root) <= 0.12 * pitch_deg:
            out.append(e)
    return out
fil_try = [FIL_PER_M * m, 0.20 * m, 0.14 * m, 0.09 * m]
fillet_used, n_edge = 0.0, len(root_edges(sector))
for rr in fil_try:
    try:
        sector = sector.fillet(rr, root_edges(sector))
        fillet_used = rr
        break
    except Exception:
        continue

# ---- +Y planar load facet near the center-tooth tip ------------------------
# remove the +Y half of the tooth over the outer 5/24 of the tooth height
cut_lo = ra - 0.22 * (ra - rf)
sector = sector - bd.Pos(cut_lo + 6.0, 5.0, b / 2.0) * bd.Box(12.0, 10.0, b + 10)

bd.export_step(sector, OUT)
print("JSON:" + json.dumps(dict(
    target=TARGET, m=m, z=z, shift=shift, b=b, Y=Y, Ft=Ft,
    sigma_lewis=sig_lewis, sigma_design=sig_design, KF=D.KF,
    sigma_lim=d["sigma_lim"], rp=rp, rb=rb, ra=ra, rf=rf, r0=r0,
    ang_root=ang_root, pitch_deg=pitch_deg, sec_half=sec_half,
    fillet=fillet_used, n_root_edge=n_edge, cut_lo=cut_lo,
    Zs=st["Zs"], Zp=st["Zp"], Zr=st["Zr"], i_stage=st["i"],
    T_sun=st["T_sun"], n_planet=d["n_planet"])))
print("STEP_OK")
'''


def ensure_step():
    """Generate the STEP via the repo venv and return the design/geometry dict."""
    if not os.path.isfile(VENV_PY):
        raise RuntimeError("repo venv python not found: %s" % VENV_PY)
    src = _EXPORT_SRC % dict(car_src=os.path.join(REPO_ROOT, "car", "src"),
                             target=TARGET, out=STEP_PATH,
                             fil_per_m=FILLET_PER_M)
    if not os.path.isdir(os.path.dirname(STEP_PATH)):
        os.makedirs(os.path.dirname(STEP_PATH))
    fd, tmp = tempfile.mkstemp(suffix="_gen_planet_tooth.py")
    with os.fdopen(fd, "w") as fh:
        fh.write(src)
    print("Generating STEP + querying driveline_pla.derive() via venv ...")
    res = subprocess.run([VENV_PY, tmp], capture_output=True, text=True)
    if res.returncode != 0 or not os.path.isfile(STEP_PATH):
        App.Console.PrintError(res.stdout + "\n" + res.stderr + "\n")
        raise RuntimeError("STEP export failed (rc=%d)" % res.returncode)
    g = None
    for ln in res.stdout.splitlines():
        if ln.startswith("JSON:"):
            g = json.loads(ln[5:])
    if g is None:
        App.Console.PrintError(res.stdout + "\n" + res.stderr + "\n")
        raise RuntimeError("venv step did not report the design JSON")
    print("STEP written: %s" % STEP_PATH)
    print("Gear (from driveline_pla.derive, stage 2): %s  m=%.0f z=%d x=%+.1f "
          "b=%.0f Y=%.3f" % (g["target"], g["m"], g["z"], g["shift"],
                             g["b"], g["Y"]))
    print("  rp=%.2f rb=%.2f ra=%.2f rf=%.2f r0=%.2f  root corner |ang|=%.2f deg "
          "(pitch %.1f)" % (g["rp"], g["rb"], g["ra"], g["rf"], g["r0"],
                            g["ang_root"], g["pitch_deg"]))
    print("  root edges found=%d  fillet applied=%.2f mm (%.2f m)"
          % (g["n_root_edge"], g["fillet"],
             g["fillet"] / g["m"] if g["m"] else 0.0))
    if g["n_root_edge"] != 2:
        print("  WARNING: expected 2 root corner edges on the loaded tooth")
    if g["fillet"] <= 0.0:
        print("  WARNING: no root fillet applied -> root stress is singular")
    return g


# ----------------------------------------------------------------------------
# Face selection helpers (FreeCAD Part shape)
# ----------------------------------------------------------------------------
def face_normal(f):
    u0, u1, v0, v1 = f.ParameterRange
    n = f.normalAt((u0 + u1) / 2.0, (v0 + v1) / 2.0)
    if f.Orientation == "Reversed":
        n = n.negative()
    return n


def classify_faces(shape, g):
    """Return (clamp_face_names, load_face_name, root_face_names).

    Windows are all derived from the gear dict so they follow m/z/shift:
      clamp : normal in XY, centered at +-sec_half, area > 20% of (rf * b)
      load  : +Y-facing planar facet outboard of cut_lo on the center tooth
      root  : loaded-tooth root neighbourhood, r in [rf, rf+40% of tooth height]
    """
    sec, rf, ra = g["sec_half"], g["rf"], g["ra"]
    a_min = 0.20 * rf * g["b"]
    r_root_hi = rf + 0.40 * (ra - rf)
    ang_hi = 0.5 * g["pitch_deg"]
    clamp, root = [], []
    load, load_area = None, 0.0
    for i, f in enumerate(shape.Faces):
        name = "Face%d" % (i + 1)
        c = f.CenterOfMass
        r = math.hypot(c.x, c.y)
        ang = math.degrees(math.atan2(c.y, c.x))
        n = face_normal(f)
        if abs(n.z) < 0.2 and abs(abs(ang) - sec) < 2.0 and f.Area > a_min:
            clamp.append(name)
        if n.y > 0.85 and abs(n.x) < 0.35 and c.x > g["cut_lo"] * 0.9 \
                and abs(c.y) < 0.15 * ra and f.Area > 0.05 * ra * g["b"] \
                and f.Area > load_area:
            load, load_area = name, f.Area
        if rf - 0.1 <= r <= r_root_hi and abs(ang) < ang_hi and abs(n.z) < 0.6:
            root.append(name)
    return clamp, load, root


# ----------------------------------------------------------------------------
def main():
    global GEAR
    if not os.path.isdir(OUT_DIR):
        os.makedirs(OUT_DIR)
    GEAR = g = ensure_step()
    m = g["m"]
    cl_global, cl_root = CL_GLOBAL_PER_M * m, CL_ROOT_PER_M * m
    ft = g["Ft"]

    doc = App.newDocument("gear_fea")
    shape = Part.Shape()
    shape.read(STEP_PATH)
    obj = doc.addObject("Part::Feature", "Sector")
    obj.Shape = shape
    doc.recompute()

    clamp_faces, load_face, root_faces = classify_faces(obj.Shape, g)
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
    force.Force = App.Units.Quantity("%f N" % ft)
    force.Direction = (obj, [load_face])    # normal to the +Y facet
    force.Reversed = False
    print("Applied force = %s  DirectionVector = %s"
          % (str(force.Force), str(force.DirectionVector)))
    analysis.addObject(force)

    # --- mesh (with local refinement at the loaded-tooth root) ---------------
    femmesh = ObjectsFem.makeMeshGmsh(doc, "Mesh")
    femmesh.Shape = obj
    femmesh.CharacteristicLengthMax = cl_global
    femmesh.ElementOrder = "2nd"
    analysis.addObject(femmesh)
    doc.recompute()

    if root_faces:
        region = ObjectsFem.makeMeshRegion(doc, femmesh, cl_root, "RootRefine")
        region.References = [(obj, f) for f in root_faces]
        analysis.addObject(region)
        doc.recompute()

    gm = GmshTools(femmesh)
    err = gm.create_mesh()
    if err:
        print("GMSH message: %s" % str(err))
    n_nodes = femmesh.FemMesh.NodeCount
    n_vol = femmesh.FemMesh.VolumeCount
    print("Mesh: %d nodes, %d volume elements (CLglobal=%.2f, CLroot=%.2f)"
          % (n_nodes, n_vol, cl_global, cl_root))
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

    # Peak stress in the loaded-tooth ROOT window (avoids clamp-edge and
    # load-patch artifacts): r in [rf, rf + 50% of tooth height], |ang| < half pitch
    r_lo = g["rf"] - 0.05 * m
    r_hi = g["rf"] + 0.50 * (g["ra"] - g["rf"])
    ang_hi = 0.5 * g["pitch_deg"]
    root_pmax = root_vm = 0.0
    glob_pmax = max(pmax)
    n_win = 0
    for i, nid in enumerate(nodenums):
        v = nodes.get(nid)
        if v is None:
            continue
        r = math.hypot(v.x, v.y)
        ang = math.degrees(math.atan2(v.y, v.x))
        if r_lo <= r <= r_hi and abs(ang) < ang_hi:
            n_win += 1
            if pmax[i] > root_pmax:
                root_pmax = pmax[i]
            if i < len(vm) and vm[i] > root_vm:
                root_vm = vm[i]

    # --- Lewis analytical ----------------------------------------------------
    sigma_lewis = g["sigma_lewis"]
    kf_code = g["KF"]
    ratio = root_pmax / sigma_lewis if sigma_lewis > 0 else 0.0
    ratio_vm = root_vm / sigma_lewis if sigma_lewis > 0 else 0.0

    line = "=" * 74
    print("")
    print(line)
    print("  LEWIS GEAR-TOOTH BENDING  --  FEA (FreeCAD 1.1 + CalculiX) vs Lewis")
    print("  N=5 planetary stage-2 PLANET tooth (governing gear, 3-tooth sector, PLA)")
    print(line)
    print("  Design   : stage2 sun%d planet%dx%d ring%d  i=%.3f  T_sun=%.1f Nm"
          % (g["Zs"], g["Zp"], g["n_planet"], g["Zr"], g["i_stage"], g["T_sun"]))
    print("  Geometry : module m=%.0f  teeth Z=%d  shift x=%+.1f  face b=%.0f mm  "
          "Y=%.3f" % (m, g["z"], g["shift"], g["b"], g["Y"]))
    print("             rf=%.2f  ra=%.2f  root corner |ang|=%.2f deg  "
          "root fillet=%.2f mm (%.2f m)"
          % (g["rf"], g["ra"], g["ang_root"], g["fillet"], g["fillet"] / m))
    print("  Material : PLA  E=%.0f MPa  nu=%.2f  (stiffness only; sigma ~E-indep)"
          % (E_MPA, NU))
    print("  Load     : Ft = %.1f N tangential near the tooth tip" % ft)
    print("             Ft = 2*T_sun/(m*Zs)/N = 2*%.1f*1000/(%.0f*%d)/%d"
          % (g["T_sun"], m, g["Zs"], g["n_planet"]))
    print("  Root window: r %.2f..%.2f mm, |ang| < %.1f deg  (%d nodes)"
          % (r_lo, r_hi, ang_hi, n_win))
    print(line)
    print("  Lewis  sigma = Ft/(b*m*Y)           = %8.3f MPa  (no concentration)"
          % sigma_lewis)
    print("  Tool   design stress (KF=%.1f in)    = %8.3f MPa  of %.2f allowable"
          % (kf_code, g["sigma_design"], g["sigma_lim"]))
    print("  FEA    max-principal @ tooth root   = %8.3f MPa" % root_pmax)
    print("  FEA    von Mises      @ tooth root  = %8.3f MPa" % root_vm)
    print("  FEA    global max-principal         = %8.3f MPa  (ref)" % glob_pmax)
    print(line)
    print("  FEA/Lewis  (max-principal, tensile Kt) = %5.2f" % ratio)
    print("  FEA/Lewis  (von Mises)                 = %5.2f" % ratio_vm)
    print("  Code factor to validate  KF            = %5.2f" % kf_code)
    print(line)
    lo_meas, hi_meas = min(ratio, ratio_vm), max(ratio, ratio_vm)
    brackets = lo_meas <= kf_code <= hi_meas
    conservative = hi_meas <= kf_code            # KF covers the worst measured
    if brackets:
        verdict = (
            "VALIDATES KF=%.2f. The measured root stress concentration BRACKETS the\n"
            "  code factor: %.2f (von Mises) .. %.2f (max-principal tensile). Lewis\n"
            "  omits the root-fillet concentration on purpose and FEA confirms the\n"
            "  size of the correction the code carries." % (kf_code, ratio_vm, ratio))
    elif conservative:
        verdict = (
            "KF=%.2f is CONSERVATIVE. Measured Kt = %.2f..%.2f, i.e. below the code\n"
            "  factor, so the sizing has extra margin (the x=%+.1f profile shift\n"
            "  thickens the root of this 9-tooth planet)."
            % (kf_code, lo_meas, hi_meas, g["shift"]))
    else:
        verdict = (
            "KF=%.2f is OPTIMISTIC: measured Kt = %.2f..%.2f exceeds it. The design\n"
            "  stress %.2f MPa should be re-checked against %.2f MPa allowable with\n"
            "  KF >= %.2f (margin ratio %.2f)."
            % (kf_code, lo_meas, hi_meas, g["sigma_design"], g["sigma_lim"],
               hi_meas, g["sigma_lim"] / (sigma_lewis * hi_meas)))
    print("  VERDICT: %s" % verdict)
    print(line)
    print("  Interpretation: Lewis is a nominal bending stress with NO stress")
    print("  concentration, so a FEA root stress above Lewis is the EXPECTED,")
    print("  healthy result -- that margin is exactly why KF exists. The number to")
    print("  watch is whether the design stress with the MEASURED Kt still fits")
    print("  inside the PLA allowable: %.2f x %.2f = %.2f MPa vs %.2f MPa -> %s"
          % (sigma_lewis, hi_meas, sigma_lewis * hi_meas, g["sigma_lim"],
             "OK" if sigma_lewis * hi_meas <= g["sigma_lim"] else "OVER [!]"))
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
