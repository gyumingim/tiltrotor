# -*- coding: utf-8 -*-
"""Wing section for Fusion with a printable, rounded trailing edge.

SD7062 c200, +3 deg incidence, LE at Y 335 / datum z 31.25 (shoulder position of the user's document), spar bores
14.3 / 12.3 as before. The trailing edge is opened XFOIL-TGAP style to TE_H (default 1.6 mm = four 0.4 mm PLA
perimeters meeting with no gap) and closed with a semicircle instead of a flat, so the printed TE is a full round.

Writes outputs/fusion/fz_wing_te.py: a Fusion MCP script that deletes the old wing chain (fillet, combine, extrude,
sketch), draws the new section as an exact B-spline (scipy make_interp_spline -> NurbsCurve3D), extrudes +-1000 and
joins the wing to the pod again.
"""
import json, math, sys
from pathlib import Path
import numpy as np
from scipy.interpolate import make_interp_spline
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
from tiltrotor.airfoils import open_trailing_edge, resolve, te_thickness_over_chord  # noqa: E402

CHORD, TE_H, INC_DEG = 200.0, float(sys.argv[1]) if len(sys.argv) > 1 else 1.6, 3.0
LE_Y = 335.0
DATUM_Z = float(sys.argv[2]) if len(sys.argv) > 2 else 31.25            # chord datum height at the LE (31.25 shoulder, 21.25 = -10)
FRESH = "--fresh" in sys.argv                                            # do not delete an old wing chain; join to 'pod_v6'
FLAT_TE = "--flat" in sys.argv                                           # close the TE with a straight line (no semicircle) for fillet experiments
_DZ = DATUM_Z - 31.25
BORES = [[370.29483, 35.96187 + _DZ, 7.15], [435.26018, 33.59861 + _DZ, 6.15]]      # (Y, z, r) in the document frame
SPAN_FULL_CM = 200.0          # setSymmetricExtent(value, isFullLength=True): value is the whole 2000 mm span
for _a in sys.argv:
    if _a.startswith("span="): SPAN_FULL_CM = float(_a[5:])       # e.g. span=14 -> a 140 mm centre piece

def section_points():
    coords = np.array(resolve("sd7062").coordinates, dtype=float)      # Selig order, unit chord
    coords = open_trailing_edge(coords, TE_H / CHORD)
    if len(coords) > 80:                                               # same thinning as tiltrotor.solid._section_face
        step = max(1, len(coords) // 80)
        idx = list(range(0, len(coords), step)) + ([len(coords) - 1] if (len(coords) - 1) % step else [])
        coords = coords[idx]
    a = math.radians(INC_DEG); c, s = math.cos(a), math.sin(a)
    x, z = coords[:, 0] * CHORD, coords[:, 1] * CHORD
    y_doc = LE_Y + x * c + z * s                                       # nose-up rotation about the LE, Y aft
    z_doc = DATUM_Z - x * s + z * c
    return np.column_stack([y_doc, z_doc]), coords

def bspline(pts):
    d = np.r_[0.0, np.cumsum(np.hypot(*np.diff(pts, axis=0).T))]; u = d / d[-1]
    spl = make_interp_spline(u, pts, k=3)
    return spl.c, list(spl.t), 3

TEMPLATE = r'''import adsk.core, adsk.fusion
POLES = __POLES__
KNOTS = __KNOTS__
DEGREE = __DEGREE__
TE_MID = __TEMID__
BORES = __BORES__
SPAN_FULL_CM = __SPANHALF__
def P(y, z): return adsk.core.Point3D.create(0.0, y/10.0, z/10.0)

def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    feats = root.features
    if des.designType != adsk.fusion.DesignTypes.ParametricDesignType: print('ABORT: not parametric'); return
    # ---- 1. unwind the old wing chain: fillet -> combine -> extrude -> sketch ----
    tl = des.timeline
    i_ext = None
    if __FRESH__:
        pod = root.bRepBodies.itemByName('pod_v6')
        if not pod or root.bRepBodies.itemByName('pod_wing_v5'): print('ABORT: need pod_v6 in root and no pod_wing_v5'); return
        build_wing(root, feats, pod); return
    for i in range(tl.count):
        e = tl.item(i).entity
        try:
            if e.objectType.split('::')[-1] == 'ExtrudeFeature' and e.profile.parentSketch.name.startswith('wing_SD7062'): i_ext = i
        except Exception: pass
    if i_ext is None: print('ABORT: old wing extrude not found'); return
    kill = []; i_comb = None                    # the wing join is the LAST combine in the timeline (tail joins come earlier)
    for i in range(i_ext + 1, tl.count):
        e = tl.item(i).entity; ot = e.objectType.split('::')[-1]
        if ot == 'FilletFeature' and e.name.startswith('fillet_wing_pod'): kill.append(i)
        if ot == 'CombineFeature': i_comb = i
    if i_comb is None: print('ABORT: wing join combine not found'); return
    kill.append(i_comb)
    for i in sorted(set(kill), reverse=True):
        it = tl.item(i); print('delete [%d] %s ->' % (i, it.name), it.entity.deleteMe())
    print('delete wing extrude ->', tl.item(i_ext).entity.deleteMe())
    for s in list(root.sketches):
        if s.name.startswith('wing_SD7062'): print('delete sketch', s.name, '->', s.deleteMe())
    if root.bRepBodies.itemByName('wing_SD7062_c200'): print('WARNING: old wing body still present')
    pod = root.bRepBodies.itemByName('pod_wing_v5') or root.bRepBodies.itemByName('pod_v5')
    if not pod: print('ABORT: pod body not found'); return
    pod.name = 'pod_v5'
    build_wing(root, feats, pod)

def build_wing(root, feats, pod):
    des = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    # ---- 2. new section: exact B-spline + semicircular TE + spar bores ----
    sk = root.sketches.add(root.yZConstructionPlane); sk.name = 'wing_SD7062_c200_z__DZTAG__'
    cps = [sk.modelToSketchSpace(P(y, z)) for y, z in POLES]
    spl = sk.sketchCurves.sketchFittedSplines.addByNurbsCurve(adsk.core.NurbsCurve3D.createNonRational(cps, DEGREE, KNOTS, False))
    if __FLAT__: sk.sketchCurves.sketchLines.addByTwoPoints(spl.endSketchPoint, spl.startSketchPoint)
    else: sk.sketchCurves.sketchArcs.addByThreePoints(spl.endSketchPoint, sk.modelToSketchSpace(P(TE_MID[0], TE_MID[1])), spl.startSketchPoint)
    for y, z, r in BORES: sk.sketchCurves.sketchCircles.addByCenterRadius(sk.modelToSketchSpace(P(y, z)), r/10.0)
    best = None
    for i in range(sk.profiles.count):
        pr = sk.profiles.item(i); ar = pr.areaProperties(adsk.fusion.CalculationAccuracy.HighCalculationAccuracy).area
        if best is None or ar > best[1]: best = (pr, ar)
    print('section profile area %.3f cm2 (%d profiles)' % (best[1], sk.profiles.count))
    inp = feats.extrudeFeatures.createInput(best[0], adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    inp.setSymmetricExtent(adsk.core.ValueInput.createByReal(SPAN_FULL_CM), True)
    wing = feats.extrudeFeatures.add(inp).bodies.item(0); wing.name = 'wing_SD7062_c200'
    bb = wing.boundingBox
    print('wing: vol %.1f cm3 faces %d  x[%.0f,%.0f] y[%.2f,%.2f] z[%.2f,%.2f]' % (wing.volume, wing.faces.count, bb.minPoint.x*10, bb.maxPoint.x*10, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10))
    # TE thickness check: the round TE face is the cylindrical face with the largest y
    for f in wing.faces:
        if f.geometry.objectType.split('::')[-1] == 'Cylinder':
            fb = f.boundingBox
            if fb.maxPoint.y*10 > 530: print('  TE round face: diameter %.2f mm, y max %.2f' % (2*f.geometry.radius*10, fb.maxPoint.y*10))
    # ---- 3. join to the pod again ----
    tools = adsk.core.ObjectCollection.create(); tools.add(wing)
    ci = feats.combineFeatures.createInput(pod, tools); ci.operation = adsk.fusion.FeatureOperations.JoinFeatureOperation; ci.isKeepToolBodies = False
    feats.combineFeatures.add(ci)
    body = root.bRepBodies.itemByName('pod_v5') or root.bRepBodies.itemByName('pod_v6'); body.name = 'pod_wing_v5'
    print('joined: vol %.1f cm3 faces %d | bodies %d | timeline %d' % (body.volume, body.faces.count, root.bRepBodies.count, des.timeline.count))
'''

def main():
    pts, coords = section_points()
    poles, knots, deg = bspline(pts)
    te_mid = 0.5 * (pts[0] + pts[-1]); u_chord = np.array([math.cos(math.radians(INC_DEG)), -math.sin(math.radians(INC_DEG))])
    arc_mid = te_mid + (TE_H / 2) * u_chord
    out = ROOT / "outputs" / "fusion"; out.mkdir(parents=True, exist_ok=True)
    code = TEMPLATE
    for k, v in {"__POLES__": "[\n" + ",\n".join("[%.5f, %.5f]" % (y, z) for y, z in poles) + "\n]",
                 "__KNOTS__": "[\n" + ",\n".join("%.9f" % t for t in knots) + "\n]", "__DEGREE__": deg,
                 "__TEMID__": "[%.5f, %.5f]" % tuple(arc_mid), "__BORES__": json.dumps(BORES), "__SPANHALF__": SPAN_FULL_CM,
                 "__FRESH__": "True" if FRESH else "False", "__FLAT__": "True" if FLAT_TE else "False",
                 "__DZTAG__": ("%.2f" % DATUM_Z).replace(".", "p") + ("_flat" if FLAT_TE else "")}.items():
        code = code.replace(k, str(v))
    (out / "fz_wing_te.py").write_text(code, encoding="utf-8")
    te_now = te_thickness_over_chord(coords) * CHORD
    print("TE thickness %.3f mm (%.2f %% c), blend over the aft %.0f %% chord; %d points, %d poles, %d knots" % (
        te_now, 100 * te_now / CHORD, 15, len(pts), len(poles), len(knots)))
    print("TE upper %s  lower %s  arc mid %s" % (pts[0].round(3), pts[-1].round(3), arc_mid.round(3)))
    print("longest line", max(len(l) for l in code.splitlines()), "-> wrote", out / "fz_wing_te.py")

if __name__ == "__main__":
    main()
