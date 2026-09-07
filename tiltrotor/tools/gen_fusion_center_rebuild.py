# -*- coding: utf-8 -*-
"""Centre-body rebuild without deleting anything (v22 -> v23): pod Ø100.6 -> Ø100.0, wing z -10.

Script A (component airframe_fixed):
  1. revolve the OLD pod envelope (R 50.3 + 0.6 bulge, +0.1 mm) as a solid tool and CUT it from pod_wing_v5 -> only the two
     wing halves (with their aileron recesses, servo pockets, tip blocks) remain, root faces shaped like the old pod surface
  2. Move -10 mm in z: the halves, spars, aileron hinge rods / servos / arms / pushrods (airframe_fixed), ailerons + horns
     (aileron_R/L components). Joints ride along.
Then (separate scripts): pod_v6 (Ø100) + a 140 mm centre wing piece at datum z 21.25 are built in root by the existing
generators, moved into airframe_fixed and joined to the halves.
Writes outputs/fusion/fz_center_A.py
"""
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import build_pod_v5 as P5  # noqa: E402

DZ = -10.0
st = P5.stations()                        # default constants = the OLD pod (R 50.3, bulge 0.6)
st[:, 1] += 0.1                           # a hair larger so the whole old shell goes
S = r'''import adsk.core, adsk.fusion
STATIONS = __ST__
Y_END, DZ = __YEND__, __DZ__
FIXED_MOVE = ['pod_wing_v5', 'spar_front_14x12', 'spar_rear_12x10', 'hinge_rod_R', 'hinge_rod_L', 'servo_9g_R', 'servo_9g_L', 'servo_arm_R', 'servo_arm_L', 'pushrod_R', 'pushrod_L']
def P(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    comp = occs['airframe_fixed'].component; feats = comp.features
    def cb(name):
        for b in comp.bRepBodies:
            if b.name == name: return b
        return None
    body = cb('pod_wing_v5')
    if body is None or abs(body.volume - 6766.7) > 2.0: print('ABORT: pod_wing_v5 not in the v22 state', body.volume if body else None); return
    # 1. old envelope solid (component sketch + revolve), then cut
    sk = comp.sketches.add(comp.yZConstructionPlane); sk.name = 'old_pod_envelope'
    col = adsk.core.ObjectCollection.create()
    for y, r in STATIONS: col.add(sk.modelToSketchSpace(P(0, y, r)))
    spl = sk.sketchCurves.sketchFittedSplines.add(col)
    l_end = sk.sketchCurves.sketchLines.addByTwoPoints(spl.endSketchPoint, sk.modelToSketchSpace(P(0, Y_END + 0.1, 0.0)))
    sk.sketchCurves.sketchLines.addByTwoPoints(l_end.endSketchPoint, spl.startSketchPoint)
    pr = max((sk.profiles.item(i) for i in range(sk.profiles.count)), key=lambda p: p.areaProperties().area)
    ri = feats.revolveFeatures.createInput(pr, comp.yConstructionAxis, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    ri.setAngleExtent(False, adsk.core.ValueInput.createByReal(2*3.141592653589793))
    tool = feats.revolveFeatures.add(ri).bodies.item(0); tool.name = 'tmp_old_envelope'
    tools = adsk.core.ObjectCollection.create(); tools.add(tool)
    ci = feats.combineFeatures.createInput(cb('pod_wing_v5'), tools); ci.operation = adsk.fusion.FeatureOperations.CutFeatureOperation; ci.isKeepToolBodies = False
    feats.combineFeatures.add(ci)
    body = cb('pod_wing_v5'); bb = body.boundingBox
    print('after envelope cut: vol %.1f cm3 (wing halves), lumps %d, x[%.0f,%.0f] z[%.1f,%.1f]' % (body.volume, body.lumps.count, bb.minPoint.x*10, bb.maxPoint.x*10, bb.minPoint.z*10, bb.maxPoint.z*10))
    # 2. move -10 mm
    T = adsk.core.Matrix3D.create(); T.translation = adsk.core.Vector3D.create(0, 0, DZ/10.0)
    def move(c, names):
        col = adsk.core.ObjectCollection.create(); found = []
        for b in c.bRepBodies:
            if b.name in names: col.add(b); found.append(b.name)
        if col.count:
            mi = c.features.moveFeatures.createInput2(col); mi.defineAsFreeMove(T); c.features.moveFeatures.add(mi)
        return found
    print('moved (fixed):', move(comp, FIXED_MOVE))
    for tag in ('R', 'L'):
        print('moved (aileron_%s):' % tag, move(occs['aileron_' + tag].component, ['aileron_' + tag, 'horn_' + tag]))
    body = cb('pod_wing_v5'); bb = body.boundingBox
    print('halves now z[%.1f,%.1f] | timeline %d | joints %d' % (bb.minPoint.z*10, bb.maxPoint.z*10, des.timeline.count, root.asBuiltJoints.count))
'''
out = ROOT / "outputs" / "fusion"
lit = "[\n" + ",\n".join("[%.4f, %.4f]" % (y, r) for y, r in st) + "\n]"
(out / "fz_center_A.py").write_text(S.replace("__ST__", lit).replace("__YEND__", str(P5.Y_END)).replace("__DZ__", str(DZ)), encoding="utf-8")
print("wrote", out / "fz_center_A.py", "| old envelope R %.1f (+0.1), bulge %.1f" % (P5.R, P5.BULGE))
