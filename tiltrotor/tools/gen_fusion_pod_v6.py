# -*- coding: utf-8 -*-
"""Pod v6 = pod v5 family with a clean Ø100.0 cylinder (R 50.0, no bulge), nose 250 ellipse, length 900, tail ring Ø58.5,
shell 1.2. Emits a Fusion script that only CREATES the body (sketch 'pod_profile_v6' -> revolve 'pod_v6' -> shell) in root;
nothing is deleted. Writes outputs/fusion/fz_pod_v6.py.
"""
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import build_pod_v5 as P5  # noqa: E402

P5.R, P5.BULGE = 50.0, 0.0
TAG = sys.argv[1] if len(sys.argv) > 1 else ""            # sketch name suffix so a re-run does not collide with an earlier pod_profile_v6
st = P5.stations()
S = r'''import adsk.core, adsk.fusion
STATIONS = __ST__
Y_END = __YEND__
def P(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    feats = root.features
    if root.bRepBodies.itemByName('pod_v6'): print('ABORT: pod_v6 exists in root'); return
    sk = root.sketches.add(root.yZConstructionPlane); sk.name = 'pod_profile_v6__TAG__'
    col = adsk.core.ObjectCollection.create()
    for y, r in STATIONS: col.add(sk.modelToSketchSpace(P(0, y, r)))
    spl = sk.sketchCurves.sketchFittedSplines.add(col)
    l_end = sk.sketchCurves.sketchLines.addByTwoPoints(spl.endSketchPoint, sk.modelToSketchSpace(P(0, Y_END, 0.0)))
    sk.sketchCurves.sketchLines.addByTwoPoints(l_end.endSketchPoint, spl.startSketchPoint)
    pr = max((sk.profiles.item(i) for i in range(sk.profiles.count)), key=lambda p: p.areaProperties().area)
    ri = feats.revolveFeatures.createInput(pr, root.yConstructionAxis, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    ri.setAngleExtent(False, adsk.core.ValueInput.createByReal(2*3.141592653589793))
    pod = feats.revolveFeatures.add(ri).bodies.item(0); pod.name = 'pod_v6'
    v_solid = pod.volume
    col2 = adsk.core.ObjectCollection.create(); col2.add(pod)
    si = feats.shellFeatures.createInput(col2, False); si.insideThickness = adsk.core.ValueInput.createByReal(0.12)
    feats.shellFeatures.add(si)
    pod = root.bRepBodies.itemByName('pod_v6'); bb = pod.boundingBox
    print('pod_v6: solid %.1f -> shell %.1f cm3, faces %d, x[%.1f,%.1f] y[%.1f,%.1f] z[%.1f,%.1f]' % (v_solid, pod.volume, pod.faces.count, bb.minPoint.x*10, bb.maxPoint.x*10, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10))
'''
out = ROOT / "outputs" / "fusion"; out.mkdir(parents=True, exist_ok=True)
lit = "[\n" + ",\n".join("[%.4f, %.4f]" % (y, r) for y, r in st) + "\n]"
(out / "fz_pod_v6.py").write_text(S.replace("__ST__", lit).replace("__YEND__", str(P5.Y_END)).replace("__TAG__", TAG), encoding="utf-8")
print("pod v6: R %.1f, bulge %.1f, %d stations, end r %.2f -> wrote %s" % (P5.R, P5.BULGE, len(st), st[-1, 1], out / "fz_pod_v6.py"))
