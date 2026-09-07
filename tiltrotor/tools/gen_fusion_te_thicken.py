# -*- coding: utf-8 -*-
"""Thicken the wing trailing edge in place (v24 -> v26): TE 2.5 -> TE_NEW mm (user: "날개 뒷쪽 5 mm").

The wing is fused into pod_wing_v5 and the ailerons are separate bodies, so the section is not rebuilt. A wedge body is made
in root: extrude(new section, TE_NEW) minus extrude(old section offset INWARD by 0.3 mm) so the wedge overlaps the existing
surfaces by 0.3 mm (a wedge cut exactly at the old surface gives coincident faces and the join fails: ASM_EDGECOIN),
restricted to Y >= 500 (aft ~18 % chord, clear of the hinge recess and the servo pockets). It is then SPLIT at the
eight planes x = +-750, +-750.5, +-959.5, +-960 (cuts alone leave one multi-lump body and did not trim reliably), the four
0.5 mm gap slivers are hidden, and the pieces are joined: centre + tips -> pod_wing_v5 (airframe_fixed), 750.5..959.5 ->
aileron_R / aileron_L. Writes outputs/fusion/fz_te_thicken.py
"""
import math, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
TE_NEW = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
TE_OLD, DATUM_Z, INSET, Y_MIN = 2.5, 21.25, 0.3, 500.0
sys.argv = [sys.argv[0], str(TE_OLD), str(DATUM_Z)]
import gen_fusion_wing_te as W  # noqa: E402
from gen_fusion_root_fairing import closed_section, offset_loop  # noqa: E402

def new_section():
    W.TE_H = TE_NEW
    pts, _ = W.section_points(); poles, knots, deg = W.bspline(pts)
    te_mid = 0.5 * (pts[0] + pts[-1]); u = np.array([math.cos(math.radians(W.INC_DEG)), -math.sin(math.radians(W.INC_DEG))])
    return poles, knots, deg, te_mid + (TE_NEW / 2) * u

def old_inner():
    W.TE_H = TE_OLD
    pts, _ = W.section_points(); loop = closed_section(np.asarray(pts))
    Q = offset_loop(loop, -INSET, -INSET, 0.0)
    u = np.array([math.cos(math.radians(W.INC_DEG)), -math.sin(math.radians(W.INC_DEG))])
    return np.roll(Q, -int(np.argmax(Q @ u)), axis=0)

def main():
    pn, kn, dn, an = new_section(); Qi = old_inner()
    S = r'''import adsk.core, adsk.fusion
NEW = (__PN__, __KN__, __DN__, __AN__)
INNER = __QI__
Y_MIN = __YMIN__
SPLITS = [750.0, 750.5, 959.5, 960.0, -750.0, -750.5, -959.5, -960.0]
def P(y, z): return adsk.core.Point3D.create(0.0, y/10.0, z/10.0)
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    feats = root.features; tmp = adsk.fusion.TemporaryBRepManager.get()
    if root.sketches.itemByName('te_section_new'): print('ABORT: already done'); return
    occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    def extrude_profile(sk, name):
        pr = max((sk.profiles.item(i) for i in range(sk.profiles.count)), key=lambda p: p.areaProperties().area)
        inp = feats.extrudeFeatures.createInput(pr, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        inp.setSymmetricExtent(adsk.core.ValueInput.createByReal(200.0), True)
        b = feats.extrudeFeatures.add(inp).bodies.item(0); b.name = name; return b
    poles, knots, deg, arc_mid = NEW
    sk = root.sketches.add(root.yZConstructionPlane); sk.name = 'te_section_new'
    cps = [sk.modelToSketchSpace(P(y, z)) for y, z in poles]
    spl = sk.sketchCurves.sketchFittedSplines.addByNurbsCurve(adsk.core.NurbsCurve3D.createNonRational(cps, deg, knots, False))
    sk.sketchCurves.sketchArcs.addByThreePoints(spl.endSketchPoint, sk.modelToSketchSpace(P(arc_mid[0], arc_mid[1])), spl.startSketchPoint)
    a = extrude_profile(sk, 'te_new_solid')
    sk2 = root.sketches.add(root.yZConstructionPlane); sk2.name = 'te_section_old_inner'
    col = adsk.core.ObjectCollection.create()
    for y, z in INNER: col.add(sk2.modelToSketchSpace(P(y, z)))
    s2 = sk2.sketchCurves.sketchFittedSplines.add(col); s2.isClosed = True
    b = extrude_profile(sk2, 'te_old_inner_solid')
    va, vb = a.volume, b.volume
    col = adsk.core.ObjectCollection.create(); col.add(b)
    ci = feats.combineFeatures.createInput(a, col); ci.operation = adsk.fusion.FeatureOperations.CutFeatureOperation; ci.isKeepToolBodies = False
    feats.combineFeatures.add(ci)
    wedge = root.bRepBodies.itemByName('te_new_solid'); wedge.name = 'te_wedge'
    # keep only the aft region Y >= Y_MIN (intersect with a slab)
    obb = adsk.core.OrientedBoundingBox3D.create(Pt(0.0, Y_MIN + 60.0, 20.0), adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0), 210.0, 12.0, 20.0)
    bf = feats.baseFeatures.add(); bf.startEdit()
    try: t = root.bRepBodies.add(tmp.createBox(obb), bf); t.name = 'tmp_slab'
    finally: bf.finishEdit()
    col = adsk.core.ObjectCollection.create(); col.add(bf.bodies.item(0))
    ci = feats.combineFeatures.createInput(root.bRepBodies.itemByName('te_wedge'), col); ci.operation = adsk.fusion.FeatureOperations.IntersectFeatureOperation; ci.isKeepToolBodies = False
    feats.combineFeatures.add(ci)
    w = root.bRepBodies.itemByName('te_wedge'); bb = w.boundingBox
    print('wedge: %.1f - %.1f -> %.1f cm3 aft of Y %.0f, y[%.1f,%.1f] z[%.1f,%.1f], lumps %d' % (va, vb, w.volume, Y_MIN, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10, w.lumps.count))
    for xm in SPLITS:
        pin = root.constructionPlanes.createInput(); pin.setByOffset(root.yZConstructionPlane, adsk.core.ValueInput.createByReal(xm/10.0)); pl = root.constructionPlanes.add(pin); pl.name = 'te_split_%+.1f' % xm
        target = None
        for cand in root.bRepBodies:
            if cand.name.startswith('te_wedge'):
                cb = cand.boundingBox
                if cb.minPoint.x*10 < xm < cb.maxPoint.x*10: target = cand
        feats.splitBodyFeatures.add(feats.splitBodyFeatures.createInput(target, pl, True))
    def bx(c): return (c.boundingBox.minPoint.x*10, c.boundingBox.maxPoint.x*10)
    pieces = [c for c in root.bRepBodies if c.name.startswith('te_wedge')]
    print('pieces:', [(c.name, '%.1f..%.1f' % bx(c), round(c.volume, 2)) for c in pieces])
    def owner(c):
        x0, x1 = bx(c); w = x1 - x0
        if w < 1.0: return 'gap', None
        if x1 <= 750.1 and x0 >= -750.1: return 'airframe_fixed', 'pod_wing_v5'
        if x0 >= 959.9 or x1 <= -959.9: return 'airframe_fixed', 'pod_wing_v5'
        if x0 >= 750.4 and x1 <= 959.6: return 'aileron_R', 'aileron_R'
        if x1 <= -750.4 and x0 >= -959.6: return 'aileron_L', 'aileron_L'
        return None, None
    plan = [(c.name, owner(c)) for c in pieces]; print('plan:', plan)
    for name, (compname, target_name) in plan:
        c = [q for q in root.bRepBodies if q.name == name][0]
        if compname == 'gap': c.isVisible = False; c.name = 'te_gap_sliver_ignore'; continue
        if compname is None: print('UNASSIGNED', name); continue
        c.moveToComponent(occs[compname]); comp = occs[compname].component
        tgt = [x for x in comp.bRepBodies if x.name == target_name][0]; tool = [x for x in comp.bRepBodies if x.name == name][0]
        col = adsk.core.ObjectCollection.create(); col.add(tool)
        ci = comp.features.combineFeatures.createInput(tgt, col); ci.operation = adsk.fusion.FeatureOperations.JoinFeatureOperation; ci.isKeepToolBodies = False
        comp.features.combineFeatures.add(ci)
    for compname, target_name in (('airframe_fixed', 'pod_wing_v5'), ('aileron_R', 'aileron_R'), ('aileron_L', 'aileron_L')):
        for x in occs[compname].component.bRepBodies:
            if x.name == target_name: bb = x.boundingBox; print('%s: vol %.1f cm3 lumps %d y max %.2f' % (target_name, x.volume, x.lumps.count, bb.maxPoint.y*10))
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('root leftovers:', [c.name for c in root.bRepBodies if c.name.startswith('te_')], '| bodies', n_all, '| timeline', des.timeline.count, '| joints', root.asBuiltJoints.count)
'''
    rep = {"__PN__": "[\n" + ",\n".join("[%.5f, %.5f]" % (y, z) for y, z in pn) + "\n]", "__KN__": "[\n" + ",\n".join("%.9f" % t for t in kn) + "\n]",
           "__DN__": str(dn), "__AN__": "(%.5f, %.5f)" % tuple(an), "__QI__": "[\n" + ",\n".join("(%.4f, %.4f)" % (y, z) for y, z in Qi) + "\n]", "__YMIN__": str(Y_MIN)}
    for k, v in rep.items(): S = S.replace(k, v)
    out = ROOT / "outputs" / "fusion"; (out / "fz_te_thicken.py").write_text(S, encoding="utf-8")
    print("TE %.1f -> %.1f mm, inner offset %.1f, aft of Y %.0f, %d inner pts; wrote %s" % (TE_OLD, TE_NEW, INSET, Y_MIN, len(Qi), out / "fz_te_thicken.py"))

if __name__ == "__main__":
    main()
