import adsk.core, adsk.fusion, math
# Pod hatches (user 2026-09-08 "몸통 뚜껑"): each hatch = the shell piece inside an angular sector x Y range, cut out of
# pod_wing_v5 with a 0.5 mm gap (sector +-0.6 deg wider, Y +-0.5 longer). Lips/latches are left to the user.
HATCHES = [('pod_hatch_top', 'top', 60.0, -20.0, 295.0), ('pod_window_camera', 'bottom', 45.0, 125.0, 225.0), ('pod_hatch_fc', 'bottom', 50.0, 365.0, 455.0)]
GAP_DEG, GAP_MM, R_TRI = 0.6, 0.5, 150.0
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def V(mm): return adsk.core.ValueInput.createByReal(mm/10.0)
def bbs(b):
    bb = b.boundingBox; return 'x[%.1f,%.1f] y[%.1f,%.1f] z[%.1f,%.1f] vol %.2f faces %d' % (bb.minPoint.x*10, bb.maxPoint.x*10, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10, b.volume, b.faces.count)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    occ = [root.occurrences.item(i) for i in range(root.occurrences.count) if root.occurrences.item(i).component.name == 'airframe_fixed'][0]; comp = occ.component; feats = comp.features
    def body(name):
        for b in comp.bRepBodies:
            if b.name.split(' (')[0] == name and b.isVisible: return b
        raise RuntimeError(name)
    if any(b.name.split(' (')[0] == 'pod_hatch_top' and b.isVisible for b in comp.bRepBodies): print('ABORT: already done'); return
    def prism(name, side, half_deg, y0, y1):
        """triangular prism with its apex on the pod axis, sides at +-half_deg from +z (top) or -z (bottom), Y y0..y1"""
        ym = 0.5*(y0 + y1)
        pin = comp.constructionPlanes.createInput(); pin.setByOffset(comp.xZConstructionPlane, V(ym)); pl = comp.constructionPlanes.add(pin)
        sk = comp.sketches.add(pl); sk.name = 'hatch_' + name
        sgn = 1.0 if side == 'top' else -1.0
        a = math.radians(half_deg); p0 = sk.modelToSketchSpace(Pt(0, ym, 0)); p1 = sk.modelToSketchSpace(Pt(R_TRI*math.sin(a), ym, sgn*R_TRI*math.cos(a))); p2 = sk.modelToSketchSpace(Pt(-R_TRI*math.sin(a), ym, sgn*R_TRI*math.cos(a)))
        sk.sketchCurves.sketchLines.addByTwoPoints(p0, p1); sk.sketchCurves.sketchLines.addByTwoPoints(p1, p2); sk.sketchCurves.sketchLines.addByTwoPoints(p2, p0)
        pr = max((sk.profiles.item(i) for i in range(sk.profiles.count)), key=lambda p: p.areaProperties().area)
        ei = feats.extrudeFeatures.createInput(pr, adsk.fusion.FeatureOperations.NewBodyFeatureOperation); ei.setSymmetricExtent(V(y1 - y0), True)
        b = feats.extrudeFeatures.add(ei).bodies.item(0); b.name = name; sk.isVisible = False; return b
    def combine(target, tool, op, keep):
        col = adsk.core.ObjectCollection.create(); col.add(tool)
        ci = feats.combineFeatures.createInput(target, col); ci.operation = op; ci.isKeepToolBodies = keep
        return feats.combineFeatures.add(ci)
    INTER, CUT = adsk.fusion.FeatureOperations.IntersectFeatureOperation, adsk.fusion.FeatureOperations.CutFeatureOperation
    for name, side, half, y0, y1 in HATCHES:
        lid = prism(name, side, half, y0, y1)
        combine(lid, body('pod_wing_v5'), INTER, True)                       # lid = shell piece inside the sector
        cutter = prism('tmp_' + name, side, half + GAP_DEG, y0 - GAP_MM, y1 + GAP_MM)
        combine(body('pod_wing_v5'), cutter, CUT, False)                    # opening with a 0.5 mm gap all round
        print('%-18s %s' % (name, bbs(body(name))))
    print('pod_wing_v5:', bbs(body('pod_wing_v5')))
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('bodies', n_all, '| timeline', des.timeline.count)
