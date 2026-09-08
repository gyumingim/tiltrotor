import adsk.core, adsk.fusion, math
# Booms Ø18x16 -> Ø25x23 (user 2026-09-08). Axis lowered 3.5 mm (z 0.3 -> -3.2) so the crown stays at 9.45 under the wing
# (wing lower skin at z 12.0) and under the mounts/fin roots. New: tube bodies, cone caps, wing saddles, leg clamps; the
# tail_loop saddles are re-cut with the Ø25.3 tube. Old bodies retired as old10_*.
OD, ID, CLR = 25.0, 23.0, 0.3
ZB, X = -3.2, 420.0
Y0, Y1, YCONE = 65.0, 1075.0, 1130.0
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def bbs(b):
    bb = b.boundingBox; return 'x[%.1f,%.1f] y[%.1f,%.1f] z[%.1f,%.1f] vol %.1f faces %d' % (bb.minPoint.x*10, bb.maxPoint.x*10, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10, b.volume, b.faces.count)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    tmp = adsk.fusion.TemporaryBRepManager.get()
    occ = [root.occurrences.item(i) for i in range(root.occurrences.count) if root.occurrences.item(i).component.name == 'airframe_fixed'][0]; comp = occ.component; feats = comp.features
    def body(name, c=None):
        for b in (c or comp).bRepBodies:
            if b.name.split(' (')[0] == name and b.isVisible: return b
        raise RuntimeError(name)
    if any(b.name.split(' (')[0] == 'boom_R_25x23' and b.isVisible for b in comp.bRepBodies): print('ABORT: already done'); return
    def tmpbody(shape, name):
        bf = feats.baseFeatures.add(); bf.startEdit()
        try: b = comp.bRepBodies.add(shape, bf); b.name = name
        finally: bf.finishEdit()
        return bf.bodies.item(bf.bodies.count - 1)
    def combine(target, tool, op, keep=False):
        col = adsk.core.ObjectCollection.create(); col.add(tool)
        ci = feats.combineFeatures.createInput(target if not isinstance(target, str) else body(target), col); ci.operation = op; ci.isKeepToolBodies = keep
        return feats.combineFeatures.add(ci)
    JOIN, CUT = adsk.fusion.FeatureOperations.JoinFeatureOperation, adsk.fusion.FeatureOperations.CutFeatureOperation
    def cyl(p0, r0, p1, r1=None): return tmp.createCylinderOrCone(Pt(*p0), r0/10.0, Pt(*p1), (r0 if r1 is None else r1)/10.0)
    def box(cx, cy, cz, lx, ly, lz):
        obb = adsk.core.OrientedBoundingBox3D.create(Pt(cx, cy, cz), adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0), lx/10.0, ly/10.0, lz/10.0); return tmp.createBox(obb)
    # ---- 1. retire ----
    n = 0
    for c in (comp, root):
        for b in c.bRepBodies:
            base = b.name.split(' (')[0]
            if b.isVisible and (base in ('boom_R_18x16', 'boom_L_18x16', 'boom_cone_R', 'boom_cone_L', 'saddle_R', 'saddle_L') or base.startswith('clamp_leg_')):
                b.name = 'old10_' + base; b.isVisible = False; n += 1
    print('retired', n)
    # ---- 2. booms (tubes) + cones ----
    for s, tag in ((1, 'R'), (-1, 'L')):
        x = s*X
        tube = cyl((x, Y0, ZB), OD/2, (x, Y1, ZB)); tmp.booleanOperation(tube, cyl((x, Y0 - 1.0, ZB), ID/2, (x, Y1 + 1.0, ZB)), adsk.fusion.BooleanTypes.DifferenceBooleanType)
        tmpbody(tube, 'boom_%s_25x23' % tag)
        tmpbody(cyl((x, Y1, ZB), OD/2, (x, YCONE, ZB), 1.0), 'boom_cone_' + tag)
        # ---- 3. tail loop saddle re-cut with the Ø25.3 tube ----
        combine('tail_loop', tmpbody(cyl((x, 880.0, ZB), (OD + CLR)/2, (x, 1085.0, ZB)), 'tmp_tube'), CUT)
        # ---- 4. wing saddle: cradle 34 wide, z -18..12.5, groove Ø25.3, top trimmed by the wing skin ----
        sad = tmpbody(box(x, 435.5, -2.75, 34.0, 201.0, 30.5), 'saddle_' + tag)
        combine(sad, tmpbody(cyl((x, 330.0, ZB), (OD + CLR)/2, (x, 541.0, ZB)), 'tmp_groove'), CUT)
        combine('saddle_' + tag, body('pod_wing_v5'), CUT, keep=True)
        print('saddle_%s:' % tag, bbs(body('saddle_' + tag)))
        # ---- 5. leg clamps: lower cradles under the boom (the motor mount plate closes the top) ----
        for yc, pos in ((97.0, 'F'), (685.0, 'R')):
            name = 'clamp_leg_%s%s' % (pos, tag)
            cl = tmpbody(box(x, yc, -11.1, 34.0, 24.0, 19.8), name)
            combine(cl, tmpbody(cyl((x, yc - 13.0, ZB), (OD + CLR)/2, (x, yc + 13.0, ZB)), 'tmp_bore'), CUT)
            print('%s:' % name, bbs(body(name)))
    print('boom_R_25x23:', bbs(body('boom_R_25x23')), '| cone:', bbs(body('boom_cone_R')), '| tail_loop:', bbs(body('tail_loop')))
    print('timeline', des.timeline.count)
