import adsk.core, adsk.fusion
# pod wall 1.2 -> 5.0 mm (user: "몸통안쪽은 두께 5mm으로 쉘"): thicken the inner cavity face inward by 3.8 mm (join)
ADD = 3.8
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def ext(bb): return tuple((getattr(bb.maxPoint, a) - getattr(bb.minPoint, a))*10 for a in 'xyz')
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    occ = [root.occurrences.item(i) for i in range(root.occurrences.count) if root.occurrences.item(i).component.name == 'airframe_fixed'][0]; comp = occ.component; feats = comp.features
    pw = [b for b in comp.bRepBodies if b.name.split(' (')[0] == 'pod_wing_v5' and b.isVisible][0]
    inner = [f for f in pw.faces if f.geometry.objectType.split('::')[-1] == 'NurbsSurface' and 96.5 < ext(f.boundingBox)[0] < 98.5 and ext(f.boundingBox)[1] > 800]
    print('inner cavity faces:', [(round(f.area, 1), round(ext(f.boundingBox)[0], 1)) for f in inner])
    if len(inner) != 1: raise RuntimeError('expected one inner face')
    v0 = pw.volume
    tmp = adsk.fusion.TemporaryBRepManager.get()
    surf = tmp.copy(inner[0])
    bf = feats.baseFeatures.add(); bf.startEdit()
    try: sb = comp.bRepBodies.add(surf, bf); sb.name = 'aux_pod_inner_surface'
    finally: bf.finishEdit()
    sb = bf.bodies.item(bf.bodies.count - 1); print('surface body faces', sb.faces.count, 'isSolid', sb.isSolid)
    col = adsk.core.ObjectCollection.create()
    for i in range(sb.faces.count): col.add(sb.faces.item(i))
    def try_thicken(sign):
        ti = feats.thickenFeatures.createInput(col, adsk.core.ValueInput.createByReal(sign*ADD/10.0), False, adsk.fusion.FeatureOperations.JoinFeatureOperation, True)
        return feats.thickenFeatures.add(ti)
    tf = try_thicken(1.0); tf.name = 'pod_wall_5mm'
    pw1 = [b for b in comp.bRepBodies if b.name.split(' (')[0] == 'pod_wing_v5' and b.isVisible][0]
    if pw1.volume - v0 < 300:
        print('thicken went outward (%+.1f cm3) -> redo with the opposite sign' % (pw1.volume - v0)); tf.deleteMe(); tf = try_thicken(-1.0); tf.name = 'pod_wall_5mm'
    sb.isVisible = False
    pw = [b for b in comp.bRepBodies if b.name.split(' (')[0] == 'pod_wing_v5' and b.isVisible][0]
    print('pod_wing_v5 volume %.1f -> %.1f cm3 (%+.1f); expected about +850 if the liner went inward' % (v0, pw.volume, pw.volume - v0))
    IN = adsk.fusion.PointContainment.PointInsidePointContainment
    for y in (0, 200, 300, 600):
        rs = [r for r in [40 + i*0.25 for i in range(44)] if pw.pointContainment(Pt(0, y, -r)) == IN]
        print('   Y %4d: wall from r %.2f to %.2f (bottom)' % (y, min(rs) if rs else -1, max(rs) if rs else -1))
    print('timeline', des.timeline.count)
