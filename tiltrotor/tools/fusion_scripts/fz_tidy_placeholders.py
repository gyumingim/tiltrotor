# Placeholder tidy (v23 -> v24): motor mounts sit on the boom (were floating 3 mm), nacelle domes trimmed below the prop
# plane (they poked 5.7 mm through the disc), leg clamps moved to the leg stations (were 45 mm aft).
import adsk.core, adsk.fusion
DZ_MOUNT = -3.0
DISC_Z0 = 50.3 + DZ_MOUNT           # disc bottom after the move -> 47.3; trim domes above 45.5
DOME_CUT_Z = DISC_Z0 - 1.8
DY_CLAMP = -45.0
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    feats = root.features; tmp = adsk.fusion.TemporaryBRepManager.get()
    m = root.bRepBodies.itemByName('mount_lift_FR')
    if m is None or abs(m.boundingBox.minPoint.z*10 - 12.3) > 0.3: print('ABORT: mounts not at the expected height', m.boundingBox.minPoint.z*10 if m else None); return
    def move(names, dx, dy, dz):
        col = adsk.core.ObjectCollection.create(); n = 0
        for b in root.bRepBodies:
            if b.name in names: col.add(b); n += 1
        T = adsk.core.Matrix3D.create(); T.translation = adsk.core.Vector3D.create(dx/10.0, dy/10.0, dz/10.0)
        mi = feats.moveFeatures.createInput2(col); mi.defineAsFreeMove(T); feats.moveFeatures.add(mi); return n
    tags = ['FR', 'RR', 'FL', 'RL']
    n1 = move(['mount_lift_' + t for t in tags] + ['motor_lift_4010_' + t for t in tags] + ['disc_lift_13in_' + t for t in tags] + ['nacelle_' + t for t in tags], 0, 0, DZ_MOUNT)
    n2 = move(['clamp_leg_' + t for t in tags], 0, DY_CLAMP, 0)
    # trim the domes: cut everything above DOME_CUT_Z with a big box (base-feature tool, combine cut)
    n3 = 0
    for t in tags:
        nac = root.bRepBodies.itemByName('nacelle_' + t)
        if nac is None: continue
        bb = nac.boundingBox; cx, cy = (bb.minPoint.x + bb.maxPoint.x)*5, (bb.minPoint.y + bb.maxPoint.y)*5
        obb = adsk.core.OrientedBoundingBox3D.create(Pt(cx, cy, DOME_CUT_Z + 20.0), adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0), 8.0, 8.0, 4.0)
        bf = feats.baseFeatures.add(); bf.startEdit()
        try: tool = root.bRepBodies.add(tmp.createBox(obb), bf); tool.name = 'tmp_domecut'
        finally: bf.finishEdit()
        tool = bf.bodies.item(0)
        col = adsk.core.ObjectCollection.create(); col.add(tool)
        ci = feats.combineFeatures.createInput(root.bRepBodies.itemByName('nacelle_' + t), col); ci.operation = adsk.fusion.FeatureOperations.CutFeatureOperation; ci.isKeepToolBodies = False
        feats.combineFeatures.add(ci); n3 += 1
    m = root.bRepBodies.itemByName('mount_lift_FR'); nac = root.bRepBodies.itemByName('nacelle_FR'); d = root.bRepBodies.itemByName('disc_lift_13in_FR'); c = root.bRepBodies.itemByName('clamp_leg_FR')
    print('moved %d motor-group bodies by %.0f, %d clamps by %.0f in Y, %d domes trimmed | mount z[%.1f,%.1f] (boom top 9.3) | nacelle top %.1f vs disc bottom %.1f | clamp y[%.0f,%.0f] (leg at 97)' % (
        n1, DZ_MOUNT, n2, DY_CLAMP, n3, m.boundingBox.minPoint.z*10, m.boundingBox.maxPoint.z*10, nac.boundingBox.maxPoint.z*10, d.boundingBox.minPoint.z*10, c.boundingBox.minPoint.y*10, c.boundingBox.maxPoint.y*10))
