import adsk.core, adsk.fusion
# inner radius is now 45: camera up 3 mm (corners r 43.9), FC placeholder 90x60x20 -> 60x60x20 at the same station (corners r 39)
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def bbs(b):
    bb = b.boundingBox; return 'x[%.0f,%.0f] y[%.0f,%.0f] z[%.1f,%.1f]' % (bb.minPoint.x*10, bb.maxPoint.x*10, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    tmp = adsk.fusion.TemporaryBRepManager.get(); feats = root.features
    cam = [b for b in root.bRepBodies if b.name.split(' (')[0] == 'camera_gimbal_60x60' and b.isVisible][0]
    col = adsk.core.ObjectCollection.create(); col.add(cam)
    mi = feats.moveFeatures.createInput2(col); mi.defineAsTranslateXYZ(adsk.core.ValueInput.createByReal(0), adsk.core.ValueInput.createByReal(0), adsk.core.ValueInput.createByReal(0.3), True)
    feats.moveFeatures.add(mi).name = 'camera_up_3'
    print('camera ->', bbs(cam))
    for b in root.bRepBodies:
        if b.name.split(' (')[0] == 'fc_gps_board' and b.isVisible: b.name = 'old10_fc_gps_board'; b.isVisible = False
    obb = adsk.core.OrientedBoundingBox3D.create(Pt(0, 410.0, -15.0), adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0), 6.0, 6.0, 2.0)
    bf = feats.baseFeatures.add(); bf.startEdit()
    try: fc = root.bRepBodies.add(tmp.createBox(obb), bf); fc.name = 'fc_rx_telemetry_60x60x20'
    finally: bf.finishEdit()
    print('fc ->', bbs(bf.bodies.item(bf.bodies.count - 1)))
    IN = adsk.fusion.PointContainment.PointInsidePointContainment
    occ = [root.occurrences.item(i) for i in range(root.occurrences.count) if root.occurrences.item(i).component.name == 'airframe_fixed'][0]
    pw = [b for b in occ.component.bRepBodies if b.name.split(' (')[0] == 'pod_wing_v5' and b.isVisible][0]
    hits = []
    for name in ('battery_6S2P_21700', 'camera_gimbal_60x60', 'esc_pdb', 'fc_rx_telemetry_60x60x20'):
        b = [x for x in root.bRepBodies if x.name.split(' (')[0] == name and x.isVisible][0]; bb = b.boundingBox
        corners = [(x, y, z) for x in (bb.minPoint.x*10, bb.maxPoint.x*10) for y in (bb.minPoint.y*10, bb.maxPoint.y*10) for z in (bb.minPoint.z*10, bb.maxPoint.z*10)]
        inside_wall = sum(1 for c in corners if pw.pointContainment(Pt(*c)) == IN)
        hits.append((name, inside_wall))
    print('corners inside the pod wall (should be 0):', hits)
