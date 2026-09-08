import adsk.core, adsk.fusion
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent; feats = root.features
    bat = [b for b in root.bRepBodies if b.name.split(' (')[0] == 'battery_6S2P_21700' and b.isVisible][0]
    col = adsk.core.ObjectCollection.create(); col.add(bat)
    mi = feats.moveFeatures.createInput2(col); mi.defineAsTranslateXYZ(adsk.core.ValueInput.createByReal(0), adsk.core.ValueInput.createByReal(0.8), adsk.core.ValueInput.createByReal(0), True)
    feats.moveFeatures.add(mi).name = 'battery_aft_8'
    bb = bat.boundingBox; print('battery -> y[%.0f,%.0f]' % (bb.minPoint.y*10, bb.maxPoint.y*10))
    occ = [root.occurrences.item(i) for i in range(root.occurrences.count) if root.occurrences.item(i).component.name == 'airframe_fixed'][0]
    pw = [b for b in occ.component.bRepBodies if b.name.split(' (')[0] == 'pod_wing_v5' and b.isVisible][0]
    IN = adsk.fusion.PointContainment.PointInsidePointContainment
    corners = [(x, y, z) for x in (bb.minPoint.x*10, bb.maxPoint.x*10) for y in (bb.minPoint.y*10, bb.maxPoint.y*10) for z in (bb.minPoint.z*10, bb.maxPoint.z*10)]
    print('battery corners inside the wall:', sum(1 for c in corners if pw.pointContainment(Pt(*c)) == IN))
