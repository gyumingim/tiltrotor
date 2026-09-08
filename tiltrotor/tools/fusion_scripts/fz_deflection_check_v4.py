import adsk.core, adsk.fusion, math
# rotate temp copies of each control surface (+ its horn) about its hinge axis by +-25 deg and intersect with the fixed tail bodies
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    tmp = adsk.fusion.TemporaryBRepManager.get()
    occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    def vis(comp): return [b for b in comp.bRepBodies if b.isVisible and b.volume > 0.005]
    fixed = [b for b in vis(occs['airframe_fixed'].component) if b.boundingBox.maxPoint.y*10 > 850 and not b.name.startswith(('pushrod', 'servo_arm'))]
    surfaces = {'elevator_R': ((0.0, 1028.5, 261.55), (1, 0, 0)), 'elevator_L': ((0.0, 1028.5, 261.55), (1, 0, 0)),
                'rudder_R': ((420.0, 1024.13, 11.59), (0, 0.017452, 0.99985)), 'rudder_L': ((-420.0, 1024.13, 11.59), (0, 0.017452, 0.99985))}
    others = {n: vis(occs[n].component) for n in surfaces}
    worst = []
    for name, (A, D) in surfaces.items():
        moving = others[name]
        for deg in (25.0, -25.0):
            m = adsk.core.Matrix3D.create(); m.setToRotation(math.radians(deg), adsk.core.Vector3D.create(*D), Pt(*A))
            hits = []
            for mb in moving:
                cm = tmp.copy(mb); tmp.transform(cm, m)
                targets = [(b.name, b) for b in fixed] + [(o.name, o) for n2, bl in others.items() if n2 != name for o in bl]
                for tn, tb in targets:
                    bb1, bb2 = cm.boundingBox, tb.boundingBox
                    if bb1.maxPoint.x < bb2.minPoint.x or bb2.maxPoint.x < bb1.minPoint.x or bb1.maxPoint.y < bb2.minPoint.y or bb2.maxPoint.y < bb1.minPoint.y or bb1.maxPoint.z < bb2.minPoint.z or bb2.maxPoint.z < bb1.minPoint.z: continue
                    try:
                        ct = tmp.copy(tb); tmp.booleanOperation(ct, tmp.copy(cm), adsk.fusion.BooleanTypes.IntersectionBooleanType); v = ct.volume
                    except Exception: v = -1
                    if v > 0.001 or v < 0: hits.append((mb.name, tn, v))
            print('%-11s %+3.0f deg: %s' % (name, deg, ', '.join('%s x %s %.3f cm3' % h for h in hits) if hits else 'no interference'))
            worst += hits
    print('total interference pairs:', len(worst))
