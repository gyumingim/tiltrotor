# Fusion MCP script: pusher placeholder 4110 (Ø41.5) -> 5008/5010 class (Ø56 x 26, 340 KV) so the Ø58.5 pod ring stays.
import adsk.core, adsk.fusion
D, L, Y0, PROP_R, SPIN_R = 56.0, 26.0, 770.0, 190.5, 22.0
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    feats = root.features; tmp = adsk.fusion.TemporaryBRepManager.get()
    if root.bRepBodies.itemByName('motor_pusher_5008'): print('ABORT: done'); return
    old = ['motor_pusher_4110', 'spinner_plate_15in', 'prop_disc_15in', 'spinner_15in']; n = 0
    for bf in list(feats.baseFeatures):
        names = [bf.bodies.item(k).name for k in range(bf.bodies.count)]
        if names and all(x in old for x in names): n += 1 if bf.deleteMe() else 0
    print('old pusher base features deleted:', n)
    def cyl(p0, p1, r0, r1=None): return tmp.createCylinderOrCone(Pt(*p0), r0/10.0, Pt(*p1), (r0 if r1 is None else r1)/10.0)
    def rootbody(shape, name):
        bf = feats.baseFeatures.add(); bf.startEdit()
        try: b = root.bRepBodies.add(shape, bf); b.name = name
        finally: bf.finishEdit()
    rootbody(cyl((0, Y0, 0), (0, Y0 + L, 0), D/2), 'motor_pusher_5008')
    rootbody(cyl((0, Y0 + L + 1.0, 0), (0, Y0 + L + 6.0, 0), SPIN_R), 'spinner_plate_15in')
    rootbody(cyl((0, Y0 + L + 7.0, 0), (0, Y0 + L + 8.5, 0), PROP_R), 'prop_disc_15in')
    rootbody(cyl((0, Y0 + L + 8.5, 0), (0, Y0 + L + 60.5, 0), SPIN_R, 0.2), 'spinner_15in')
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('pusher 5008 placed: bell Ø%.0f x %.0f at Y %.0f..%.0f, prop at Y %.1f | bodies %d' % (D, L, Y0, Y0 + L, Y0 + L + 7.75, n_all))
