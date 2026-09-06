# Fusion MCP script (v20 -> v21): drag items from the mission check and the missing wing-boom link, as placeholders:
#  * leg fairings: elliptical sleeves 24 x 10 mm around each Ø8 leg (Cd 1.0 -> ~0.25)
#  * motor nacelles: domes Ø52 over the four lift motor cans (Cd 0.6 -> ~0.15)
#  * wing-boom saddles: blocks under the wing at x +-420 (Y 335..536) wrapping the boom (Ø18.3 bore) — the structural link
#  * servo pod lids: 1.2 mm plates closing the outboard pocket openings
import adsk.core, adsk.fusion, math
BOOM_X, BOOM_Z, BOOM_R = 420.0, 15.3, 9.15
LIFT_Y = (97.0, 685.0)
GROUND_Z, SPLAY = -230.5, 15.0
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    feats = root.features; tmp = adsk.fusion.TemporaryBRepManager.get()
    if root.bRepBodies.itemByName('saddle_R'): print('ABORT: done'); return
    def add(shape, name):
        bf = feats.baseFeatures.add(); bf.startEdit()
        try: b = root.bRepBodies.add(shape, bf); b.name = name
        finally: bf.finishEdit()
    def box(cx, cy, cz, lx, ly, lz):
        obb = adsk.core.OrientedBoundingBox3D.create(Pt(cx, cy, cz), adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0), lx/10.0, ly/10.0, lz/10.0)
        return tmp.createBox(obb)
    def cyl(p0, p1, r): return tmp.createCylinderOrCone(Pt(*p0), r/10.0, Pt(*p1), r/10.0)
    n = 0
    for s, side in ((1, 'R'), (-1, 'L')):
        x = s*BOOM_X
        # saddle: block under the wing chord, boom bore through it
        sad = box(x, 435.5, 13.0, 26.0, 201.0, 20.0)
        tmp.booleanOperation(sad, cyl((x, 300.0, BOOM_Z), (x, 570.0, BOOM_Z), BOOM_R), adsk.fusion.BooleanTypes.DifferenceBooleanType)
        add(sad, 'saddle_' + side); n += 1
        # servo pod lid on the outboard face (pod x extent +-13 from the fin plane)
        add(box(x + s*(13.0 - 0.6), 987.5, 19.5, 1.2, 75.0, 57.0), 'servo_pod_lid_' + side); n += 1
        for y, fr in zip(LIFT_Y, ('F', 'R')):
            tag = fr + side
            # nacelle dome over the motor can (mount top z 27.3 + 3 = 30.3, can to 57.3): sphere r 27 centred at can mid, cut below the plate
            dome = tmp.createSphere(Pt(x, y, 44.0), 2.7)
            tmp.booleanOperation(dome, box(x, y, 20.0, 80.0, 80.0, 20.6), adsk.fusion.BooleanTypes.DifferenceBooleanType)
            add(dome, 'nacelle_' + tag); n += 1
            # leg fairing: elliptical sleeve along the leg (major axis along Y = flow direction)
            top = Pt(x, y, BOOM_Z - BOOM_R + 4.0 - 6.0); foot = Pt(x + s*(11.0 - GROUND_Z) * math.tan(math.radians(SPLAY)), y, GROUND_Z + 8.0)
            try:
                sleeve = tmp.createEllipticalCylinderOrCone(top, 1.2, 0.5, foot, 1.2, 0.5, adsk.core.Vector3D.create(0, 1, 0))
            except Exception:
                sleeve = None
            if sleeve is None:
                L = math.hypot(foot.x - top.x, foot.z - top.z) * 10
                sleeve = box(x + s*0.5*(11.0 - GROUND_Z) * math.tan(math.radians(SPLAY)), y, 0.5 * (BOOM_Z - BOOM_R - 2.0 + GROUND_Z + 8.0), 10.0, 24.0, L * math.cos(math.radians(SPLAY)))
            add(sleeve, 'leg_fairing_' + tag); n += 1
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('added', n, 'placeholder bodies (saddles, lids, nacelles, leg fairings) | bodies total', n_all)
