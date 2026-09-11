import adsk.core, adsk.fusion, math
# lift props 13 -> 15 in, rear motor station Y 685 -> 710 (user: "알아서 ㄱㄱ")
SHIFT = 25.0; Y_F, Y_R = 97.0, 685.0 + 25.0; D15 = 15 * 25.4
REAR = ('mount_lift_RR', 'mount_lift_RL', 'motor_lift_4010_RR', 'motor_lift_4010_RL', 'nacelle_RR', 'nacelle_RL', 'clamp_leg_RR', 'clamp_leg_RL', 'leg_RR', 'leg_RL', 'foot_RR', 'foot_RL')
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def bbs(b):
    bb = b.boundingBox; return 'x[%.0f,%.0f] y[%.0f,%.0f] z[%.1f,%.1f]' % (bb.minPoint.x*10, bb.maxPoint.x*10, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    tmp = adsk.fusion.TemporaryBRepManager.get(); feats = root.features
    if any(b.name.startswith('disc_lift_15in') and b.isVisible for b in root.bRepBodies): print('ABORT: already done'); return
    occ = [root.occurrences.item(i) for i in range(root.occurrences.count) if root.occurrences.item(i).component.name == 'airframe_fixed'][0]; comp = occ.component
    def find(name):
        for c in (root, comp):
            for b in c.bRepBodies:
                if b.name.split(' (')[0] == name and b.isVisible: return b, c
        raise RuntimeError(name)
    groups = {}
    for n in REAR:
        b, c = find(n); groups.setdefault(c.name, (c, adsk.core.ObjectCollection.create()))[1].add(b)
    for cname, (c, col) in groups.items():
        mi = c.features.moveFeatures.createInput2(col); mi.defineAsTranslateXYZ(adsk.core.ValueInput.createByReal(0), adsk.core.ValueInput.createByReal(SHIFT/10.0), adsk.core.ValueInput.createByReal(0), True)
        c.features.moveFeatures.add(mi).name = 'rear_station_aft_25'; print('moved %d bodies in %s' % (col.count, cname))
    find2 = find
    def find(name): return find2(name)[0]
    print('rear station moved:', bbs(find('motor_lift_4010_RR')), bbs(find('leg_RR')))
    old = [b for b in root.bRepBodies if b.name.startswith('disc_lift_13in') and b.isVisible]
    zc = 0.5*(old[0].boundingBox.minPoint.z + old[0].boundingBox.maxPoint.z)*10
    for b in old: b.name = 'old11_' + b.name; b.isVisible = False
    for tag, x, y in (('FR', 420.0, Y_F), ('FL', -420.0, Y_F), ('RR', 420.0, Y_R), ('RL', -420.0, Y_R)):
        bf = feats.baseFeatures.add(); bf.startEdit()
        try: d = root.bRepBodies.add(tmp.createCylinderOrCone(Pt(x, y, zc - 0.75), D15/20.0, Pt(x, y, zc + 0.75), D15/20.0), bf); d.name = 'disc_lift_15in_' + tag
        finally: bf.finishEdit()
    print('discs 15 in at z %.1f: %s' % (zc, bbs(find('disc_lift_15in_RR'))))
    R = D15/2
    print('clearances: front disc -> wing LE %.1f mm | rear disc over wing TE (535) %.1f mm overlap in plan, disc z %.1f vs wing top 40 | rear disc -> tail LE (958.5) %.1f mm | disc -> pod (R 50) %.1f mm | front-rear discs %.1f mm apart' % (
        335.0 - (Y_F + R), (Y_R - R) - 535.0 if (Y_R - R) < 535.0 else 0.0, zc, 958.5 - (Y_R + R), 420.0 - R - 50.0, (Y_R - Y_F) - 2*R))
    # rear lift disc vs pusher prop disc (x 0, Y 813, R 216): inner edge of the rear disc at Y 813
    dy = 813.0 - Y_R; xin = 420.0 - math.sqrt(max(0.0, R**2 - dy**2)); print('rear disc inner edge at Y 813: x %.1f vs pusher tip 215.9 -> %.1f mm' % (xin, xin - 215.9))
    print('timeline', des.timeline.count)
