import adsk.core, adsk.fusion
# Pusher motor = Makeflyeasy 5020 (user 2026-09-08). Exact spec not found online -> placeholder Ø58 x 38 (5020-class can),
# 17-in prop. Replaces motor_pusher_5008 (Ø56 x 26) + 15-in prop/spinner placeholders (retired old10_*).
Y_MOTOR0, MOTOR_D, MOTOR_L = 770.0, 58.0, 38.0
PLATE_L, PROP_IN, PROP_T, SPINNER_D, SPINNER_L = 5.0, 17.0, 1.5, 44.0, 52.0
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def bbs(b):
    bb = b.boundingBox; return 'x[%.1f,%.1f] y[%.1f,%.1f] z[%.1f,%.1f] vol %.1f' % (bb.minPoint.x*10, bb.maxPoint.x*10, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10, b.volume)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    tmp = adsk.fusion.TemporaryBRepManager.get(); feats = root.features
    if any(b.name.split(' (')[0] == 'motor_pusher_5020' and b.isVisible for b in root.bRepBodies): print('ABORT: already done'); return
    n = 0
    for b in root.bRepBodies:
        base = b.name.split(' (')[0]
        if b.isVisible and base in ('motor_pusher_5008', 'spinner_plate_15in', 'prop_disc_15in', 'spinner_15in'): b.name = 'old10_' + base; b.isVisible = False; n += 1
    def tmpbody(shape, name):
        bf = feats.baseFeatures.add(); bf.startEdit()
        try: b = root.bRepBodies.add(shape, bf); b.name = name
        finally: bf.finishEdit()
        return bf.bodies.item(bf.bodies.count - 1)
    def cyl(y0, y1, r0, r1=None): return tmp.createCylinderOrCone(Pt(0, y0, 0), r0/10.0, Pt(0, y1, 0), (r0 if r1 is None else r1)/10.0)
    y1 = Y_MOTOR0 + MOTOR_L; y2 = y1 + PLATE_L; y3 = y2 + PROP_T; y4 = y3 + SPINNER_L
    m = tmpbody(cyl(Y_MOTOR0, y1, MOTOR_D/2), 'motor_pusher_5020')
    p = tmpbody(cyl(y1, y2, SPINNER_D/2), 'spinner_plate_17in')
    d = tmpbody(cyl(y2, y3, PROP_IN*25.4/2), 'prop_disc_17in')
    s = tmpbody(cyl(y3, y4, SPINNER_D/2, 1.0), 'spinner_17in')
    print('retired', n, '| motor', bbs(m), '| prop disc', bbs(d), '| spinner', bbs(s))
    # clearances: prop tip radius vs stab lower surface (z ~255) and vs the fins/booms (x +-420)
    R = PROP_IN*25.4/2
    print('prop R %.1f: clearance to stab underside (z 255) %.1f mm, to booms (x 420 - 12.5) %.1f mm' % (R, 255.0 - R, 407.5 - R))
