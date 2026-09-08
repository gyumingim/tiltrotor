import adsk.core, adsk.fusion, math
# "다른 카본도 최대한 굵게" (user 2026-09-08): wing spars 14x12/12x10 -> 22x20/20x18 (max by the SD7062 thickness at the spar
# stations: 26.6 / 23.0 mm, walls 2.2 / 1.35), tail spars Ø5 -> Ø8x6 tubes, tail hinge rods Ø3 -> Ø4 (joints re-made),
# landing legs Ø8 rod -> Ø12x10 tube (fairings retired). Old bodies -> old10_*.
YP, ZS, INC = 1002.5, 262.0, 1.0
FRONT = (370.29, 25.96, 22.0, 20.0); REAR = (435.26, 23.60, 20.0, 18.0)          # (Y, z, OD, ID)
CLR, ROD_CLR = 0.3, 0.3
STAB_SPAR_X, FIN_SPAR = 350.0, (970.5, 15.0, 190.0)
TAIL_SPAR = (8.0, 6.0); HINGE_ROD = 4.0
HINGE = 1028.5; ELEV_X = 345.0; RODZ = (12.0, 200.0); X = 420.0
LEG_TOP = (420.0, -3.2); LEG_BOT = (480.0, -231.5); LEG = (12.0, 10.0); LEG_Y = {'F': 97.0, 'R': 685.0}
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def bbs(b):
    bb = b.boundingBox; return 'x[%.1f,%.1f] y[%.1f,%.1f] z[%.1f,%.1f] vol %.1f' % (bb.minPoint.x*10, bb.maxPoint.x*10, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10, b.volume)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    tmp = adsk.fusion.TemporaryBRepManager.get()
    occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    occW = occs['airframe_fixed']; comp = occW.component; feats = comp.features
    th = math.radians(-INC)
    def rp(x, y, z):
        dy, dz = y - YP, z - ZS; ct, st = math.cos(th), math.sin(th)
        return (x, YP + dy*ct - dz*st, ZS + dy*st + dz*ct)
    def body(name, c=None):
        for b in (c or comp).bRepBodies:
            if b.name.split(' (')[0] == name and b.isVisible: return b
        raise RuntimeError('body %s not found' % name)
    if any(b.name.split(' (')[0] == 'spar_front_22x20' and b.isVisible for b in comp.bRepBodies): print('ABORT: already done'); return
    def tmpbody(shape, name, c=None):
        c = c or comp; f = c.features
        bf = f.baseFeatures.add(); bf.startEdit()
        try: b = c.bRepBodies.add(shape, bf); b.name = name
        finally: bf.finishEdit()
        return bf.bodies.item(bf.bodies.count - 1)
    def cut(target_name, shape, c=None):
        c = c or comp; f = c.features; t = body(target_name, c); tool = tmpbody(shape, 'tmp_cut', c)
        col = adsk.core.ObjectCollection.create(); col.add(tool)
        ci = f.combineFeatures.createInput(t, col); ci.operation = adsk.fusion.FeatureOperations.CutFeatureOperation; ci.isKeepToolBodies = False
        return f.combineFeatures.add(ci)
    def cyl(p0, r0, p1, r1=None): return tmp.createCylinderOrCone(Pt(*p0), r0/10.0, Pt(*p1), (r0 if r1 is None else r1)/10.0)
    def tube(p0, p1, od, idm):
        L = math.sqrt(sum((b - a)**2 for a, b in zip(p0, p1))); d = [(b - a)/L for a, b in zip(p0, p1)]
        q0 = [a - 1.0*k for a, k in zip(p0, d)]; q1 = [b + 1.0*k for b, k in zip(p1, d)]
        t = cyl(p0, od/2, p1); tmp.booleanOperation(t, cyl(q0, idm/2, q1), adsk.fusion.BooleanTypes.DifferenceBooleanType); return t
    def retire(names, c):
        n = 0
        for b in c.bRepBodies:
            base = b.name.split(' (')[0]
            if b.isVisible and (base in names or any(base.startswith(p) for p in names if p.endswith('_'))): b.name = 'old10_' + base; b.isVisible = False; n += 1
        return n
    # ---- 1. wing spars ----
    n = retire(('spar_front_14x12', 'spar_rear_12x10'), comp)
    for (y, z, od, idm), name in ((FRONT, 'spar_front_22x20'), (REAR, 'spar_rear_20x18')):
        cut('pod_wing_v5', cyl((-1001.0, y, z), (od + CLR)/2, (1001.0, y, z)))
        tmpbody(tube((-1000.0, y, z), (1000.0, y, z), od, idm), name)
        print(name, bbs(body(name)))
    # ---- 2. tail spars Ø8x6 (stab on the pivot line, fins rotated with the loop) ----
    n += retire(('spar_hstab_5mm', 'spar_fin_5mm_R', 'spar_fin_5mm_L'), comp)
    od, idm = TAIL_SPAR
    cut('tail_loop', cyl((-STAB_SPAR_X, YP, ZS), (od + CLR)/2, (STAB_SPAR_X, YP, ZS)))
    tmpbody(tube((-STAB_SPAR_X, YP, ZS), (STAB_SPAR_X, YP, ZS), od, idm), 'spar_hstab_8x6')
    fy, z0, z1 = FIN_SPAR
    for s, tag in ((1, 'R'), (-1, 'L')):
        p0, p1 = rp(s*X, fy, z0), rp(s*X, fy, z1)
        cut('tail_loop', cyl(p0, (od + CLR)/2, p1))
        tmpbody(tube(p0, p1, od, idm), 'spar_fin_8x6_' + tag)
    print('tail spars:', bbs(body('spar_hstab_8x6')), '|', bbs(body('spar_fin_8x6_R')))
    # ---- 3. tail hinge rods Ø4: enlarge bores in the loop + surfaces, re-make rods and joints ----
    for j in list(root.asBuiltJoints):
        if j.name in ('hinge_elevator_R', 'hinge_elevator_L', 'hinge_rudder_R', 'hinge_rudder_L'): j.deleteMe()
    n += retire(('hinge_rod_elevator', 'hinge_rod_rudder_R', 'hinge_rod_rudder_L'), comp)
    rb = (HINGE_ROD + ROD_CLR)/2
    e0, e1 = rp(-ELEV_X, HINGE, ZS), rp(ELEV_X, HINGE, ZS)
    cut('tail_loop', cyl(e0, rb, e1))
    for tag in ('R', 'L'): cut('elevator_' + tag, cyl(e0, rb, e1), occs['elevator_' + tag].component)
    tmpbody(cyl(e0, HINGE_ROD/2, e1), 'hinge_rod_elevator')
    for s, tag in ((1, 'R'), (-1, 'L')):
        r0, r1 = rp(s*X, HINGE, RODZ[0]), rp(s*X, HINGE, RODZ[1])
        cut('tail_loop', cyl(r0, rb, r1)); cut('rudder_' + tag, cyl(r0, rb, r1), occs['rudder_' + tag].component)
        tmpbody(cyl(r0, HINGE_ROD/2, r1), 'hinge_rod_rudder_' + tag)
    def rod_face(name):
        for f in body(name).faces:
            if f.geometry.objectType.split('::')[-1] == 'Cylinder': return f
        raise RuntimeError('rod %s has no cylinder face' % name)
    def joint(occA, rodname, jname):
        geo = adsk.fusion.JointGeometry.createByNonPlanarFace(rod_face(rodname), adsk.fusion.JointKeyPointTypes.MiddleKeyPoint)
        ji = root.asBuiltJoints.createInput(occA, occW, geo); ji.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        j = root.asBuiltJoints.add(ji); j.name = jname
        m = adsk.fusion.RevoluteJointMotion.cast(j.jointMotion)
        m.rotationLimits.isMinimumValueEnabled = True; m.rotationLimits.minimumValue = -math.radians(25)
        m.rotationLimits.isMaximumValueEnabled = True; m.rotationLimits.maximumValue = math.radians(25)
    for tag in ('R', 'L'):
        joint(occs['elevator_' + tag], 'hinge_rod_elevator', 'hinge_elevator_' + tag)
        joint(occs['rudder_' + tag], 'hinge_rod_rudder_' + tag, 'hinge_rudder_' + tag)
    print('hinge rods Ø4 re-made, joints', root.asBuiltJoints.count)
    # ---- 4. landing legs Ø12x10 tubes from the clamp axis to the foot (fairings retired) ----
    n += retire(('leg_FR', 'leg_RR', 'leg_FL', 'leg_RL', 'leg_fairing_'), root)
    od, idm = LEG
    for s, side in ((1, 'R'), (-1, 'L')):
        for pos, y in LEG_Y.items():
            p0 = (s*LEG_TOP[0], y, LEG_TOP[1]); p1 = (s*LEG_BOT[0], y, LEG_BOT[1])
            tmpbody(tube(p0, p1, od, idm), 'leg_%s%s' % (pos, side))
    print('legs:', bbs(body('leg_FR')), '| retired total', n)
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('bodies', n_all, '| joints', root.asBuiltJoints.count, '| timeline', des.timeline.count)
