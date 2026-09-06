# Fusion MCP script: propulsion / battery / landing gear decisions applied to the v17 document.
#  * booms 16x14 -> 18x16 (bodies replaced; fin boss + servo pod bores re-cut to 18.3 in component context)
#  * lift props 11 in -> 13 in discs (R 165.1), lift motors 4010 class (Ø44 x 27) bodies
#  * pusher 5015 -> 4110 class (Ø41.5 x 30, 120 g) + 15x5.5 prop disc (R 190.5) + spinner Ø40
#  * battery 6S2P 21700 (63 x 42 x 140) at Y 0..140, camera 60x60x90 at Y 145..235, FC board 90x20x40 at Y 300..360 (placeholders inside the pod)
#  * landing gear: 4 x Ø8 carbon legs on the booms at the motor stations, 15 deg splay, foot pads, boom clamps (placeholders)
import adsk.core, adsk.fusion, math
BOOM_OD, BOOM_ID, BOOM_Y0, BOOM_Y1, BOOM_X, BOOM_Z = 18.0, 16.0, 65.0, 1020.0, 420.0, 15.3
LIFT_R, LIFT_Y = 165.1, (97.0, 685.0)
MOTOR_D, MOTOR_H = 44.0, 27.0
PUSH_D, PUSH_L, PUSH_Y0, PROP_R, SPIN_R = 41.5, 30.0, 770.0, 190.5, 20.0
GROUND_Z = -(PROP_R + 40.0)                     # 40 mm prop-tip ground clearance -> -230.5
LEG_D, SPLAY = 8.0, 15.0
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    feats = root.features; tmp = adsk.fusion.TemporaryBRepManager.get()
    if des.designType != adsk.fusion.DesignTypes.ParametricDesignType: print('ABORT: not parametric'); return
    occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    if root.bRepBodies.itemByName('leg_FR'): print('ABORT: already applied'); return
    fixed = occs['airframe_fixed']; comp = fixed.component
    def cyl(p0, p1, r0, r1=None): return tmp.createCylinderOrCone(Pt(*p0), r0/10.0, Pt(*p1), (r0 if r1 is None else r1)/10.0)
    def box(cx, cy, cz, lx, ly, lz):
        obb = adsk.core.OrientedBoundingBox3D.create(Pt(cx, cy, cz), adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0), lx/10.0, ly/10.0, lz/10.0)
        return tmp.createBox(obb)
    def rootbody(shape, name):
        bf = feats.baseFeatures.add(); bf.startEdit()
        try: b = root.bRepBodies.add(shape, bf); b.name = name
        finally: bf.finishEdit()
        return bf.bodies.item(bf.bodies.count - 1)
    def compbody(shape, name):
        bf = comp.features.baseFeatures.add(); bf.startEdit()
        try: b = comp.bRepBodies.add(shape, bf); b.name = name
        finally: bf.finishEdit()
        return bf.bodies.item(bf.bodies.count - 1)
    def cbody(name):
        for b in comp.bRepBodies:
            if b.name == name: return b
        raise RuntimeError(name)
    def ccut(target, tool):
        col = adsk.core.ObjectCollection.create(); col.add(tool)
        ci = comp.features.combineFeatures.createInput(cbody(target), col); ci.operation = adsk.fusion.FeatureOperations.CutFeatureOperation; ci.isKeepToolBodies = False
        comp.features.combineFeatures.add(ci)
    def kill_root_base(names):
        n = 0
        for bf in list(feats.baseFeatures):
            bn = [bf.bodies.item(k).name for k in range(bf.bodies.count)]
            if bn and all(x in names for x in bn): n += 1 if bf.deleteMe() else 0
        return n
    # ---- 1. booms 18x16: bounce the old ones out of the component, delete, add new in the component; re-bore bosses/pods ----
    for tag in ('R', 'L'):
        for b in list(comp.bRepBodies):
            if b.name == 'boom_%s_16x14_v2' % tag: b.deleteMe()
    print('old boom base features deleted:', kill_root_base(['boom_R_16x14_v2 (1)', 'boom_L_16x14_v2 (1)', 'boom_R_16x14_v2', 'boom_L_16x14_v2']))
    for s, tag in ((1, 'R'), (-1, 'L')):
        x = s*BOOM_X
        shape = cyl((x, BOOM_Y0, BOOM_Z), (x, BOOM_Y1, BOOM_Z), BOOM_OD/2)
        tmp.booleanOperation(shape, cyl((x, BOOM_Y0 - 1, BOOM_Z), (x, BOOM_Y1 + 1, BOOM_Z), BOOM_ID/2), adsk.fusion.BooleanTypes.DifferenceBooleanType)
        compbody(shape, 'boom_%s_18x16' % tag)
        ccut('fin_' + tag, compbody(cyl((x, 940.0, BOOM_Z), (x, 1030.0, BOOM_Z), BOOM_OD/2 + 0.15), 'tmp_bore'))
        ccut('servo_pod_' + tag, compbody(cyl((x, 925.0, BOOM_Z), (x, 1030.0, BOOM_Z), BOOM_OD/2 + 0.15), 'tmp_bore'))
    # ---- 2. lift rotors 13 in + 4010 motors; pusher 4110 + 15 in prop ----
    print('old lift/pusher placeholders deleted:', kill_root_base(['motor_lift_FR', 'motor_lift_RR', 'motor_lift_FL', 'motor_lift_RL', 'disc_lift_FR', 'disc_lift_RR', 'disc_lift_FL', 'disc_lift_RL',
                                                                  'motor_pusher_M5015_v5', 'spinner_plate_v5', 'prop_disc_18in_v5', 'spinner_v5']))
    for s, side in ((1, 'R'), (-1, 'L')):
        for y, fr in zip(LIFT_Y, ('F', 'R')):
            x = s*BOOM_X; tag = fr + side
            zb = BOOM_Z + BOOM_OD/2 + 3.0                               # motor mount plate 3 mm on top of the boom
            rootbody(box(x, y, zb + 1.5, 30.0, 30.0, 3.0), 'mount_lift_' + tag)
            rootbody(cyl((x, y, zb + 3.0), (x, y, zb + 3.0 + MOTOR_H), MOTOR_D/2), 'motor_lift_4010_' + tag)
            zp = zb + 3.0 + MOTOR_H + 8.0
            rootbody(cyl((x, y, zp), (x, y, zp + 1.5), LIFT_R), 'disc_lift_13in_' + tag)
    rootbody(cyl((0, PUSH_Y0, 0), (0, PUSH_Y0 + PUSH_L, 0), PUSH_D/2), 'motor_pusher_4110')
    rootbody(cyl((0, PUSH_Y0 + PUSH_L + 1.0, 0), (0, PUSH_Y0 + PUSH_L + 6.0, 0), SPIN_R), 'spinner_plate_15in')
    rootbody(cyl((0, PUSH_Y0 + PUSH_L + 7.0, 0), (0, PUSH_Y0 + PUSH_L + 8.5, 0), PROP_R), 'prop_disc_15in')
    rootbody(cyl((0, PUSH_Y0 + PUSH_L + 8.5, 0), (0, PUSH_Y0 + PUSH_L + 58.5, 0), SPIN_R, 0.2), 'spinner_15in')
    # ---- 3. pod internals (placeholders) ----
    rootbody(box(0, 70.0, 0.0, 63.0, 140.0, 42.0), 'battery_6S2P_21700')
    rootbody(box(0, 190.0, -5.0, 60.0, 90.0, 60.0), 'camera_gimbal_60x60')
    rootbody(box(0, 330.0, 0.0, 90.0, 60.0, 20.0), 'fc_gps_board')
    rootbody(box(0, 420.0, -25.0, 60.0, 60.0, 15.0), 'esc_pdb')
    # ---- 4. landing gear: legs from clamps on the booms at the motor stations, splayed 15 deg outboard, to the ground plane ----
    dz = (BOOM_Z - BOOM_OD/2) - GROUND_Z; L = dz / math.cos(math.radians(SPLAY)); dx = dz * math.tan(math.radians(SPLAY))
    for s, side in ((1, 'R'), (-1, 'L')):
        for y, fr in zip(LIFT_Y, ('F', 'R')):
            x = s*BOOM_X; tag = fr + side
            top = (x, y, BOOM_Z - BOOM_OD/2 + 4.0); foot = (x + s*dx, y, GROUND_Z)
            rootbody(cyl(top, foot, LEG_D/2), 'leg_' + tag)
            rootbody(cyl((foot[0], y, GROUND_Z), (foot[0], y, GROUND_Z - 6.0), 14.0), 'foot_' + tag)
            clamp = box(x, y + 45.0, BOOM_Z, 26.0, 24.0, 26.0)                      # clamp block 45 mm aft of the motor
            tmp.booleanOperation(clamp, cyl((x, y + 30.0, BOOM_Z), (x, y + 60.0, BOOM_Z), BOOM_OD/2 + 0.15), adsk.fusion.BooleanTypes.DifferenceBooleanType)
            rootbody(clamp, 'clamp_leg_' + tag)
    print('legs: length %.0f mm, splay %.0f deg, foot x offset %.0f, ground z %.1f (15 in prop tip clearance 40 mm)' % (L, SPLAY, dx, GROUND_Z))
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('bodies total', n_all, '| root', root.bRepBodies.count, '| airframe_fixed', comp.bRepBodies.count, '| timeline', des.timeline.count)
