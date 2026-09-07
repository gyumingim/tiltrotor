# Rebuild step F (v23): move the boom group down 15 mm (wing went -10; boom top must stay under the wing's lower surface),
# and re-make the legs / leg fairings so the feet stay on the ground plane (z -230.5).
import adsk.core, adsk.fusion, math
DZ = -15.0
FIXED = ['boom_R_18x16', 'boom_L_18x16', 'fin_R', 'fin_L', 'hstab', 'hinge_rod_elevator', 'hinge_rod_rudder_R', 'hinge_rod_rudder_L',
         'spar_hstab_5mm', 'spar_fin_5mm_R', 'spar_fin_5mm_L', 'servo_pod_R', 'servo_pod_L', 'servo_9g_elev_R', 'servo_9g_elev_L',
         'servo_9g_rud_R', 'servo_9g_rud_L', 'servo_arm_elev_R', 'servo_arm_elev_L', 'servo_arm_rud_R', 'servo_arm_rud_L',
         'pushrod_elev_R_vert', 'pushrod_elev_L_vert', 'pushrod_elev_R_link', 'pushrod_elev_L_link', 'pushrod_rud_R', 'pushrod_rud_L']
ROOT_MOVE = ['mount_lift_FR', 'mount_lift_RR', 'mount_lift_FL', 'mount_lift_RL', 'motor_lift_4010_FR', 'motor_lift_4010_RR', 'motor_lift_4010_FL', 'motor_lift_4010_RL',
             'disc_lift_13in_FR', 'disc_lift_13in_RR', 'disc_lift_13in_FL', 'disc_lift_13in_RL', 'saddle_R', 'saddle_L', 'servo_pod_lid_R', 'servo_pod_lid_L',
             'nacelle_FR', 'nacelle_RR', 'nacelle_FL', 'nacelle_RL', 'clamp_leg_FR', 'clamp_leg_RR', 'clamp_leg_FL', 'clamp_leg_RL']
LEGS = ['leg_FR', 'leg_RR', 'leg_FL', 'leg_RL', 'leg_fairing_FR', 'leg_fairing_RR', 'leg_fairing_FL', 'leg_fairing_RL']
BOOM_X, BOOM_Z, BOOM_R, GROUND_Z, SPLAY, LEG_D = 420.0, 15.3 + DZ, 9.0, -230.5, 15.0, 8.0
LIFT_Y = (97.0, 685.0)
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    feats = root.features; tmp = adsk.fusion.TemporaryBRepManager.get()
    occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    comp = occs['airframe_fixed'].component
    boom = [b for b in comp.bRepBodies if b.name == 'boom_R_18x16'][0]
    if abs(boom.boundingBox.maxPoint.z*10 - 24.3) > 0.5: print('ABORT: booms already moved (top z %.1f)' % (boom.boundingBox.maxPoint.z*10)); return
    T = adsk.core.Matrix3D.create(); T.translation = adsk.core.Vector3D.create(0, 0, DZ/10.0)
    def move(c, names):
        col = adsk.core.ObjectCollection.create(); found = []
        for b in c.bRepBodies:
            if b.name in names: col.add(b); found.append(b.name)
        if col.count:
            mi = c.features.moveFeatures.createInput2(col); mi.defineAsFreeMove(T); c.features.moveFeatures.add(mi)
        return len(found)
    n = move(comp, FIXED)
    for tag in ('R', 'L'):
        n += move(occs['elevator_' + tag].component, ['elevator_' + tag, 'horn_elev_' + tag])
        n += move(occs['rudder_' + tag].component, ['rudder_' + tag, 'horn_rud_' + tag])
    n += move(root, ROOT_MOVE)
    # legs + fairings: delete their base features, recreate from the new boom bottom to the ground
    k = 0
    for bf in list(feats.baseFeatures):
        try: names = [bf.bodies.item(i).name for i in range(bf.bodies.count)]
        except Exception: continue
        if names and all(x in LEGS for x in names): k += 1 if bf.deleteMe() else 0
    def rootbody(shape, name):
        bf = feats.baseFeatures.add(); bf.startEdit()
        try: b = root.bRepBodies.add(shape, bf); b.name = name
        finally: bf.finishEdit()
    def cyl(p0, p1, r): return tmp.createCylinderOrCone(Pt(*p0), r/10.0, Pt(*p1), r/10.0)
    dz = (BOOM_Z - BOOM_R) - GROUND_Z; dx = (11.0 + 0 - GROUND_Z) * math.tan(math.radians(SPLAY))
    for s, side in ((1, 'R'), (-1, 'L')):
        for y, fr in zip(LIFT_Y, ('F', 'R')):
            x = s*BOOM_X; tag = fr + side
            top = (x, y, BOOM_Z - BOOM_R + 4.0); foot = (x + s*dz*math.tan(math.radians(SPLAY)), y, GROUND_Z)
            rootbody(cyl(top, foot, LEG_D/2), 'leg_' + tag)
            t2 = Pt(x, y, BOOM_Z - BOOM_R - 2.0); f2 = Pt(foot[0], y, GROUND_Z + 8.0)
            try: sleeve = tmp.createEllipticalCylinderOrCone(t2, 1.2, 0.5, f2, 1.2, 0.5, adsk.core.Vector3D.create(0, 1, 0))
            except Exception: sleeve = cyl((x, y, BOOM_Z - BOOM_R - 2.0), (foot[0], y, GROUND_Z + 8.0), 5.0)
            rootbody(sleeve, 'leg_fairing_' + tag)
    boom = [b for b in comp.bRepBodies if b.name == 'boom_R_18x16'][0]; hs = [b for b in comp.bRepBodies if b.name == 'hstab'][0]
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('moved %d bodies, legs/fairings recreated (%d base features replaced) | boom z[%.1f,%.1f] hstab z[%.1f,%.1f] | leg length %.0f | bodies %d | joints %d' % (
        n, k, boom.boundingBox.minPoint.z*10, boom.boundingBox.maxPoint.z*10, hs.boundingBox.minPoint.z*10, hs.boundingBox.maxPoint.z*10, dz / math.cos(math.radians(SPLAY)), n_all, root.asBuiltJoints.count))
