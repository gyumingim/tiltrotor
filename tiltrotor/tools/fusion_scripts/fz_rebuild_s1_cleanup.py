# Rebuild step 1 (v22 -> v23): remove the old centre body and aileron mechanism, move the wing spars down 10 mm.
#  - aileron joints + aileron_R/L components (aileron bodies, horns)
#  - pod_wing_v5 (feature body -> Remove feature)
#  - aileron base bodies in airframe_fixed: hinge rods, servos, arms, pushrods (bounce to root, delete base features)
#  - spar_front_14x12 / spar_rear_12x10: Move -10 mm in z (component context)
import adsk.core, adsk.fusion
DZ_WING = -10.0
AIL_BASE = ['hinge_rod_R', 'hinge_rod_L', 'servo_9g_R', 'servo_9g_L', 'servo_arm_R', 'servo_arm_L', 'pushrod_R', 'pushrod_L']
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    if des.designType != adsk.fusion.DesignTypes.ParametricDesignType: print('ABORT: not parametric'); return
    occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    if 'aileron_R' not in occs: print('ABORT: already cleaned'); return
    fixed = occs['airframe_fixed'].component
    # 1. aileron joints
    n_j = 0
    for j in list(root.asBuiltJoints):
        if j.name in ('hinge_R', 'hinge_L'): n_j += 1 if j.deleteMe() else 0
    # 2. aileron components (bodies inside are feature bodies from splits -> go with the component)
    n_o = 0
    for n in ('aileron_R', 'aileron_L'):
        n_o += 1 if occs[n].deleteMe() else 0
    # 3. old centre body
    pw = [b for b in fixed.bRepBodies if b.name == 'pod_wing_v5']
    print('pod_wing_v5 removed ->', pw[0].deleteMe() if pw else 'not found')
    # 4. aileron base bodies: bounce out of the component, then delete their base features
    for b in list(fixed.bRepBodies):
        if b.name in AIL_BASE: b.deleteMe()
    n_b = 0
    for bf in list(root.features.baseFeatures):
        names = [bf.bodies.item(k).name.split(' (')[0] for k in range(bf.bodies.count)]
        if names and all(x in AIL_BASE for x in names): n_b += 1 if bf.deleteMe() else 0
    # 5. spars down 10
    col = adsk.core.ObjectCollection.create()
    for b in fixed.bRepBodies:
        if b.name in ('spar_front_14x12', 'spar_rear_12x10'): col.add(b)
    T = adsk.core.Matrix3D.create(); T.translation = adsk.core.Vector3D.create(0, 0, DZ_WING / 10.0)
    mi = fixed.features.moveFeatures.createInput2(col); mi.defineAsFreeMove(T); fixed.features.moveFeatures.add(mi)
    sp = [b for b in fixed.bRepBodies if b.name == 'spar_front_14x12'][0].boundingBox
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('joints deleted %d, aileron components %d, base features %d | spar_front z[%.1f,%.1f] | root leftovers %s | bodies %d | joints %d' % (
        n_j, n_o, n_b, sp.minPoint.z*10, sp.maxPoint.z*10, [b.name for b in root.bRepBodies if b.name.split(' (')[0] in AIL_BASE], n_all, root.asBuiltJoints.count))
