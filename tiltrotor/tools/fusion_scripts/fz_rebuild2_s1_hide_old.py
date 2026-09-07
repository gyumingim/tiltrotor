# Clean-wing rebuild step 1 (v27 -> v28): retire the old centre body and aileron mechanism WITHOUT deleting bodies
# (deleting CutPasted bodies bounces them to root and can drop features). Old bodies are renamed old_* and hidden,
# the two aileron joints are deleted, the aileron occurrences are deleted (their bodies bounce to root as old_*).
import adsk.core, adsk.fusion
AIL_MECH = ['hinge_rod_R', 'hinge_rod_L', 'servo_9g_R', 'servo_9g_L', 'servo_arm_R', 'servo_arm_L', 'pushrod_R', 'pushrod_L']
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    if 'aileron_R' not in occs: print('ABORT: already done'); return
    fixed = occs['airframe_fixed'].component
    n = 0
    for b in fixed.bRepBodies:
        if b.name == 'pod_wing_v5': b.name = 'old_center_v27'; b.isVisible = False; n += 1
        elif b.name in AIL_MECH: b.name = 'old_' + b.name; b.isVisible = False; n += 1
    for tag in ('R', 'L'):
        comp = occs['aileron_' + tag].component
        for b in comp.bRepBodies:
            b.name = 'old_' + b.name; b.isVisible = False; n += 1
    nj = 0
    for j in list(root.asBuiltJoints):
        if j.name in ('hinge_R', 'hinge_L'): nj += 1 if j.deleteMe() else 0
    no = 0
    for tag in ('R', 'L'):
        no += 1 if occs['aileron_' + tag].deleteMe() else 0
    for b in root.bRepBodies:
        if b.name.startswith('old_'): b.isVisible = False
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('renamed/hidden %d bodies, joints deleted %d, aileron occurrences deleted %d | root old_* now: %s | bodies %d | joints %d | occ %d' % (
        n, nj, no, [b.name for b in root.bRepBodies if b.name.startswith('old_')], n_all, root.asBuiltJoints.count, root.occurrences.count))
