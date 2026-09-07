# Flat-TE rebuild step 1 (v28 -> v29): retire the v28 centre body and aileron mechanism (rename old2_*, hide),
# delete the aileron joints and the aileron occurrences (bodies bounce to root, hidden there).
import adsk.core, adsk.fusion
AIL_MECH = ['hinge_rod_R', 'hinge_rod_L', 'servo_9g_R', 'servo_9g_L', 'servo_arm_R', 'servo_arm_L', 'pushrod_R', 'pushrod_L']
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    if 'aileron_R' not in occs: print('ABORT: already done'); return
    fixed = occs['airframe_fixed'].component; n = 0
    for b in fixed.bRepBodies:
        base = b.name.split(' (')[0]
        if base == 'pod_wing_v5': b.name = 'old2_center_v28'; b.isVisible = False; n += 1
        elif base in AIL_MECH and not b.name.startswith('old'): b.name = 'old2_' + base; b.isVisible = False; n += 1
    for tag in ('R', 'L'):
        for b in occs['aileron_' + tag].component.bRepBodies:
            b.name = 'old2_' + b.name.split(' (')[0]; b.isVisible = False; n += 1
    nj = sum(1 for j in list(root.asBuiltJoints) if j.name in ('hinge_R', 'hinge_L') and j.deleteMe())
    no = sum(1 for tag in ('R', 'L') if occs['aileron_' + tag].deleteMe())
    bounced = []
    for b in root.bRepBodies:
        base = b.name.split(' (')[0]
        if base in ('aileron_R', 'aileron_L', 'horn_R', 'horn_L'): b.name = 'old2_' + base; b.isVisible = False; bounced.append(b.name)
        elif base.startswith('old'): b.isVisible = False
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('hidden %d, joints deleted %d, occurrences deleted %d, bounced->root %s | bodies %d | joints %d | occ %d' % (n, nj, no, bounced, n_all, root.asBuiltJoints.count, root.occurrences.count))
