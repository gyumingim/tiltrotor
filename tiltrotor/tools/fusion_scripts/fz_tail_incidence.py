# Fusion MCP script: H-stab incidence -2 deg -> +1 deg (VLM trim at CG 426, V 15-18 m/s).
# Rotates the stab group (hstab, elevator halves, elevator hinge rod, stab spar, elevator horns, elevator pushrod links)
# by +3 deg about the stab spar axis (X axis through Y 1002.5, z 276.49; TE goes down), then re-cuts the elevator hinge-rod
# bore in both fins at the new hinge position. Bodies live in components -> Move features in each component's context.
import adsk.core, adsk.fusion, math
AXIS_Y, AXIS_Z, DELTA_DEG = 1002.5, 276.49, 3.0
HINGE_Y, OLD_HINGE_Z, BORE_R = 1028.5, 277.40, 1.6
FIN_X = 420.0
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    tmp = adsk.fusion.TemporaryBRepManager.get()
    if des.designType != adsk.fusion.DesignTypes.ParametricDesignType: print('ABORT: not parametric'); return
    occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    fixed = occs['airframe_fixed'].component
    marker = None
    for b in fixed.bRepBodies:
        if b.name == 'hstab': marker = b
    if marker is None or abs(marker.boundingBox.minPoint.z*10 - 271.2) > 0.5: print('ABORT: hstab not at the -2 deg position (already rotated?)'); return
    # rotation: +3 deg about the +X axis through (0, AXIS_Y, AXIS_Z); with Y aft and Z up, a positive rotation about +X
    # lifts the aft end (TE up); we need the TE DOWN, so rotate by -3 deg
    T = adsk.core.Matrix3D.create()
    T.setToRotation(math.radians(-DELTA_DEG), adsk.core.Vector3D.create(1, 0, 0), Pt(0, AXIS_Y, AXIS_Z))
    def move(comp, names):
        col = adsk.core.ObjectCollection.create(); found = []
        for b in comp.bRepBodies:
            if b.name in names: col.add(b); found.append(b.name)
        if col.count == 0: return found
        mi = comp.features.moveFeatures.createInput2(col); mi.defineAsFreeMove(T)
        comp.features.moveFeatures.add(mi); return found
    print('fixed moved:', move(fixed, ['hstab', 'hinge_rod_elevator', 'spar_hstab_5mm', 'pushrod_elev_R_link', 'pushrod_elev_L_link']))
    for tag in ('R', 'L'):
        print('elevator_%s moved:' % tag, move(occs['elevator_' + tag].component, ['elevator_' + tag, 'horn_elev_' + tag]))
    # new hinge position: rotate the old hinge point about the axis
    dy, dz = HINGE_Y - AXIS_Y, OLD_HINGE_Z - AXIS_Z; a = math.radians(-DELTA_DEG)
    ny, nz = AXIS_Y + dy*math.cos(a) - dz*math.sin(a), AXIS_Z + dy*math.sin(a) + dz*math.cos(a)
    for s, tag in ((1, 'R'), (-1, 'L')):
        bf = fixed.features.baseFeatures.add(); bf.startEdit()
        try: tool = fixed.bRepBodies.add(tmp.createCylinderOrCone(Pt(-430.0, ny, nz), BORE_R/10.0, Pt(430.0, ny, nz), BORE_R/10.0), bf); tool.name = 'tmp_bore'
        finally: bf.finishEdit()
        tool = bf.bodies.item(0)
        fin = [b for b in fixed.bRepBodies if b.name == 'fin_' + tag][0]
        col = adsk.core.ObjectCollection.create(); col.add(tool)
        ci = fixed.features.combineFeatures.createInput(fin, col); ci.operation = adsk.fusion.FeatureOperations.CutFeatureOperation; ci.isKeepToolBodies = False
        fixed.features.combineFeatures.add(ci)
    hs = [b for b in fixed.bRepBodies if b.name == 'hstab'][0]; bb = hs.boundingBox
    print('new hinge axis (Y %.2f, z %.2f); hstab now y[%.1f,%.1f] z[%.1f,%.1f]' % (ny, nz, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10))
    print('timeline', des.timeline.count, '| joints', root.asBuiltJoints.count)
