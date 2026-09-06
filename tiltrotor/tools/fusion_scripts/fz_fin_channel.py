# Fusion MCP script (run with scratchpad fusion_mcp.py): Ø3.2 elevator pushrod channel inside each fin (component context),
# exit notch on the inboard face near the top, and the pushrod placeholder split into a vertical run + the link to the horn.
import adsk.core, adsk.fusion
FIN_X, CH_Y, CH_R = 420.0, 990.0, 1.6
Z0, Z1 = 45.0, 262.0                    # channel: from inside the root pod up to just under the exit notch
NOTCH_Z, NOTCH_H = 258.0, 10.0
HORN = dict(x=408.0, y=1036.5, z=265.0)  # link end at the elevator horn (under the elevator, z_top 274.1 - 9)
POD_ARM_Z = 48.0                         # elevator servo arm tip height in the pod (ez + 12)
def Pt(x, y, z): return adsk.core.Point3D.create(x/10.0, y/10.0, z/10.0)
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    tmp = adsk.fusion.TemporaryBRepManager.get()
    if des.designType != adsk.fusion.DesignTypes.ParametricDesignType: print('ABORT: not parametric'); return
    occ = None
    for i in range(root.occurrences.count):
        if root.occurrences.item(i).component.name == 'airframe_fixed': occ = root.occurrences.item(i)
    if occ is None: print('ABORT: airframe_fixed missing'); return
    comp = occ.component; cf = comp.features
    def cbody(name):
        for b in comp.bRepBodies:
            if b.name == name: return b
        raise RuntimeError('component body %s not found' % name)
    if any(b.name == 'pushrod_elev_R_vert' for b in comp.bRepBodies): print('ABORT: already done'); return
    def ctmp(shape, name):
        bf = cf.baseFeatures.add(); bf.startEdit()
        try: b = comp.bRepBodies.add(shape, bf); b.name = name
        finally: bf.finishEdit()
        out = bf.bodies.item(bf.bodies.count - 1) if bf.bodies.count else None
        if out is None: raise RuntimeError('temp body %s missing' % name)
        return out
    def ccut(target_name, tool):
        col = adsk.core.ObjectCollection.create(); col.add(tool)
        ci = cf.combineFeatures.createInput(cbody(target_name), col)
        ci.operation = adsk.fusion.FeatureOperations.CutFeatureOperation; ci.isKeepToolBodies = False
        return cf.combineFeatures.add(ci)
    def cyl(p0, p1, r): return tmp.createCylinderOrCone(Pt(*p0), r/10.0, Pt(*p1), r/10.0)
    def box(cx, cy, cz, lx, ly, lz):
        obb = adsk.core.OrientedBoundingBox3D.create(Pt(cx, cy, cz), adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0), lx/10.0, ly/10.0, lz/10.0)
        return tmp.createBox(obb)
    # old one-piece pushrod placeholders: delete through their base features (deleteMe on the body only bounces it to root)
    n_del = 0
    for bf in list(root.features.baseFeatures):
        names = [bf.bodies.item(k).name for k in range(bf.bodies.count)]
        if names in (['pushrod_elev_R'], ['pushrod_elev_L']): n_del += 1 if bf.deleteMe() else 0
    print('old pushrod placeholders deleted:', n_del)
    for s, tag in ((1, 'R'), (-1, 'L')):
        x = s*FIN_X
        v0 = cbody('fin_' + tag).volume
        ccut('fin_' + tag, ctmp(cyl((x, CH_Y, Z0), (x, CH_Y, Z1 + 1.0), CH_R), 'tmp_channel'))
        ccut('fin_' + tag, ctmp(box(x - s*4.0, CH_Y + 3.0, NOTCH_Z + NOTCH_H/2, 8.0, 10.0, NOTCH_H), 'tmp_notch'))
        ctmp(cyl((x, CH_Y, POD_ARM_Z), (x, CH_Y, Z1), 0.6), 'pushrod_elev_%s_vert' % tag)
        ctmp(cyl((x, CH_Y, Z1), (s*HORN['x'], HORN['y'], HORN['z']), 0.6), 'pushrod_elev_%s_link' % tag)
        print('fin_%s volume %.1f -> %.1f cm3 (channel + notch)' % (tag, v0, cbody('fin_' + tag).volume))
    n_all = root.bRepBodies.count + sum(root.occurrences.item(i).bRepBodies.count for i in range(root.occurrences.count))
    print('bodies total', n_all, '| airframe_fixed', comp.bRepBodies.count, '| timeline', des.timeline.count, '| joints', root.asBuiltJoints.count)
