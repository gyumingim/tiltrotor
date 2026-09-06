# Fusion MCP script: cut print parts straight out of the master model and export STLs (outputs/print/v002_fusion/).
# Everything is done with temporary BRep copies added as base bodies, exported, and the whole script is then UNDONE by
# the caller (fusion_mcp.py undo) so the document is untouched. Pod segmentation is deferred (user), so the centre wing
# / pod is not exported; the identical inner wing segments come from build_wing_segments_identical.py.
import adsk.core, adsk.fusion, json, os
OUT = 'C:/Users/a3162/Documents/GitHub/tiltrotor/tiltrotor/outputs/print/v002_fusion'
BIG = 5000.0
PARTS = [  # name, [source bodies (unioned)], slab (x0,x1,y0,y1,z0,z1) or None, note
    ('wing_outer_R', ['pod_wing_v5'], (750.0, 1000.5, -BIG, BIG, -BIG, BIG), 'outer wing segment R: fixed 75 % + tip block, hinge recess, rod bore, servo pocket; print standing (span vertical)'),
    ('wing_outer_L', ['pod_wing_v5'], (-1000.5, -750.0, -BIG, BIG, -BIG, BIG), 'mirror of wing_outer_R'),
    ('aileron_R', ['aileron_R'], None, 'print flat on the hinge side or standing; Ø3.2 rod bore'),
    ('aileron_L', ['aileron_L'], None, ''),
    ('elevator_R', ['elevator_R'], None, '405 mm: standing on the tip end (fits 250 only if split) -> see elevator_R_in/out'),
    ('elevator_R_in', ['elevator_R'], (0.0, 213.0, -BIG, BIG, -BIG, BIG), 'inboard half 202 mm, standing'),
    ('elevator_R_out', ['elevator_R'], (213.0, 430.0, -BIG, BIG, -BIG, BIG), 'outboard half 202 mm'),
    ('elevator_L_in', ['elevator_L'], (-213.0, 0.0, -BIG, BIG, -BIG, BIG), ''),
    ('elevator_L_out', ['elevator_L'], (-430.0, -213.0, -BIG, BIG, -BIG, BIG), ''),
    ('rudder_R', ['rudder_R'], None, '244 mm tall, standing'),
    ('rudder_L', ['rudder_L'], None, ''),
    ('hstab_in_R', ['hstab'], (0.0, 212.5, -BIG, BIG, -BIG, BIG), 'stab quarter, Ø5.3 spar bore + Ø3.2 hinge bore; standing on the root face'),
    ('hstab_in_L', ['hstab'], (-212.5, 0.0, -BIG, BIG, -BIG, BIG), ''),
    ('hstab_tip_R', ['hstab', 'fin_R'], (212.5, 430.0, -BIG, BIG, 271.2, BIG), 'stab outer quarter fused with the fin cap above the stab'),
    ('hstab_tip_L', ['hstab', 'fin_L'], (-430.0, -212.5, -BIG, BIG, 271.2, BIG), ''),
    ('fin_upper_R', ['fin_R'], (-BIG, BIG, -BIG, BIG, 150.0, 271.2), 'fin top piece 121 mm (spar Ø5.3 joiner), standing'),
    ('fin_upper_L', ['fin_L'], (-BIG, BIG, -BIG, BIG, 150.0, 271.2), ''),
    ('tail_root_R', ['fin_R', 'servo_pod_R'], (-BIG, BIG, -BIG, BIG, -11.0, 150.0), 'fin root + servo pod 161 mm tall; boom bore Ø18.3; standing on the pod bottom'),
    ('tail_root_L', ['fin_L', 'servo_pod_L'], (-BIG, BIG, -BIG, BIG, -11.0, 150.0), ''),
    ('clamp_leg', ['clamp_leg_FR'], None, 'x4, boom clamp Ø18.3 for the Ø8 leg (placeholder block)'),
    ('mount_lift', ['mount_lift_FR'], None, 'x4, motor plate (placeholder)'),
    ('foot', ['foot_FR'], None, 'x4'),
]
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    tmp = adsk.fusion.TemporaryBRepManager.get(); em = des.exportManager
    os.makedirs(OUT, exist_ok=True)
    allb = {}
    for b in root.bRepBodies: allb[b.name] = b
    for i in range(root.occurrences.count):
        for b in root.occurrences.item(i).bRepBodies: allb[b.name] = b
    def slab(x0, x1, y0, y1, z0, z1):
        c = adsk.core.Point3D.create((x0 + x1)/20.0, (y0 + y1)/20.0, (z0 + z1)/20.0)
        obb = adsk.core.OrientedBoundingBox3D.create(c, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0), (x1 - x0)/10.0, (y1 - y0)/10.0, (z1 - z0)/10.0)
        return tmp.createBox(obb)
    bf = root.features.baseFeatures.add(); bf.startEdit()
    made = []
    try:
        for name, srcs, box, note in PARTS:
            shape = tmp.copy(allb[srcs[0]])
            for s in srcs[1:]: tmp.booleanOperation(shape, tmp.copy(allb[s]), adsk.fusion.BooleanTypes.UnionBooleanType)
            if box: tmp.booleanOperation(shape, slab(*box), adsk.fusion.BooleanTypes.IntersectionBooleanType)
            b = root.bRepBodies.add(shape, bf); b.name = 'print_' + name; made.append((name, note))
    finally:
        bf.finishEdit()
    manifest = []
    for k, (name, note) in enumerate(made):              # creation order == bf.bodies order (renames of copied bodies do not stick)
        b = bf.bodies.item(k)
        path = os.path.join(OUT, name + '.stl')
        opts = em.createSTLExportOptions(b, path); opts.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
        ok = em.execute(opts)
        bb = b.boundingBox; size = [round((bb.maxPoint.x - bb.minPoint.x)*10, 1), round((bb.maxPoint.y - bb.minPoint.y)*10, 1), round((bb.maxPoint.z - bb.minPoint.z)*10, 1)]
        manifest.append(dict(part=name, stl=os.path.basename(path), size_mm=size, volume_cm3=round(b.volume, 1), area_cm2=round(b.area, 1), exported=bool(ok), note=note))
        print('%-16s %s  size %s  vol %.1f cm3' % (name, 'ok ' if ok else 'FAIL', size, b.volume))
    json.dump(manifest, open(os.path.join(OUT, 'manifest_fusion.json'), 'w', encoding='utf-8'), indent=1, ensure_ascii=False)
    print('exported', len(manifest), 'parts ->', OUT, '| NOW UNDO this script to restore the document')
