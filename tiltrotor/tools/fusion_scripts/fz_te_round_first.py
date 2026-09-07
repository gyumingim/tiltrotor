# TE full-round fillet (R 2.4 on the 5 mm flat TE) applied BEFORE the wing-pod junction fillet (v32 order).
# Only true TE faces (Y > 520, thickness < 6, span extent > 150) — the recess lips on the hinge plane (Y 484.8) are excluded.
import adsk.core, adsk.fusion
R = 2.4
def ext(bb): return tuple((getattr(bb.maxPoint, a) - getattr(bb.minPoint, a))*10 for a in 'xyz')
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    V = lambda mm: adsk.core.ValueInput.createByReal(mm/10.0)
    for compname, bname in (('airframe_fixed', 'pod_wing_v5'), ('aileron_R', 'aileron_R'), ('aileron_L', 'aileron_L')):
        comp = occs[compname].component; feats = comp.features
        def body():
            for b in comp.bRepBodies:
                if b.name.split(' (')[0] == bname and b.isVisible: return b
        b = body(); n_tl = des.timeline.count; v0 = b.volume
        te_faces = [f for f in b.faces if ext(f.boundingBox)[0] > 150 and ext(f.boundingBox)[1] < 3.5 and 4.0 < ext(f.boundingBox)[2] < 6.0 and f.boundingBox.minPoint.y*10 > 520]
        col = adsk.core.ObjectCollection.create(); n = 0
        for f in te_faces:
            for i in range(f.edges.count):
                e = f.edges.item(i)
                if e.length*10 > 50: col.add(e); n += 1
        if n == 0: print(bname, 'no TE flat face found'); continue
        try:
            fi = feats.filletFeatures.createInput()
            try: fi.edgeSetInputs.addConstantRadiusEdgeSet(col, V(R), True)
            except Exception: fi.addConstantRadiusEdgeSet(col, V(R), True)
            ff = feats.filletFeatures.add(fi)
            if ff.healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState: raise RuntimeError(ff.errorOrWarningMessage or 'unhealthy')
            ff.name = 'fillet_TE_round_R%.1f_%s' % (R, bname)
            print('%s: TE round R%.1f OK on %d edges (%d TE faces) -> %d fillet faces, volume %+.2f cm3' % (bname, R, n, len(te_faces), ff.faces.count, body().volume - v0))
        except Exception as ex:
            print('%s: TE round failed: %s' % (bname, str(ex).splitlines()[0][:80]))
            while des.timeline.count > n_tl:
                try: des.timeline.item(des.timeline.count - 1).entity.deleteMe()
                except Exception: break
    print('timeline', des.timeline.count)
