# v33 fix: the 40 mm tip blocks (x +-960..1000) still had a flat 5 mm TE while the ailerons next to them were rounded.
# Order kept "TE round first": delete the junction fillet, round the tip-block TE (R 2.4), re-apply the junction fillet.
import adsk.core, adsk.fusion
R = 2.4
RADII = [33.0, 32.0, 30.0]
def ext(bb): return tuple((getattr(bb.maxPoint, a) - getattr(bb.minPoint, a))*10 for a in 'xyz')
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    comp = occs['airframe_fixed'].component; feats = comp.features
    V = lambda mm: adsk.core.ValueInput.createByReal(mm/10.0)
    def body():
        for b in comp.bRepBodies:
            if b.name.split(' (')[0] == 'pod_wing_v5' and b.isVisible: return b
    for f in list(feats.filletFeatures):
        if f.name.startswith('fillet_wing_pod'): print('removed', f.name, '->', f.deleteMe())
    b = body(); v0 = b.volume
    tip_faces = []
    for f in b.faces:
        bb = f.boundingBox; e = ext(bb); cx = (bb.minPoint.x + bb.maxPoint.x)*5
        if bb.minPoint.y*10 > 520 and 4.0 < e[2] < 6.0 and e[1] < 3.5 and 30 < e[0] < 50 and abs(cx) > 900: tip_faces.append(f)
    col = adsk.core.ObjectCollection.create(); n = 0
    for f in tip_faces:
        for i in range(f.edges.count):
            ed = f.edges.item(i)
            if ed.length*10 > 30: col.add(ed); n += 1
    print('tip TE faces', len(tip_faces), 'edges', n)
    if len(tip_faces) != 2 or n != 4: print('ABORT: unexpected tip TE topology'); raise RuntimeError('tip TE topology')
    fi = feats.filletFeatures.createInput()
    try: fi.edgeSetInputs.addConstantRadiusEdgeSet(col, V(R), True)
    except Exception: fi.addConstantRadiusEdgeSet(col, V(R), True)
    ff = feats.filletFeatures.add(fi)
    if ff.healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState: raise RuntimeError('tip TE round unhealthy: ' + (ff.errorOrWarningMessage or ''))
    ff.name = 'fillet_TE_round_R%.1f_tip' % R
    print('tip TE round OK -> %d faces, volume %+.2f cm3' % (ff.faces.count, body().volume - v0))
    def kinds(bd):
        k = {}
        for f in bd.faces:
            e = ext(f.boundingBox)
            if abs(e[0] - 100.0) < 0.6 and e[1] > 800: k[f.tempId] = 'pod_out'
            elif abs(e[0] - 97.6) < 0.8 and e[1] > 800: k[f.tempId] = 'pod_in'
            elif e[0] > 500: k[f.tempId] = 'wing'
            else: k[f.tempId] = 'other'
        return k
    def junction(bd):
        k = kinds(bd); c = adsk.core.ObjectCollection.create()
        for ed in bd.edges:
            fs = [ed.faces.item(i) for i in range(ed.faces.count)]
            if sorted(k.get(f.tempId, '?') for f in fs) == ['pod_out', 'wing']: c.add(ed)
        return c
    v1 = body().volume; n_tl = des.timeline.count
    for r in RADII:
        try:
            edges = junction(body())
            fi = feats.filletFeatures.createInput()
            try: fi.edgeSetInputs.addConstantRadiusEdgeSet(edges, V(r), True)
            except Exception: fi.addConstantRadiusEdgeSet(edges, V(r), True)
            jf = feats.filletFeatures.add(fi)
            if jf.healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState:
                print('R%.0f unhealthy' % r); jf.deleteMe(); continue
            jf.name = 'fillet_wing_pod_R%.0f' % r
            print('junction fillet R%.0f OK: %d faces, volume %+.1f cm3' % (r, jf.faces.count, body().volume - v1)); break
        except Exception as ex:
            print('R%.0f failed: %s' % (r, str(ex).splitlines()[0][:80]))
            while des.timeline.count > n_tl:
                try: des.timeline.item(des.timeline.count - 1).entity.deleteMe()
                except Exception: break
    else:
        raise RuntimeError('junction fillet failed at every radius -> whole transaction rolled back')
    print('timeline', des.timeline.count, '| joints', root.asBuiltJoints.count)
