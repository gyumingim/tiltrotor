# Replace the wing-pod junction fillet with the largest constant radius that Fusion accepts (component airframe_fixed).
import adsk.core, adsk.fusion, math
RADII = [40.0, 38.0, 36.0, 35.0, 34.0, 33.0, 32.0, 31.0, 30.0, 29.0, 28.0, 26.0, 25.0]
def ext(bb): return tuple((getattr(bb.maxPoint, a) - getattr(bb.minPoint, a))*10 for a in 'xyz')
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    comp = occs['airframe_fixed'].component; feats = comp.features
    def body():
        for b in comp.bRepBodies:
            if b.name.split(' (')[0] == 'pod_wing_v5' and b.isVisible: return b
    for f in list(feats.filletFeatures):
        if f.name.startswith('fillet_wing_pod'): print('removed', f.name, '->', f.deleteMe())
    def kinds(b):
        k = {}
        for f in b.faces:
            e = ext(f.boundingBox)
            if abs(e[0] - 100.0) < 0.6 and e[1] > 800: k[f.tempId] = 'pod_out'
            elif abs(e[0] - 97.6) < 0.8 and e[1] > 800: k[f.tempId] = 'pod_in'
            elif e[0] > 500: k[f.tempId] = 'wing'
            else: k[f.tempId] = 'other'
        return k
    def junction(b):
        k = kinds(b); col = adsk.core.ObjectCollection.create()
        for ed in b.edges:
            fs = [ed.faces.item(i) for i in range(ed.faces.count)]
            if sorted(k.get(f.tempId, '?') for f in fs) == ['pod_out', 'wing']: col.add(ed)
        return col
    v0 = body().volume; n_tl = des.timeline.count
    for r in RADII:
        try:
            edges = junction(body())
            if edges.count == 0: print('no junction edges'); return
            fi = feats.filletFeatures.createInput(); val = adsk.core.ValueInput.createByReal(r/10.0)
            try: fi.edgeSetInputs.addConstantRadiusEdgeSet(edges, val, True)
            except Exception: fi.addConstantRadiusEdgeSet(edges, val, True)
            ff = feats.filletFeatures.add(fi)
            if ff.healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState:
                print('R%.0f unhealthy: %s' % (r, (ff.errorOrWarningMessage or '')[:70])); ff.deleteMe(); continue
            ff.name = 'fillet_wing_pod_R%.0f' % r
            b = body(); print('fillet R%.0f OK: %d faces, volume %+.1f cm3' % (r, ff.faces.count, b.volume - v0))
            for i in range(ff.faces.count):
                bb = ff.faces.item(i).boundingBox; print('   face %d area %.1f cm2 x[%.0f,%.0f] y[%.0f,%.0f] z[%.1f,%.1f]' % (i, ff.faces.item(i).area, bb.minPoint.x*10, bb.maxPoint.x*10, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10))
            return
        except Exception as ex:
            print('R%.0f failed: %s' % (r, str(ex).splitlines()[0][:80]))
            while des.timeline.count > n_tl:
                try: des.timeline.item(des.timeline.count - 1).entity.deleteMe()
                except Exception: break
    print('NO fillet succeeded')
