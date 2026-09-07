# Wing-pod junction fillet on pod_wing_v5 inside the airframe_fixed component (v23: pod Ø100, wing datum z 21.25).
# Junction edges = edges shared by the pod's outer revolved face and a wing face; constant radius, largest that succeeds.
import adsk.core, adsk.fusion, math
RADII = [10.0, 8.0, 6.0, 5.0, 4.0]
def ext(bb): return tuple((getattr(bb.maxPoint, a) - getattr(bb.minPoint, a))*10 for a in 'xyz')
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    comp = occs['airframe_fixed'].component; feats = comp.features
    def body():
        for b in comp.bRepBodies:
            if b.name == 'pod_wing_v5': return b
    b = body()
    if any(f.name.startswith('fillet_wing_pod') for f in feats.filletFeatures): print('ABORT: fillet exists'); return
    # classify faces
    def kinds(b):
        k = {}
        for f in b.faces:
            e = ext(f.boundingBox)
            if abs(e[0] - 100.0) < 0.6 and e[1] > 800: k[f.tempId] = 'pod_out'
            elif abs(e[0] - 97.6) < 0.8 and e[1] > 800: k[f.tempId] = 'pod_in'
            elif e[0] > 500: k[f.tempId] = 'wing'
            else: k[f.tempId] = 'other'
        return k
    k = kinds(b)
    from collections import Counter
    print('faces:', Counter(k.values()))
    def junction(b, k):
        col = adsk.core.ObjectCollection.create(); info = []
        for ed in b.edges:
            fs = [ed.faces.item(i) for i in range(ed.faces.count)]
            if sorted(k.get(f.tempId, '?') for f in fs) == ['pod_out', 'wing']:
                col.add(ed); bb = ed.boundingBox
                pe = ed.evaluator.getParameterExtents(); ok, pt = ed.evaluator.getPointAtParameter((pe[1] + pe[2]) / 2)
                n = [f.evaluator.getNormalAtPoint(pt)[1] for f in fs]
                info.append((round(ed.length*10, 1), round(bb.minPoint.z*10, 1), round(bb.maxPoint.z*10, 1), round(math.degrees(math.acos(max(-1, min(1, n[0].dotProduct(n[1]))))))))
        return col, info
    edges, info = junction(b, k)
    print('junction edges: %d' % edges.count, info)
    if edges.count == 0: print('ABORT: no junction edges'); return
    v0 = b.volume; n_tl = des.timeline.count
    for r in RADII:
        try:
            b = body(); k = kinds(b); edges, _ = junction(b, k)
            fi = feats.filletFeatures.createInput(); val = adsk.core.ValueInput.createByReal(r/10.0)
            try: fi.edgeSetInputs.addConstantRadiusEdgeSet(edges, val, True)
            except Exception: fi.addConstantRadiusEdgeSet(edges, val, True)
            ff = feats.filletFeatures.add(fi)
            if ff.healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState:
                print('R%.0f unhealthy: %s' % (r, ff.errorOrWarningMessage[:60])); ff.deleteMe(); continue
            ff.name = 'fillet_wing_pod_R%.0f' % r
            b = body(); print('fillet R%.0f OK: %d faces added, volume %+.1f cm3' % (r, ff.faces.count, b.volume - v0))
            for i in range(ff.faces.count):
                bb = ff.faces.item(i).boundingBox; print('   face %d area %.1f cm2 x[%.0f,%.0f] y[%.0f,%.0f] z[%.1f,%.1f]' % (i, ff.faces.item(i).area, bb.minPoint.x*10, bb.maxPoint.x*10, bb.minPoint.y*10, bb.maxPoint.y*10, bb.minPoint.z*10, bb.maxPoint.z*10))
            return
        except Exception as ex:
            print('R%.0f failed: %s' % (r, str(ex).splitlines()[0][:70]))
            while des.timeline.count > n_tl:
                try: des.timeline.item(des.timeline.count - 1).entity.deleteMe()
                except Exception: break
    print('NO fillet succeeded')
