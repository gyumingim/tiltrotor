# Wing tip rounding (v24 -> v25) on the two tip end faces (x = +-1000) of pod_wing_v5, two stages:
#   A) aft edges E2/E3 (Y 485 -> TE, thickness 11.6 -> 2.5 mm): constant 1.0 mm
#   B) forward loop E1 (upper hinge point -> LE nose r 3 -> lower hinge point): the largest constant radius that works (5 -> 2)
# Spar-bore circles on the tip face and the TE round-face edge are never selected.
import adsk.core, adsk.fusion
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    occs = {root.occurrences.item(i).component.name: root.occurrences.item(i) for i in range(root.occurrences.count)}
    comp = occs['airframe_fixed'].component; feats = comp.features
    def body():
        for b in comp.bRepBodies:
            if b.name == 'pod_wing_v5': return b
    if any(f.name.startswith('fillet_wingtip') for f in feats.filletFeatures): print('ABORT: exists'); return
    def tip_edges(kinds):
        b = body(); col = adsk.core.ObjectCollection.create(); n = 0
        tips = [f for f in b.faces if abs(abs(f.boundingBox.minPoint.x*10) - 1000.0) < 0.2 and abs(abs(f.boundingBox.maxPoint.x*10) - 1000.0) < 0.2 and f.area > 20]
        for f in tips:
            for i in range(f.edges.count):
                e = f.edges.item(i); L = e.length*10; bb = e.boundingBox
                if L > 250: k = 'E1'
                elif 45 < L < 60 and bb.minPoint.y*10 > 480 and bb.maxPoint.y*10 > 530: k = 'E2E3'
                else: continue
                if k in kinds: col.add(e); n += 1
        return col, n
    V = lambda mm: adsk.core.ValueInput.createByReal(mm/10.0)
    def fillet(name, kinds, r):
        n_tl = des.timeline.count; v0 = body().volume
        try:
            col, n = tip_edges(kinds)
            fi = feats.filletFeatures.createInput()
            try: fi.edgeSetInputs.addConstantRadiusEdgeSet(col, V(r), False)
            except Exception: fi.addConstantRadiusEdgeSet(col, V(r), False)
            ff = feats.filletFeatures.add(fi)
            if ff.healthState != adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState: raise RuntimeError(ff.errorOrWarningMessage or 'unhealthy')
            ff.name = name; print('%s R%.1f OK on %d edges: %d faces, volume %+.2f cm3' % (name, r, n, ff.faces.count, body().volume - v0)); return True
        except Exception as ex:
            print('%s R%.1f failed: %s' % (name, r, str(ex).splitlines()[0][:80]))
            while des.timeline.count > n_tl:
                try: des.timeline.item(des.timeline.count - 1).entity.deleteMe()
                except Exception: break
            return False
    okA = False
    for r in (1.0, 0.8):
        if fillet('fillet_wingtip_aft', ('E2E3',), r): okA = True; break
    for r in (5.0, 4.0, 3.0, 2.5, 2.0, 1.5):
        if fillet('fillet_wingtip_fwd', ('E1',), r): break
    else: print('forward loop: no radius worked')
    print('aft stage ok:', okA)
