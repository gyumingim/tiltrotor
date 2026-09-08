import adsk.core, adsk.fusion
# pairwise overlap test among visible bodies in the tail region (Y max > 850), temporary copies + boolean intersect
def run(_context: str):
    app = adsk.core.Application.get(); des = adsk.fusion.Design.cast(app.activeProduct); root = des.rootComponent
    tmp = adsk.fusion.TemporaryBRepManager.get()
    allb = [('root', b) for b in root.bRepBodies]
    for i in range(root.occurrences.count):
        occ = root.occurrences.item(i)
        allb += [(occ.component.name, b) for b in occ.bRepBodies]
    near = [(w, b) for w, b in allb if b.isVisible and b.volume > 0.005 and b.boundingBox.maxPoint.y*10 > 850]
    print('visible bodies in the tail region:', len(near))
    hits = []; n_pairs = 0
    for i in range(len(near)):
        for j in range(i + 1, len(near)):
            a, c = near[i][1], near[j][1]
            ba, bc = a.boundingBox, c.boundingBox
            if ba.maxPoint.x < bc.minPoint.x or bc.maxPoint.x < ba.minPoint.x or ba.maxPoint.y < bc.minPoint.y or bc.maxPoint.y < ba.minPoint.y or ba.maxPoint.z < bc.minPoint.z or bc.maxPoint.z < ba.minPoint.z: continue
            n_pairs += 1
            try:
                ca = tmp.copy(a); tmp.booleanOperation(ca, tmp.copy(c), adsk.fusion.BooleanTypes.IntersectionBooleanType); v = ca.volume
            except Exception: v = -1
            if v > 0.001 or v < 0: hits.append((a.name, c.name, v))
    print('bbox-overlapping pairs tested:', n_pairs, '| real overlaps (> 0.001 cm3):', len(hits))
    for h in sorted(hits, key=lambda t: -t[2]): print('  %-26s x %-26s %.3f cm3' % h)
